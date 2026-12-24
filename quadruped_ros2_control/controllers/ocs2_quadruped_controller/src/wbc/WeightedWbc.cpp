//
// Created by qiayuan on 22-12-23.
//

#include "ocs2_quadruped_controller/wbc/WeightedWbc.h"

#include <qpOASES.hpp>
#include <Eigen/QR>
#include <fstream>
#include <iomanip>
#include <cstdlib>
#include <algorithm>
#include <cmath>
#include <ocs2_centroidal_model/AccessHelperFunctions.h>
#include <gz_quadruped_hardware/actuator.hpp>

#include <boost/property_tree/info_parser.hpp>
#include <boost/property_tree/ptree.hpp>
#include <ocs2_core/misc/LoadData.h>

namespace ocs2::legged_robot
{
    vector_t WeightedWbc::update(const vector_t& stateDesired, const vector_t& inputDesired,
                                 const vector_t& rbdStateMeasured, size_t mode,
                                 scalar_t period)
    {
        WbcBase::update(stateDesired, inputDesired, rbdStateMeasured, mode, period);

        // First track the accepted swing (MPC PD when unavailable). Safety projects its
        // feasible output, keeping baseline and correction in the same space.
        Task swingTask = formulateSwingLegTask();
        const Task otherTasks = formulateBaseAccelTask(stateDesired, inputDesired, period) * weightBaseAccel_ +
            formulateContactForceTask(inputDesired) * weightContactForce_;
        const Task dynamics = formulateConstraints();
        Task safetyDynamics = dynamics;
        vector_t qpSol = vector_t::Zero(getNumDecisionVars());
        const auto solve = [&](const Task& constraints) {
            const Task weighedTask = swingTask * weightSwingLeg_ + otherTasks;
            size_t numConstraints = constraints.b_.size() + constraints.f_.size();

            Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> A(numConstraints, getNumDecisionVars());
            vector_t lbA(numConstraints), ubA(numConstraints); // clang-format off
            A << constraints.a_,
                    constraints.d_;

            lbA << constraints.b_,
                    -qpOASES::INFTY * vector_t::Ones(constraints.f_.size());
            ubA << constraints.b_,
                    constraints.f_; // clang-format on

            // Cost
            Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> H =
                weighedTask.a_.transpose() * weighedTask.a_;
            vector_t g = -weighedTask.a_.transpose() * weighedTask.b_;

            // Solve
            auto qpProblem = qpOASES::QProblem(getNumDecisionVars(), numConstraints);
            qpOASES::Options options;
            options.setToMPC();
            options.printLevel = qpOASES::PL_NONE;
            options.enableEqualities = qpOASES::BT_TRUE;
            qpProblem.setOptions(options);
            // A cold start can need >20 iterations even during standing up.
            int nWsr = 100;

            solver_status_ = qpProblem.init(H.data(), g.data(), A.data(), nullptr, nullptr, lbA.data(), ubA.data(), nWsr);
            solver_iterations_ = nWsr;
            qpSol.setZero();
            const auto primalStatus = qpProblem.getPrimalSolution(qpSol.data());
            const vector_t value = A * qpSol;
            constraint_violation_ = std::max(0.0, std::max((lbA - value).maxCoeff(), (value - ubA).maxCoeff()));
            return primalStatus == qpOASES::SUCCESSFUL_RETURN && qpSol.allFinite() &&
                constraint_violation_ <= 1e-5 &&
                (solver_status_ == qpOASES::SUCCESSFUL_RETURN || solver_status_ == qpOASES::RET_MAX_NWSR_REACHED);
        };
        solution_valid_ = solve(dynamics);
        const vector_t originalBaseline = qpSol;
        vector_t jointPd = vector_t::Zero(info_.actuatedDofNum);
        vector_t torqueLower(info_.actuatedDofNum), torqueUpper(info_.actuatedDofNum);
        actuator_prediction_ = vector_t::Constant(info_.actuatedDofNum, std::numeric_limits<double>::quiet_NaN());
        actuator_model_valid_ = false;
        bool safetyProjection = false;
        bool baselineReachable = true;
        bool actuatorPredictionAvailable = false;
        if (solution_valid_ && swing_safety_callback_ && actuatorSafetyModel_) {
            // Predict the nominal tracking QP's *net*
            // torque, including the hardware PD, before projecting for safety.
            const auto qDesired = mapping_.getPinocchioJointPosition(stateDesired);
            jointPd = joint_kp_ * (qDesired.tail(info_.actuatedDofNum) - q_measured_.tail(info_.actuatedDofNum)) +
                joint_kd_ * (centroidal_model::getJointVelocities(inputDesired, info_) - v_measured_.tail(info_.actuatedDofNum));
            for (size_t leg = 0; leg < touchdown_adjustment_.size(); ++leg)
                if (touchdown_adjustment_[leg] != TouchdownAdjustment::None) jointPd.segment<3>(3*leg).setZero();
            if (motor_current_.size() == info_.actuatedDofNum && motor_applied_.size() == info_.actuatedDofNum &&
                motor_current_.allFinite() && motor_applied_.allFinite()) {
                gazebo::Actuator_ motor;
                for (size_t i = 0; i < info_.actuatedDofNum; ++i) {
                    const double speed = v_measured_(6 + i);
                    const double tnLow = motor.GetTorque(-1e6, speed), tnHigh = motor.GetTorque(1e6, speed);
                    const double currentLow = motor.getActuatorT(motor_current_[i] - 3.0, motor_applied_[i]);
                    const double currentHigh = motor.getActuatorT(motor_current_[i] + 3.0, motor_applied_[i]);
                    torqueLower[i] = std::max(tnLow, currentLow);
                    torqueUpper[i] = std::min(tnHigh, currentHigh);
                    const double target = motor.GetTorque(originalBaseline.tail(info_.actuatedDofNum)[i] + jointPd[i], speed);
                    const double current = motor.getActuatorI(target, speed);
                    actuator_prediction_[i] = std::abs(current - motor_current_[i]) <= 3.0 ? target :
                        motor.getActuatorT(std::clamp(current, motor_current_[i] - 3.0, motor_current_[i] + 3.0), motor_applied_[i]);
                    baselineReachable &= std::abs(current - motor_current_[i]) <= 3.0 &&
                        std::abs(target - originalBaseline.tail(info_.actuatedDofNum)[i] - jointPd[i]) <= 1e-8;
                }
                // Contact-constrained forward dynamics of the baseline actuator
                // output. Preserve this body/support acceleration, not the
                // ideal WBC acceleration that omitted PD and motor saturation.
                const int nMotion = info_.generalizedCoordinatesNum + 3 * info_.numThreeDofContacts;
                // Commands are held while hardware PD keeps evolving at 1 kHz.
                // Freeze configuration/contact over this WBC period and integrate
                // PD plus passive resistance. Torque remains the INITIAL net input,
                // so existing motor bounds and final PD compensation still apply.
                for (size_t i=0;i<info_.actuatedDofNum;++i) {
                    const double kp = joint_kp_;
                    const double kd = joint_kd_;
                    const double holdGain = .5*period*(kd+safetyJointDamping_) + period*period*kp/6.;
                    const double velocity=v_measured_[6+i];
                    safetyDynamics.a_(6+i,6+i) += holdGain;
                    // Resistance at the initial state is already in dynamics.
                    safetyDynamics.b_[6+i] -= .5*period*kp*velocity;
                }
                const matrix_t forwardA = safetyDynamics.a_.leftCols(nMotion);
                const vector_t forwardB = safetyDynamics.b_ - safetyDynamics.a_.rightCols(info_.actuatedDofNum) * actuator_prediction_;
                const vector_t motion = forwardA.completeOrthogonalDecomposition().solve(forwardB);
                vector_t physical = originalBaseline;
                physical.head(nMotion) = motion;
                physical.tail(info_.actuatedDofNum) = actuator_prediction_;
                actuatorPredictionAvailable = physical.allFinite() &&
                    (safetyDynamics.a_ * physical - safetyDynamics.b_).lpNorm<Eigen::Infinity>() < 1e-5 &&
                    (torqueUpper - torqueLower).minCoeff() >= 0.0;
                // The hold model assumes the requested current has already
                // been reached. A slew-limited initial torque continues changing
                // at 1 kHz; its frozen prediction cannot certify this WBC hold.
                actuator_model_valid_ = actuatorPredictionAvailable && baselineReachable &&
                    (dynamics.d_ * physical - dynamics.f_).maxCoeff() < 1e-5;
                if (actuatorPredictionAvailable) qpSol = std::move(physical);
            }
        }
        baseline_foot_acceleration_.setConstant(std::numeric_limits<double>::quiet_NaN());
        if (solution_valid_) {
            for (size_t i = 0; i < info_.numThreeDofContacts; ++i) {
                baseline_foot_acceleration_.col(i) = j_.middleRows<3>(3 * i) *
                    qpSol.head(info_.generalizedCoordinatesNum) + foot_acceleration_bias_.segment<3>(3 * i);
            }
        }
        if (solution_valid_ && swing_safety_callback_) {
            swingTask = formulateSwingLegTask(&baseline_foot_acceleration_);
        }
        const vector_t experimentBaseline = qpSol;
        const bool constrained = swing_safety_constraints_.f_.size() > 0;
        const auto baselineSafe = [&](const Task& safety, const vector_t& baseline) {
            return (safety.f_ - safety.d_ * baseline).minCoeff() >= -1e-8;
        };
        if (solution_valid_ && constrained && actuatorSafetyModel_ && !actuator_model_valid_) {
            for (auto& result : safety_results_) {
                if (!result.active()) continue;
                if (result.tubeRowCount > 0) result.tubeStatus = SafetyFilterStatus::JointInfeasible;
                result.status = SafetyFilterStatus::JointInfeasible;
            }
        } else if (solution_valid_ && constrained && !baselineSafe(swing_safety_constraints_, qpSol)) {
            // First preserve the feasible baseline's body acceleration. Merely
            // adding foot rows to a weighted objective allows them to sacrifice
            // body support even when the combined QP is mathematically feasible.
            const vector_t baseline = qpSol;
            const auto baselineStatus = solver_status_;
            const auto baselineIterations = solver_iterations_;
            const auto baselineViolation = constraint_violation_;
            matrix_t body = matrix_t::Zero(6, getNumDecisionVars());
            body.leftCols(6).setIdentity();
            const Task preserveBody(body, baseline.head(6), matrix_t(), vector_t());
            const int nForces = 3 * info_.numThreeDofContacts;
            matrix_t forceBox = matrix_t::Zero(2 * nForces, getNumDecisionVars());
            forceBox.block(0, info_.generalizedCoordinatesNum, nForces, nForces).setIdentity();
            forceBox.bottomRows(nForces) = -forceBox.topRows(nForces);
            vector_t forceBounds(2 * nForces);
            forceBounds << baseline.segment(info_.generalizedCoordinatesNum, nForces),
                          -baseline.segment(info_.generalizedCoordinatesNum, nForces);
            forceBounds.array() += safetyContactForceDeviation_;
            const Task preserveSupport(matrix_t(), vector_t(), forceBox, forceBounds);
            // The reference PD+feedforward target can already differ from the
            // original MPC/WBC task. Its correction box alone does not bound
            // how far the safety solve moves the feasible baseline output.
            matrix_t footBox(2 * swingTask.a_.rows(), getNumDecisionVars());
            footBox << swingTask.a_, -swingTask.a_;
            const vector_t baselineFoot = swingTask.a_ * baseline;
            vector_t footBounds(footBox.rows());
            footBounds << baselineFoot, -baselineFoot;
            footBounds.array() += safetyAccelerationDeviation_;
            const Task preserveSwing(matrix_t(), vector_t(), footBox, footBounds);
            // A geometric Z barrier has no authority to change horizontal
            // progress, or to use another unconstrained swing foot as a
            // compensator. Preserve axes outside the active safety normals.
            const auto preserveUnconstrained = [&](bool geometryOnly) {
                matrix_t unchanged = matrix_t::Zero(3 * (info_.numThreeDofContacts-num_contacts_), getNumDecisionVars());
                Eigen::Index unchangedRows = 0;
                for (size_t leg = 0; leg < info_.numThreeDofContacts; ++leg) {
                    if (contact_flag_[leg]) continue;
                    const auto& result = safety_results_[leg];
                    if (result.active() && (result.status == SafetyFilterStatus::LandingSolved ||
                        result.status == SafetyFilterStatus::LandingGeometryOnly ||
                        (!geometryOnly && result.tubeRowCount > 0))) continue;
                    for (int axis = 0; axis < 3; ++axis) {
                        if (result.active() && (result.tubeRowBegin <= 0 ||
                            result.accelerationA.col(axis).head(result.tubeRowBegin).norm()>1e-10)) continue;
                        unchanged.block(unchangedRows++, 0, 1, info_.generalizedCoordinatesNum) =
                            j_.row(3*leg+axis);
                    }
                }
                unchanged.conservativeResize(unchangedRows, Eigen::NoChange);
                const vector_t target = unchanged * baseline;
                return Task(unchanged, target, matrix_t(), vector_t());
            };
            Task actuatorBounds(getNumDecisionVars());
            if (actuatorPredictionAvailable) {
                matrix_t d = matrix_t::Zero(2 * info_.actuatedDofNum, getNumDecisionVars());
                d.topRightCorner(info_.actuatedDofNum, info_.actuatedDofNum).setIdentity();
                d.bottomRows(info_.actuatedDofNum) = -d.topRows(info_.actuatedDofNum);
                vector_t bound(2 * info_.actuatedDofNum); bound << torqueUpper, -torqueLower;
                actuatorBounds = Task(matrix_t(), vector_t(), d, bound);
            }
            const Task constrainedDynamics = safetyDynamics + actuatorBounds + preserveBody + preserveSupport + preserveSwing;
            const auto restoreBaseline = [&]() {
                qpSol = baseline;
                solver_status_ = baselineStatus;
                solver_iterations_ = baselineIterations;
                constraint_violation_ = baselineViolation;
            };
            safetyProjection = solve(constrainedDynamics + preserveUnconstrained(false) + swing_safety_constraints_);
            if (!safetyProjection) {
                std::vector<Eigen::Index> geometryRows;
                if (!strict_swing_safety_) {
                    Eigen::Index offset = 0;
                    for (const auto& result : safety_results_) {
                        if (!result.active()) continue;
                        for (int row = 0; row < result.activeRows; ++row) {
                            if (row < result.tubeRowBegin || row >= result.tubeRowBegin + result.tubeRowCount)
                                geometryRows.push_back(offset + row);
                        }
                        offset += result.activeRows;
                    }
                }
                bool geometryFeasible = false;
                if (!geometryRows.empty() && static_cast<Eigen::Index>(geometryRows.size()) < swing_safety_constraints_.f_.size()) {
                    Task geometry(matrix_t(), vector_t(),
                        swing_safety_constraints_.d_(geometryRows, Eigen::all), swing_safety_constraints_.f_(geometryRows));
                    if (baselineSafe(geometry, baseline)) {
                        restoreBaseline();
                        geometryFeasible = true;
                    } else {
                        safetyProjection = solve(constrainedDynamics + preserveUnconstrained(true) + geometry);
                        geometryFeasible = safetyProjection;
                    }
                    if (geometryFeasible) swing_safety_constraints_ = std::move(geometry);
                }
                for (auto& result : safety_results_) {
                    if (!result.active()) continue;
                    if (result.tubeRowCount > 0) {
                        result.tubeStatus = SafetyFilterStatus::JointInfeasible;
                        if (geometryFeasible) {
                            const int tail = result.activeRows - result.tubeRowBegin - result.tubeRowCount;
                            result.accelerationA.middleRows(result.tubeRowBegin, tail) =
                                result.accelerationA.bottomRows(tail).eval();
                            result.accelerationB.segment(result.tubeRowBegin, tail) =
                                result.accelerationB.tail(tail).eval();
                            result.activeRows -= result.tubeRowCount;
                            result.accelerationA.conservativeResize(result.activeRows, Eigen::NoChange);
                            result.accelerationB.conservativeResize(result.activeRows);
                            result.tubeRowCount = 0;
                            result.status = result.status == SafetyFilterStatus::LandingSolved ?
                                SafetyFilterStatus::LandingGeometryOnly : SafetyFilterStatus::GeometryOnly;
                        }
                    }
                    if (!geometryFeasible) result.status = SafetyFilterStatus::JointInfeasible;
                }
                if (!geometryFeasible) restoreBaseline();
            }
        }
        // The predicted nominal actuation is an intervention centre even
        // when its torques or contact forces violate the WBC inequalities.
        // Only an accepted constrained solution can then certify the command.
        if (solution_valid_ && constrained) {
            for (size_t i = 0; i < info_.numThreeDofContacts; ++i) {
                const auto& result = safety_results_[i];
                if (!result.active()) continue;
                const vector3_t acceleration =
                    j_.middleRows<3>(3 * i) * qpSol.head(info_.generalizedCoordinatesNum) +
                    foot_acceleration_bias_.segment<3>(3 * i);
                safety_residuals_[i] = (result.accelerationB - result.accelerationA * acceleration).minCoeff();
            }
        }
        // guardrail: opt-in synchronous diagnostic I/O changes runtime; never
        // use instrumented WBC latency as an uninstrumented performance claim.
        const char* exportPath=std::getenv("FIXED_TOUCHDOWN_EXPORT");
        if (exportPath && solution_valid_ && std::isfinite(experiment_time_) &&
            experiment_time_-last_experiment_time_>=0.0199) {
            last_experiment_time_=experiment_time_;
            std::ofstream out(exportPath,std::ios::app);
            const auto writeMatrix=[&](const char* name,const auto& m){
                out<<",\""<<name<<"\":[";
                for(int i=0;i<m.rows();++i){out<<(i?",":"")<<"[";
                    for(int k=0;k<m.cols();++k){if(k)out<<",";
                        if(std::isfinite(m(i,k)))out<<m(i,k);else out<<"null";}
                    out<<"]";}out<<"]";
            };
            out<<std::setprecision(17)<<"{\"time\":"<<experiment_time_
               <<",\"mode\":"<<mode<<",\"actuator_valid\":"<<actuator_model_valid_
               <<",\"safety_projection\":"<<safetyProjection;
            const auto& executionDynamics=actuatorPredictionAvailable ? safetyDynamics : dynamics;
            writeMatrix("E",executionDynamics.a_);writeMatrix("e",executionDynamics.b_);
            writeMatrix("D",dynamics.d_);writeMatrix("d",dynamics.f_);
            writeMatrix("H",swing_safety_constraints_.d_);writeMatrix("h",swing_safety_constraints_.f_);
            writeMatrix("q",qpSol);writeMatrix("baseline",experimentBaseline);
            writeMatrix("J",j_);writeMatrix("drift",foot_acceleration_bias_);
            writeMatrix("nominal",nominal_foot_acceleration_);
            writeMatrix("reference",reference_foot_acceleration_);
            writeMatrix("tracking",foot_tracking_);
            if(actuatorPredictionAvailable){writeMatrix("torque_lower",torqueLower);writeMatrix("torque_upper",torqueUpper);}
            out<<",\"force_delta\":"<<safetyContactForceDeviation_
               <<",\"accel_delta\":"<<safetyAccelerationDeviation_;
            for(size_t i=0;i<4;++i){
                const std::string name="planes_"+std::to_string(i);
                writeMatrix(name.c_str(),safety_results_[i].hocbfDiagnostics);
                out<<",\"status_"<<i<<"\":"<<int(safety_results_[i].status);
            }
            out<<"}\n";
        }
        if (!solution_valid_) qpSol.setZero();
        commanded_foot_acceleration_.setConstant(std::numeric_limits<double>::quiet_NaN());
        if (solution_valid_) {
            for (size_t i=0;i<info_.numThreeDofContacts;++i) {
                commanded_foot_acceleration_.col(i)=j_.middleRows<3>(3*i)*qpSol.head(info_.generalizedCoordinatesNum)+
                    foot_acceleration_bias_.segment<3>(3*i);
            }
        }
        if (solution_valid_ && actuatorSafetyModel_ && swing_safety_callback_) {
            if (safetyProjection && actuator_model_valid_) {
                actuator_prediction_ = qpSol.tail(info_.actuatedDofNum);
                // Compensate PD only for the accepted net-torque correction.
                // The unchanged baseline is never globally PD-cancelled.
                qpSol.tail(info_.actuatedDofNum) -= jointPd;
            } else {
                qpSol.tail(info_.actuatedDofNum) = originalBaseline.tail(info_.actuatedDofNum);
            }
        }
        return qpSol;
    }

    Task WeightedWbc::formulateConstraints()
    {
        return formulateFloatingBaseEomTask() + formulateTorqueLimitsTask() + formulateFrictionConeTask() +
            formulateNoContactMotionTask();
    }

    void WeightedWbc::loadTasksSetting(const std::string& taskFile, bool verbose)
    {
        WbcBase::loadTasksSetting(taskFile, verbose);

        boost::property_tree::ptree pt;
        read_info(taskFile, pt);
        safetyContactForceDeviation_ = pt.get<scalar_t>("swingLegTask.safetyContactForceDeviation", 5.0);
        safetyAccelerationDeviation_ = pt.get<scalar_t>("swing_trajectory_config.safetyFilterMaxCorrection", 40.0);
        if (!std::isfinite(safetyContactForceDeviation_) || safetyContactForceDeviation_ <= 0.0) {
            throw std::invalid_argument("swingLegTask.safetyContactForceDeviation must be positive.");
        }
        if (!std::isfinite(safetyAccelerationDeviation_) || safetyAccelerationDeviation_ <= 0.0) {
            throw std::invalid_argument("swing_trajectory_config.safetyFilterMaxCorrection must be positive.");
        }
        const std::string prefix = "weight.";
        if (verbose)
        {
            std::cerr << "\n #### WBC weight:";
            std::cerr << "\n #### =============================================================================\n";
        }
        loadData::loadPtreeValue(pt, weightSwingLeg_, prefix + "swingLeg", verbose);
        loadData::loadPtreeValue(pt, weightBaseAccel_, prefix + "baseAccel", verbose);
        loadData::loadPtreeValue(pt, weightContactForce_, prefix + "contactForce", verbose);
    }
} // namespace legged
