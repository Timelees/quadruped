//
// Created by qiayuan on 2022/7/1.
//

#include "ocs2_quadruped_controller/wbc/WbcBase.h"

#include <utility>
#include <ocs2_centroidal_model/AccessHelperFunctions.h>
#include <ocs2_centroidal_model/ModelHelperFunctions.h>
#include <ocs2_core/misc/LoadData.h>
#include <pinocchio/fwd.hpp>  // forward declarations must be included first.
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/rnea.hpp>

namespace ocs2::legged_robot
{
    WbcBase::WbcBase(const PinocchioInterface& pinocchioInterface, CentroidalModelInfo info,
                     const PinocchioEndEffectorKinematics& eeKinematics)
        : pinocchio_interface_measured_(pinocchioInterface),
          pinocchio_interface_desired_(pinocchioInterface),
          info_(std::move(info)),
          ee_kinematics_(eeKinematics.clone()),
          mapping_(info_),
          input_last_(vector_t::Zero(info_.inputDim))
    {
        num_decision_vars_ = info_.generalizedCoordinatesNum + 3 * info_.numThreeDofContacts + info_.actuatedDofNum;
        q_measured_ = vector_t(info_.generalizedCoordinatesNum);
        v_measured_ = vector_t(info_.generalizedCoordinatesNum);
    }

    vector_t WbcBase::update(const vector_t& stateDesired, const vector_t& inputDesired,
                             const vector_t& rbdStateMeasured, size_t mode,
                             scalar_t period)
    {
        contact_flag_ = modeNumber2StanceLeg(mode);
        if (contact_feedback_enabled_)
            support_load_.update(contact_flag_, contact_force_feedback_, std::max(0., period));
        num_contacts_ = 0;
        for (const bool flag : contact_flag_)
        {
            if (flag)
            {
                num_contacts_++;
            }
        }

        updateMeasured(rbdStateMeasured);
        updateDesired(stateDesired, inputDesired);

        return {};
    }

    void WbcBase::updateMeasured(const vector_t& rbdStateMeasured)
    {
        q_measured_.head<3>() = rbdStateMeasured.segment<3>(3);     // 基座位置
        q_measured_.segment<3>(3) = rbdStateMeasured.head<3>();     // 基座姿态
        q_measured_.tail(info_.actuatedDofNum) = rbdStateMeasured.segment(6, info_.actuatedDofNum);     // 关节角度
        v_measured_.head<3>() = rbdStateMeasured.segment<3>(info_.generalizedCoordinatesNum + 3);       // 基座线速度
        v_measured_.segment<3>(3) = getEulerAnglesZyxDerivativesFromGlobalAngularVelocity<scalar_t>(
            q_measured_.segment<3>(3), rbdStateMeasured.segment<3>(info_.generalizedCoordinatesNum));
        v_measured_.tail(info_.actuatedDofNum) = rbdStateMeasured.segment(
            info_.generalizedCoordinatesNum + 6, info_.actuatedDofNum);

        const auto& model = pinocchio_interface_measured_.getModel();
        auto& data = pinocchio_interface_measured_.getData();

        // For floating base EoM task
        forwardKinematics(model, data, q_measured_, v_measured_);
        computeJointJacobians(model, data);
        updateFramePlacements(model, data);
        crba(model, data, q_measured_);
        data.M.triangularView<Eigen::StrictlyLower>() = data.M.transpose().triangularView<Eigen::StrictlyLower>();
        nonLinearEffects(model, data, q_measured_, v_measured_);
        // RNEA omits passive joint resistance. Use the same calibrated model
        // in nominal inverse dynamics and the actuator forward prediction.
        // guardrail: tanh approximates breakaway friction; its residual still
        // needs a validated disturbance bound before claiming a robust Tube.
        for (size_t i = 6; i < info_.generalizedCoordinatesNum; ++i) {
            data.nle[i] += safetyJointDamping_ * v_measured_[i] +
                safetyJointFriction_ * std::tanh(v_measured_[i] / .10);
        }
        
        // 足端雅可比
        j_ = matrix_t(3 * info_.numThreeDofContacts, info_.generalizedCoordinatesNum);
        for (size_t i = 0; i < info_.numThreeDofContacts; ++i)
        {
            Eigen::Matrix<scalar_t, 6, Eigen::Dynamic> jac;
            jac.setZero(6, info_.generalizedCoordinatesNum);
            getFrameJacobian(model, data, info_.endEffectorFrameIndices[i], pinocchio::LOCAL_WORLD_ALIGNED,
                             jac);
            // 取前 3 行（线速度部分）
            j_.block(3 * i, 0, 3, info_.generalizedCoordinatesNum) = jac.template topRows<3>();
        }

        // Zero-qdd classical FK includes the configuration-dependent bias of
        // Translation + SphericalZYX, which this Pinocchio Jdot path omits.
        forwardKinematics(model, data, q_measured_, v_measured_, vector_t::Zero(model.nv).eval());
        foot_acceleration_bias_.resize(3 * info_.numThreeDofContacts);
        for (size_t i = 0; i < info_.numThreeDofContacts; ++i)
        {
            foot_acceleration_bias_.segment<3>(3 * i) = getFrameClassicalAcceleration(
                model, data, info_.endEffectorFrameIndices[i], pinocchio::LOCAL_WORLD_ALIGNED).linear();
        }
    }

    void WbcBase::updateDesired(const vector_t& stateDesired, const vector_t& inputDesired)
    {
        const auto& model = pinocchio_interface_desired_.getModel();
        auto& data = pinocchio_interface_desired_.getData();

        mapping_.setPinocchioInterface(pinocchio_interface_desired_);
        // stateDesired 映射为 Pinocchio 广义坐标（qDesired）
        const auto qDesired = mapping_.getPinocchioJointPosition(stateDesired);
        forwardKinematics(model, data, qDesired);
        computeJointJacobians(model, data, qDesired);
        updateFramePlacements(model, data);
        updateCentroidalDynamics(pinocchio_interface_desired_, info_, qDesired);
        // 映射期望速度（vDesired），更新运动学
        const vector_t vDesired = mapping_.getPinocchioJointVelocity(stateDesired, inputDesired);
        forwardKinematics(model, data, qDesired, vDesired);
    }

    Eigen::Matrix<scalar_t, 6, 1> WbcBase::comTracking()
    {
        // Reuse the kinematics already computed for this WBC tick.
        Eigen::Matrix<scalar_t, 6, 1> result;
        result.head<3>() = pinocchio::centerOfMass(pinocchio_interface_measured_.getModel(),
            pinocchio_interface_measured_.getData(), false);
        result.tail<3>() = pinocchio::centerOfMass(pinocchio_interface_desired_.getModel(),
            pinocchio_interface_desired_.getData(), false);
        return result;
    }

    Task WbcBase::formulateFloatingBaseEomTask()
    {
        const auto& data = pinocchio_interface_measured_.getData();
        // 选择矩阵  s（12 × 18）选择关节力矩，忽略基座自由度
        matrix_t s(info_.actuatedDofNum, info_.generalizedCoordinatesNum);
        s.block(0, 0, info_.actuatedDofNum, 6).setZero();
        s.block(0, 6, info_.actuatedDofNum, info_.actuatedDofNum).setIdentity();
        // 等式约束
        matrix_t a = (matrix_t(info_.generalizedCoordinatesNum, num_decision_vars_) << data.M, -j_.transpose(), -s.
            transpose()).finished();
        vector_t b = -data.nle;

        return {a, b, matrix_t(), vector_t()};
    }

    Task WbcBase::formulateTorqueLimitsTask()
    {
        // 约束力矩
        matrix_t d(2 * info_.actuatedDofNum, num_decision_vars_);
        d.setZero();
        matrix_t i = matrix_t::Identity(info_.actuatedDofNum, info_.actuatedDofNum);
        d.block(0, info_.generalizedCoordinatesNum + 3 * info_.numThreeDofContacts, info_.actuatedDofNum,
                info_.actuatedDofNum) = i;
        d.block(info_.actuatedDofNum, info_.generalizedCoordinatesNum + 3 * info_.numThreeDofContacts,
                info_.actuatedDofNum,
                info_.actuatedDofNum) = -i;
        vector_t f(2 * info_.actuatedDofNum);   // 约束边界
        for (size_t l = 0; l < 2 * info_.actuatedDofNum / 3; ++l)
        {
            f.segment<3>(3 * l) = torque_limits_;
        }

        return {matrix_t(), vector_t(), d, f};
    }

    Task WbcBase::formulateNoContactMotionTask()
    {
        matrix_t a(3 * num_contacts_, num_decision_vars_);
        vector_t b(a.rows());
        a.setZero();
        b.setZero();
        size_t j = 0;
        for (size_t i = 0; i < info_.numThreeDofContacts; i++)
        {
            if (contact_flag_[i])
            {
                a.block(3 * j, 0, 3, info_.generalizedCoordinatesNum) = j_.block(
                    3 * i, 0, 3, info_.generalizedCoordinatesNum);
                b.segment(3 * j, 3) = -foot_acceleration_bias_.segment<3>(3 * i);
                j++;
            }
        }

        return {a, b, matrix_t(), vector_t()};
    }

    Task WbcBase::formulateFrictionConeTask()
    {
        // 非接触足零力
        matrix_t a(3 * (info_.numThreeDofContacts - num_contacts_), num_decision_vars_);
        a.setZero();
        size_t j = 0;
        for (size_t i = 0; i < info_.numThreeDofContacts; ++i)
        {
            if (!contact_flag_[i])
            {
                a.block(3 * j++, info_.generalizedCoordinatesNum + 3 * i, 3, 3) = matrix_t::Identity(3, 3);
            }
        }
        vector_t b(a.rows());
        b.setZero();
        // 摩擦椎约束
        matrix_t frictionPyramic(5, 3); // clang-format off
        frictionPyramic << 0, 0, -1,
                1, 0, -friction_coeff_,
                -1, 0, -friction_coeff_,
                0, 1, -friction_coeff_,
                0, -1, -friction_coeff_; // clang-format on

        matrix_t d(5 * num_contacts_ + 3 * (info_.numThreeDofContacts - num_contacts_), num_decision_vars_);
        d.setZero();
        j = 0;
        for (size_t i = 0; i < info_.numThreeDofContacts; ++i)
        {
            if (contact_flag_[i])
            {
                d.block(5 * j++, info_.generalizedCoordinatesNum + 3 * i, 5, 3) = frictionPyramic;
            }
        }
        vector_t f = Eigen::VectorXd::Zero(d.rows());

        return {a, b, d, f};
    }

    Task WbcBase::formulateBaseAccelTask(const vector_t& stateDesired, const vector_t& inputDesired, scalar_t period)
    {
        matrix_t a(6, num_decision_vars_);
        a.setZero();
        a.block(0, 0, 6, 6) = matrix_t::Identity(6, 6);

        vector_t jointAccel = vector_t::Zero(info_.actuatedDofNum);
        if (base_task_initialized_ && period > 0.0) {
            jointAccel = centroidal_model::getJointVelocities(inputDesired - input_last_, info_) / period;
        }
        base_task_initialized_ = true;
        input_last_ = inputDesired;
        mapping_.setPinocchioInterface(pinocchio_interface_desired_);

        const auto& model = pinocchio_interface_desired_.getModel();
        auto& data = pinocchio_interface_desired_.getData();
        const auto qDesired = mapping_.getPinocchioJointPosition(stateDesired);
        const vector_t vDesired = mapping_.getPinocchioJointVelocity(stateDesired, inputDesired);

        const auto& A = getCentroidalMomentumMatrix(pinocchio_interface_desired_);
        const Matrix6 Ab = A.template leftCols<6>();
        const auto AbInv = computeFloatingBaseCentroidalMomentumMatrixInverse(Ab);
        const auto Aj = A.rightCols(info_.actuatedDofNum);
        const auto ADot = dccrba(model, data, qDesired, vDesired);
        Vector6 centroidalMomentumRate = info_.robotMass * getNormalizedCentroidalMomentumRate(
            pinocchio_interface_desired_, info_, inputDesired);
        centroidalMomentumRate.noalias() -= ADot * vDesired;
        centroidalMomentumRate.noalias() -= Aj * jointAccel;

        Vector6 b = AbInv * centroidalMomentumRate;
        // The original task is pure feedforward. Close the base tracking error
        // with the continuous double-integrator Riccati solution, using the
        // existing MPC pose/momentum costs and WBC acceleration cost. Project
        // momentum weights into generalized base velocity at the desired pose.
        Vector6 poseError=qDesired.head<6>()-q_measured_.head<6>();
        for (int axis=3;axis<6;++axis) poseError[axis]=std::remainder(poseError[axis],2*M_PI);
        const Vector6 velocityError=vDesired.head<6>()-v_measured_.head<6>();
        for (int axis=0;axis<6;++axis) {
            const double qv=(base_momentum_cost_.array()*
                (Ab.col(axis)/info_.robotMass).array().square()).sum();
            const double kp=std::sqrt(base_position_cost_[axis]/base_acceleration_cost_);
            const double kd=std::sqrt(qv/base_acceleration_cost_+2*kp);
            b[axis]+=kp*poseError[axis]+kd*velocityError[axis];
        }

        return {a, b, matrix_t(), vector_t()};
    }

    Eigen::Matrix<scalar_t, 6, 4> WbcBase::measureFeet(const vector_t& state) {
        updateMeasured(state);
        ee_kinematics_->setPinocchioInterface(pinocchio_interface_measured_);
        const auto p = ee_kinematics_->getPosition(vector_t());
        const auto v = ee_kinematics_->getVelocity(vector_t(),vector_t());
        Eigen::Matrix<scalar_t, 6, 4> feet;
        for (size_t i=0; i<4; ++i) feet.col(i) << p[i],v[i];
        return feet;
    }

    void WbcBase::setTouchdownSchedule(const ModeSchedule& schedule, scalar_t now)
    {
        landing_blend_.fill(0.);
        if (landing_window_ <= 0.) return;
        for (size_t k = 0; k < schedule.eventTimes.size(); ++k) {
            const scalar_t remaining = schedule.eventTimes[k] - now;
            if (remaining > landing_window_) break;
            if (remaining < 0.) continue;
            const auto stance = modeNumber2StanceLeg(schedule.modeSequence[k+1]);
            const scalar_t u = 1. - remaining / landing_window_;
            for (size_t leg = 0; leg < stance.size(); ++leg)
                if (stance[leg] && landing_blend_[leg] == 0.)
                    landing_blend_[leg] = u*u*(3. - 2.*u);
        }
    }

    Task WbcBase::formulateSwingLegTask(const Eigen::Matrix<scalar_t,3,4>* feasibleAcceleration)
    {
        ee_kinematics_->setPinocchioInterface(pinocchio_interface_measured_);
        std::vector<vector3_t> posMeasured = ee_kinematics_->getPosition(vector_t());
        std::vector<vector3_t> velMeasured = ee_kinematics_->getVelocity(vector_t(), vector_t());
        ee_kinematics_->setPinocchioInterface(pinocchio_interface_desired_);
        std::vector<vector3_t> posDesired = ee_kinematics_->getPosition(vector_t());
        std::vector<vector3_t> velDesired = ee_kinematics_->getVelocity(vector_t(), vector_t());

        for (size_t i = 0; i < info_.numThreeDofContacts; ++i) {
            foot_tracking_.col(i) << posMeasured[i], velMeasured[i], posDesired[i], velDesired[i];
        }

        matrix_t a(3 * (info_.numThreeDofContacts - num_contacts_), num_decision_vars_);
        vector_t b(a.rows());
        a.setZero();
        b.setZero();
        swing_safety_constraints_ = Task(num_decision_vars_);
        safety_residuals_.fill(std::numeric_limits<double>::quiet_NaN());
        nominal_swing_target_.resize(b.size());
        reference_foot_acceleration_.setConstant(std::numeric_limits<double>::quiet_NaN());
        nominal_foot_acceleration_.setConstant(std::numeric_limits<double>::quiet_NaN());
        size_t j = 0;
        for (size_t i = 0; i < info_.numThreeDofContacts; ++i)
        {
            auto& filtered = safety_results_[i];
            filtered = {};
            if (contact_flag_[i]) filtered.status = SafetyFilterStatus::Contact;
            if (!contact_flag_[i])
            {
                // Fall back to the MPC PD target when no accepted swing is available.
                vector3_t baselineAccel = swing_kp_ * (posDesired[i] - posMeasured[i]) +
                    swing_kd_ * (velDesired[i] - velMeasured[i]);
                // Flat ground: the rolling sphere's bottom point should approach
                // zero tangential speed. Leave vertical clearance tracking intact.
                const scalar_t blend = landing_blend_[i];
                if (blend > 0.) {
                    const auto motion = getFrameVelocity(pinocchio_interface_measured_.getModel(),
                        pinocchio_interface_measured_.getData(), info_.endEffectorFrameIndices[i],
                        pinocchio::LOCAL_WORLD_ALIGNED);
                    const vector3_t slip = motion.linear() - motion.angular().cross(foot_radius_ * vector3_t::UnitZ());
                    baselineAccel.head<2>() *= 1. - blend;
                    baselineAccel.head<2>() -= blend * landing_gain_ * slip.head<2>();
                }
                SwingReference reference;
                // guardrail: probe only during the short overlap. Persistent
                // loss of support needs a coordinated MPC/gait recovery.
                const auto adjustment = touchdown_adjustment_[i];
                if (adjustment == TouchdownAdjustment::Early) {
                    // A contact impulse does not make a reliable support.
                    // Damp residual motion without pushing toward a buried target.
                    baselineAccel = -swing_kd_ * velMeasured[i];
                } else if (adjustment == TouchdownAdjustment::Probe) {
                    // Close a 1 cm gap during overlap. Brake vertical motion as
                    // the reference is reached, without following horizontal drift.
                    baselineAccel = -20. * velMeasured[i];
                    const double gap = posMeasured[i].z() - posDesired[i].z();
                    const double vz = -std::clamp(20. * gap, .08, .20);
                    baselineAccel.z() = std::clamp(80. * (vz - velMeasured[i].z()), -25., 16.);
                } else if (adjustment == TouchdownAdjustment::Late) {
                    baselineAccel = 20. * (-.08 * vector3_t::UnitZ() - velMeasured[i]);
                }
                const bool haveReference = adjustment == TouchdownAdjustment::None &&
                    swing_reference_callback_ && swing_reference_callback_(i,reference);
                if (haveReference) {
                    reference_foot_acceleration_.col(i)=reference.acceleration;
                    // Differentiate the MPC's existing hard Z equation:
                    // vz-vref+k(z-zref)=0. This follows the MPC target's
                    // acceleration without differentiating delivered policies.
                    if (reference.verticalErrorGain>0.0 && !reference.onlineUpdate)
                        baselineAccel.z() += reference.acceleration.z() - reference.verticalErrorGain *
                            (velDesired[i].z()-reference.velocity.z());
                    // On a step the relaxed MPC foot target can land short of
                    // the edge. Track the committed XY spline with a bounded
                    // correction before both nominal WBC and safety projection.
                    if (reference.trackStep && !reference.onlineUpdate) {
                        const vector3_t spline = reference.acceleration +
                            swing_kp_ * (reference.position - posMeasured[i]) +
                            swing_kd_ * (reference.velocity - velMeasured[i]);
                        const auto correction = (spline - baselineAccel).head<2>().eval();
                        // A rear foot clearing a riser can lag by > 0.5 m/s.
                        // Allow recovery over ~20 ms, still subject to the
                        // same WBC torque limits and safety constraints.
                        const double maxCorrection = i >= 2 ? 26.0 : 12.0; // m/s^2
                        baselineAccel.head<2>() += correction *
                            (maxCorrection / std::max(maxCorrection, correction.norm()));
                    }
                    // Diagnostics must describe the target actually used below.
                    // Ordinary swing tracks MPC, whereas an admitted online
                    // replacement tracks the spline. Keep its acceleration in
                    // the separate reference channel for safety diagnostics.
                    if (reference.onlineUpdate)
                        foot_tracking_.col(i).tail<6>() << reference.position,reference.velocity;
                }
                // The tube must use the SAME target as nominal execution.
                // Ordinary swing follows MPC; only an admitted online update
                // replaces that target by the full spline tracking law.
                const vector3_t u_ref = haveReference && reference.onlineUpdate ?
                    reference.acceleration + swing_kp_ * (reference.position - posMeasured[i]) +
                        swing_kd_ * (reference.velocity - velMeasured[i]) : baselineAccel;
                // Project the tracking-law u_ref, not the achieved acceleration.
                // The safety filter minimises |u_f - u_ref|^2 per paper eq. 31.
                // The whole-body projection stays nearest its feasible nominal
                // output; the foot filter contributes hard rows, not a second
                // tracking objective that can move otherwise unconstrained axes.
                // Preserve ordinary MPC tracking. A committed in-swing update
                // must actually drive the nominal task, even with HOCBF off.
                const vector3_t trackingAccel = haveReference && reference.onlineUpdate ? u_ref : baselineAccel;
                const vector3_t accel = feasibleAcceleration ? vector3_t(feasibleAcceleration->col(i)) : trackingAccel;
                const auto jacobian = j_.block(3 * i, 0, 3, info_.generalizedCoordinatesNum);
                nominal_foot_acceleration_.col(i) = accel;
                const vector3_t bias = foot_acceleration_bias_.segment<3>(3 * i);
                nominal_swing_target_.segment<3>(3 * j) = trackingAccel - bias;
                if (feasibleAcceleration && swing_safety_callback_) {
                    filtered = swing_safety_callback_(i, posMeasured[i], velMeasured[i], u_ref);
                    if (filtered.active()) {
                        matrix_t d = matrix_t::Zero(filtered.accelerationA.rows(), num_decision_vars_);
                        d.leftCols(info_.generalizedCoordinatesNum) = filtered.accelerationA * jacobian;
                        swing_safety_constraints_ = swing_safety_constraints_ + Task(matrix_t(), vector_t(), d,
                            filtered.accelerationB - filtered.accelerationA * bias);
                    }
                }
                a.block(3 * j, 0, 3, info_.generalizedCoordinatesNum) = jacobian;
                b.segment(3 * j, 3) = accel - bias;
                j++;
            }
        }

        return {a, b, matrix_t(), vector_t()};
    }

    Task WbcBase::formulateContactForceTask(const vector_t& inputDesired)
    {
        matrix_t a(3 * info_.numThreeDofContacts, num_decision_vars_);
        vector_t b(a.rows());
        a.setZero();

        for (size_t i = 0; i < info_.numThreeDofContacts; ++i)
        {
            a.block(3 * i, info_.generalizedCoordinatesNum + 3 * i, 3, 3) = matrix_t::Identity(3, 3);
        }
        b = inputDesired.head(a.rows());
        if (contact_feedback_enabled_) {
            SupportLoad::Forces planned;
            SupportLoad::Footprint xy;
            for (size_t leg = 0; leg < planned.size(); ++leg) {
                planned[leg] = b[3*leg+2];
                xy[leg] = {foot_tracking_(0,leg), foot_tracking_(1,leg)};
            }
            support_target_ = support_load_.target(contact_flag_, planned, xy);
            for (size_t leg = 0; leg < planned.size(); ++leg) {
                const Eigen::Index row = 3*leg+2;
                if (!contact_flag_[leg]) continue;
                // Raise the normal-force tracking weight only when a load
                // correction is requested. Keep it a soft objective.
                const double scale = 1. + 5. * std::min(1., std::abs(support_target_[leg]-planned[leg]) / 10.);
                a.row(row) *= scale;
                b[row] = scale * support_target_[leg];
            }
        }

        return {a, b, matrix_t(), vector_t()};
    }

    // Foot placement CBF task is not part of the baseline WBC.

    void WbcBase::loadTasksSetting(const std::string& taskFile, const bool verbose)
    {
        // Load task file
        torque_limits_ = vector_t(info_.actuatedDofNum / 4);
        loadData::loadEigenMatrix(taskFile, "torqueLimitsTask", torque_limits_);
        if (verbose)
        {
            std::cerr << "\n #### Torque Limits Task:";
            std::cerr << "\n #### =============================================================================\n";
            std::cerr << "\n #### Hip_joint Thigh_joint Calf_joint: " << torque_limits_.transpose() << "\n";
            std::cerr << " #### =============================================================================\n";
        }
        boost::property_tree::ptree pt;
        read_info(taskFile, pt);
        actuatorSafetyModel_ = pt.get<bool>("swingLegTask.actuatorSafetyModel", true);
        safetyJointDamping_ = pt.get<scalar_t>("swingLegTask.safetyJointDamping", 0.0);
        safetyJointFriction_ = pt.get<scalar_t>("swingLegTask.safetyJointFriction", 0.0);
        if (!std::isfinite(safetyJointDamping_) || safetyJointDamping_ < 0.0 ||
            !std::isfinite(safetyJointFriction_) || safetyJointFriction_ < 0.0)
            throw std::invalid_argument("Invalid execution joint resistance.");
        matrix_t stateCost(info_.stateDim,info_.stateDim);
        loadData::loadEigenMatrix(taskFile,"Q",stateCost);
        base_position_cost_=stateCost.diagonal().segment<6>(6);
        base_momentum_cost_=stateCost.diagonal().head<6>();
        const double accelerationWeight=pt.get<double>("weight.baseAccel");
        base_acceleration_cost_=accelerationWeight*accelerationWeight;
        if (!base_position_cost_.allFinite() || !base_momentum_cost_.allFinite() ||
            (base_position_cost_.array()<0).any() || (base_momentum_cost_.array()<0).any() ||
            !std::isfinite(base_acceleration_cost_) || base_acceleration_cost_<=0)
            throw std::invalid_argument("Invalid base Riccati tracking costs.");
        std::string prefix = "frictionConeTask.";
        if (verbose)
        {
            std::cerr << "\n #### Friction Cone Task:";
            std::cerr << "\n #### =============================================================================\n";
        }
        loadData::loadPtreeValue(pt, friction_coeff_, prefix + "frictionCoefficient", verbose);
        if (verbose)
        {
            std::cerr << " #### =============================================================================\n";
        }
        prefix = "swingLegTask.";
        if (verbose)
        {
            std::cerr << "\n #### Swing Leg Task:";
            std::cerr << "\n #### =============================================================================\n";
        }
        landing_window_ = pt.get<scalar_t>(prefix + "landingWindow", 0.);
        landing_gain_ = pt.get<scalar_t>(prefix + "landingGain", 0.);
        foot_radius_ = pt.get<scalar_t>("swing_trajectory_config.footRadius", 0.);
        if (landing_window_ > 0. && !(landing_gain_ > 0. && foot_radius_ > 0.))
            throw std::invalid_argument("Landing control requires positive landingGain and footRadius");
        loadData::loadPtreeValue(pt, swing_kp_, prefix + "kp", verbose);
        loadData::loadPtreeValue(pt, swing_kd_, prefix + "kd", verbose);

        // prefix = "footPlacementCbfTask.";
        // if (verbose)
        // {
        //     std::cerr << "\n #### Foot Placement CBF Task:";
        //     std::cerr << "\n #### =============================================================================\n";
        // }
        // if (const auto gamma = pt.get_optional<scalar_t>(prefix + "gamma"))
        // {
        //     foot_cbf_gamma_ = *gamma;
        // }
        // if (const auto xi = pt.get_optional<scalar_t>(prefix + "xi"))
        // {
        //     foot_cbf_xi_ = *xi;
        // }
        // if (const auto activationProgress = pt.get_optional<scalar_t>(prefix + "swingActivationProgress"))
        // {
        //     foot_cbf_activation_progress_ = *activationProgress;
        // }
        // if (const auto relaxationDerivativeDt = pt.get_optional<scalar_t>(prefix + "relaxationDerivativeDt"))
        // {
        //     foot_cbf_relaxation_derivative_dt_ = *relaxationDerivativeDt;
        // }
        // if (const auto maxRelaxationRate = pt.get_optional<scalar_t>(prefix + "maxRelaxationRate"))
        // {
        //     foot_cbf_max_relaxation_rate_ = *maxRelaxationRate;
        // }
        // if (const auto maxRelaxationAccel = pt.get_optional<scalar_t>(prefix + "maxRelaxationAccel"))
        // {
        //     foot_cbf_max_relaxation_accel_ = *maxRelaxationAccel;
        // }
        // if (verbose)
        // {
        //     std::cerr << prefix << "gamma: " << foot_cbf_gamma_ << std::endl;
        //     std::cerr << prefix << "xi: " << foot_cbf_xi_ << std::endl;
        //     std::cerr << prefix << "swingActivationProgress: " << foot_cbf_activation_progress_ << std::endl;
        //     std::cerr << prefix << "relaxationDerivativeDt: " << foot_cbf_relaxation_derivative_dt_ << std::endl;
        //     std::cerr << prefix << "maxRelaxationRate: " << foot_cbf_max_relaxation_rate_ << std::endl;
        //     std::cerr << prefix << "maxRelaxationAccel: " << foot_cbf_max_relaxation_accel_ << std::endl;
        // }
    }
} // namespace legged
