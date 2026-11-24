// Exercise the production problem assembly, not just the swing planner switch.
#include <pinocchio/fwd.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <ocs2_core/cost/StateInputCostCollection.h>
#include <ocs2_core/cost/StateCostCollection.h>
#include <ocs2_core/constraint/StateInputConstraintCollection.h>
#include <ocs2_quadruped_controller/perceptive/interface/PerceptiveLeggedInterface.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_core/soft_constraint/StateInputSoftConstraint.h>
#include <ocs2_core/soft_constraint/StateSoftConstraint.h>
#include <ocs2_quadruped_controller/interface/LeggedRobotPreComputation.h>
#include <ocs2_legged_robot/common/utils.h>
#include <ocs2_centroidal_model/ModelHelperFunctions.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematicsCppAd.h>
#include <ocs2_quadruped_controller/wbc/WbcBase.h>
#include <convex_plane_decomposition/GeometryUtils.h>
#include <grid_map_core/iterators/GridMapIterator.hpp>
#include <iostream>
#include <stdexcept>

class ObservedCalfTerrain final : public ocs2::legged_robot::TerrainInterface {
public:
    bool obstacle=true;
    double getHeight(double,double) const override { return 0.; }
    std::shared_ptr<TerrainInterface> snapshot() const override {
        return std::make_shared<ObservedCalfTerrain>(*this);
    }
    std::vector<ocs2::legged_robot::TerrainPrism> getPrisms(
        const Eigen::Vector2d&,const Eigen::Vector2d&) const override {
        std::vector<ocs2::legged_robot::TerrainPrism> prisms{{{-2,-2},{2,2},0}};
        if (obstacle) prisms.push_back({{-.5,-.06},{.5,.06},.12});
        return prisms;
    }
};

class SwingTaskProbe final : public ocs2::legged_robot::WbcBase {
public:
    using WbcBase::WbcBase;
    using WbcBase::formulateSwingLegTask;
    using WbcBase::formulateBaseAccelTask;
    const auto& safetyRows() const { return swing_safety_constraints_; }
};

void checkModelConsistency(ocs2::legged_robot::PerceptiveLeggedInterface& interface,
                           const ocs2::vector_t& initial) {
    using namespace ocs2;
    const auto& info=interface.getCentroidalModelInfo();
    const auto infoAd=info.toCppAd();
    const CentroidalModelPinocchioMappingCppAd mappingAd(infoAd);
    PinocchioEndEffectorKinematicsCppAd generated(
        interface.getPinocchioInterface(),mappingAd,interface.modelSettings().contactNames3DoF,
        info.stateDim,info.inputDim,
        [&infoAd](const ad_vector_t& state,PinocchioInterfaceCppAd& pinocchio) {
            const ad_vector_t q=centroidal_model::getGeneralizedCoordinates(state,infoAd);
            updateCentroidalDynamics(pinocchio,infoAd,q);
        },"ALL_FOOT",interface.modelSettings().modelFolderCppAd,false,false);
    auto pinocchio=interface.getPinocchioInterface();
    CentroidalModelPinocchioMapping mapping(info);
    mapping.setPinocchioInterface(pinocchio);
    PinocchioEndEffectorKinematics numerical(pinocchio,mapping,interface.modelSettings().contactNames3DoF);
    numerical.setPinocchioInterface(pinocchio);
    const auto& problem=interface.getOptimalControlProblem();
    for (double scale : {0.0,.5,1.0}) {
        vector_t state=initial;
        state.head<6>() << .03,-.02,.01,.003,.002,-.001;
        state.segment<3>(9) << .4,-.15,.08;
        state[13]+=.25*scale;state[14]-=.5*scale;
        state[22]+=.15*scale;state[23]-=.3*scale;
        vector_t input=vector_t::Zero(info.inputDim);
        for (int i=0;i<info.actuatedDofNum;++i) input[input.size()-info.actuatedDofNum+i]=.4*std::sin(i+scale);
        const vector_t q=mapping.getPinocchioJointPosition(state);
        updateCentroidalDynamics(pinocchio,info,q);
        const vector_t velocity=mapping.getPinocchioJointVelocity(state,input);
        pinocchio::forwardKinematics(pinocchio.getModel(),pinocchio.getData(),q,velocity);
        pinocchio::updateFramePlacements(pinocchio.getModel(),pinocchio.getData());
        const auto expected=numerical.getVelocity(vector_t(),vector_t());
        const auto actual=generated.getVelocity(state,input);
        for (size_t leg=0;leg<4;++leg)
            if ((expected[leg]-actual[leg]).norm()>1e-8)
                throw std::runtime_error("Cached AD foot velocity differs from the current robot model.");
        const auto flow=problem.dynamicsPtr->computeFlowMap(.5,state,input,*problem.preComputationPtr);
        if ((flow.segment<6>(6)-velocity.head<6>()).norm()>1e-8)
            throw std::runtime_error("Cached AD dynamics differs from the current centroidal mapping.");
    }
}

void checkNominalWbc(ocs2::legged_robot::PerceptiveLeggedInterface& interface,
                     const ocs2::vector_t& state, const std::string& taskFile) {
    using namespace ocs2;
    using namespace ocs2::legged_robot;
    const auto& info = interface.getCentroidalModelInfo();
    CentroidalModelPinocchioMapping mapping(info);
    PinocchioEndEffectorKinematics kinematics(interface.getPinocchioInterface(), mapping,
        interface.modelSettings().contactNames3DoF);
    SwingTaskProbe wbc(interface.getPinocchioInterface(), info, kinematics);
    wbc.loadTasksSetting(taskFile, false);
    vector_t measured = vector_t::Zero(2 * info.generalizedCoordinatesNum);
    measured.head<3>() = state.segment<3>(9);
    measured.segment<3>(3) = state.segment<3>(6);
    measured.segment(6, info.actuatedDofNum) = state.tail(info.actuatedDofNum);
    wbc.update(state, vector_t::Zero(info.inputDim), measured, 9, .005);
    const auto zeroInput=vector_t::Zero(info.inputDim).eval();
    wbc.resetControlHistory();
    const auto baseNominal=wbc.formulateBaseAccelTask(state,zeroInput,.005);
    measured[3]+=.01;
    wbc.update(state,zeroInput,measured,9,.005);
    wbc.resetControlHistory();
    const auto displaced=wbc.formulateBaseAccelTask(state,zeroInput,.005);
    matrix_t stateCost(info.stateDim,info.stateDim);loadData::loadEigenMatrix(taskFile,"Q",stateCost);
    boost::property_tree::ptree settings;boost::property_tree::read_info(taskFile,settings);
    const double expected=-.01*std::sqrt(stateCost(6,6))/settings.get<double>("weight.baseAccel");
    if (std::abs(displaced.b_[0]-baseNominal.b_[0]-expected)>1e-10 ||
        (displaced.b_.tail<5>()-baseNominal.b_.tail<5>()).norm()>1e-10)
        throw std::runtime_error("Base position drift did not receive its Riccati restoring acceleration.");
    measured[3]-=.01;measured[0]+=2*M_PI;
    wbc.update(state,zeroInput,measured,9,.005);wbc.resetControlHistory();
    if ((wbc.formulateBaseAccelTask(state,zeroInput,.005).b_-baseNominal.b_).norm()>1e-8)
        throw std::runtime_error("Base feedback treated equivalent yaw as a full-turn error.");
    measured[0]-=2*M_PI;
    measured.segment<3>(info.generalizedCoordinatesNum+3)<<.02,-.03,.04;
    wbc.update(state,zeroInput,measured,9,.005);wbc.resetControlHistory();
    const auto damped=wbc.formulateBaseAccelTask(state,zeroInput,.005);
    if ((damped.b_.head<3>()-baseNominal.b_.head<3>()).dot(vector3_t(.02,-.03,.04))>=0)
        throw std::runtime_error("Base feedback amplified velocity drift.");
    measured.segment<3>(info.generalizedCoordinatesNum+3).setZero();
    wbc.update(state,zeroInput,measured,9,.005);
    const auto nominal = wbc.formulateSwingLegTask();
    const auto feet = wbc.footTracking();
    const vector3_t feedforward(3, -4, 5);
    wbc.setSwingReferenceCallback([&](size_t leg, WbcBase::SwingReference& reference) {
        reference.position = feet.col(leg).head<3>()+vector3_t(.05,-.03,.02);
        reference.velocity = feet.col(leg).segment<3>(3);
        reference.acceleration = feedforward;
        return true;
    });
    const auto withReference = wbc.formulateSwingLegTask();
    if ((withReference.b_-nominal.b_).norm()>1e-10)
        throw std::runtime_error("Ordinary swing bypassed the MPC/WBC tracking contract.");
    if ((wbc.footTracking().bottomRows<6>()-feet.bottomRows<6>()).norm()>1e-10)
        throw std::runtime_error("Ordinary swing diagnostics reported a spline target instead of MPC.");
    wbc.setSwingReferenceCallback([&](size_t leg,WbcBase::SwingReference& reference) {
        reference.position=feet.col(leg).head<3>();
        reference.velocity=feet.col(leg).segment<3>(3)+vector3_t(0,0,.1);
        reference.acceleration=feedforward;reference.verticalErrorGain=20.;return true;
    });
    const auto differentiated=wbc.formulateSwingLegTask();
    for (Eigen::Index row=0;row<differentiated.b_.size();row+=3) {
        const vector3_t delta=differentiated.b_.segment<3>(row)-nominal.b_.segment<3>(row);
        if ((delta-vector3_t(0,0,7)).norm()>1e-10)
            throw std::runtime_error("Hard-Z MPC acceleration feedforward is inconsistent with its velocity equation.");
    }
    wbc.setSwingReferenceCallback([&](size_t leg,WbcBase::SwingReference& reference) {
        reference.position=feet.col(leg).head<3>();
        reference.velocity=feet.col(leg).segment<3>(3);
        reference.acceleration=feedforward;reference.onlineUpdate=true;return true;
    });
    const auto onlineReference=wbc.formulateSwingLegTask();
    for (Eigen::Index row=0;row<onlineReference.b_.size();row+=3)
        if ((onlineReference.b_.segment<3>(row)-feedforward).norm()>1e-10)
            throw std::runtime_error("Accepted online swing lost its acceleration feedforward.");
    wbc.setSwingReferenceCallback({});
    if ((wbc.formulateSwingLegTask().b_-nominal.b_).norm()>1e-10)
        throw std::runtime_error("Missing accepted swing changed the MPC fallback task.");
    wbc.setSwingReferenceCallback([&](size_t leg,WbcBase::SwingReference& reference) {
        reference.position=feet.col(leg).head<3>();
        reference.velocity=feet.col(leg).segment<3>(3);
        reference.acceleration=feedforward;return true;
    });
    bool called = false;
    wbc.setSwingSafetyCallback([&](size_t, const vector3_t&, const vector3_t&, const vector3_t& target) {
        called = true;
        if ((target - feedforward).norm() > 1e-10)
            throw std::runtime_error("Safety projection lost reference acceleration feedforward.");
        SafetyFilterResult result; result.status = SafetyFilterStatus::NoCorridor;
        return result;
    });
    if ((wbc.formulateSwingLegTask().b_ - withReference.b_).norm() > 1e-10)
        throw std::runtime_error("Enabling safety filtering changed the nominal tracking target.");
    const Eigen::Matrix<scalar_t, 3, 4> feasible = Eigen::Matrix<scalar_t, 3, 4>::Constant(2.0);
    const auto unavailable = wbc.formulateSwingLegTask(&feasible);
    if (!called || (unavailable.b_ - vector_t::Constant(unavailable.b_.size(), 2.0)).norm() > 1e-10)
        throw std::runtime_error("Unavailable safety filter changed the nominal WBC task.");
    const vector3_t correction(.5, -.25, .75);
    wbc.setSwingSafetyCallback([&](size_t, const vector3_t&, const vector3_t&, const vector3_t& target) {
        SafetyFilterResult result; result.status = SafetyFilterStatus::Solved;
        result.acceleration = target + correction;
        result.accelerationA = matrix_t::Identity(3, 3);
        result.accelerationB = result.acceleration;
        return result;
    });
    const auto projected = wbc.formulateSwingLegTask(&feasible);
    if ((projected.b_ - unavailable.b_).norm() > 1e-10)
        throw std::runtime_error("Whole-body safety projection changed the feasible nominal tracking objective.");
    if (wbc.safetyRows().f_.size() != projected.b_.size())
        throw std::runtime_error("Safety projection lost its hard acceleration constraints.");
    for (Eigen::Index row = 0; row < wbc.safetyRows().f_.size(); row += 3)
        if ((wbc.safetyRows().f_.segment<3>(row) - feedforward - correction).norm() > 1e-10)
            throw std::runtime_error("Safety projection changed its hard acceleration bounds.");
}

int main(int argc, char** argv) {
    if (argc != 4) {
        std::cerr << "Usage: nominal_control_regression TASK URDF REFERENCE\n";
        return 2;
    }
    try {
        ocs2::legged_robot::PerceptiveLeggedInterface interface(argv[1], argv[2], argv[3]);
        const std::vector<std::string> feet{"FL_foot", "FR_foot", "RL_foot", "RR_foot"};
        interface.setupJointNames({"FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
                                  "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
                                  "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
                                  "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint"}, feet);
        interface.setupOptimalControlProblem(argv[1], argv[2], argv[3], false);
        const bool terrain = interface.getSwitchedModelReferenceManagerPtr()
            ->getSwingTrajectoryPlanner()->isTerrainPlanningEnabled();
        const auto& problem = interface.getOptimalControlProblem();
        if (!problem.stateInequalityConstraintPtr->empty()) {
            throw std::runtime_error("Unexpected hard state constraints in the production soft-collision path.");
        }
        for (const auto& foot : feet) {
            size_t index;
            auto require = [&](bool ok, const std::string& message) {
                if (!ok) { throw std::runtime_error(foot + ": " + message); }
            };
            require(problem.softConstraintPtr->getTermIndex(foot + "_footPlacementCbf", index) == !terrain,
                    "legacy foothold CBF registration does not match the nominal path");
            require(problem.equalityConstraintPtr->getTermIndex(foot + "_normalVelocity", index) == !terrain,
                    "nominal Z velocity equality registration changed");
            require(problem.softConstraintPtr->getTermIndex(foot + "_swingTracking", index) == terrain,
                    "3D tracking leaked into the nominal path");
            const bool hardVertical = terrain && interface.getSwitchedModelReferenceManagerPtr()
                ->getSwingTrajectoryPlanner()->getConfig().trackingVerticalHardConstraint;
            require(problem.equalityConstraintPtr->getTermIndex(foot + "_swingVerticalTracking", index) == hardVertical,
                    "vertical swing equality registration does not match configuration");
            for (const auto& suffix : {"_footPlacement", "_footCollision"}) {
                require(problem.stateSoftConstraintPtr->getTermIndex(foot + suffix, index),
                        std::string("missing shared terrain cost ") + suffix);
            }
        }
        auto manager = std::dynamic_pointer_cast<ocs2::legged_robot::PerceptiveLeggedReferenceManager>(
            interface.getSwitchedModelReferenceManagerPtr());
        auto selector = manager->getConvexRegionSelectorPtr();
        ocs2::vector_t state = ocs2::vector_t::Zero(interface.getCentroidalModelInfo().stateDim);
        ocs2::loadData::loadEigenMatrix(argv[1], "initialState", state);
        checkNominalWbc(interface, state, argv[1]);
        checkModelConsistency(interface,state);
        ocs2::TargetTrajectories targets({0.0, 3.0}, {state, state},
            {ocs2::vector_t::Zero(interface.getCentroidalModelInfo().inputDim),
             ocs2::vector_t::Zero(interface.getCentroidalModelInfo().inputDim)});
        ocs2::ModeSchedule schedule;
        schedule.eventTimes = {.5, 1.0, 1.3, 1.6, 1.9, 2.2};
        schedule.modeSequence = {15, 15, 0, 15, 0, 15, 15};
        selector->update(schedule, .95, state, targets);
        {
            ocs2::ModeSchedule stance; stance.modeSequence={15};
            manager->getSwingTrajectoryPlanner()->update(stance,0.0);
            auto& pre=*problem.preComputationPtr;
            const auto input=ocs2::vector_t::Zero(interface.getCentroidalModelInfo().inputDim).eval();
            const auto request=ocs2::Request::Constraint+ocs2::Request::Approximation;
            for (const auto& foot:feet) {
                auto& collision=problem.stateSoftConstraintPtr->get<ocs2::StateSoftConstraint>(foot+"_footCollision")
                    .get<ocs2::StateConstraint>();
                pre.request(request,.5,state,input);
                const auto linear=collision.getLinearApproximation(.5,state,pre);
                // A sub-voxel base displacement must agree with the distance
                // gradient used by the MPC, including through a cloned term.
                auto shifted=state; shifted[8]+=.001;
                pre.request(request,.5,shifted,input);
                std::unique_ptr<ocs2::StateConstraint> copy(collision.clone());
                const auto moved=copy->getValue(.5,shifted,pre);
                if (!linear.f.allFinite() || !linear.dfdx.allFinite() ||
                    (moved-linear.f-.001*linear.dfdx.col(8)).norm()>1e-6)
                    throw std::runtime_error("Foot SDF value/gradient disagrees with sub-voxel displacement.");
            }
        }
        const auto original = selector->getProjection(0, 1.15).positionInWorld;
        // An accepted policy can differ from the last generated plan. Its
        // endpoint owns both swing tracking and the committed landing region.
        std::array<ocs2::legged_robot::vector3_t, 4> acceptedTouchdowns;
        acceptedTouchdowns.fill(original + ocs2::legged_robot::vector3_t(.10, .03, 0));
        selector->update(schedule, 1.02, state, targets, &acceptedTouchdowns);
        const auto accepted = selector->getProjection(0, 1.31);
        const auto landingSet = selector->getConvexPolygon(0, 1.31);
        if ((accepted.positionInWorld - acceptedTouchdowns[0]).norm() > 1e-12 ||
            !convex_plane_decomposition::isInside(accepted.positionInTerrainFrame, landingSet)) {
            throw std::runtime_error("Committed landing region disagrees with the accepted swing endpoint.");
        }
        auto map = selector->getPlanarTerrainPtr();
        for (double now : {1.02, 1.1, 1.2, 1.4}) {
            map->planarRegions.front().transformPlaneToWorld.translation().z() += .03;
            selector->update(schedule, now, state, targets);
            const auto retained = selector->getProjection(0, 1.31);
            if ((retained.positionInWorld - acceptedTouchdowns[0]).norm() > 1e-12 ||
                std::abs(retained.regionPtr->transformPlaneToWorld.translation().z()) > 1e-12) {
                throw std::runtime_error("Committed touchdown changed with map replacement during swing/stance.");
            }
            if (selector->getProjection(0, 2.0).positionInWorld.z() < .02) {
                throw std::runtime_error("Future touchdown was frozen before its swing.");
            }
        }
        acceptedTouchdowns.fill(ocs2::legged_robot::vector3_t::Constant(1000));
        selector->update(schedule, 1.65, state, targets, &acceptedTouchdowns);
        if (selector->getProjection(0, 2.0).positionInWorld.z() < .1) {
            throw std::runtime_error("Next swing inherited the previous committed foothold.");
        }
        if (selector->getProjection(0, 2.0).positionInWorld.norm() > 10) {
            throw std::runtime_error("Out-of-map endpoint created a committed landing region.");
        }
        if (terrain && manager->getSwingTrajectoryPlanner()->getConfig().trackingVerticalHardConstraint) {
            // Exercise production configuration, row extraction, linearization and clone.
            auto planner = manager->getSwingTrajectoryPlanner();

            ocs2::ModeSchedule stance; stance.modeSequence = {15};
            planner->update(stance, 0.0);
            const auto input = ocs2::vector_t::Zero(interface.getCentroidalModelInfo().inputDim);
            auto& pre = *problem.preComputationPtr;
            pre.request(ocs2::Request::Constraint + ocs2::Request::Approximation, 0.5, state, input);
            for (size_t i = 0; i < feet.size(); ++i) {
                auto& full = problem.softConstraintPtr->get<ocs2::StateInputSoftConstraint>(feet[i] + "_swingTracking")
                    .get<ocs2::StateInputConstraint>();
                auto& vertical = problem.equalityConstraintPtr->get(feet[i] + "_swingVerticalTracking");
                const auto f = full.getLinearApproximation(.5, state, input, pre);
                const auto z = vertical.getLinearApproximation(.5, state, input, pre);
                std::unique_ptr<ocs2::StateInputConstraint> copy(vertical.clone());
                if (vertical.getNumConstraints(.5) != 1 || f.f.size() != 3 ||
                    (z.f - f.f.tail(1)).norm() > 1e-10 ||
                    (z.dfdx - f.dfdx.bottomRows(1)).norm() > 1e-10 ||
                    (z.dfdu - f.dfdu.bottomRows(1)).norm() > 1e-10 ||
                    (copy->getValue(.5, state, input, pre) - z.f).norm() > 1e-10) {
                    throw std::runtime_error("Vertical swing equality row/clone mismatch");
                }
                const auto& config = dynamic_cast<ocs2::legged_robot::LeggedRobotPreComputation&>(pre)
                    .getEeNormalVelocityConstraintConfigs()[i];
                if (std::abs(config.Ax(2,2) - planner->getConfig().trackingVerticalErrorGain) > 1e-12 ||
                    std::abs(config.Ax(0,0) - planner->getConfig().trackingPositionErrorGain) > 1e-12) {
                    throw std::runtime_error("Vertical gain changed horizontal tracking");
                }
            }
        }
        // A tilted initial body must not suppress terrain following; yaw rotates
        // the terrain gradient into body pitch, and manual pitch takes precedence.
        map->planarRegions.front().transformPlaneToWorld.translation().z() = 0.0;
        for (double yaw : {0.0, 1.5707963267948966}) {
            for (grid_map::GridMapIterator it(map->gridMap); !it.isPastEnd(); ++it) {
                grid_map::Position xy; map->gridMap.getPosition(*it, xy);
                map->gridMap.at("smooth_planar", *it) = 0.5 * (std::cos(yaw)*xy.x() + std::sin(yaw)*xy.y());
            }
            for (double command : {0.0, 0.10}) {
                auto initial = state; initial[9] = yaw; initial[10] = 0.08;
                auto goal = initial; goal[10] = command;
                manager->setTargetTrajectories(ocs2::TargetTrajectories({0.0, 0.3, 2.0},
                    {initial, goal, goal}, {ocs2::vector_t::Zero(interface.getCentroidalModelInfo().inputDim),
                    ocs2::vector_t::Zero(interface.getCentroidalModelInfo().inputDim),
                    ocs2::vector_t::Zero(interface.getCentroidalModelInfo().inputDim)}));
                manager->preSolverRun(0.0, 1.0, initial);
                const auto& reference = manager->getTargetTrajectories();
                const double pitch = reference.getDesiredState(0.5)[10];
                if (std::abs(pitch - (command == 0.0 ? -0.20 : command)) > 1e-7 ||
                    std::abs(reference.getDesiredState(0.0)[10] - initial[10]) > 1e-10) {
                    throw std::runtime_error("Terrain pitch blend, yaw, limit or manual override regression");
                }
            }
        }
        if (terrain) {
            const auto planner=manager->getSwingTrajectoryPlanner();
            auto geometry=std::make_shared<ObservedCalfTerrain>();
            planner->setTerrainInterface(geometry);planner->setMapTiming({0.,2.});
            ocs2::ModeSchedule trackingSchedule;
            trackingSchedule.eventTimes={.2,.6};trackingSchedule.modeSequence={15,0,15};
            manager->setModeSchedule(trackingSchedule);
            manager->setTargetTrajectories(targets);
            manager->preSolverRun(0.,1.,state);
            ocs2::legged_robot::feet_array_t<ocs2::scalar_array_t> heights;
            ocs2::legged_robot::feet_array_t<std::vector<Eigen::Vector3d>> positions;
            heights.fill(ocs2::scalar_array_t(3,0));
            positions.fill(std::vector<Eigen::Vector3d>(3,Eigen::Vector3d::Zero()));
            // The MPC must see the same planning reserve as the spline QP,
            // evaluated at its own optimized foot centre, not at the spline.
            geometry->obstacle=false;
            planner->setMapTiming({0.,2.});
            planner->updateTerrain(trackingSchedule,heights,heights,positions,positions,0.,1.);
            auto& pre=*problem.preComputationPtr;
            const auto input=ocs2::vector_t::Zero(interface.getCentroidalModelInfo().inputDim).eval();
            const auto request=ocs2::Request::Constraint+ocs2::Request::Approximation;
            {
                auto numerical=interface.getPinocchioInterface();
                ocs2::CentroidalModelPinocchioMapping mapping(interface.getCentroidalModelInfo());
                auto corridorState=state;
                corridorState[8]-=planner->getConfig().terrainQpConfig.trackingMargin;
                const auto q=mapping.getPinocchioJointPosition(corridorState);
                pinocchio::forwardKinematics(numerical.getModel(),numerical.getData(),q);
                pinocchio::updateFramePlacements(numerical.getModel(),numerical.getData());
                const auto centre=numerical.getData().oMf[numerical.getModel().getFrameId("FL_foot")].translation().eval();
                const auto swings=planner->executionSwings();
                double expected=std::numeric_limits<double>::infinity();
                for (const auto& swing:(*swings)[0]) for (const auto& cell:swing.corridor.cells) {
                    if (.5<cell.start || .5>cell.end) continue;
                    for (const auto& plane:cell.halfSpaces)
                        if (plane.source==ocs2::legged_robot::CorridorPlaneSource::FootObstacle)
                            expected=std::min(expected,plane.planningOffset-plane.normal.dot(centre));
                }
                auto& collision=problem.stateSoftConstraintPtr->get<ocs2::StateSoftConstraint>("FL_foot_footCollision")
                    .get<ocs2::StateConstraint>();
                pre.request(request,.4,corridorState,input);
                const auto linear=collision.getLinearApproximation(.4,corridorState,pre);
                if (!std::isfinite(expected) || expected>=-.001 || std::abs(linear.f[0]-expected)>1e-9)
                    throw std::runtime_error("MPC foot model discarded the spline corridor's planning reserve: expected="+
                        std::to_string(expected)+", actual="+std::to_string(linear.f[0]));
                std::unique_ptr<ocs2::StateConstraint> clone(collision.clone());
                for (int axis=6;axis<state.size();++axis) {
                    auto moved=corridorState;moved[axis]+=1e-6;
                    pre.request(request,.4,moved,input);
                    const auto value=clone->getValue(.4,moved,pre);
                    if (std::abs(value[0]-linear.f[0]-1e-6*linear.dfdx(0,axis))>1e-8)
                        throw std::runtime_error("MPC corridor value/gradient or clone disagrees with state displacement.");
                }
            }
            geometry->obstacle=true;planner->setMapTiming({0.,2.});
            planner->updateTerrain(trackingSchedule,heights,heights,positions,positions,0.,1.);
            for (double time : {.4,.7}) for (const auto& foot:feet) {
                auto& collision=problem.stateSoftConstraintPtr->get<ocs2::StateSoftConstraint>(foot+"_footCollision")
                    .get<ocs2::StateConstraint>();
                pre.request(request,time,state,input);
                if (!collision.isActive(time)) throw std::runtime_error("Calf model disappeared in stance.");
                const auto linear=collision.getLinearApproximation(time,state,pre);
                if (linear.f.size()!=3 || !linear.f.allFinite() ||
                    linear.dfdx.bottomRows(2).norm()<.1)
                    throw std::runtime_error("Observed swing calf geometry absent from MPC state model.");
                std::unique_ptr<ocs2::StateConstraint> clone(collision.clone());
                for (int axis=6;axis<state.size();++axis) {
                    auto moved=state;moved[axis]+=1e-6;
                    pre.request(request,time,moved,input);
                    const auto value=clone->getValue(time,moved,pre);
                    if ((value.tail(2)-linear.f.tail(2)-1e-6*linear.dfdx.bottomRows(2).col(axis)).norm()>1e-8)
                        throw std::runtime_error("Calf capsule value/gradient or clone disagrees with state displacement.");
                }
                geometry->obstacle=false;planner->setMapTiming({0.,2.});
                pre.request(request,time,state,input);
                const auto floor=collision.getLinearApproximation(time,state,pre);
                if ((floor.f.tail(2)-Eigen::Vector2d::Ones()).norm()>1e-12 ||
                    floor.dfdx.bottomRows(2).norm()>1e-12)
                    throw std::runtime_error("Swing calf cost repelled legal flat support.");
                geometry->obstacle=true;planner->setMapTiming({0.,2.});
            }
            // A state can already intersect a column in a warm-started policy.
            // Its signed penetration must retain an escape gradient, including
            // in stance, instead of the unsigned distance's constant zero.
            auto numerical=interface.getPinocchioInterface();
            ocs2::CentroidalModelPinocchioMapping mapping(interface.getCentroidalModelInfo());
            const auto q=mapping.getPinocchioJointPosition(state);
            pinocchio::forwardKinematics(numerical.getModel(),numerical.getData(),q);
            pinocchio::updateFramePlacements(numerical.getModel(),numerical.getData());
            auto penetrating=state;
            penetrating[7]+=.025-numerical.getData().oMf[numerical.getModel().getFrameId("FL_foot")].translation().y();
            auto& collision=problem.stateSoftConstraintPtr->get<ocs2::StateSoftConstraint>("FL_foot_footCollision")
                .get<ocs2::StateConstraint>();
            pre.request(request,.7,penetrating,input);
            const auto penetration=collision.getLinearApproximation(.7,penetrating,pre);
            if (penetration.f[1]>=-planner->getConfig().terrainQpConfig.shinRadius ||
                penetration.dfdx.row(1).norm()<.1)
                throw std::runtime_error("Penetrating calf lost signed distance or escape gradient.");
            for (int axis=6;axis<state.size();++axis) {
                auto plus=penetrating,minus=penetrating;plus[axis]+=1e-6;minus[axis]-=1e-6;
                pre.request(request,.7,plus,input);const auto hi=collision.getValue(.7,plus,pre);
                pre.request(request,.7,minus,input);const auto lo=collision.getValue(.7,minus,pre);
                if (((hi-lo).tail(2)/2e-6-penetration.dfdx.bottomRows(2).col(axis)).norm()>1e-4)
                    throw std::runtime_error("Signed penetration gradient disagrees with state finite differences.");
            }
        }
        std::cout << "Production control problem regression passed: terrain=" << terrain << '\n';
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
