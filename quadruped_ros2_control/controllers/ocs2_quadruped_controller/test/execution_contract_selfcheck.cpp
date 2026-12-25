#include <pinocchio/fwd.hpp>
#include <cmath>
#include "ocs2_quadruped_controller/wbc/ContactTransfer.h"
#include "ocs2_quadruped_controller/control/StairHandoff.h"
#include "ocs2_quadruped_controller/control/StairPhase.h"
#include <iostream>
#include <stdexcept>
#include <ocs2_mpc/MRT_BASE.h>
#include <ocs2_centroidal_model/FactoryFunctions.h>
#include <ocs2_core/misc/LoadData.h>
#include <boost/filesystem/path.hpp>
#include <gz_quadruped_hardware/actuator.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include "ocs2_quadruped_controller/wbc/WeightedWbc.h"
#include "ocs2_quadruped_controller/interface/constraint/SwingTrajectoryPlanner.h"
#include "ocs2_quadruped_controller/perceptive/synchronize/PlanarTerrainReceiver.h"
#include "ocs2_quadruped_controller/perceptive/interface/ConvexRegionSelector.h"

using namespace ocs2;
using namespace ocs2::legged_robot;
namespace {
void require(bool value,const char* message) { if (!value) throw std::runtime_error(message); }
class WbcDynamicsProbe final : public WbcBase {
 public:
    using WbcBase::WbcBase;
    using WbcBase::formulateFloatingBaseEomTask;
    const auto& position() const { return q_measured_; }
    const auto& velocity() const { return v_measured_; }
    vector_t footAcceleration(const vector_t& qdd) const { return j_ * qdd + foot_acceleration_bias_; }
};
class Flat final : public TerrainInterface {
 public:
    double height=0.0;
    double getHeight(double,double) const override { return height; }
    std::vector<TerrainPrism> getPrisms(const Eigen::Vector2d&,const Eigen::Vector2d&) const override {
        return {{{-2,-2},{2,2},height}};
    }
};
class FixedFeet final : public EndEffectorKinematics<double> {
 public:
    FixedFeet* clone() const override { return new FixedFeet; }
    const std::vector<std::string>& getIds() const override {
        static const std::vector<std::string> ids{"LF","RF","LH","RH"}; return ids;
    }
    std::vector<vector3_t> getPosition(const vector_t& s) const override {
        return {{s[6],s[7]-.1,0},{s[6],s[7]+.1,0},{s[6],s[7]-.1,0},{s[6],s[7]+.1,0}};
    }
    std::vector<VectorFunctionLinearApproximation> getPositionLinearApproximation(const vector_t&) const override { throw std::logic_error("unused"); }
    std::vector<vector3_t> getVelocity(const vector_t&,const vector_t&) const override { throw std::logic_error("unused"); }
    std::vector<vector3_t> getOrientationError(const vector_t&,const std::vector<quaternion_t>&) const override { throw std::logic_error("unused"); }
    std::vector<VectorFunctionLinearApproximation> getVelocityLinearApproximation(const vector_t&,const vector_t&) const override { throw std::logic_error("unused"); }
    std::vector<VectorFunctionLinearApproximation> getOrientationErrorLinearApproximation(const vector_t&,const std::vector<quaternion_t>&) const override { throw std::logic_error("unused"); }
};
double integratedJerk(const BSpline& curve,double start,double end) {
    double cost=0;
    constexpr int samples=4000;
    for (int i=0;i<samples;++i) {
        const double time=start+(end-start)*(i+.5)/samples;
        cost+=curve.generateSplineDerivativeBasis(Eigen::VectorXd::Constant(1,time),3)
            .operator*(curve.getControlPoints()).squaredNorm();
    }
    return cost*(end-start)/samples;
}
void planningPlaneExecutionCheck() {
    TerrainSafetyCorridor corridor;
    corridor.valid=true;corridor.start=0;corridor.end=1;
    CorridorPolytope cell;cell.start=0;cell.end=1;
    cell.halfSpaces.push_back({-Eigen::Vector3d::UnitZ(),0,-.02});
    // Both local planning bounds would fail the fixed-space barrier entry
    // test. Neither describes foot-obstacle double-integrator dynamics.
    cell.halfSpaces.push_back({Eigen::Vector3d::UnitX(),-.1,-.12,0,
        CorridorPlaneSource::SearchBoundary});
    cell.halfSpaces.push_back({Eigen::Vector3d::UnitY(),-.1,-.12,0,
        CorridorPlaneSource::LowerLeg});
    corridor.cells.push_back(cell);
    SafetyFilterConfig config;config.enabled=true;config.tubeEnabled=false;
    SwingSafetyFilter::FootState state;state.position={0,0,.2};
    const auto result=SwingSafetyFilter(config).filter(corridor,state,Eigen::Vector3d::Zero(),.5,.005);
    require(result.active() && result.correction.norm()<1e-10,
        "local planning planes interfered with unobstructed foot execution");
    state.position.z()=-.01;
    require(SwingSafetyFilter(config).filter(corridor,state,Eigen::Vector3d::Zero(),.5,.005).status==
        SafetyFilterStatus::BarrierEntry,"physical foot obstacle was dropped with planning bounds");
}
void directCalfQpCheck() {
    auto terrain=std::make_shared<Flat>();
    SwingTrajectoryQpConfig config;config.maxCorrection=.2;config.maxVelocity=3;
    const auto reference=createSwingHeightBSpline(3,3.4,0,0,.085,0,0);
    // Foot clears the floor. The synthetic whole-calf gap still needs more
    // lift, and must be imposed without any collision-aware height callback.
    auto calf=[](double t,const Eigen::Vector3d& p) {
        const double phase=(t-3)/.4;
        return p.z()-.11*std::pow(std::sin(M_PI*phase),2);
    };
    const auto result=SwingTrajectoryQpOptimizer(config,terrain).optimizeSwingTrajectory(
        reference,3,3.4,reference.getPosition(3),reference.getPosition(3.4),{},{},calf);
    require(result.valid(),"direct calf constraints required a collision height search");
    for (int i=0;i<=40;++i) {
        const double t=3+.4*i/40.;
        require(calf(t,result.bspline->getPosition(t))>=-1e-4,"direct calf QP left a collision");
    }
    require(result.bspline->getPosition(3.2).z()>.10,"whole-calf constraint was ignored");
    const auto rejected=SwingTrajectoryQpOptimizer(config,terrain).optimizeSwingTrajectory(
        reference,3,3.4,reference.getPosition(3),reference.getPosition(3.4),{},{},
        [](double,const Eigen::Vector3d&){return -.01;});
    require(!rejected.valid(),"flat clearance Jacobian silently accepted a collision");
}
void contactResidualQpCheck() {
    auto terrain=std::make_shared<Flat>();
    SwingTrajectoryQpConfig config;
    config.calfLength=0;
    config.safetyCorridorEnabled=true;
    config.corridorConfig.contactPhase=.25;
    config.verifyOutput=false;
    config.checkReference=false;
    for (double clearance:{0.,.03})
      for (double residual:{.000212005,.002,-.002}) for (bool reverse:{false,true}) {
        config.groundClearance=clearance;
        terrain->height=residual;
        const double lift=reverse ? residual : 0.;
        const double land=reverse ? 0. : residual;
        auto reference=createSwingHeightBSpline(3,3.4,lift,0,.085+residual,land,0);
        const auto z=reference.getControlPoints().col(2).eval();
        const Eigen::VectorXd progress=(Eigen::VectorXd(7)<<0,0,0,.5,1,1,1).finished();
        reference.setControlPoints(.2*progress,Eigen::VectorXd::Zero(7),z);
        const auto result=SwingTrajectoryQpOptimizer(config,terrain).optimizeSwingTrajectory(
            reference,3,3.4,reference.getPosition(3),reference.getPosition(3.4));
        require(result.valid(),"local support-map residual made a C2 swing QP infeasible");
        for (double t:{3.,3.4}) {
            require((result.bspline->getPosition(t)-reference.getPosition(t)).norm()<1e-9,
                    "support residual changed a fixed contact position");
            require(result.bspline->getVelocity(t).norm()<1e-8 &&
                    result.bspline->getAcceleration(t).norm()<1e-6,
                    "support residual broke contact C2 continuity");
        }
        require(result.corridorCertified,"support residual removed the noncontact corridor certificate");
    }
    terrain->height=.02;
    const auto blocked=createSwingHeightBSpline(3,3.4,0,0,.085,.02,0);
    require(!SwingTrajectoryQpOptimizer(config,terrain).optimizeSwingTrajectory(
        blocked,3,3.4,blocked.getPosition(3),blocked.getPosition(3.4)).valid(),
        "a raised obstacle was released as local support-map error");
}
class PartlyObserved final : public TerrainInterface {
 public:
    double getHeight(double,double) const override { return 0; }
    std::vector<TerrainPrism> getPrisms(const Eigen::Vector2d&,const Eigen::Vector2d&) const override {
        return {{{-2,-2},{2,2},0},{{.14,-.02},{.16,.02},.10},
                {{.14,-.01},{.16,.01},std::numeric_limits<double>::quiet_NaN()}};
    }
};
void checkCalfTrackingTube() {
    Eigen::Matrix3d foot=Eigen::Matrix3d::Identity(),knee=foot;
    foot(0,0)=2;foot(1,1)=.5;
    const double margin=lowerLegTrackingMargin(foot,knee,.02);
    require(std::abs(margin-.04)<1e-12,"Foot error amplification was not transferred to the calf.");
    for (double alpha:{0.,.2,.6,1.})
        for (const vector3_t& error:std::vector<vector3_t>{{.02,0,0},{0,.02,0},{0,0,.02},{.012,.016,0}})
            require((((1-alpha)*Eigen::Matrix3d::Identity()+alpha*knee*foot.inverse())*error).norm()
                    <=margin+1e-12,"Calf interior escaped the local tracking envelope.");
    require(std::abs(lowerLegTrackingMargin(foot,.1*knee,.02)-.02)<1e-12,
            "Calf tracking envelope omitted its foot endpoint.");
    foot.row(2).setZero();
    require(!std::isfinite(lowerLegTrackingMargin(foot,knee,.02)),
            "Singular IK was accepted as a finite tracking envelope.");
}
void checkObservedObstacleFallback() {
    SwingTrajectoryQpConfig config;
    config.safetyCorridorEnabled=true;
    config.corridorConfig.verticalExtent=.2;
    config.maxCorrection=.2;config.maxVelocity=3;
    config.calfLength=0;
    config.checkReference=config.verifyOutput=false;
    const auto terrain=std::make_shared<PartlyObserved>();
    auto reference=createSwingHeightBSpline(0,.4,0,0,.085,0,0);
    const auto z=reference.getControlPoints().col(2).eval();
    const Eigen::VectorXd progress=(Eigen::VectorXd(7)<<0,0,0,.5,1,1,1).finished();
    reference.setControlPoints(.30*progress,Eigen::VectorXd::Zero(7),z);
    int calfQueries=0;
    const auto result=SwingTrajectoryQpOptimizer(config,terrain).optimizeSwingTrajectory(
        reference,0,.4,reference.getPosition(0),reference.getPosition(.4),{},{},
        [&](double time,const Eigen::Vector3d& point) -> LegClearanceResult {
            ++calfQueries;
            return {time>.18 && time<.22 ? point.z()-.17 :
                std::numeric_limits<double>::infinity(),false};
        });
    require(result.valid() && calfQueries>=41,
        "Unknown coverage bypassed known-obstacle/calf trajectory optimization.");
    require(!result.corridorCertified && !result.corridor.valid && result.corridor.hasUnknownTerrain,
        "Partial terrain coverage was promoted to a safety certificate.");
    require(result.bspline->getPosition(.2).z()>=.17-1e-4,
        "Unknown coverage discarded a correctable known calf collision.");
    require(result.bspline->getVelocity(0).norm()<1e-8 && result.bspline->getAcceleration(.4).norm()<1e-6,
        "Observed-obstacle fallback lost its C2 contact boundary.");
    const auto rejected=SwingTrajectoryQpOptimizer(config,terrain).optimizeSwingTrajectory(
        reference,0,.4,reference.getPosition(0),reference.getPosition(.4),{},{},
        [](double,const Eigen::Vector3d&) { return -.01; });
    require(!rejected.valid() && !rejected.corridorCertified && rejected.footFeasibleFallback,
        "Failed calf refinement lost the known-obstacle foot continuation.");
    require(reference.getPosition(.2).z()<.10 && rejected.footFeasibleFallback->getPosition(.2).z()>.12,
        "Whole-leg failure restored the obstacle-intersecting seed.");
    bool strictExportRejected=false;
    try { corridorControlPointConstraints(result.corridor); }
    catch (const std::invalid_argument&) { strictExportRejected=true; }
    require(strictExportRejected,"Incomplete planning cells escaped the strict certificate export.");
    double bound;
    bool coverage=true;
    bound=terrain->getSphereClearanceUpperBound({.15,0},{.15,0},.019,&coverage);
    require(!coverage && std::isfinite(bound),"Partial sphere query lost observed terrain or unknown status.");
    bool strictSphereRejected=false;
    try { terrain->getSphereClearanceUpperBound({.15,0},{.15,0},.019); }
    catch (const TerrainUnavailable&) { strictSphereRejected=true; }
    require(strictSphereRejected,"Strict sphere coverage silently accepted unknown terrain.");
}
void checkLazyWorkspaceCuts() {
    SwingTrajectoryQpConfig config;
    config.numCurveSamples = 60;
    config.verbose = config.checkReference = config.verifyOutput = false;
    SwingTrajectoryQpOptimizer optimizer(config, std::make_shared<Flat>());
    const auto reference = createSwingHeightBSpline(0, .4, 0, 0, .085, 0, 0);
    int sections = 0, checks = 0;
    const auto workspace = [&](double, const Eigen::Vector3d&) -> Eigen::Vector2d {
        ++sections;
        return {-.01, .3};
    };
    auto result = optimizer.optimizeSwingTrajectory(reference, 0, .4,
        Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), workspace, {},
        [&](double, const Eigen::Vector3d&) { ++checks; return .01; });
    require(result.valid() && checks >= 41 && sections == 0,
            "Reachable full-leg curve repeated global workspace boundary searches.");
    sections = checks = 0;
    result = optimizer.optimizeSwingTrajectory(reference, 0, .4,
        Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), workspace, {},
        [&](double, const Eigen::Vector3d&) {
            ++checks;
            return -std::numeric_limits<double>::infinity();
        });
    require(!result.valid() && sections > 0 && checks > 0,
            "Unreachable full-leg curve bypassed workspace restoration or final verification.");
}

void smoothObjectiveCheck() {
    auto terrain=std::make_shared<Flat>();
    SwingTrajectoryQpConfig config;
    config.maxCorrection=.2;config.maxVelocity=3;
    BSpline reference(5);
    Eigen::VectorXd z=Eigen::VectorXd::Constant(11,.12);
    z.head(3).setZero();z.tail(3).setZero();
    reference.setControlPoints(Eigen::VectorXd::Zero(11),Eigen::VectorXd::Zero(11),z);
    reference.setKnots(reference.generateKnots(11,3,3.4));
    const auto result=SwingTrajectoryQpOptimizer(config,terrain).optimizeSwingTrajectory(
        reference,3,3.4,reference.getPosition(3),reference.getPosition(3.4));
    require(result.valid(),"minimum-jerk fixture rejected");
    require(integratedJerk(*result.bspline,3,3.4)<.98*integratedJerk(reference,3,3.4),
        "feasible curve bypassed total jerk optimization");
    require(result.bspline->getPosition(3.2).z()>=reference.getPosition(3.2).z()-1e-8,
        "smoothing erased required foot lift");
    for (double t:{3.,3.4}) {
        require((result.bspline->getPosition(t)-reference.getPosition(t)).norm()<1e-8,"contact moved");
        require((result.bspline->getVelocity(t)-reference.getVelocity(t)).norm()<1e-7,"contact velocity moved");
        require((result.bspline->getAcceleration(t)-reference.getAcceleration(t)).norm()<1e-6,"contact acceleration moved");
    }
    for (int i=6;i<result.bspline->getControlPoints().rows();++i) {
        const double t=result.bspline->getKnots()[i];
        require((result.bspline->getAcceleration(t-1e-8)-result.bspline->getAcceleration(t+1e-8)).norm()<.001,
            "interior acceleration discontinuity");
    }
    config.numCurveSamples=120;
    const auto dense=SwingTrajectoryQpOptimizer(config,terrain).optimizeSwingTrajectory(
        reference,3,3.4,reference.getPosition(3),reference.getPosition(3.4));
    require(dense.valid() && (dense.bspline->getControlPoints()-result.bspline->getControlPoints()).norm()<1e-7,
        "sampling count changed integrated objective");
}
void footholdRegionCheck() {
    auto terrain=std::make_shared<convex_plane_decomposition::PlanarTerrain>();
    for (const auto& bounds:std::vector<Eigen::Vector2d>{{-.6,.10},{.14,.6}}) {
        convex_plane_decomposition::CgalPolygon2d polygon;
        polygon.push_back({bounds[0],-.8}); polygon.push_back({bounds[1],-.8});
        polygon.push_back({bounds[1],.8}); polygon.push_back({bounds[0],.8});
        convex_plane_decomposition::PlanarRegion region;
        region.boundaryWithInset.boundary=convex_plane_decomposition::CgalPolygonWithHoles2d(polygon);
        region.boundaryWithInset.insets.push_back(region.boundaryWithInset.boundary);
        region.bbox2d=polygon.bbox(); region.transformPlaneToWorld=Eigen::Isometry3d::Identity();
        terrain->planarRegions.push_back(region);
    }
    CentroidalModelInfo info{}; info.numThreeDofContacts=4; info.actuatedDofNum=12; info.stateDim=24;
    FixedFeet feet;
    ConvexRegionSelector selector(info,terrain,feet,8);
    vector_t state=vector_t::Zero(24); state[0]=.1; state[8]=.28;
    TargetTrajectories targets({0.,1.4},{state,state},{});
    ModeSchedule schedule; schedule.eventTimes={-1.,.1,.5,.9,1.3};
    schedule.modeSequence={15,15,0,15,0,15};
    // A collision screen that accepts every foothold must leave the ordinary
    // joint selection and its repeated-update hysteresis unchanged.
    ConvexRegionSelector ordinary(info,terrain,feet,8), screened(info,terrain,feet,8);
    int queries=0;
    for (double now:{0.,.02,.07}) {
        ordinary.update(schedule,now,state,targets);
        screened.update(schedule,now,state,targets,nullptr,
            [&](size_t,double,double,const vector3_t&) { ++queries;return true; });
        for (size_t leg=0;leg<4;++leg)
            require((ordinary.getProjection(leg,.7).positionInWorld-
                     screened.getProjection(leg,.7).positionInWorld).norm()<1e-12,
                    "Obstacle-free calf screening changed joint foothold selection or hysteresis.");
    }
    require(queries>0,"Neutral foothold screen was not exercised.");
    selector.update(schedule,0.,state,targets,nullptr,
        [](size_t,double,double,const vector3_t& p) { return p.x()>.15 && p.x()<.35; });
    for (size_t leg=0;leg<4;++leg) {
        const auto projection=selector.getProjection(leg,.7);
        require(projection.positionInWorld.x()>.15 && projection.positionInWorld.x()<.35,
                "calf screen stayed in an infeasible approach-side polygon");
        require(projection.regionPtr && projection.regionPtr->bbox2d.xmin()>.1,
                "alternative foothold retained the old support region");
    }

}
class FakeMrt final : public MRT_BASE {
 public:
    void resetMpcNode(const TargetTrajectories&) override {}
    void setCurrentObservation(const SystemObservation&) override {}
    void publish(double marker) {
        auto command=std::make_unique<CommandData>(); command->mpcInitObservation_.time=marker;
        auto solution=std::make_unique<PrimalSolution>();solution->timeTrajectory_={marker};
        moveToBuffer(std::move(command),std::move(solution),std::make_unique<PerformanceIndex>());
    }
};
class Gate final : public MrtObserver {
 public:
    bool allow=true;
    double active=-1;
    bool acceptBufferedSolution(const CommandData&,const PrimalSolution&) override { return allow; }
    void modifyActiveSolution(const CommandData& command,PrimalSolution&) override { active=command.mpcInitObservation_.time; }
};
void mrtCheck() {
    FakeMrt mrt;auto gate=std::make_shared<Gate>();mrt.addMrtObserver(gate);
    mrt.publish(1);require(mrt.updatePolicy(),"initial MRT update");
    gate->allow=false;mrt.publish(2);
    require(!mrt.updatePolicy(),"veto did not reject package");
    require(mrt.getPolicy().timeTrajectory_.front()==1 && mrt.getCommand().mpcInitObservation_.time==1 && gate->active==1,
        "veto partially swapped policy, command or observer");
    require(!mrt.updatePolicy(),"rejected package retried without new data");
    gate->allow=true;mrt.publish(3);require(mrt.updatePolicy() && gate->active==3,"MRT did not recover after veto");
    mrt.setPolicyTransportDelay(.05); mrt.setPolicyTransportTime(10); mrt.publish(4);
    mrt.setPolicyTransportTime(10.049); mrt.publish(5);
    require(!mrt.updatePolicy() && gate->active==3,"transport released package early");
    mrt.setPolicyTransportTime(10.051);
    require(mrt.updatePolicy() && gate->active==4 && mrt.getCommand().mpcInitObservation_.time==4,
        "transport hold mixed policy and observer snapshot");
    require(mrt.policyTransportResidence()>=.05 && mrt.policyTransportDrops()==1,"transport residence/drop accounting");
    gate->allow=false; mrt.publish(6); mrt.setPolicyTransportTime(10.11);
    require(!mrt.updatePolicy() && gate->active==4,"delayed package bypassed actual admission");
    gate->allow=true; mrt.setPolicyTransportDelay(.05,20.0); mrt.publish(7);
    require(mrt.updatePolicy() && gate->active==7,"transport delay started before its configured time");
    mrt.setPolicyTransportTime(20.0); mrt.publish(8);
    require(!mrt.updatePolicy(),"transport start boundary released early");
    mrt.setPolicyTransportTime(20.051);
    require(mrt.updatePolicy() && gate->active==8,"scheduled transport injection did not start");
}
void actuatorCheck() {
    gazebo::Actuator_ motor;
    require(motor.CerrentLoopResponse(1,0,0)==1,"uninitialized first motor sample");
    for (double target : {12.0,-12.0,4.0,-3.0}) {
        const double previous=motor.current(0);
        const double actual=motor.CerrentLoopResponse(motor.GetTorque(target,0),0,0);
        require(std::abs(motor.current(0)-previous)<=3.0+1e-8,"current slew violated");
        require(std::abs(motor.getActuatorI(actual,0)-motor.current(0))<1e-5,"current/torque model mismatch");
    }
    require(motor.GetTorque(12,40)==0 && motor.GetTorque(-12,40)==-12,"TN quadrant bounds");
}
void noninterveningSafetyCheck() {
    const auto robot = boost::filesystem::path(__FILE__).parent_path().parent_path()
        .parent_path().parent_path() / "descriptions/cyberdog_description";
    const auto task = (robot / "config/ocs2/task.info").string();
    const std::vector<std::string> joints{
        "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
        "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
        "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
        "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint"};
    const std::vector<std::string> feet{"FL_foot", "FR_foot", "RL_foot", "RR_foot"};
    auto pinocchio = centroidal_model::createPinocchioInterface((robot / "urdf/robot.urdf").string(), joints);
    const auto info = centroidal_model::createCentroidalModelInfo(pinocchio,
        centroidal_model::loadCentroidalType(task), centroidal_model::loadDefaultJointState(12,
            (robot / "config/ocs2/reference.info").string()), feet, {});
    CentroidalModelPinocchioMapping mapping(info);
    PinocchioEndEffectorKinematics kinematics(pinocchio, mapping, feet);
    vector_t state = vector_t::Zero(info.stateDim);
    loadData::loadEigenMatrix(task, "initialState", state);
    vector_t measured = vector_t::Zero(2 * info.generalizedCoordinatesNum);
    measured.head<3>() = state.segment<3>(9);
    measured.segment<3>(3) = state.segment<3>(6);
    measured.segment(6, 12) = state.tail(12);
    {
        // Check nonzero floating-base rotation against both classical FK and
        // an independent central difference of world foot velocity.
        WbcDynamicsProbe probe(pinocchio, info, kinematics);
        probe.loadTasksSetting(task, false);
        auto sensed = measured;
        sensed.head<3>() << .3, -.2, .15;
        sensed.segment<3>(info.generalizedCoordinatesNum) << .7, -.4, .6;
        sensed.segment<3>(info.generalizedCoordinatesNum + 3) << .1, -.2, .05;
        sensed.tail(12) = vector_t::LinSpaced(12, -.8, 1.1);
        probe.update(state, vector_t::Zero(info.inputDim), sensed, 9, .005);
        const auto q = probe.position(), v = probe.velocity();
        const vector_t qdd = vector_t::LinSpaced(info.generalizedCoordinatesNum, -.6, .4);
        const auto acceleration = probe.footAcceleration(qdd);
        auto check = pinocchio;
        pinocchio::forwardKinematics(check.getModel(), check.getData(), q, v, qdd);
        for (size_t leg = 0; leg < 4; ++leg) {
            const vector3_t expected = pinocchio::getFrameClassicalAcceleration(check.getModel(), check.getData(),
                info.endEffectorFrameIndices[leg], pinocchio::LOCAL_WORLD_ALIGNED).linear();
            require((acceleration.segment<3>(3 * leg) - expected).norm() < 1e-9,
                "WBC foot acceleration omitted floating-base classical bias");
        }
        constexpr double dt = 1e-6;
        Eigen::Matrix<double, 3, 4> before, after;
        for (int sign : {-1, 1}) {
            const vector_t sampleQ = q + sign * dt * v + .5 * dt * dt * qdd;
            const vector_t sampleV = v + sign * dt * qdd;
            pinocchio::forwardKinematics(check.getModel(), check.getData(), sampleQ, sampleV);
            for (size_t leg = 0; leg < 4; ++leg)
                (sign < 0 ? before : after).col(leg) = pinocchio::getFrameVelocity(check.getModel(), check.getData(),
                    info.endEffectorFrameIndices[leg], pinocchio::LOCAL_WORLD_ALIGNED).linear();
        }
        for (size_t leg = 0; leg < 4; ++leg)
            require((acceleration.segment<3>(3 * leg) - (after.col(leg) - before.col(leg)) / (2 * dt)).norm() < 1e-7,
                "WBC foot acceleration differs from world velocity derivative");
        vector_t expectedBias = pinocchio::nonLinearEffects(check.getModel(), check.getData(), q, v);
        for (Eigen::Index joint = 6; joint < expectedBias.size(); ++joint)
            expectedBias[joint] += .05 * v[joint] + .30 * std::tanh(v[joint] / .10);
        require((probe.formulateFloatingBaseEomTask().b_ + expectedBias).norm() < 1e-9,
            "Nominal WBC and execution prediction use different passive resistance");
    }
    int unavailable = 0;
    for (size_t mode : {size_t(6), size_t(9)}) for (double error : {-.04, 0., .04}) {
        auto desired = state;
        desired.tail(12).array() += error;
        vector_t input = vector_t::Zero(info.inputDim);
        const auto contact = modeNumber2StanceLeg(mode);
        for (int leg = 0; leg < 4; ++leg)
            if (contact[leg]) input[3*leg+2] = info.robotMass*9.81/2;
        WeightedWbc nominal(pinocchio, info, kinematics), filtered(pinocchio, info, kinematics);
        nominal.loadTasksSetting(task, false);
        filtered.loadTasksSetting(task, false);
        nominal.setActuatorState(vector_t::Zero(12), vector_t::Zero(12), 40., 1.5);
        filtered.setActuatorState(vector_t::Zero(12), vector_t::Zero(12), 40., 1.5);
        // Nonbinding obstacle rows must not trigger a repair of the predicted
        // contact forces or current slew by changing otherwise safe swing axes.
        filtered.setSwingSafetyCallback([](size_t, const vector3_t&, const vector3_t&, const vector3_t&) {
            SafetyFilterResult result;
            result.status = SafetyFilterStatus::GeometryOnly;
            result.accelerationA.resize(6, 3);
            result.accelerationA << matrix_t::Identity(3, 3), -matrix_t::Identity(3, 3);
            result.accelerationB = vector_t::Constant(6, 1e6);
            result.activeRows = 6;
            return result;
        });
        const auto baseline = nominal.update(desired, input, measured, mode, .005);
        const auto command = filtered.update(desired, input, measured, mode, .005);
        require(nominal.solutionValid() && filtered.solutionValid(), "nonintervention fixture WBC infeasible");
        require((command.tail(12)-baseline.tail(12)).lpNorm<Eigen::Infinity>() < 1e-8,
            "nonbinding safety rows changed nominal motor commands");
        if (!filtered.actuatorModelValid()) {
            ++unavailable;
            for (int leg = 0; leg < 4; ++leg) if (!contact[leg])
                require(filtered.safetyResults()[leg].status == SafetyFilterStatus::JointInfeasible,
                    "contact-infeasible prediction was certified");
        }
    }
    require(unavailable > 0, "nonintervention fixture did not exercise an infeasible actuator prediction");
    int interventions = 0;
    for (size_t mode : {size_t(6), size_t(9)})
      for (auto geometryStatus : {SafetyFilterStatus::GeometryOnly, SafetyFilterStatus::Solved}) {
        vector_t input = vector_t::Zero(info.inputDim);
        const auto contact = modeNumber2StanceLeg(mode);
        for (int leg = 0; leg < 4; ++leg)
            if (contact[leg]) input[3*leg+2] = info.robotMass*9.81/2;
        WeightedWbc nominal(pinocchio, info, kinematics), filtered(pinocchio, info, kinematics);
        nominal.loadTasksSetting(task, false);
        filtered.loadTasksSetting(task, false);
        const auto baseline = nominal.update(state, input, measured, mode, .005);
        gazebo::Actuator_ motor;
        vector_t currents(12);
        for (int joint = 0; joint < 12; ++joint)
            currents[joint] = motor.getActuatorI(baseline.tail(12)[joint], 0.);
        filtered.setActuatorState(currents, baseline.tail(12), 40., 1.5);
        filtered.setSwingSafetyCallback([&filtered, geometryStatus](size_t leg, const vector3_t&, const vector3_t&, const vector3_t&) {
            SafetyFilterResult result;
            result.status = geometryStatus;
            result.accelerationA = matrix_t::Zero(1, 3);
            result.accelerationA(0, 2) = 1.;
            result.accelerationB = vector_t::Constant(1, filtered.baselineFootAcceleration()(2,leg)-.1);
            result.activeRows = 1;
            result.tubeRowBegin = 1;
            return result;
        });
        filtered.update(state, input, measured, mode, .005);
        require(filtered.solutionValid() && filtered.actuatorModelValid(),
            "reachable-actuator fixture actuator prediction invalid");
        for (int leg = 0; leg < 4; ++leg) {
            if (!contact[leg] && filtered.safetyResults()[leg].active()) {
                ++interventions;
                require((filtered.commandedFootAcceleration().col(leg)-filtered.baselineFootAcceleration().col(leg))
                        .head<2>().norm()<1e-7,
                    "vertical safety row changed unconstrained horizontal progress");
                require(filtered.safetyResiduals()[leg]>=-1e-5,
                    "reachable-actuator projection violated its swing row");
                require(filtered.commandedFootAcceleration()(2,leg)<filtered.baselineFootAcceleration()(2,leg)-.09,
                    "actuator validity check silently disabled the binding swing filter");
            }
        }
        // Just beyond the current slew boundary the frozen initial torque
        // differs by only 0.01 A from a valid prediction, but it will keep
        // ramping during the hold. It must not be treated as a valid hold model.
        vector_t previousTorque = baseline.tail(12);
        for (int leg = 0; leg < 4; ++leg) if (!contact[leg]) {
            currents[3*leg] -= 3.01;
            previousTorque[3*leg] = motor.getActuatorT(currents[3*leg], previousTorque[3*leg]);
            break;
        }
        filtered.setActuatorState(currents, previousTorque, 40., 1.5);
        filtered.setSwingSafetyCallback([](size_t, const vector3_t&, const vector3_t&, const vector3_t&) {
            SafetyFilterResult result;
            result.status = SafetyFilterStatus::GeometryOnly;
            result.accelerationA = matrix_t::Zero(1, 3);
            result.accelerationA(0, 2) = 1.;
            result.accelerationB = vector_t::Constant(1, 1e6);
            result.activeRows = 1;
            return result;
        });
        const auto ramping = filtered.update(state, input, measured, mode, .005);
        require(filtered.solutionValid() && !filtered.actuatorModelValid(),
            "current ramp was certified as a frozen hold");
        require((ramping.tail(12)-baseline.tail(12)).norm()<1e-8,
            "invalid current-hold prediction changed nominal motor commands");
        for (int leg = 0; leg < 4; ++leg) if (!contact[leg])
            require(filtered.safetyResults()[leg].status == SafetyFilterStatus::JointInfeasible,
                "current-hold mismatch did not invalidate safety rows");
    }
    require(interventions>0, "reachable-actuator fixture exercised no accepted intervention");


}
void swingCommitmentCheck() {
    for (bool terrainPlanning : {false, true}) {
        SwingTrajectoryPlanner::Config config; config.useTerrainPlanning = terrainPlanning;
        config.terrainQpConfig.checkReference = false; config.terrainQpConfig.verifyOutput = false;
        SwingTrajectoryPlanner planner(config, 4);
        planner.setTerrainInterface(std::make_shared<Flat>());
        ModeSchedule schedule; schedule.eventTimes = {1.0, 1.4}; schedule.modeSequence = {15, 0, 15};
        feet_array_t<scalar_array_t> heights, landing;
        heights.fill({0, 0, 0}); landing.fill({0, .1, .1});
        feet_array_t<std::vector<Eigen::Vector3d>> positions;
        positions.fill(std::vector<Eigen::Vector3d>(3, Eigen::Vector3d::Zero()));
        const auto update = [&](double now) {
            if (terrainPlanning) planner.updateTerrain(schedule, heights, landing, positions, positions, now, 1.4);
            else planner.update(schedule, heights, landing, now);
        };
        update(.85);
        auto accepted = std::make_shared<SwingTrajectoryPlanner::ExecutionSwings>();
        (*accepted)[0].push_back({createSwingHeightBSpline(1, 1.4, 0, config.liftOffVelocity,
            .1 + config.swingHeight, .1, config.touchDownVelocity), {}, 1, 1.4});
        planner.setActiveExecutionSwings(accepted);
        landing[0][1] = .2;
        update(.95); // an in-flight policy may cross lift-off within the delivery budget
        require(std::abs(planner.getZpositionConstraint(0, std::nextafter(1.4, 1.0)) - .1) < 1e-9,
            "In-flight policy changed the accepted terminal state inside the delivery budget.");
        const double retained = planner.getZpositionConstraint(0, 1.2);
        planner.setActiveExecutionSwings({}); // model the updated reference becoming the last policy
        landing[0][1] = .3;
        update(1.05);
        require(std::abs(planner.getZpositionConstraint(0, 1.2) - retained) < 1e-12,
            "Executing swing changed its fixed terminal state after lift-off.");
    }
}
void mapCheck() {
    auto terrain=std::make_shared<convex_plane_decomposition::PlanarTerrain>();
    auto& map=terrain->gridMap;map.setGeometry(grid_map::Length(1,1),.1);map.add("elevation",0.0);
    map.get("elevation").setConstant(.2);
    PlanarTerrainReceiver::preserveObservationLayer(map,"elevation");
    auto previous=map;previous.get("elevation").setZero();
    PlanarTerrainReceiver::filterHeightLayer(map,previous,"elevation",.5);
    GridMapTerrainInterface query(terrain,"elevation");
    require(query.getHeight(0,0)>=.2-1e-7,"filter reduced a new obstacle's certified height");
    auto frozen=query.snapshot();map.get(certifiedElevationLayer("elevation")).setConstant(.8);
    require(frozen->getHeight(0,0)<.21,"immutable certification map changed");
    map.erase(certifiedElevationLayer("elevation"));
    map.get("elevation").setConstant(std::numeric_limits<float>::quiet_NaN());
    PlanarTerrainReceiver::preserveObservationLayer(map,"elevation");
    map.get("elevation").setZero(); // dense SDF inpainting must not erase unknown evidence
    PlanarTerrainReceiver::preserveObservationLayer(map,"elevation");
    bool rejected=false;
    try { query.getPrisms({-.1,-.1},{.1,.1}); } catch(const TerrainUnavailable&) { rejected=true; }
    require(rejected,"inpainted unknown patch admitted");

    const auto patch=query.getCollisionPrisms({0,0},{0,0}).front();
    map.atPosition(certifiedElevationLayer("elevation"),patch.minXY)=.12;
    const auto partial=query.getCollisionPrisms({0,0},{0,0});
    require(std::any_of(partial.begin(),partial.end(),[](const auto& p) {
        return std::isfinite(p.height) && p.height>=.12-1e-7;
    }),"one unknown map corner erased an observed obstacle from planning");
    require(std::any_of(partial.begin(),partial.end(),[](const auto& p) {
        return std::isnan(p.height);
    }),"partly observed map patch lost its unknown collision column");
    rejected=false;
    try { query.getPrisms({0,0},{0,0}); } catch(const TerrainUnavailable&) { rejected=true; }
    require(rejected,"partly observed obstacle was promoted to complete coverage");

    grid_map::GridMap observed({"elevation"});
    observed.setGeometry(grid_map::Length(1,1),.1);
    observed.get("elevation").setConstant(.12);
    observed.atPosition("elevation",{-.3,0})=std::numeric_limits<float>::quiet_NaN();
    observed.setTimestamp(1000000000ULL);
    PlanarTerrainReceiver::preserveObservationLayer(observed,"elevation");
    PlanarTerrainReceiver::retainRecentObservations(observed,nullptr,"elevation",4.0);
    auto occluded=observed;
    occluded.move({.1,0});
    occluded.get(certifiedElevationLayer("elevation")).setConstant(std::numeric_limits<float>::quiet_NaN());
    occluded.setTimestamp(2000000000ULL);
    PlanarTerrainReceiver::retainRecentObservations(occluded,&observed,"elevation",4.0);
    require(std::abs(occluded.atPosition(certifiedElevationLayer("elevation"),{0,0})-.12)<1e-6,
            "rolling-map occlusion lost a recent observed obstacle");
    require(!std::isfinite(occluded.atPosition(certifiedElevationLayer("elevation"),{-.3,0})),
            "observation memory filled never-observed terrain");
    auto expired=occluded;
    expired.get(certifiedElevationLayer("elevation")).setConstant(std::numeric_limits<float>::quiet_NaN());
    expired.setTimestamp(6000000000ULL);
    PlanarTerrainReceiver::retainRecentObservations(expired,&occluded,"elevation",4.0);
    require(!std::isfinite(expired.atPosition(certifiedElevationLayer("elevation"),{0,0})),
            "reused observation refreshed its age instead of expiring");
}
void activationCheck() {
    SwingTrajectoryPlanner::Config config;config.useTerrainPlanning=true;config.replanConfig.enabled=true;
    config.terrainQpConfig.safetyCorridorEnabled=true;
    config.terrainQpConfig.corridorConfig.contactPhase=.25;
    config.terrainQpConfig.checkReference=false;config.terrainQpConfig.verifyOutput=false;
    auto terrain=std::make_shared<Flat>();
    SwingTrajectoryPlanner planner(config,4);
    auto reference=createSwingHeightBSpline(3,3.4,0,0,.10,0,0);
    auto corridor=planner.certifyReference(reference,3,3.4,3,{terrain,{2.9,4}});
    require(corridor.valid,"activation fixture corridor");
    SwingReplanConfig rc;rc.enabled=true;
    auto decision=SwingOnlineReplanner(rc).admit(reference,corridor,3,3.14,3.4,
        reference.getPosition(3.14),reference.getVelocity(3.14),reference.getAcceleration(3.14));
    require(decision.admitted(),decision.reason.c_str());
    SwingTrajectoryPlanner::ExecutionSwing previous{reference,corridor,3,3.4},candidate{decision.candidate,corridor,3,3.4};
    const double now=3.15;
    const auto p=candidate.reference.getPosition(now)+config.footRadius*Eigen::Vector3d::UnitZ();
    const auto v=candidate.reference.getVelocity(now);
    const auto accepted=planner.checkActivation(candidate,&previous,now,.005,p,v,{terrain,{2.9,4}});
    require(accepted.accepted,accepted.reason.c_str());
    require(!planner.checkActivation(candidate,&previous,now,.005,p+Eigen::Vector3d(.1,0,0),v,{terrain,{2.9,4}}).accepted,
        "actual state mismatch admitted");
    require(!planner.checkActivation(candidate,&previous,now,.005,p,v,{terrain,{2.9,3.1}}).accepted,"expired activation map");
    require(!planner.checkActivation(candidate,&previous,3.26,.005,p,v,{terrain,{2.9,4}}).accepted,"late activation admitted");
    terrain->height=.25;
    require(!planner.checkActivation(candidate,&previous,now,.005,p,v,{terrain,{2.9,4}}).accepted,"new obstacle admitted");
    terrain->height=0;
    SwingTrajectoryQpOptimizer optimizer(config.terrainQpConfig,terrain);
    auto result=optimizer.optimizeSwingTrajectory(reference,3,3.4,reference.getPosition(3),reference.getPosition(3.4));
    require(result.valid(),"physical derivative constrained baseline rejected");
    require(result.derivativeBounds.row(1).maxCoeff()<=config.terrainQpConfig.maxAcceleration+1e-7,"initial acceleration bound");
    const auto calfRejected=optimizer.optimizeSwingTrajectory(reference,3,3.4,
        reference.getPosition(3),reference.getPosition(3.4),{}, {},
        [](double time,const Eigen::Vector3d&) { return std::abs(time-3.2)<.02 ? -.01 : .1; });
    require(!calfRejected.valid() && !calfRejected.corridorCertified,
            "foot-safe trajectory with calf collision admitted");
    require(static_cast<bool>(calfRejected.footFeasibleFallback),
            "whole-leg rejection discarded the foot-feasible continuation");
    const auto& continuation=*calfRejected.footFeasibleFallback;
    for (double t:{3.,3.4})
        require((continuation.getPosition(t)-reference.getPosition(t)).norm()<1e-8 &&
                (continuation.getVelocity(t)-reference.getVelocity(t)).norm()<1e-8 &&
                (continuation.getAcceleration(t)-reference.getAcceleration(t)).norm()<1e-7,
                "foot-feasible continuation changed the contact C2 contract");
    Eigen::VectorXd q(3*continuation.getControlPoints().rows());
    const auto controls=continuation.getControlPoints();q<<controls.col(0),controls.col(1),controls.col(2);
    const auto rows=corridorControlPointConstraints(calfRejected.corridor,true);
    require((rows.A*q-rows.b).maxCoeff()<1e-6,
            "degraded continuation lost the full foot-corridor rows");
    for (double failure:{-std::numeric_limits<double>::infinity(),
                         std::numeric_limits<double>::quiet_NaN()}) {
        const auto unreachable=optimizer.optimizeSwingTrajectory(reference,3,3.4,
            reference.getPosition(3),reference.getPosition(3.4),{}, {},
            [failure](double time,const Eigen::Vector3d&) {
                return time>3.38 ? failure : (std::abs(time-3.2)<.02 ? -.01 : .1);
            });
        require(!unreachable.valid() && !unreachable.footFeasibleFallback,
                "early calf rejection retained a later unreachable continuation");
    }
    require(optimizer.optimizeSwingTrajectory(reference,3,3.4,
        reference.getPosition(3),reference.getPosition(3.4),{}, {},
        [](double,const Eigen::Vector3d&) { return .1; }).valid(),"clear calf trajectory rejected");
    BSpline delayed(5);
    const Eigen::VectorXd transfer=(Eigen::VectorXd(11)<<0,0,0,0,.2,.5,.8,1,1,1,1).finished();
    Eigen::VectorXd heights=Eigen::VectorXd::Constant(11,.12);
    heights.head(3).setZero(); heights.tail(3).setZero();
    delayed.setControlPoints(.3*transfer,Eigen::VectorXd::Zero(11),heights);
    delayed.setKnots(delayed.generateKnots(11,3,3.4));
    const auto fitted=optimizer.optimizeSwingTrajectory(delayed,3,3.4,
        delayed.getPosition(3),delayed.getPosition(3.4));
    require(fitted.valid(),"delayed transfer reference rejected");
    require(std::abs(fitted.bspline->getPosition(3.1).x()-delayed.getPosition(3.1).x())<.001,
            "height QP replaced the supplied horizontal transfer timing");
    const auto heightOnly=optimizer.optimizeSwingTrajectory(reference,3,3.4,
        Eigen::Vector3d(.1,0,0),Eigen::Vector3d(.4,0,0));
    require(heightOnly.valid(),"legacy height-only reference rejected");
    require(std::abs(heightOnly.bspline->getPosition(3.1).x()-(.1+.3*.103515625))<1e-7,
            "height-only caller lost the endpoint-generated smoothstep");
    config.terrainQpConfig.maxAcceleration=.1;
    require(!SwingTrajectoryQpOptimizer(config.terrainQpConfig,terrain).optimizeSwingTrajectory(reference,3,3.4,
        reference.getPosition(3),reference.getPosition(3.4)).valid(),"initial acceleration bound bypassed");
}
void remainingCorridorCheck() {
    class PastObstacle final : public TerrainInterface {
    public:
        double getHeight(double x, double) const override { return x<.10 ? .4 : 0.; }
        std::vector<TerrainPrism> getPrisms(const Eigen::Vector2d&,const Eigen::Vector2d&) const override {
            return {{{-2,-2},{2,2},0.},{{-.1,-.1},{.10,.1},.4}};
        }
    };
    SwingTrajectoryPlanner::Config config;
    config.terrainQpConfig.corridorConfig.contactPhase=.25;
    auto terrain=std::make_shared<PastObstacle>();
    SwingTrajectoryPlanner planner(config,4);
    auto reference=createSwingHeightBSpline(3,3.4,0,0,.10,0,0);
    auto controls=reference.getControlPoints();
    controls.col(0)=Eigen::VectorXd::LinSpaced(controls.rows(),0.,.3);
    reference.setControlPoints(controls.col(0),controls.col(1),controls.col(2));
    require(!planner.certifyReference(reference,3,3.4,3,{terrain,{2.9,4}}).valid,
        "fixture did not invalidate the past section");
    const auto future=planner.certifyReference(reference,3,3.4,3.26,{terrain,{2.9,4}});
    require(future.valid,future.failureReason.c_str());
    require(future.start>=.65-1e-8,"remaining certificate included a past cell");
}
void heldInputCheck() {
    SwingTrajectoryPlanner::Config planning;
    planning.terrainQpConfig.corridorConfig.contactPhase=.25;
    auto terrain=std::make_shared<Flat>();
    SwingTrajectoryPlanner planner(planning,4);
    const auto reference=createSwingHeightBSpline(3,3.4,0,0,.10,0,0);
    const auto corridor=planner.certifyReference(reference,3,3.4,3,{terrain,{2.9,4}});
    require(corridor.valid,"held input fixture corridor");
    SafetyFilterConfig config;config.enabled=true;config.tubeRate=60;config.tubeSampleRate=0;
    config.positionMeasurementError=0; config.velocityMeasurementError=0;
    SwingSafetyFilter filter(config);
    // The hold crosses the spline's internal knot; the exact reference, rather
    // than a constant-acceleration approximation, must satisfy every tube face.
    const double now=3.198,period=.005;
    SwingSafetyFilter::FootState state;
    state.reference=&reference;state.referenceTime=now;
    state.positionError={.004,0,0};state.velocityError={.06,0,0};
    const Eigen::Vector3d offset=planning.footRadius*Eigen::Vector3d::UnitZ();
    state.position=reference.getPosition(now)+offset+state.positionError;
    state.velocity=reference.getVelocity(now)+state.velocityError;
    state.referenceAcceleration=reference.getAcceleration(now);
    const auto result=filter.filter(corridor,state,state.referenceAcceleration,(now-3)/.4,period,3.4-now);
    require(result.active(),"exact reference hold rejected feasible knot crossing");
    for (int axis=0;axis<3;++axis) for (double sign:{-1.0,1.0}) {
        const Eigen::Vector3d disturbance=sign*config.disturbanceBound*Eigen::Vector3d::Unit(axis);
        const Eigen::Vector3d acceleration=result.acceleration+disturbance;
        for (int sample=0;sample<=100;++sample) {
            const double t=period*sample/100;
            const Eigen::Vector3d p=state.position+t*state.velocity+.5*t*t*acceleration;
            const Eigen::Vector3d v=state.velocity+t*acceleration;
            const Eigen::Vector3d e=p-reference.getPosition(now+t)-offset;
            const Eigen::Vector3d ev=v-reference.getVelocity(now+t);
            const Eigen::Vector3d ea=acceleration-reference.getAcceleration(now+t);
            const auto check=[&](const Eigen::Vector3d& lp,const Eigen::Vector3d& lv,double bound) {
                require(config.tubeRate*(bound-lp.dot(e)-lv.dot(ev))-lp.dot(ev)-lv.dot(ea)>=-1e-7,
                    "tube residual violated inside held input interval");
            };
            for (int i=0;i<3;++i) for (double s:{-1.0,1.0}) {
                const Eigen::Vector3d unit=s*Eigen::Vector3d::Unit(i);
                check(unit,unit/config.couplingGain,config.positionBound);
                require(std::abs(e[i])<=config.positionBound+1e-7,
                    "position HOCBF left the original error box during hold");
                check(Eigen::Vector3d::Zero(),unit,config.velocityBound);
                for (double vs:{-1.0,1.0}) check(config.couplingGain*unit,vs*Eigen::Vector3d::Unit(i),config.couplingBound);
            }
            for (const auto& cell:corridor.cells) {
                const double phase=(now+t-3)/.4;
                if (phase<cell.start || phase>cell.end) continue;
                for (const auto& plane:cell.halfSpaces) {
                    const double h=plane.geometricOffset-plane.normal.dot(p),hdot=-plane.normal.dot(v);
                    require(-plane.normal.dot(acceleration)+(config.hocbfGain1+config.hocbfGain2)*hdot+
                        config.hocbfGain1*config.hocbfGain2*h>=-1e-7,"HOCBF residual violated during hold");
                }
            }
        }
    }
}
}
int main() {
    try {
        ContactTransfer transfer;
        ModeSchedule switchPlan({.34,.46,.80},{LF_RH,STANCE,RF_LH,STANCE});
        ContactTransfer::Adjustments change{};
        auto step=[&](double time,double old,double incoming,double phase=.25) {
            change={};
            return transfer.update(time,time<=.46?STANCE:RF_LH,switchPlan,phase,
                {old,incoming,80.,1.},{0.,.018,0.,0.},change);
        };
        require(step(.405,14,1)==STANCE && step(.410,14,1)==11,"probe during overlap");
        require(step(.465,9,1)==10 && change[0]==TouchdownAdjustment::Hold &&
                change[1]==TouchdownAdjustment::Probe,"retain loaded foot on same tick");
        require(step(.470,9,12)==RF_LH && step(.475,12,0)==RF_LH,"confirmed contact releases hold");
        for (int i=0;i<3;++i) {
            transfer={};
            step(.435,15,1);
            step(.440,15,1);
            require(step(i==0?.485:.470,i==1?2.:15.,1.,i==2?.02:.25)==RF_LH,
                    "timeout, lost support or end of transition");
        }
        transfer={};
        auto pair=[&](double time,double right) {
            change={};
            return transfer.update(time,time<=.46?STANCE:RF_LH,switchPlan,.25,
                {15.,1.,80.,right},{0.,.018,0.,0.},change);
        };
        pair(.430,22.);
        pair(.435,22.);
        require(pair(.465,22.)==11 && pair(.470,2.)==10 && pair(.475,22.)==10,
                "hold both loaded feet, never reacquire a swinging foot");
        // Trial 184, 17.690--17.700 s. The old front foot unloads
        // before the last 65 ms of overlap.
        transfer={};
        auto replay=[&](double time,double old,double incoming,double partner,double gap) {
            change={};
            return transfer.update(time,STANCE,switchPlan,.25,
                {old,incoming,partner,1.},{0.,gap,0.,0.},change);
        };
        require(replay(.355,20.,1.,129.,.005)==STANCE &&
                replay(.360,22.,3.,129.,.007)==STANCE &&
                replay(.365,18.,2.,118.,.010)==11,"detect early loss while old foot is loaded");
        require(replay(.370,15.,11.,105.,.012)==STANCE,"release after early recovery");
        transfer={};
        auto missed=[&](double time,double load) {
            change={};
            return transfer.update(time,time<=.46?STANCE:RF_LH,switchPlan,.25,
                {20.,22.,load,45.},{0.,0.,-.035,0.},change);
        };
        require(missed(.400,1.)==STANCE && missed(.405,1.)==13 &&
                missed(.465,1.)==13 && change[2]==TouchdownAdjustment::Probe &&
                missed(.470,15.)==RF_LH,"brake unloaded foot below reference");
        StairHandoff gate;
        ModeSchedule plan({.34,.46,.80,.92,1.26},{LF_RH,STANCE,RF_LH,STANCE,LF_RH,STANCE});
        auto feed = [&](double support, double gap){
            gate.reset();
            for(int i=0;i<4;++i) gate.observe(.425+.005*i,plan,{support,1.,30.,0.},{0.,gap,0.,0.});
        };
        feed(0.,.01);
        require(!gate.extendNext(.48,plan),"no old support");
        feed(30.,.002);
        require(!gate.extendNext(.48,plan),"normal unloading");
        feed(30.,.01);
        require(!gate.extendNext(.8,plan),"late handoff");
        feed(30.,.01);
        require(gate.extendNext(.48,plan) && !gate.extendNext(.49,plan),"one handoff per request");
        require(plan.eventTimes[2]==.80 && std::abs(plan.eventTimes[3]-.96)<1e-9 &&
                std::abs(plan.eventTimes[4]-1.30)<1e-9,"unchanged swing duration");
        using A = TouchdownAdjustment;
        TouchdownState foot;
        require(foot.update(.24,false,false,0.,30.,15.)==A::None, "mid-swing collision");
        require(foot.update(.25,false,true,.09,30.,15.)==A::None, "riser collision");
        require(foot.update(.26,false,true,.01,30.,15.)==A::None, "single sample");
        require(foot.update(.265,false,true,.01,30.,15.)==A::Early, "confirmed early contact");
        require(foot.update(.268,false,true,.01,0.,15.)==A::Early, "do not chase a rebound");
        require(foot.update(.27,true,false,.02,20.,15.)==A::None, "return to support");
        foot.update(.60,false,true,.003,0.,15.);
        require(foot.update(.61,true,false,.003,0.,15.)==A::None, "normal unloaded transition");
        foot.update(.92,false,true,.02,0.,15.);
        require(foot.update(.93,true,false,.02,0.,15.)==A::None, "missing touchdown");
        foot.update(.935,true,false,.02,20.,15.);
        require(foot.update(.945,true,false,.02,0.,15.)==A::None, "probe completed");
        foot.update(1.33,false,true,.02,0.,15.);
        require(foot.update(1.34,true,false,.02,0.,15.)==A::None &&
                foot.update(1.365,true,false,.02,0.,15.)==A::Late &&
                foot.update(1.40,true,false,.02,0.,15.)==A::None, "bounded probe");

        foot.update(1.80,false,true,.095,180.,15.);
        require(foot.update(1.805,false,true,.095,115.,15.)==A::Early, "high step impact");
        SupportLoad loads;
        const SupportLoad::Contacts all{true,true,true,true};
        const SupportLoad::Forces normal{20.,20.,20.,20.};
        const SupportLoad::Footprint xy{{{.2,.1},{.2,-.1},{-.2,.1},{-.2,-.1}}};
        loads.update({true,false,false,true},normal,.005);
        loads.update(all,normal,.005);
        const auto first = loads.target(all, normal,xy);
        require(first[1] > 0. && first[1] < 15. && first[0] > 25., "gradual loading");
        for (int i=0;i<12;++i) loads.update(all,normal,.005);
        require(loads.target(all,normal,xy)==normal,"settled load");
        for (int i=0;i<8;++i) loads.update(all,{0.,20.,20.,20.},.005);
        const auto lost = loads.target(all,normal,xy);
        require(lost[0]<20. && lost[1]>20. && lost[2]>20. && lost[3]<20.,"redistribute missing support");
        const SupportLoad::Footprint skew{{{.27,.11},{.14,-.12},{-.18,.12},{-.21,-.08}}};
        const auto balanced = loads.target(all,normal,skew);
        Eigen::Vector3d residual = Eigen::Vector3d::Zero();
        for (size_t i=0;i<4;++i)
            residual += (balanced[i]-normal[i])*Eigen::Vector3d(1.,skew[i][0],skew[i][1]);
        require(residual.norm()<1e-9 && balanced[0]<normal[0], "normal force and moment conservation");
        for (int i=0;i<8;++i) loads.update(all,{0.,0.,0.,20.},.005);
        require(loads.target(all,normal,xy)==normal,"no extra load on lone support");
        for (int i=0;i<8;++i) loads.update(all,{},.005);
        require(loads.target(all,normal,xy)==normal,"unobservable support fallback");
        // Synthetic 10 cm steps. A corrupt lateral track must not change the phase.
        auto steps = [](double x, double) { return .10*std::floor((x-.035)/.30); };
        auto noisy = [&](double x, double y) { return y > .1 ? 42. : steps(x,y); };
        auto missing = [&](double x, double y) { return x > .4 ? NAN : steps(x,y); };
        const double behind = stairPhaseLead(0., .46, .14, steps);
        require(behind > 0. && behind <= .021 && stairPhaseLead(.23,.46,.14,steps) < 0.,
                "correct both signs of stair phase error");
        require(std::abs(behind-stairPhaseLead(.46,.46,.14,noisy)) < 1e-10,
                "continuous phase across diagonal changes");
        require(std::abs(stairPhaseLead(0.,.46,.105,steps,0.) - behind - .012) < 1e-10 &&
                std::abs(stairPhaseLead(0.,.46,.105,steps,-.2) - behind) < 1e-10 &&
                stairPhaseLead(0.,.46,.105,steps,NAN) == 0.,
                "fade low-speed approach preview as pitch builds");
        require(stairPhaseLead(.2,.46,.14,[](double x, double){return -.1*std::floor(x/.30);}) == 0. &&
                stairPhaseLead(.2,.46,.14,[](double x, double){return .1*std::floor(x/.40);}) == 0.,
                "ignore descending or incompatible stairs");
        require(stairPhaseLead(.2,.46,.14,missing) == 0. &&
                stairPhaseLead(.2,.46,.14,[](double x, double){return .25*x;}) == 0. &&
                stairPhaseLead(.2,.46,.14,[](double x, double){return x > .3 ? .1 : 0.;}) == 0.,
                "no phase bias on unknown terrain, ramps or isolated edges");
        require(stairPhaseLead(.2,.46,0.,steps) == 0. && stairPhaseLead(.2,.46,-.12,steps) == 0. &&
                stairPhaseLead(.2,.2,.14,steps) == 0., "inactive when stopping, reversing or off cadence");
        StairSpeed speed;
        auto flat = [](double,double) { return 0.; };
        require(speed.forward(.3)==0., "uninitialized terrain");
        speed.observe(0.,true,flat);
        require(speed.forward(.3)==.3, "flat ground command");
        speed.observe(.1,true,[](double x,double) { return x>.6 ? .1 : 0.; });
        require(speed.forward(.3)==speed.uphill && speed.forward(.1)==.1, "rise or low speed");
        speed.observe(.2,true,flat);
        require(speed.forward(.3)==speed.uphill, "release too soon");
        speed.observe(.6,true,flat);
        require(speed.forward(.3)==.3, "limit failed to release");
        speed.observe(.7,true,[](double x,double) { return x>-.3 ? -.1 : 0.; });
        require(speed.forward(.3)==speed.downhill, "drop behind base");
        speed.observe(.8,false,flat);
        require(speed.forward(.3)==0. && speed.forward(-.1)==-.1 && speed.forward(0.)==0., "stale map");
        contactResidualQpCheck();checkCalfTrackingTube();checkObservedObstacleFallback();checkLazyWorkspaceCuts();directCalfQpCheck();planningPlaneExecutionCheck();smoothObjectiveCheck();mrtCheck();actuatorCheck();noninterveningSafetyCheck();swingCommitmentCheck();mapCheck();footholdRegionCheck();activationCheck();remainingCorridorCheck();heldInputCheck();}
    catch(const std::exception& error) {std::cerr<<error.what()<<'\n';return 1;}
    std::cout<<"MRT atomic admission / observed terrain / physical derivatives self-check passed\n";
}
