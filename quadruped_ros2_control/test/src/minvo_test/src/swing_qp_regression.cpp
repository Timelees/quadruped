// Regression checks against the production optimizer (no copied QP implementation).
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <memory>
#include <chrono>
#include <limits>
#include <grid_map_core/iterators/GridMapIterator.hpp>
#include <ocs2_quadruped_controller/perceptive/synchronize/PlanarTerrainReceiver.h>
#include <ocs2_quadruped_controller/interface/constraint/SwingTrajectoryQPOptimizer.h>
#include <ocs2_quadruped_controller/interface/constraint/SwingTrajectoryPlanner.h>
#include <ocs2_quadruped_controller/perceptive/interface/PerceptiveLeggedReferenceManager.h>
#include <ocs2_quadruped_controller/perceptive/interface/ConvexRegionSelector.h>
#include <ocs2_quadruped_controller/control/SupportRecovery.h>

using namespace ocs2::legged_robot;

void require(bool condition, const char* message) {
    if (!condition) { throw std::runtime_error(message); }
}

template <typename Function>
void requireThrows(Function function, const char* message) {
    try { function(); } catch (const std::exception&) { return; }
    throw std::runtime_error(message);
}

// A curved workspace: moving x requires raising z, even though the vertical
// section at the new x is reachable. Exercise the production section search.
class CurvedWorkspaceKinematics final : public ocs2::EndEffectorKinematics<double> {
public:
    CurvedWorkspaceKinematics* clone() const override { return new CurvedWorkspaceKinematics; }
    const std::vector<std::string>& getIds() const override {
        static const std::vector<std::string> ids{"foot"};
        return ids;
    }
    std::vector<vector3_t> getPosition(const ocs2::vector_t& state) const override {
        const vector3_t q = state.tail<3>();
        return {{q.x(), q.y(), -1.0 + q.head<2>().squaredNorm() + q.z()}};
    }
    std::vector<ocs2::VectorFunctionLinearApproximation> getPositionLinearApproximation(const ocs2::vector_t& state) const override {
        ocs2::VectorFunctionLinearApproximation result;
        result.f = getPosition(state).front();
        result.dfdx = ocs2::matrix_t::Zero(3, state.size());
        result.dfdx.rightCols<3>() << 1, 0, 0, 0, 1, 0,
            2 * state[state.size() - 3], 2 * state[state.size() - 2], 1;
        return {result};
    }
    std::vector<vector3_t> getVelocity(const ocs2::vector_t&, const ocs2::vector_t&) const override { throw std::logic_error("unused"); }
    std::vector<vector3_t> getOrientationError(const vector_t&, const std::vector<quaternion_t>&) const override { throw std::logic_error("unused"); }
    std::vector<ocs2::VectorFunctionLinearApproximation> getVelocityLinearApproximation(const ocs2::vector_t&, const ocs2::vector_t&) const override { throw std::logic_error("unused"); }
    std::vector<ocs2::VectorFunctionLinearApproximation> getOrientationErrorLinearApproximation(const ocs2::vector_t&, const std::vector<quaternion_t>&) const override { throw std::logic_error("unused"); }
};

class WorkspaceReferenceManager final : public PerceptiveLeggedReferenceManager {
public:
    using PerceptiveLeggedReferenceManager::PerceptiveLeggedReferenceManager;
    using PerceptiveLeggedReferenceManager::swingHeightBounds;
    using PerceptiveLeggedReferenceManager::swingNominalState;
};

void checkWorkspaceSeed() {
    ocs2::CentroidalModelInfo info{};
    info.actuatedDofNum = 3;
    info.stateDim = 15;
    info.numThreeDofContacts = 1;
    SwingTrajectoryPlanner::Config config;
    config.footRadius = 0.0;
    auto planner = std::make_shared<SwingTrajectoryPlanner>(config, 1);
    CurvedWorkspaceKinematics kinematics;
    WorkspaceReferenceManager manager(info, nullptr, planner, nullptr, kinematics, 0.28);
    manager.setJointLimits(Eigen::Vector3d(-1, -1, 0), Eigen::Vector3d(1, 1, 1));
    ocs2::vector_t initial = ocs2::vector_t::Zero(15);
    ocs2::vector_t target = initial;
    initial[0] = target[0] = 0.1;
    target[6] = 0.1;
    ocs2::TargetTrajectories targets({0.0, 1.0}, {initial, target}, {});
    require(std::abs(manager.swingNominalState(1.3, 0.0, initial, targets)[6] - 0.13) < 1e-12,
            "Swing workspace froze the body at the target horizon before touchdown.");
    const auto bounds = manager.swingHeightBounds(0, ocs2::vector_t::Zero(15), {0.5, 0, 0});
    // Section bisection uses 1 mm resolution; pose IK converges independently.
    require(std::abs(bounds[0] + 0.75) < 2e-3 && std::abs(bounds[1] - 0.25) < 2e-3,
            "Workspace search rejected a reachable vertical line because nominal height was infeasible.");
    requireThrows([&] { manager.swingHeightBounds(0, ocs2::vector_t::Zero(15), {1.5, 0, 0}); },
                  "Workspace search accepted an unreachable horizontal path.");
}

class TerrainCommitProbe final : public PlanarTerrainReceiver {
public:
    using PlanarTerrainReceiver::PlanarTerrainReceiver;
    int revision = 0;
    void preSolverRun(double, double, const ocs2::vector_t&,
                      const ocs2::ReferenceManagerInterface&) override { ++revision; }
    void postSolverRun(const ocs2::PrimalSolution&) override {}
};

class TerrainReferenceProbe final : public PerceptiveLeggedReferenceManager {
public:
    using PerceptiveLeggedReferenceManager::PerceptiveLeggedReferenceManager;
    std::shared_ptr<TerrainCommitProbe> terrain;
    int referenceRevision = 0;
protected:
    void modifyReferences(double, double, const ocs2::vector_t&, ocs2::TargetTrajectories&,
                          ocs2::ModeSchedule&) override {
        require(terrain->revision == referenceRevision + 1,
                "References were generated before the current terrain snapshot was committed.");
        referenceRevision = terrain->revision;
    }
};

void checkTerrainCommitOrder() {
    ocs2::CentroidalModelInfo info{};
    CurvedWorkspaceKinematics kinematics;
    auto map=std::make_shared<convex_plane_decomposition::PlanarTerrain>();
    auto sdf=std::make_shared<grid_map::SignedDistanceField>();
    auto planner=std::make_shared<SwingTrajectoryPlanner>(SwingTrajectoryPlanner::Config{},1);
    auto selector=std::make_shared<ConvexRegionSelector>(info,map,kinematics,4);
    if (!rclcpp::ok()) rclcpp::init(0,nullptr);
    auto node=std::make_shared<rclcpp_lifecycle::LifecycleNode>("terrain_commit_order_regression");
    TerrainReferenceProbe manager(info, nullptr, planner, selector, kinematics, 0.28);
    manager.terrain = std::make_shared<TerrainCommitProbe>(node,map,sdf,"/terrain_commit_test","height");
    manager.setTerrainReceiver(manager.terrain);
    for (int i = 0; i < 2; ++i) {
        manager.preSolverRun(i, i + 1.0, ocs2::vector_t::Zero(15));
        require(manager.referenceRevision == i + 1,
                "Reference update did not consume the newly committed terrain.");
    }
}


class Terrain final : public TerrainInterface {
public:
    mutable int heightQueries=0;
    double getHeight(double,double) const override { ++heightQueries;return 0; }
    std::vector<TerrainPrism> getPrisms(const Eigen::Vector2d&,const Eigen::Vector2d&) const override {
        ++heightQueries;return {{{-2,-2},{2,2},0}};
    }
};
BSpline reference(double t0, double tf) {
    BSpline spline(3);
    Eigen::VectorXd z(7);
    const double endpointOffset = 0.04 * (tf - t0) / 12.0;
    z << 0.0, endpointOffset, 0.07, 0.13, 0.07, endpointOffset, 0.0;
    spline.setControlPoints(Eigen::VectorXd::Zero(7), Eigen::VectorXd::Zero(7), z);
    spline.setKnots(spline.generateKnots(7, t0, tf));
    return spline;
}

void checkDerivatives() {
    const auto curve = reference(1.0, 1.4);
    require(std::abs(curve.getVelocity(1.0).z() - 0.04) < 1e-10, "Wrong initial derivative.");
    require(std::abs(curve.getVelocity(1.4).z() + 0.04) < 1e-10, "Wrong final derivative.");
    for (double t : {1.01, 1.07, 1.19, 1.31, 1.39}) {
        constexpr double dt = 1e-6;
        const Eigen::Vector3d numericalVelocity = (curve.getPosition(t + dt) - curve.getPosition(t - dt)) / (2.0 * dt);
        const Eigen::Vector3d numericalAcceleration = (curve.getVelocity(t + dt) - curve.getVelocity(t - dt)) / (2.0 * dt);
        require((curve.getVelocity(t) - numericalVelocity).norm() < 1e-7, "Spline derivative differs from position derivative.");
        require((curve.getAcceleration(t) - numericalAcceleration).norm() < 1e-5, "Spline second derivative differs from velocity derivative.");
    }
}

void checkPlannerSwitch() {
    SwingTrajectoryPlanner::Config config;
    config.useTerrainPlanning = false;
    config.footRadius = 0.019;
    SwingTrajectoryPlanner planner(config, 4);
    ocs2::ModeSchedule schedule;
    schedule.modeSequence = {15}; // full stance
    feet_array_t<ocs2::scalar_array_t> heights;
    heights.fill({0.0});
    feet_array_t<std::vector<Eigen::Vector3d>> positions;
    planner.updateTerrain(schedule, heights, heights, positions, positions);
    require(std::abs(planner.getZpositionConstraint(0, 0.0)) < 1e-12,
            "terrain planning-off legacy height changed due to the terrain planning foot radius.");
    require(std::abs(planner.getPositionConstraint(0, 0.0).z() - config.footRadius) < 1e-12,
            "terrain planning 3D reference lost its foot-center offset.");

    // Disabling swing terrain planning must bypass terrain/workspace optimization on steps too.
    auto terrain = std::make_shared<Terrain>();
    planner.setTerrainInterface(terrain);
    planner.setWorkspace([](size_t, double, const Eigen::Vector3d&) -> Eigen::Vector2d {
        throw std::runtime_error("terrain planning-off swing queried the joint workspace.");
    });
    SwingTrajectoryPlanner nominal(config, 4);
    schedule.eventTimes = {1.0, 1.3};
    schedule.modeSequence = {15, 0, 15};
    for (double stepHeight : {0.1, -0.1, 0.0}) {
        feet_array_t<ocs2::scalar_array_t> landing;
        heights.fill({0.0, 0.0, stepHeight});
        landing.fill({0.0, stepHeight, stepHeight});
        nominal.update(schedule, heights, landing);
        // Empty XYZ arrays are deliberate: the legacy path only needs heights.
        planner.updateTerrain(schedule, heights, landing, positions, positions);
        for (size_t leg = 0; leg < 4; ++leg) {
            for (int i = 0; i <= 100; ++i) {
                const double time = 1.0 + 0.3 * i / 100.0;
                require(planner.getZpositionConstraint(leg, time) == nominal.getZpositionConstraint(leg, time) &&
                        planner.getZvelocityConstraint(leg, time) == nominal.getZvelocityConstraint(leg, time),
                        "terrain planning-off step trajectory differs from the nominal height planner.");
            }
        }
    }
    require(terrain->heightQueries == 0, "terrain planning-off step trajectory queried terrain optimization.");
    config.useTerrainPlanning = true;
    SwingTrajectoryPlanner enabled(config, 4);
    require(enabled.isTerrainPlanningEnabled(), "Missing terrain silently disabled requested terrain planning.");
    requireThrows([&] { enabled.updateTerrain(schedule, heights, heights, positions, positions); },
                  "Enabled terrain planning without terrain silently fell back.");
}

void checkNominalExecutingSwing() {
    SwingTrajectoryPlanner::Config config;
    SwingTrajectoryPlanner planner(config, 4);
    ocs2::ModeSchedule schedule;
    schedule.eventTimes = {1.0, 1.3, 1.6, 1.9};
    schedule.modeSequence = {15, 0, 15, 0, 15};
    feet_array_t<ocs2::scalar_array_t> heights, landing;
    heights.fill({0, 0, .1, .1, .2});
    landing.fill({0, .1, .1, .2, .2});
    planner.update(schedule, heights, landing, .95);
    const double before = planner.getZpositionConstraint(0, 1.15);
    // Future swing remains replannable before lift-off.
    landing[0][1] = .12;
    planner.update(schedule, heights, landing, .98);
    const double committed = planner.getZpositionConstraint(0, 1.15);
    require(committed != before, "Future nominal swing was frozen too early.");
    const double velocity = planner.getZvelocityConstraint(0, 1.15);
    for (double now : {1.02, 1.08, 1.20}) {
        landing[0][1] += .03;
        landing[0][3] += .02;
        planner.update(schedule, heights, landing, now);
        require(planner.getZpositionConstraint(0, 1.15) == committed &&
                planner.getZvelocityConstraint(0, 1.15) == velocity,
                "A later horizon swing or changing touchdown replaced the executing nominal swing.");
    }
    // New swing after touchdown must not inherit the old frozen trajectory.
    planner.update(schedule, heights, landing, 1.65);
    const double next = planner.getZpositionConstraint(0, 1.75);
    landing[0][3] += .1;
    planner.update(schedule, heights, landing, 1.70);
    require(planner.getZpositionConstraint(0, 1.75) == next,
            "Second executing swing did not retain its own trajectory.");
}

void checkMovingTerrainFilter() {
    grid_map::GridMap previous({"height"});
    previous.setGeometry(grid_map::Length(2, 2), .1);
    previous.setFrameId("odom");
    auto fill = [](grid_map::GridMap& map) {
        for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
            grid_map::Position p; map.getPosition(*it, p);
            map.at("height", *it) = p.x() >= 0 ? .1f : 0.f;
        }
    };
    fill(previous);
    auto current = previous;
    current.move(grid_map::Position(.2, .1));
    fill(current);
    const auto expected = current;
    PlanarTerrainReceiver::filterHeightLayer(current, previous, "height", .5);
    require((current.getPosition() - expected.getPosition()).norm() == 0 &&
            (current.getStartIndex() == expected.getStartIndex()).all(),
            "Terrain filter changed the map's world geometry.");
    require((current.get("height") - expected.get("height")).cwiseAbs().maxCoeff() < 1e-7,
            "Rolling-map filter moved or blurred a stationary stair edge.");
}

void checkExecutingSwing() {
    SwingTrajectoryPlanner::Config config;
    config.useTerrainPlanning = true;
    config.terrainQpConfig.numCurveSamples = 30;
    config.terrainQpConfig.verbose = false;
    SwingTrajectoryPlanner planner(config, 4);
    auto terrain = std::make_shared<Terrain>();
    planner.setTerrainInterface(terrain);
    ocs2::ModeSchedule schedule;
    schedule.eventTimes = {1.0, 1.3};
    schedule.modeSequence = {15, 0, 15};
    feet_array_t<ocs2::scalar_array_t> heights;
    heights.fill({0.0, 0.0, 0.0});
    feet_array_t<std::vector<Eigen::Vector3d>> positions;
    positions.fill(std::vector<Eigen::Vector3d>(3, Eigen::Vector3d::Zero()));
    planner.updateTerrain(schedule, heights, heights, positions, positions, 0.0, 0.9);
    require(terrain->heightQueries == 0, "Swing outside the MPC horizon triggered terrain optimization.");
    planner.updateTerrain(schedule, heights, heights, positions, positions, 0.95, 1.2);
    schedule.eventTimes = {1.0, 1.3, 1.6, 1.9};
    schedule.modeSequence = {15, 0, 15, 0, 15};
    heights.fill({0, 0, 0, 0, 0});
    positions.fill(std::vector<Eigen::Vector3d>(5, Eigen::Vector3d::Zero()));
    planner.updateTerrain(schedule, heights, heights, positions, positions, 1.05, 1.95);
    const double height = planner.getZpositionConstraint(0, 1.15);
    const int queries = terrain->heightQueries;
    planner.updateTerrain(schedule, heights, heights, positions, positions, 1.10, 1.3);
    require(terrain->heightQueries == queries, "Executing swing was replanned against a changing map.");
    require(planner.getZpositionConstraint(0, 1.15) == height, "Executing reference changed between MPC updates.");
    planner.updateTerrain(schedule, heights, heights, positions, positions, 1.4, 1.5);
    require(terrain->heightQueries == queries, "Historical swing triggered terrain optimization.");
}

void checkRejectedContactRecovery() {
    SwingTrajectoryPlanner::Config config;
    config.useTerrainPlanning=true;config.terrainQpConfig.safetyCorridorEnabled=true;
    config.terrainQpConfig.verbose=false;
    SwingTrajectoryPlanner planner(config,4);
    planner.setTerrainInterface(std::make_shared<Terrain>());
    planner.setMapTiming({0.,3.});
    ocs2::ModeSchedule swing({1.,1.4},{15,7,15}),stand({1.,1.4},{15,15,15});
    feet_array_t<ocs2::scalar_array_t> heights;heights.fill({0.,0.,0.});
    feet_array_t<std::vector<Eigen::Vector3d>> positions;
    positions.fill(std::vector<Eigen::Vector3d>(3,Eigen::Vector3d::Zero()));
    planner.updateTerrain(swing,heights,heights,positions,positions,.8,1.8);
    auto active=std::make_shared<SwingTrajectoryPlanner::ExecutionSwings>(*planner.executionSwings());
    require(!(*active)[0].empty(),"Missing execution continuity fixture.");
    (*active)[0][0].corridor.valid=false; // uncertified execution still owns its touchdown
    planner.setActiveExecutionSwings(active);
    const auto reference=(*active)[0][0].reference;
    // A rejected speculative hold must not erase the active reference when
    // the following solve restores its executing contact schedule.
    planner.updateTerrain(stand,heights,heights,positions,positions,.99,1.8);
    require(!preservesExecutingReferences(*active,*planner.executionSwings(),1.05),
            "An omitted executing reference passed the MRT continuity gate.");
    planner.updateTerrain(swing,heights,heights,positions,positions,1.05,1.8);
    const auto restored=planner.executionSwings();
    require(preservesExecutingReferences(*active,*restored,1.05),
            "Rejected hold erased an airborne swing from the execution snapshot.");
    require((restored->at(0).front().reference.getPosition(1.2)-reference.getPosition(1.2)).norm()<1e-12,
            "Execution restoration changed the frozen reference.");
    planner.updateTerrain(stand,heights,heights,positions,positions,1.41,1.8);
    require(preservesExecutingReferences(*active,*planner.executionSwings(),1.41),
            "Completed swing unnecessarily blocked a later policy.");
}

void checkTerrainFallback() {
    class UnavailableTerrain final : public TerrainInterface {
    public:
        double getHeight(double, double) const override { throw TerrainUnavailable("test map gap"); }
        std::vector<TerrainPrism> getPrisms(const Eigen::Vector2d&, const Eigen::Vector2d&) const override {
            throw TerrainUnavailable("test map gap");
        }
    };
    SwingTrajectoryPlanner::Config config;
    config.useTerrainPlanning = true;
    config.terrainQpConfig.checkReference = false;
    config.terrainQpConfig.enableShinSweepConstraint = true;
    SwingTrajectoryPlanner planner(config, 4);
    planner.setTerrainInterface(std::make_shared<UnavailableTerrain>());
    {
        BSpline stationary(5);
        stationary.setKnots(stationary.generateKnots(6,1.,1.3));
        stationary.setControlPoints(Eigen::VectorXd::Zero(6),Eigen::VectorXd::Zero(6),
                                   Eigen::VectorXd::Constant(6,.1));
        SwingTrajectoryPlanner::ExecutionSwing swing{stationary,{},1.,1.3};
        planner.setLegClearance([](size_t,double,const Eigen::Vector3d&) {
            return LegClearanceResult(std::numeric_limits<double>::infinity(),false);
        });
        require(!planner.hasKnownSwingFailure(0,swing),"Unknown coverage was treated as a known collision.");
        planner.setLegClearance([](size_t,double,const Eigen::Vector3d&) {
            return LegClearanceResult(-.002,false);
        });
        require(planner.hasKnownSwingFailure(0,swing),"Unknown coverage hid a known calf collision.");
        planner.setLegClearance([](size_t,double,const Eigen::Vector3d&) {
            return LegClearanceResult(-std::numeric_limits<double>::infinity());
        });
        require(planner.hasKnownSwingFailure(0,swing),"Failed swing IK was admitted.");
        planner.setLegClearance({});
        require(planner.hasKnownSwingFailure(0,swing),"Missing required calf checker admitted a recovery swing.");
    }
    ocs2::ModeSchedule schedule;
    schedule.eventTimes = {1.0, 1.3};
    schedule.modeSequence = {15, 0, 15};
    feet_array_t<ocs2::scalar_array_t> heights;
    heights.fill({0.1, 0.1, 0.1});
    feet_array_t<std::vector<Eigen::Vector3d>> liftOff, touchDown;
    const Eigen::Vector3d a(2.3, -0.15, 0.1), b(2.5, -0.12, 0.1);
    liftOff.fill(std::vector<Eigen::Vector3d>(3, a));
    touchDown.fill(std::vector<Eigen::Vector3d>(3, b));
    for (double horizon : {0.9, 1.3}) {
        // Exercise both horizon padding and the actual failed-QP branch.
        planner.updateTerrain(schedule, heights, heights, liftOff, touchDown, 0.95, horizon);
        for (double phase : {0.0, 0.1, 0.5, 0.9, 1.0}) {
            const double t = phase == 0.0 ? std::nextafter(1.0, 1.3) : 1.0 + 0.3 * phase;
            const double progress = phase * phase * phase * (10 + phase * (-15 + 6 * phase));
            const auto expected = a + progress * (b - a);
            require((planner.getPositionConstraint(0, t).head<2>() - expected.head<2>()).norm() < 1e-10,
                    "Failed terrain QP/padding redirected XY toward the world origin.");
        }
        for (double t : {std::nextafter(1.0, 1.3), 1.3}) {
            require(planner.getVelocityConstraint(0, t).head<2>().norm() < 1e-9,
                    "Fallback lost zero endpoint horizontal velocity.");
        }
    }
}

// Height interpolation may be unavailable beside an observed thin bar. Even
// when whole-leg IK rejects the QP, retain that observation in the nominal guide.
void checkObservedNominalHeight() {
    class ObservedBar final : public TerrainInterface {
    public:
        double getHeight(double,double) const override { throw TerrainUnavailable("interpolation gap"); }
        std::vector<TerrainPrism> getPrisms(const Eigen::Vector2d&,const Eigen::Vector2d&) const override {
            return {{{-2,-2},{2,2},0.},{{.10,-.3},{.13,.3},.12}};
        }
    };
    SwingTrajectoryPlanner::Config config;
    config.useTerrainPlanning=true;config.terrainQpConfig.verbose=false;
    SwingTrajectoryPlanner planner(config,4);
    planner.setTerrainInterface(std::make_shared<ObservedBar>());
    planner.setLegClearance([](size_t,double,const Eigen::Vector3d&) {
        return LegClearanceResult(-std::numeric_limits<double>::infinity());
    });
    ocs2::ModeSchedule schedule;
    schedule.eventTimes={1.,1.4};schedule.modeSequence={15,0,15};
    feet_array_t<ocs2::scalar_array_t> heights;heights.fill({0.,0.,0.});
    feet_array_t<std::vector<Eigen::Vector3d>> starts,ends;
    starts.fill(std::vector<Eigen::Vector3d>(3,Eigen::Vector3d::Zero()));
    ends.fill(std::vector<Eigen::Vector3d>(3,Eigen::Vector3d(.24,0,0)));
    planner.updateTerrain(schedule,heights,heights,starts,ends,.95,1.4);
    require(planner.getPositionConstraint(0,1.2).z()>.12+config.footRadius,
        "Observed bar was lost from the nominal guide when point interpolation failed.");
    for (double time:{std::nextafter(1.,1.4),std::nextafter(1.4,1.)}) {
        require(planner.getVelocityConstraint(0,time).norm()<1e-8,
            "Observed nominal guide changed fixed contact velocity.");
    }
}

// Fixed endpoint violations cannot be repaired by the height QP. They must
// trigger fallback rather than being silently removed from collision checks.
void checkWorkspaceBoundaryQpFeasibility() {
    SwingTrajectoryQpConfig qpConfig;
    qpConfig.numControlPoints = 15;
    qpConfig.numCurveSamples = 60;
    qpConfig.geometryMode = SwingGeometryMode::Minvo;
    qpConfig.subdivisionsPerSpan = 4;
    qpConfig.groundClearance = 0.03;
    qpConfig.footRadius = 0.019;
    qpConfig.verbose = false;
    qpConfig.checkReference = false;
    qpConfig.verifyOutput = false;

    auto terrain = std::make_shared<Terrain>();
    SwingTrajectoryQpOptimizer optimizer(qpConfig, terrain);

    const auto refSpline = createSwingHeightBSpline(0.0, 0.3, 0.0, 0.05, 0.085, 0.0, -0.05);

    const Eigen::Vector3d liftOff(0.1, 0.0, -0.006);  // outside the 5 mm support/map residual tolerance
    const Eigen::Vector3d touchDown(0.2, 0.0, 0.0);

    // Workspace that constrains z at each control point phase — the endpoint
    // phases map B.row to fixed boundary control points, reproducing free_norm=0.
    auto workspace = SwingTrajectoryQpOptimizer::HeightBounds(
        [](double /*t*/, const Eigen::Vector3d& /*pos*/) -> Eigen::Vector2d {
            return {-0.01, 0.3};  // terrain, rather than this workspace bound, must reject the penetration
        });

    auto result = optimizer.optimizeSwingTrajectory(refSpline, 0.0, 0.3, liftOff, touchDown, workspace);
    require(!result.solved,
            "QP accepted a fixed endpoint below the terrain by dropping collision rows.");
    auto feasibleLiftOff = liftOff;
    feasibleLiftOff.z() = 0.0;
    result = optimizer.optimizeSwingTrajectory(refSpline, 0.0, 0.3, feasibleLiftOff, touchDown, workspace);
    require(result.solved, "Feasible contact endpoints were rejected.");
}

// A nominal apex can be unreachable without making the fixed contact window
// infeasible. Shape fidelity must not override the actual whole-leg workspace.
void checkUnreachableNominalPeak() {
    auto terrain=std::make_shared<Terrain>();
    SwingTrajectoryQpConfig config;
    config.calfLength=0.;config.verbose=false;
    config.checkReference=false;config.verifyOutput=false;
    const double start=2.,end=2.4,ceiling=.12;
    auto reference=createSwingHeightBSpline(start,end,0.,0.,.18,0.,0.);
    const auto controls=reference.getControlPoints();
    const Eigen::VectorXd progress=(Eigen::VectorXd(7)<<0,0,0,.5,1,1,1).finished();
    reference.setControlPoints(.20*progress,Eigen::VectorXd::Zero(7),controls.col(2));
    const auto workspace=[&](double,const Eigen::Vector3d&) -> Eigen::Vector2d { return {0.,ceiling}; };
    const auto leg=[&](double,const Eigen::Vector3d& point) -> LegClearanceResult {
        return point.z()<=ceiling ? std::numeric_limits<double>::infinity():
            -std::numeric_limits<double>::infinity();
    };
    const auto result=SwingTrajectoryQpOptimizer(config,terrain).optimizeSwingTrajectory(
        reference,start,end,{0,0,0},{.20,0,0},workspace,{},leg);
    require(result.valid(),"Unreachable nominal apex prevented a feasible lower fixed-XY arc.");
    for (double time:{start,end}) {
        require((result.bspline->getPosition(time)-reference.getPosition(time)).norm()<1e-9,
            "Apex correction changed the fixed contact position.");
        require((result.bspline->getVelocity(time)-reference.getVelocity(time)).norm()<1e-8,
            "Apex correction changed the fixed contact velocity.");
        require((result.bspline->getAcceleration(time)-reference.getAcceleration(time)).norm()<1e-6,
            "Apex correction changed the fixed contact acceleration.");
    }
    for (int i=0;i<=400;++i) {
        const double time=start+(end-start)*i/400.;
        const auto point=result.bspline->getPosition(time);
        require(point.z()<=ceiling+1e-3 && point.z()>=-1e-6,"Apex correction left the physical height interval.");
        require((point-reference.getPosition(time)).head<2>().norm()<1e-9,"Apex correction changed horizontal timing.");
    }
}

// An obstacle at the next toe-off: a height ceiling makes the prescribed
// horizontal timing infeasible, while the same fixed swing window admits a
// delayed horizontal transfer. Check the production solver against actual boxes.
void checkCloseObstacleProgress() {
    class CloseBar final : public TerrainInterface {
    public:
        double x;
        bool unavailableHeight;
        explicit CloseBar(double x,bool unavailableHeight=false):x(x),unavailableHeight(unavailableHeight) {}
        double getHeight(double a,double) const override {
            if (unavailableHeight && a>=x && a<=x+.03)
                throw TerrainUnavailable("Observed bar has incomplete point interpolation support.");
            return a>=x && a<=x+.03 ? .12:0.;
        }
        std::vector<TerrainPrism> getPrisms(const Eigen::Vector2d&,const Eigen::Vector2d&) const override {
            return {{{-2,-2},{2,2},0.},{{x,-.3},{x+.03,.3},.12}};
        }
    };
    std::vector<Eigen::Vector4d> cases;
    for (double bar:{.025,.035,.175}) for (double ceiling:{.215,.18,.155})
        cases.emplace_back(bar,ceiling,0.,0.);
    // The folded leg's upper workspace moves with horizontal progress. A
    // rejected sample's vertical section must not freeze its old XY in the
    // next joint solve. Exercise the same -infinity IK signal as production.
    cases.emplace_back(.035,.145,.6,0.);
    cases.emplace_back(.035,.18,-1.,0.);
    cases.emplace_back(.035,.125,1.5,0.);  // A folded leg can need a small transverse displacement.
    // The collision map observes the bar even when point interpolation cannot
    // answer its height. That must still admit internal timing optimization.
    cases.emplace_back(.035,.155,0.,1.);
    for (const auto& test:cases) {
        const double bar=test.x(),ceiling=test.y(),slope=test.z();
        const bool lateralCase=slope>1.;
        auto terrain=std::make_shared<CloseBar>(bar,test.w()>0.);
        SwingTrajectoryQpConfig config;
        config.safetyCorridorEnabled=true;
        config.checkReference=false;config.verifyOutput=false;
        config.groundClearance=.035;config.calfLength=0.;
        config.maxVelocity=3.;config.maxCorrection=.2;
        config.corridorConfig.contactPhase=.25;
        config.corridorConfig.verticalExtent=.16;
        config.corridorConfig.maxHeight=.25;
        config.verbose=true;
        SwingTrajectoryQpOptimizer optimizer(config,terrain);
        const double start=2.,end=2.4;
        auto reference=createSwingHeightBSpline(start,end,0.,0.,.20,0.,0.);
        auto controls=reference.getControlPoints();
        const Eigen::VectorXd progress=(Eigen::VectorXd(7)<<0,0,0,.5,1,1,1).finished();
        reference.setControlPoints(.24*progress,Eigen::VectorXd::Zero(7),controls.col(2));
        const auto workspace=[&](double time,const Eigen::Vector3d& point) -> Eigen::Vector2d {
            const double phase=(time-start)/(end-start);
            const double nominal=.24*phase*phase*phase*(10.+phase*(-15.+6.*phase));
            return {0.,ceiling+(lateralCase ? slope*point.y():std::max(0.,slope)*(nominal-point.x()))};
        };
        const auto leg=slope==0. ? SwingTrajectoryQpOptimizer::CollisionClearance{} :
            SwingTrajectoryQpOptimizer::CollisionClearance([&](double time,const Eigen::Vector3d& point) {
                if (slope<0.) {
                    const double s=std::clamp(std::min(time-start,end-time)/(.25*(end-start)),0.,1.);
                    const double reserve=.02*s*s*s*(10.+s*(-15.+6.*s));
                    auto foot=point;foot.z()+=config.footRadius;
                    const double calf=capsuleTerrainSignedClearance(
                        {{{bar,-.3},{bar+.03,.3},.12}},foot,foot+Eigen::Vector3d(-.10,0,.12),.0185+reserve);
                    return LegClearanceResult(std::min(calf,workspace(time,point)[1]-point.z()));
                }
                const auto limits=workspace(time,point);
                return LegClearanceResult(point.z()>=limits[0]-1e-7 && point.z()<=limits[1]+1e-7 ?
                    std::numeric_limits<double>::infinity():-std::numeric_limits<double>::infinity());
            });
        const auto result=optimizer.optimizeSwingTrajectory(reference,start,end,{0,0,0},{.24,0,0},
            workspace,{},leg);
        require(result.valid(),("Close 12 cm bar has no fixed-touchdown progress solution: bar="+
            std::to_string(bar)+" ceiling="+std::to_string(ceiling)+" slope="+std::to_string(slope)).c_str());
        require(result.startTime==start && result.endTime==end,"Progress optimization changed touchdown time.");
        const auto& curve=*result.bspline;
        for (double t:{start,end}) {
            require((curve.getPosition(t)-reference.getPosition(t)).norm()<1e-9,"Progress changed endpoint position.");
            require((curve.getVelocity(t)-reference.getVelocity(t)).norm()<1e-8,"Progress changed endpoint velocity.");
            require((curve.getAcceleration(t)-reference.getAcceleration(t)).norm()<1e-6,"Progress changed endpoint acceleration.");
        }
        double previous=-1.;
        const auto prisms=terrain->getPrisms({-1,-1},{1,1});
        for (int i=0;i<=3000;++i) {
            const double t=start+(end-start)*i/3000.;
            auto point=curve.getPosition(t);
            require(point.x()>=-config.trackingMargin-1e-8 && point.x()<=.24+1e-8 &&
                std::abs(point.y())<=(lateralCase ? config.trackingMargin+1e-8:1e-8),
                "Progress left its bounded staging path.");
            if (i>1500) require(point.x()>=previous-1e-8,"Progress reversed during transfer/descent.");
            previous=point.x();
            require(point.z()<=workspace(t,point)[1]+1e-3,"Progress exceeded the IK height ceiling.");
            point.z()+=config.footRadius;
            require(capsuleTerrainClearance(prisms,point,point,config.footRadius)>=-1e-6,
                    "Progress solution collides with the foot sphere.");
            if (slope<0.) require(capsuleTerrainClearance({{{bar,-.3},{bar+.03,.3},.12}},point,
                point+Eigen::Vector3d(-.10,0,.12),.0185)>=-1e-5,"Progress solution collides with the trailing calf.");
        }
    }
}

// An undefined/flat local clearance tangent must not suppress the rest of
// the curve's violated samples. A later height cut can also repair the earlier
// flat sample after nonlinear verification, with the same endpoint contract.
void checkDegenerateClearanceSample() {
    class FlatTerrain final : public TerrainInterface {
    public:
        double getHeight(double,double) const override { return 0.; }
        std::vector<TerrainPrism> getPrisms(const Eigen::Vector2d&,const Eigen::Vector2d&) const override {
            return {{{-2,-2},{2,2},0.}};
        }
    };
    SwingTrajectoryQpConfig config;
    config.safetyCorridorEnabled=true;config.checkReference=false;config.verifyOutput=false;
    config.verbose=false;config.calfLength=0.;config.jerkSmoothnessWeight=0.;config.maxVelocity=3.;config.maxCorrection=.2;
    config.corridorConfig.verticalExtent=.20;config.corridorConfig.maxHeight=.30;
    auto terrain=std::make_shared<FlatTerrain>();
    SwingTrajectoryQpOptimizer optimizer(config,terrain);
    const double start=2.,end=2.8;
    const auto reference=createSwingHeightBSpline(start,end,0.,0.,.085,0.,0.);
    const auto clearance=[&](double time,const Eigen::Vector3d& point) -> LegClearanceResult {
        const double phase=(time-start)/(end-start);
        if (phase>=.32 && phase<=.33) return point.z()<.121 ? -.005:.005;
        if (phase>=.45 && phase<=.55) return point.z()-.16;
        return 1.;
    };
    const auto result=optimizer.optimizeSwingTrajectory(reference,start,end,{0,0,0},{0,0,0},{},{},clearance);
    require(result.valid(),"Flat early calf tangent suppressed later repairable clearance cuts.");
    for (int i=0;i<=40;++i) {
        const double time=start+(end-start)*i/40.;
        require(clearance(time,result.bspline->getPosition(time)).distance>=-1e-4,
                "Degenerate-tangent recovery bypassed nonlinear clearance verification.");
    }
    for (double time:{start,end}) {
        require((result.bspline->getPosition(time)-reference.getPosition(time)).norm()<1e-9 &&
                (result.bspline->getVelocity(time)-reference.getVelocity(time)).norm()<1e-8 &&
                (result.bspline->getAcceleration(time)-reference.getAcceleration(time)).norm()<1e-6,
                "Degenerate-tangent recovery changed fixed boundary p/v/a.");
    }
}

// Fixed p/v/a at an unreachable contact cannot be repaired by any
// interior timing. Detect it before terrain QPs and nonlinear IK samples.
void checkUnreachablePrescribedContact() {
    struct Floor final : TerrainInterface {
        double getHeight(double,double) const override { return 0.; }
        std::vector<TerrainPrism> getPrisms(const Eigen::Vector2d&,const Eigen::Vector2d&) const override {
            return {{{-2.,-2.},{2.,2.},0.}};
        }
    };
    SwingTrajectoryQpConfig config;
    config.safetyCorridorEnabled=true;config.checkReference=false;config.verifyOutput=false;
    auto floor=std::make_shared<Floor>();
    SwingTrajectoryQpOptimizer optimizer(config,floor);
    const double start=2.,end=2.4;
    auto reference=createSwingHeightBSpline(start,end,0.,0.,.085,0.,0.);
    const auto controls=reference.getControlPoints();
    const Eigen::VectorXd progress=(Eigen::VectorXd(7)<<0,0,0,.5,1,1,1).finished();
    reference.setControlPoints(.24*progress,Eigen::VectorXd::Zero(7),controls.col(2));
    for (bool invalidStart:{false,true}) {
        int interiorQueries=0;
        const auto clearance=[&](double time,const Eigen::Vector3d&) -> LegClearanceResult {
            if (std::abs(time-(invalidStart ? start:end))<1e-10)
                return -std::numeric_limits<double>::infinity();
            if (time>start+1e-10 && time<end-1e-10) ++interiorQueries;
            return std::numeric_limits<double>::infinity();
        };
        const auto result=optimizer.optimizeSwingTrajectory(reference,start,end,{0,0,0},{.24,0,0},{},{},clearance);
        require(!result.valid() && !result.footFeasibleFallback,
            "Unreachable contact acquired an executable whole-leg continuation.");
        require(interiorQueries==0,"Unreachable prescribed contact still ran interior IK/QP refinement.");
        require(result.startTime==start && result.endTime==end,"Boundary rejection lost the fixed swing window.");
    }
}

int main(int argc, char** argv) {
    try {
        if (argc == 2 && std::string(argv[1]) == "--progress-only") {
            checkCloseObstacleProgress();
            std::cout << "Close obstacle progress checks passed.\n";
            return 0;
        }
        if (argc == 2 && std::string(argv[1]) == "--nominal-only") {
            checkTerrainCommitOrder();
            checkDerivatives();
            checkPlannerSwitch();
            checkNominalExecutingSwing();
            checkMovingTerrainFilter();
            std::cout << "Nominal swing and terrain commit checks passed.\n";
            return 0;
        }
        if (argc == 2 && std::string(argv[1]) == "--continuity-only") {
            checkNominalExecutingSwing();checkMovingTerrainFilter();checkExecutingSwing();checkRejectedContactRecovery();
            std::cout << "Swing continuity checks passed.\n";
            return 0;
        }
        checkDegenerateClearanceSample();
        checkRejectedContactRecovery();
        checkUnreachablePrescribedContact();
        checkWorkspaceSeed();checkTerrainCommitOrder();checkDerivatives();checkPlannerSwitch();checkExecutingSwing();checkObservedNominalHeight();
        checkTerrainFallback();
        checkWorkspaceBoundaryQpFeasibility();
        checkUnreachableNominalPeak();
        checkCloseObstacleProgress();
        std::cout << "Swing integration checks passed.\n";
    } catch(const std::exception& e) { std::cerr<<e.what()<<'\n';return 1; }
}
