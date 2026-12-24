#pragma once

#include <ocs2_quadruped_controller/interface/constraint/SwingTrajectoryPlanner.h>
#include <algorithm>
#include <stdexcept>

namespace minvo_test {
using namespace ocs2::legged_robot;

// Test adapter around the actual controller planning entry point. No duplicated
// adaptive-height, seed-retry or optimization implementation. The fixture has no
// robot state: workspace/whole-leg callbacks and execution-time replanning are
// intentionally absent, as in a foot-only static terrain experiment.
struct ScenePlan {
    std::shared_ptr<BSpline> bspline;
    TerrainSafetyCorridor corridor;
    CollisionCertificate certificate;
    bool corridorCertified = false;
    double corridorMaxViolation = std::numeric_limits<double>::infinity();
    double referenceDeviation = 0;  // mean squared position deviation, NOT the QP objective
    int constraintRows = 0;
    bool valid() const { return bspline && corridorCertified && certificate.status == CollisionStatus::ProvenSafe; }
};

inline ScenePlan planSwing(SwingTrajectoryPlanner::Config settings, std::shared_ptr<TerrainInterface> terrain,
                          const BSpline& nominal, double duration) {
    if (!settings.useTerrainPlanning || !settings.terrainQpConfig.safetyCorridorEnabled)
        throw std::runtime_error("Paper scenes require controller terrain planning and corridor enabled");
    SwingTrajectoryPlanner planner(settings, 4);
    planner.setTerrainInterface(terrain);
    // The offline height map is observed at t=0 and static throughout the swing.
    planner.setMapTiming({0.0, duration});
    const Eigen::Vector3d start = nominal.getPosition(0), goal = nominal.getPosition(duration);
    ocs2::ModeSchedule schedule;
    schedule.eventTimes = {0, duration};
    schedule.modeSequence = {15, 0, 15};
    feet_array_t<ocs2::scalar_array_t> lift, land, peak;
    lift.fill({start.z(), start.z(), goal.z()});
    land.fill({start.z(), goal.z(), goal.z()});
    peak.fill({start.z(), std::max(start.z(), goal.z()), goal.z()});
    feet_array_t<std::vector<Eigen::Vector3d>> starts, goals;
    starts.fill({start, start, goal});
    goals.fill({start, goal, goal});
    planner.updateTerrain(schedule, lift, land, peak, starts, goals, -0.01, duration);
    const auto swings = planner.executionSwings();
    if (!swings || (*swings)[0].size() != 1) throw std::runtime_error("Controller did not export one swing");
    const auto& swing = (*swings)[0].front();
    ScenePlan result;
    result.bspline = std::make_shared<BSpline>(swing.reference);
    result.corridor = swing.corridor;
    result.certificate = SwingCollisionCertifier(terrain, settings.terrainQpConfig.collisionCheck)
        .check(*result.bspline, settings.footRadius);
    if (result.corridor.valid) {
        const auto rows = corridorControlPointConstraints(result.corridor);
        const auto controls = result.bspline->getControlPoints();
        Eigen::VectorXd q(3 * controls.rows());
        q << controls.col(0), controls.col(1), controls.col(2);
        if (rows.A.cols() == q.size()) {
            result.corridorMaxViolation = (rows.A * q - rows.b).maxCoeff();
            result.corridorCertified = result.corridorMaxViolation <= 1e-9;
            result.constraintRows = rows.A.rows();
        }
    }
    for (int i = 0; i <= 2000; ++i) {
        const double t = duration * i / 2000.;
        result.referenceDeviation += (result.bspline->getPosition(t) - nominal.getPosition(t)).squaredNorm() / 2001.;
    }
    if (!result.valid()) throw std::runtime_error("Controller swing lacks a valid corridor/physical certificate: " +
        result.corridor.failureReason + " residual=" + std::to_string(result.corridorMaxViolation) +
        " collision_status=" + std::to_string(static_cast<int>(result.certificate.status)));
    return result;
}
}  // namespace minvo_test
