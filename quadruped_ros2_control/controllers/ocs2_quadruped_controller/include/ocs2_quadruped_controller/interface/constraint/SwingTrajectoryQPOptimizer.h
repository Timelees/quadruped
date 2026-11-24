#pragma once

#include <ocs2_core/Types.h>

#include <array>
#include <functional>
#include <limits>

#include "ocs2_quadruped_controller/interface/constraint/SwingCollisionCertifier.h"
#include "ocs2_quadruped_controller/interface/constraint/TerrainSafetyCorridor.h"

namespace ocs2::legged_robot {
enum class SwingGeometryMode { Discrete = 0, Bezier = 1, Minvo = 2 };

struct SwingTrajectoryQpConfig {
    int numControlPoints = 15;
    int numCurveSamples = 60;
    int splineOrder = 5;
    double controlPointTrackingWeight = 0.8;
    double positionTrackingWeight = 0.8;
    double velocityTrackingWeight = 0.35;
    double accelerationTrackingWeight = 0.2;
    double jerkSmoothnessWeight = 0.08;
    double groundClearance = 0.03;
    double landingPositionWindow = 0.025;
    double landingMaxDownSpeed = 0.30;
    double landingMaxUpSpeed = 0.10;
    double footRadius = 0.019;
    // Section 3.1 corridor shrink: reference-to-executed tracking error the
    // terrain rows must reserve (b_bar = b - sigma_E). Applied with the same
    // C2 envelope as groundClearance so contacts stay feasible.
    double trackingMargin = 0.02;
    // Body envelope F behind the foot: a trailing calf bound sampled at these
    // horizontal distances, tilted by tan(theta) to follow the shank. Scaled by
    // the same C2 envelope so a touchdown next to a riser stays feasible.
    // Optional legacy direction envelope. Production uses IK-derived calf
    // collision height sections through HeightBounds instead.
    double calfLength = 0.09;
    double calfSlope = 0.6;
    int calfSamples = 3;
    bool enableShinSweepConstraint = true;
    // Cyberdog URDF: 16x16 mm box + 5.5 mm foot-frame axis offset;
    // knee enclosure also includes the offset 16 mm rubber sphere.
    // guardrail: capsule enclosures; configure these for a different robot.
    double shinRadius = 0.0185;
    double kneeRadius = 0.029;
    double shinClearanceMargin = 0.008;
    // Position correction box, and physical per-axis TOTAL trajectory derivatives.
    double maxCorrection = 0.10;
    double maxVelocity = 2.0;
    double maxAcceleration = 80.0;
    double maxJerk = 12000.0;
    double hessianRegularization = 1e-8;
    int qpMaxWorkingSetRecalculations = 200;
    std::string elevationLayer = "elevation";
    bool verbose = false;
    SwingGeometryMode geometryMode = SwingGeometryMode::Minvo;
    int subdivisionsPerSpan = 4;
    bool checkReference = true;
    bool verifyOutput = true;  // disable only for uncertified ablation output
    CollisionCheckConfig collisionCheck;
    // Optional immutable 3D corridor rows, additional to existing terrain/calf
    // rows. Applies to the explicit non-contact interval in corridorConfig.
    bool safetyCorridorEnabled = false;
    CorridorConfig corridorConfig;
};

struct LegClearanceResult {
    double distance;
    bool observed;
    LegClearanceResult(double distance, bool observed = true) : distance(distance), observed(observed) {}
};

class SwingTrajectoryQpOptimizer {
   public:
    struct OptimizedTrajectory {
        std::shared_ptr<BSpline> bspline;
        // Degraded continuation after whole-leg rejection. All original foot-QP
        // rows and derivative bounds hold, but this is NOT a calf certificate.
        std::shared_ptr<BSpline> footFeasibleFallback;
        scalar_t startTime = 0.0, endTime = 0.0;
        bool solved = false;
        double correctionCost = 0.0;
        CollisionCertificate referenceCertificate, certificate;
        int constraintRows = 0, workingSetIterations = 0;
        TerrainSafetyCorridor corridor;
        bool corridorCertified = false;  // all six hull vertices, non-contact interval only
        double corridorMaxViolation = std::numeric_limits<double>::infinity();
        Eigen::Matrix3d derivativeBounds = Eigen::Matrix3d::Constant(std::numeric_limits<double>::quiet_NaN());
        bool valid() const { return solved && static_cast<bool>(bspline); }
    };
    using HeightBounds = std::function<Eigen::Vector2d(double, const Eigen::Vector3d&)>;
    using CollisionClearance = std::function<LegClearanceResult(double, const Eigen::Vector3d&)>;
    SwingTrajectoryQpOptimizer(SwingTrajectoryQpConfig config, std::shared_ptr<TerrainInterface> terrain);
    OptimizedTrajectory optimizeSwingTrajectory(const BSpline& reference, scalar_t start, scalar_t end,
                                                const Eigen::Vector3d& liftOff,
                                                const Eigen::Vector3d& touchDown,
                                                const HeightBounds& workspace = {}, TerrainMapTiming map = {},
                                                const CollisionClearance& legClearance = {}) const;
    const SwingTrajectoryQpConfig& getConfig() const { return config_; }

   private:
    // Surface-reference Z bound (foot centre minus radius). Only a local support
    // residual uses the C2 contact envelope; other occupied terrain stays hard.
    double terrainLowerBound(const Eigen::Vector2d& xy, const Eigen::Vector2d& heading, double envelope,
                             double contactHeight, const Eigen::Vector3d& support,
                             bool& completeCoverage) const;
    bool solveQp(const Eigen::MatrixXd& hessian, const Eigen::VectorXd& gradient,
                 const Eigen::MatrixXd& constraints,
                 const Eigen::VectorXd& lowerBounds, const Eigen::VectorXd& reference,
                 Eigen::VectorXd& solution, int& iterations) const;
    void sampleReferenceTrajectoryToControlPoints(const BSpline& reference, scalar_t start, scalar_t end,
                                                  const Eigen::Vector3d& liftOff,
                                                  const Eigen::Vector3d& touchDown,
                                                  std::vector<Eigen::Vector3d>& points) const;
    std::shared_ptr<TerrainInterface> terrainInterface_;
    SwingTrajectoryQpConfig config_;
    // Immutable normalized bases shared by every swing of this optimizer.
    Eigen::MatrixXd fitBasis_, constraintBasis_;
    std::array<Eigen::MatrixXd, 4> derivativeGram_;
};
}  // namespace ocs2::legged_robot
