#pragma once

#include <ocs2_core/Types.h>

#include <array>
#include <functional>
#include <limits>

#include "ocs2_quadruped_controller/interface/constraint/SwingCollisionCertifier.h"
#include "ocs2_quadruped_controller/interface/constraint/TerrainSafetyCorridor.h"

namespace ocs2::legged_robot {
// 几何约束模式：离散采样、Bezier 凸包、MINVO 凸包；后两者用于覆盖整段轨迹。
enum class SwingGeometryMode { Discrete = 0, Bezier = 1, Minvo = 2 };

// 完整摆动轨迹 QP 参数。单位以 m、s 为基准；以下默认值可被 task.info 中的加载配置覆盖。
// 约束分为：地形/走廊几何、端点边界、导数上限、IK/小腿检查，代价权重与这些硬约束分开设置。
struct SwingTrajectoryQpConfig {
    // 五次样条两端各固定三个控制点，实际高度优化变量数为 numControlPoints-6。
    int numControlPoints = 15;
    int numCurveSamples = 60;  // 拟合与离散约束采样数；连续凸包细分数由 subdivisionsPerSpan 控制。
    int splineOrder = 5;  // 样条次数，当前实现要求五次；不是控制点个数。
    double controlPointTrackingWeight = 0.8;  // 控制点修正代价的权重。
    double positionTrackingWeight = 0.8;  // 位置偏离参考的积分型代价权重。
    double velocityTrackingWeight = 0.35;  // 速度偏离参考的积分型代价权重。
    double accelerationTrackingWeight = 0.2;  // 加速度偏离参考的积分型代价权重。
    double jerkSmoothnessWeight = 0.08;  // 总轨迹 jerk 平滑权重，而非仅修正量 jerk。
    double groundClearance = 0.03;  // 地形净空裕量，接触附近按 C2 包络衰减。
    double landingPositionWindow = 0.025;  // 落足 Z 相对目标的允许窗口 [m]。
    double landingMaxDownSpeed = 0.30;  // 允许向下的落足垂直速度幅值 [m/s]。
    double landingMaxUpSpeed = 0.10;  // 允许向上的落足垂直速度 [m/s]。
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
    // maxCorrection 限制自由 Z 控制点相对参考的位移；下面三个界限针对总轨迹的逐轴物理导数。
    double maxCorrection = 0.10;
    double maxVelocity = 2.0;  // 逐轴速度绝对值上限 [m/s]。
    double maxAcceleration = 80.0;  // 逐轴加速度绝对值上限 [m/s^2]。
    double maxJerk = 12000.0;  // 逐轴 jerk 绝对值上限 [m/s^3]。
    double hessianRegularization = 1e-8;
    int qpMaxWorkingSetRecalculations = 200;  // 约束生成各轮共享的工作集重算预算。
    std::string elevationLayer = "elevation";
    bool verbose = false;
    SwingGeometryMode geometryMode = SwingGeometryMode::Minvo;
    int subdivisionsPerSpan = 4;  // 每个非零节点段的目标细分数，实际按二分增长。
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
    // 返回结构同时保留求解结果与证书诊断；valid() 只判断 solved+曲线存在，并不代替 corridorCertified。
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
    // HeightBounds(t,p) 返回固定 XY 下的可达 Z 区间；CollisionClearance(t,p) 返回整腿净空和地形是否已观测。
    using HeightBounds = std::function<Eigen::Vector2d(double, const Eigen::Vector3d&)>;
    using CollisionClearance = std::function<LegClearanceResult(double, const Eigen::Vector3d&)>;
    SwingTrajectoryQpOptimizer(SwingTrajectoryQpConfig config, std::shared_ptr<TerrainInterface> terrain);
    // 主入口：输入物理时间参考与起落足位置，输出相同时间窗的 XYZ 样条；XY 沿用拟合参考，只修正 Z。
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
