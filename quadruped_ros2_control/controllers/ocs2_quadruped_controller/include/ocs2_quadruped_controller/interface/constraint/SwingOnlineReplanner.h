#pragma once

#include <Eigen/Core>

#include <string>
#include <functional>

#include "ocs2_quadruped_controller/interface/constraint/BSpline.h"
#include "ocs2_quadruped_controller/interface/constraint/TerrainSafetyCorridor.h"

namespace ocs2::legged_robot {

// 在线更新保持原落足时刻，先用 Hermite 匹配激活状态，再对剩余高度轨迹作约束 QP 修正。
// 准入需要通过几何、导数、终端等检查；规划成功后仍需实际激活复核。
struct SwingReplanConfig {
    // Off by default: enabling it changes the executing reference during a swing.
    bool enabled = false;
    // Correction window delta of eq. (36). The candidate rejoins the old
    // reference with C2 continuity after this many seconds.
    // delta 是状态差归零的修正窗时长，不是整个剩余摆动时间；实际取 min(delta,end-activation)。
    double correctionDuration = 0.08;
    // Predicted latency between the update request and the actual activation.
    // activationDelay 用于规划时预测；maxActivationDelay 则限制执行层可接受的候选年龄。
    double activationDelay = 0.0;
    double maxActivationDelay = 0.10; // actual reference age accepted at MRT [s]
    // State deviations that are rejected before building anything.
    double maxPositionDeviation = 0.06;  // 激活测量位置与旧参考的范数偏差门槛 [m]。
    double maxVelocityDeviation = 0.40;  // 激活测量速度与旧参考的范数偏差门槛 [m/s]。
    // Z control correction in the remaining-trajectory QP. This is distinct
    // from the measured-state gate above; the loader shares the terrain QP's
    // existing correction budget instead of relaxing state admission.
    double maxTrajectoryCorrection = 0.06;  // 剩余 QP 的自由 Z 控制点修正预算 [m]，与测量偏差门槛分开。
    // Eq. (39) consumes the margin available over the correction window. The
    // fraction reserves part of it for the executor.
    double maxMarginFraction = 0.5;  // 修正最多使用的可用几何裕量比例，其余预留给执行。
    // 剩余时间过短直接拒绝；updateInterval 限制连续规划尝试频率，避免每周期反复求解。
    double minRemainingTime = 0.10;
    double updateInterval = 0.06;  // 同一条腿连续尝试重规划的最小时间间隔 [s]。
    // Physical derivative bounds on the complete candidate, per axis.
    double nominalTrackingWeight = 0.15;  // 对状态匹配后候选的控制点修正代价权重。
    double previousTrackingWeight = 1.0;  // 对原执行曲线的控制点和归一化导数偏差权重。
    double landingPositionWindow = 0.025;
    double landingMaxDownSpeed = 0.30;
    double landingMaxUpSpeed = 0.10;
    double maxVelocity = 3.0;
    double maxAcceleration = 80.0;
    double maxJerk = 12000.0;
    // Eq. (34), isotropic state-estimation/model budgets.
    double positionUncertainty = 0.001;  // 逐轴位置误差盒半径 [m]。
    double velocityUncertainty = 0.01;  // 逐轴速度误差盒半径 [m/s]。
    double disturbanceBound = 0.5;  // 逐轴加速度误差预算 [m/s^2]，也用于延迟传播。
};

// 结果枚举用于区分失败阶段；Admitted 是轨迹更新准入，不代表整机已经成功跨障。
enum class SwingReplanOutcome {
    Disabled,
    Admitted,
    NoExecutingReference,
    RejectedDeviation,
    RejectedMargin,
    RejectedCandidate,
    RejectedCorridor,
    RejectedTerminal,
    RejectedActivation,
    RejectedControl,
};

// Counters for the admission-rate statistics of section 5.3. One attempt is one
// update of an executing swing, not one MPC cycle of a future swing.
struct SwingReplanStats {
    int attempts = 0;
    int admitted = 0;
    int noReference = 0;
    int rejectedDeviation = 0;
    int rejectedMargin = 0;
    int rejectedCandidate = 0;
    int rejectedCorridor = 0;
    int rejectedTerminal = 0;
    int rejectedActivation = 0;
    int rejectedControl = 0;
    std::string json() const;
};

// 保存候选和失败原因；拒绝时 candidate 也可能已构造，调用方必须检查 admitted() 再使用。
struct SwingReplanDecision {
    SwingReplanOutcome outcome = SwingReplanOutcome::Disabled;
    BSpline candidate;  // 若已构造则定义于 [activation,end]；是否可用以 admitted() 为准。
    double activation = 0.0;
    double end = 0.0;
    double correctionBound = 0.0;  // worst max_j a^T D_j over the corridor planes
    double availableMargin = 0.0;  // worst eq. (11) margin over the same planes
    std::string reason;
    bool admitted() const { return outcome == SwingReplanOutcome::Admitted; }
};

class SwingOnlineReplanner {
   public:
    explicit SwingOnlineReplanner(SwingReplanConfig config = {});

    // Select obstacle faces around the state-matched XY curve, since the
    // subsequent QP can change only Z. Returned cell phases and hull mappings
    // still refer to the executing reference and original swing clock.
    TerrainSafetyCorridor buildStateMatchedCorridor(const TerrainInterface& terrain,
        const BSpline& oldReference, const CorridorConfig& geometry, int subdivisions,
        TerrainMapTiming map, double swingStart, double activation, double end,
        const Eigen::Vector3d& position, const Eigen::Vector3d& velocity,
        const Eigen::Vector3d& acceleration) const;

    // 接口约定：position 是接触参考坐标（球心减 r*ez），与 BSpline 一致；速度/加速度与其同点。
    // swingStart/end 是原整段摆动时钟，activation 是当前候选开始执行的物理时刻。
    // oldReference must cover [activation, end] and is the reference currently
    // being executed. swingStart is that reference's lift-off time: the corridor's
    // cell phases are normalized to [swingStart, end], not to the activation
    // instant. position/velocity/acceleration use the measured contact-reference
    // state at activation (sphere centre minus footRadius*ez). corridor is the executing swing's corridor, so its
    // hull mappings match oldReference's control points.
    SwingReplanDecision admit(const BSpline& oldReference, const TerrainSafetyCorridor& corridor,
                              double swingStart, double activation, double end,
                              const Eigen::Vector3d& position, const Eigen::Vector3d& velocity,
                              const Eigen::Vector3d& acceleration);
    SwingReplanDecision admit(const BSpline& oldReference, const TerrainSafetyCorridor& corridor,
                              double swingStart, double activation, double end,
                              const Eigen::Vector3d& position, const Eigen::Vector3d& velocity,
                              const Eigen::Vector3d& acceleration,
                              const std::function<Eigen::Vector2d(double,const Eigen::Vector3d&)>& workspace);

    // 两阶段入口：admit 可求剩余轨迹 QP；instantiate 不求 QP，只在最新边界上重实例化并认证。
    // Actual control-boundary instantiation, with no QP in the control loop.
    // Certifies the affine Hermite family for a componentwise p/v/a uncertainty
    // box using exact support functions on position and derivative controls.
    SwingReplanDecision instantiate(const BSpline& planned, const TerrainSafetyCorridor& corridor,
        double swingStart, double activation, double end, const Eigen::Vector3d& position,
        const Eigen::Vector3d& velocity, const Eigen::Vector3d& acceleration) const;

    // Rebuild mappings in the candidate's own knot space, using exact segment
    // restriction at every corridor boundary. No sampling enters the certificate.
    static TerrainSafetyCorridor remapCorridor(const BSpline& reference,
                                               const TerrainSafetyCorridor& corridor,
                                               double swingStart, double swingEnd);
    bool validate(const BSpline& candidate, const TerrainSafetyCorridor& corridor,
                  double swingStart, double swingEnd) const;
    void reject(SwingReplanOutcome outcome);
    void recordRejection(SwingReplanOutcome outcome) { ++stats_.attempts; reject(outcome); }
    void revokeAdmission(SwingReplanOutcome outcome) { --stats_.admitted; reject(outcome); }

    const SwingReplanConfig& config() const { return config_; }
    void setEnabled(bool enabled) { config_.enabled = enabled; }
    const SwingReplanStats& stats() const { return stats_; }

   private:
    bool validate(const BSpline& candidate, const TerrainSafetyCorridor& corridor,
                  double swingStart, double swingEnd, std::string* failure) const;
    // Bernstein control points D_0..D_5 of eq. (38), in metres.
    static void correctionControlPoints(double delta, const Eigen::Vector3d& dPosition,
                                        const Eigen::Vector3d& dVelocity, const Eigen::Vector3d& dAcceleration,
                                        std::vector<Eigen::Vector3d>& controls);

    SwingReplanConfig config_;
    SwingReplanStats stats_;
};
}  // namespace ocs2::legged_robot
