#include "ocs2_quadruped_controller/estimator/STAObserver.h"
#include "ocs2_quadruped_controller/estimator/NonlinearFilterBase.h"
#include <algorithm>
#include <cmath>

namespace ocs2::legged_robot
{
    double STAObserver::computeK1FromBandwidth(const double bandwidth)
    {
        return 1.1 * std::max(bandwidth, 0.0);
    }

    double STAObserver::computeK2FromBandwidth(const double bandwidth)
    {
        return 1.5 * std::sqrt(std::max(bandwidth, 0.0));
    }

    Eigen::Quaterniond STAObserver::normalizeQuaternion(const Eigen::Quaterniond &q)
    {
        Eigen::Quaterniond q_out = q;
        if (!q_out.coeffs().allFinite() || q_out.norm() < 1e-12)
        {
            return Eigen::Quaterniond::Identity();
        }
        q_out.normalize();
        return q_out;
    }

    Eigen::Vector3d STAObserver::rotationError(const Eigen::Quaterniond &q_meas,
                                               const Eigen::Quaterniond &q_pred)
    {
        // 右不变误差：与后续 z_q * Exp(delta) 的右乘注入保持一致。
        const Eigen::Quaterniond q_err = normalizeQuaternion(q_pred.inverse() * q_meas);
        return Sophus::SO3d(q_err).log();
    }

    void STAObserver::syncVectorFromNominalState()
    {
        z_.segment<3>(STAState::ROT_IDX) = Sophus::SO3d(z_q_).log();
        z_prev_.segment<3>(STAState::ROT_IDX) = Sophus::SO3d(z_q_prev_).log();
        z_pred_.segment<3>(STAState::ROT_IDX) = Sophus::SO3d(z_q_pred_).log();
    }

    void STAObserver::init(const double k1, const double k2)
    {
        (void)k1;
        (void)k2;
        z_ = STAStateVec::Zero();
        z1_ = STADisturbanceVec::Zero();
        z1_smoothed_ = STADisturbanceVec::Zero();
        z1_filtered_ = STADisturbanceVec::Zero();

        z_q_.setIdentity();
        z_q_prev_.setIdentity();
        z_q_pred_.setIdentity();

        disturbance_history_.reserve(max_history_size_);
        disturbance_history_.clear();
        disturbance_history_.push_back(z1_filtered_);
        z_prev_ = z_;
        z1_prev_ = z1_;
        initialized_ = false;
    }

    void STAObserver::setChannelParameters(const STAChannelParams &pos, const STAChannelParams &vel,
                                           const STAChannelParams &rot, const int covariance_window,
                                           const double epsilon, const double covariance_regularization,
                                           const double max_covariance, const double disturbance_lpf,
                                           const double gated_decay)
    {
        channel_pos_ = pos;
        channel_vel_ = vel;
        channel_rot_ = rot;

        covariance_window_ = std::max(2, covariance_window);
        max_history_size_ = static_cast<std::size_t>(covariance_window_);
        epsilon_ = std::max(epsilon, 1e-12);
        covariance_regularization_ = std::max(covariance_regularization, 0.0);
        max_covariance_ = std::max(max_covariance, covariance_regularization_);
        disturbance_lpf_ = std::clamp(disturbance_lpf, 0.0, 0.99);
        gated_decay_ = std::clamp(gated_decay, 0.0, 1.0);

        if (disturbance_history_.size() > max_history_size_)
        {
            const auto overflow = disturbance_history_.size() - max_history_size_;
            disturbance_history_.erase(disturbance_history_.begin(),
                                     disturbance_history_.begin() + static_cast<long>(overflow));
        }
    }

    void STAObserver::predictNominalState(const double dt, const STADynamicsInput &dynamics)
    {
        const Eigen::Vector3d p_prev = z_prev_.segment<3>(STAState::POS_IDX);
        const Eigen::Vector3d v_prev = z_prev_.segment<3>(STAState::VEL_IDX);

        if (dynamics.valid)
        {
            // dynamics 已由 OCS2 质心动力学给出 base 加速度和机体系姿态增量。
            z_pred_.segment<3>(STAState::POS_IDX) =
                p_prev + v_prev * dt + 0.5 * dynamics.accel_world * dt * dt;
            z_pred_.segment<3>(STAState::VEL_IDX) = v_prev + dynamics.accel_world * dt;
            z_q_pred_ = normalizeQuaternion(
                z_q_prev_ * Sophus::SO3d::exp(dynamics.delta_theta_body).unit_quaternion());
        }
        else
        {
            z_pred_.segment<3>(STAState::POS_IDX) = p_prev + v_prev * dt;
            z_pred_.segment<3>(STAState::VEL_IDX) = v_prev;
            z_q_pred_ = normalizeQuaternion(
                z_q_prev_ * Sophus::SO3d::exp(dynamics.omega_body_fallback * dt).unit_quaternion());
        }
    }

    void STAObserver::reset(const ESKFNominalState &state)
    {
        z_.segment<3>(STAState::POS_IDX) = state.p;
        z_.segment<3>(STAState::VEL_IDX) = state.v;
        z_q_ = normalizeQuaternion(state.q);

        z_prev_ = z_;
        z_q_prev_ = z_q_;
        z_q_pred_ = z_q_;
        syncVectorFromNominalState();

        z1_.setZero();
        z1_prev_.setZero();
        z1_smoothed_.setZero();
        z1_filtered_.setZero();
        disturbance_history_.clear();
        disturbance_history_.push_back(z1_filtered_);
        initialized_ = true;
    }

    void STAObserver::updateStaLinearChannel(const int state_idx, const int dist_idx,
                                               const Eigen::Vector3d &z_pred_block,
                                               const Eigen::Vector3d &e_block,
                                               const STAChannelParams &params, const double dt,
                                               const STAGatingInput &gating)
    {
        Eigen::Vector3d z_block = z_.segment<3>(state_idx);
        Eigen::Vector3d z1_block = z1_.segment<3>(dist_idx);
        const Eigen::Vector3d z1_prev_block = z1_prev_.segment<3>(dist_idx);
        const Eigen::Vector3d z1_applied_prev = z1_filtered_.segment<3>(dist_idx);

        const double scale = std::max(params.error_scale, 1e-6);
        const double innov_norm = (e_block / scale).norm();

        const bool gate_open = gating.allow_update && gating.dynamics_valid && params.enable_learning &&
                               innov_norm <= params.innovation_gate;
        const double trust = std::clamp(gating.contact_trust, 0.0, 1.0);

        if (!gate_open)
        {
            // 同步到有限后验，防止预测漂出门限后永久拒绝更新。
            z_block = z_pred_block + z1_applied_prev * dt + e_block;
            z1_block = gated_decay_ * z1_prev_block;
        }
        else
        {
            const double norm = std::max(innov_norm, epsilon_);
            const double sqrt_norm = std::sqrt(norm);
            const double k1 = computeK1FromBandwidth(params.bandwidth);
            const double k2 = computeK2FromBandwidth(params.bandwidth);

            // Super-Twisting 式 (21)
            z_block = z_pred_block + k1 * (e_block / sqrt_norm) * dt * trust + z1_applied_prev * dt;
            z1_block = z1_prev_block + k2 * (e_block / norm) * dt * trust;
        }

        const double block_norm = z1_block.norm();
        if (block_norm > params.max_disturbance)
        {
            z1_block *= params.max_disturbance / block_norm;
        }
        z_.segment<3>(state_idx) = z_block;
        z1_.segment<3>(dist_idx) = z1_block;
    }

    void STAObserver::updateStaRotationChannel(const Eigen::Vector3d &e_rot,
                                                   const STAChannelParams &params, const double dt,
                                                   const STAGatingInput &gating)
    {
        Eigen::Vector3d z1_rot = z1_.segment<3>(STADisturbance::ROT_IDX);
        const Eigen::Vector3d z1_prev_rot = z1_prev_.segment<3>(STADisturbance::ROT_IDX);

        const double scale = std::max(params.error_scale, 1e-6);
        const double innov_norm = (e_rot / scale).norm();

        const bool gate_open = gating.allow_update && gating.dynamics_valid && params.enable_learning &&
                               innov_norm <= params.innovation_gate;
        const double trust = std::clamp(gating.contact_trust, 0.0, 1.0);
        const Eigen::Vector3d z1_applied_prev =
            z1_filtered_.segment<3>(STADisturbance::ROT_IDX);
        const Eigen::Quaterniond z_q_ff = normalizeQuaternion(
            z_q_pred_ * Sophus::SO3d::exp(z1_applied_prev * dt).unit_quaternion());

        if (!gate_open)
        {
            z_q_ = normalizeQuaternion(z_q_ff * Sophus::SO3d::exp(e_rot).unit_quaternion());
            z1_rot = gated_decay_ * z1_prev_rot;
        }
        else
        {
            const double norm = std::max(innov_norm, epsilon_);
            const double sqrt_norm = std::sqrt(norm);
            const double k1 = computeK1FromBandwidth(params.bandwidth);
            const double k2 = computeK2FromBandwidth(params.bandwidth);

            const Eigen::Vector3d twist = k1 * (e_rot / sqrt_norm) * dt * trust;
            z_q_ = normalizeQuaternion(z_q_ff * Sophus::SO3d::exp(twist).unit_quaternion());
            z1_rot = z1_prev_rot + k2 * (e_rot / norm) * dt * trust;
        }

        const double block_norm = z1_rot.norm();
        if (block_norm > params.max_disturbance)
        {
            z1_rot *= params.max_disturbance / block_norm;
        }
        z1_.segment<3>(STADisturbance::ROT_IDX) = z1_rot;
        z_.segment<3>(STAState::ROT_IDX) = Sophus::SO3d(z_q_).log();
    }

    void STAObserver::update(const double dt, const ESKFNominalState &state,
                             const STADynamicsInput &dynamics, const STAGatingInput &gating)
    {
        if (dt <= 0.0 || !std::isfinite(dt))
        {
            return;
        }
        if (!initialized_)
        {
            reset(state);
            return;
        }

        // 测量：ESKF 后验；预测：由上一时刻后验经 MPC 动力学传播得到的名义轨迹
        const Eigen::Vector3d p_meas = state.p;
        const Eigen::Vector3d v_meas = state.v;
        const Eigen::Quaterniond q_meas = normalizeQuaternion(state.q);

        if (!dynamics.valid || !dynamics.accel_world.allFinite() ||
            !dynamics.delta_theta_body.allFinite())
        {
            reset(state);
            return;
        }
        predictNominalState(dt, dynamics);

        // 残差对齐到“动力学预测 + 上一时刻扰动前馈”后的 observer 预测状态，
        // 避免已由 z1_prev 解释的扰动在下一步被重复学习。
        const Eigen::Vector3d z_pos_ff =
            z_pred_.segment<3>(STAState::POS_IDX) + z1_filtered_.segment<3>(STADisturbance::POS_IDX) * dt;
        const Eigen::Vector3d z_vel_ff =
            z_pred_.segment<3>(STAState::VEL_IDX) + z1_filtered_.segment<3>(STADisturbance::VEL_IDX) * dt;
        const Eigen::Quaterniond z_q_ff = normalizeQuaternion(
            z_q_pred_ *
            Sophus::SO3d::exp(z1_filtered_.segment<3>(STADisturbance::ROT_IDX) * dt).unit_quaternion());

        const Eigen::Vector3d e_pos = p_meas - z_pos_ff;
        const Eigen::Vector3d e_vel = v_meas - z_vel_ff;
        const Eigen::Vector3d e_rot = rotationError(q_meas, z_q_ff);

        // 式 (21) 双层 Super-Twisting：z 由 K1 项 + z1 前馈更新，z1 由 K2 积分

        updateStaLinearChannel(STAState::POS_IDX, STADisturbance::POS_IDX,
                               z_pred_.segment<3>(STAState::POS_IDX), e_pos, channel_pos_, dt, gating);
        updateStaLinearChannel(STAState::VEL_IDX, STADisturbance::VEL_IDX,
                               z_pred_.segment<3>(STAState::VEL_IDX), e_vel, channel_vel_, dt, gating);
        updateStaRotationChannel(e_rot, channel_rot_, dt, gating);

        filterDisturbanceOutput();

        z_prev_ = z_;
        z_q_prev_ = z_q_;
        syncVectorFromNominalState();
        z1_prev_ = z1_;

        disturbance_history_.push_back(z1_filtered_);
        if (disturbance_history_.size() > max_history_size_)
        {
            disturbance_history_.erase(disturbance_history_.begin());
        }
    }

    void STAObserver::filterDisturbanceOutput()
    {
        const double alpha = std::clamp(disturbance_lpf_, 0.0, 0.99);
        const auto blend = [&](const int idx, const double gain)
        {
            z1_smoothed_.segment<3>(idx) =
                alpha * z1_smoothed_.segment<3>(idx) + (1.0 - alpha) * z1_.segment<3>(idx);
            z1_filtered_.segment<3>(idx) = z1_smoothed_.segment<3>(idx) * gain;
        };

        blend(STADisturbance::POS_IDX, channel_pos_.output_gain);
        blend(STADisturbance::VEL_IDX, channel_vel_.output_gain);
        blend(STADisturbance::ROT_IDX, channel_rot_.output_gain);
    }

    STADisturbanceCov STAObserver::getDisturbanceCovariance() const
    {
        return computeDisturbanceCovariance(covariance_window_);
    }

    STADisturbanceCov STAObserver::computeDisturbanceCovariance(const int window_size) const
    {
        if (disturbance_history_.size() < 2)
        {
            return STADisturbanceCov::Identity() * covariance_regularization_;
        }

        const int n = std::max(2, std::min(static_cast<int>(disturbance_history_.size()), window_size));
        const int start_idx = static_cast<int>(disturbance_history_.size()) - n;

        STADisturbanceVec mean = STADisturbanceVec::Zero();
        for (int i = start_idx; i < static_cast<int>(disturbance_history_.size()); ++i)
        {
            mean += disturbance_history_[i];
        }
        mean /= static_cast<double>(n);

        STADisturbanceCov Q_d = STADisturbanceCov::Zero();
        for (int i = start_idx; i < static_cast<int>(disturbance_history_.size()); ++i)
        {
            const STADisturbanceVec err = disturbance_history_[i] - mean;
            Q_d += err * err.transpose();
        }
        Q_d /= static_cast<double>(n);

        // 对行列成对缩放，保留相关性和半正定性，再补正则项。
        const double limit = max_covariance_ - covariance_regularization_;
        for (int i = 0; i < STADisturbance::DISTURBANCE_DIM; ++i)
        {
            if (Q_d(i, i) > limit)
            {
                const double scale = std::sqrt(limit / Q_d(i, i));
                Q_d.row(i) *= scale;
                Q_d.col(i) *= scale;
            }
        }
        Q_d.diagonal().array() += covariance_regularization_;
        return 0.5 * (Q_d + Q_d.transpose());
    }

} // namespace ocs2::legged_robot

#include "ocs2_quadruped_controller/estimator/KinematicSTA.h"
#include <Eigen/Cholesky>

namespace ocs2::legged_robot
{
namespace
{
// Continuous boundary layer around zero. Both terms use the same axis residual.
void twistAxis(double& z, double& d, double measured, double nominalRate,
               double dt, double L, double boundary, double limit)
{
    const double prior = z + (nominalRate + d) * dt;
    const double e = measured - prior;
    const double norm = std::hypot(e, boundary);
    z = prior + std::min(1., dt * 1.5 * std::sqrt(L / norm)) * e;
    d = std::clamp(d + dt * 1.1 * L * e / norm, -limit, limit);
}
}

void KinematicSTA::updateMomentum(double dt, const Six& measured, const Six& rate, double mass)
{
    if (!momentumReady || !measured.allFinite() || !rate.allFinite())
    {
        momentumReady = measured.allFinite() && rate.allFinite();
        if (momentumReady) momentum = measured;
        wrench.setZero();
        consistency = 1.;
        return;
    }
    // Normalize by mass and a 0.25 m characteristic length for angular momentum.
    double squared = 0.;
    for (int i=0; i<6; ++i)
    {
        const double scale = mass * (i<3 ? 1. : .25);
        twistAxis(momentum[i], wrench[i], measured[i], rate[i], dt,
                  12.*scale, .025*scale, 3.*scale);
        squared += std::pow(wrench[i]/scale, 2);
    }
    // External wrench is already sensed by the IMU. Only reduce confidence.
    consistency = std::clamp(1. / (1. + squared), .15, 1.);
}

void KinematicSTA::update(double dt, char variant, const Vec& predicted, const Vec& imuAcceleration,
                          const Eigen::Matrix3d& velocityCov, const Feet& contactVelocity,
                          const Eigen::Vector4d& weights, const Eigen::Vector4d& frictionUsage,
                          double sigma, double bandwidth, double limit, double gain, double lpf)
{
    learning = false;
    if (!(dt>0. && dt<.05) || !predicted.allFinite() || !imuAcceleration.allFinite()
        || !contactVelocity.allFinite() || !weights.allFinite())
    {
        *this = KinematicSTA{};
        return;
    }
    const double decay = std::exp(-dt/.045);
    if ((weights.array()>0.).count()<2)
    {
        velocity = predicted;
        integral *= decay;
        output *= decay;
        slip.setZero();
        slipRate.setZero();
        ready = false;
        return;
    }
    const Eigen::Vector4d w = weights/weights.sum();
    const Vec raw = contactVelocity*w;
    if (variant >= 'F')
    {
        // Only relative tangential slip is observable. Require a persistent
        // difference to the other support feet. No correction for common motion.
        for (int i=0; i<4; ++i)
        {
            const Vec diff = raw - contactVelocity.col(i);
            if (w[i]<=0. || diff.head<2>().norm() < .025)
            {
                slip.col(i) *= decay;
                slipRate.col(i) *= decay;
                continue;
            }
            const double confidence = std::clamp(frictionUsage[i], .15, 1.);
            for (int j=0; j<2; ++j)
            {
                twistAxis(slip(j,i), slipRate(j,i), confidence*diff[j], 0., dt, 4., .01, .5);
                slip(j,i) = std::clamp(slip(j,i), -.1, .1);
            }
        }
    }
    const Vec measured = raw + slip*w;
    const Vec residual = measured - predicted;
    Eigen::Matrix3d S = velocityCov;
    S.diagonal().array() += sigma*sigma*w.squaredNorm() + 1e-8;
    const Eigen::LDLT<Eigen::Matrix3d> ldlt(S);
    if (ldlt.info()!=Eigen::Success || !ldlt.isPositive())
    {
        *this = KinematicSTA{};
        return;
    }
    const double sample = residual.dot(ldlt.solve(residual));
    nis += (1.-std::exp(-dt/.08))*(std::min(sample, 16.) - nis);
    if (variant >= 'E')
    {
        // Hysteresis with slow gain increase. Isolated contact shocks cannot drive adaptation.
        const double slope = nis>5. ? 2. : (nis<2. ? -1. : 0.);
        multiplier = std::clamp(multiplier + dt*slope, .25, 3.);
    }
    if (!ready || sample>16. || !std::isfinite(sample))
    {
        velocity = predicted;
        integral *= decay;
        output *= decay;
        ready = true;
        return;
    }
    learning = true;
    const double L = std::max(1e-4, bandwidth*bandwidth*sigma*multiplier);
    for (int j=0; j<3; ++j)
        twistAxis(velocity[j], integral[j], measured[j], imuAcceleration[j], dt, L, .01, limit);
    output = lpf*output + (1.-lpf)*gain*consistency*integral;
    const Vec delta = output-mean;
    const double beta = 1.-std::exp(-dt/.1);
    mean += beta*delta;
    variance = (1.-beta)*(variance + beta*delta.cwiseProduct(delta));
}
}
