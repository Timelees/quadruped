#include "ocs2_quadruped_controller/estimator/CovarianceProduct.h"
#include "ocs2_quadruped_controller/estimator/InvariantEKF.h"

#include <cmath>
#include "ocs2_quadruped_controller/estimator/InvariantMath.h"

namespace ocs2::legged_robot {

using Eigen::Matrix3d;
using Eigen::Vector3d;
using Sophus::SO3d;
using State = ESKFNominalState;
static_assert(State::ROT_IDX == 6 && State::F1_IDX == 9 && State::BA_IDX == 21 && State::BG_IDX == 24 &&
              State::HEIGHT_IDX == 27 && State::OMEGA_IDX == 31);

// Body axes, ordered as propagation error times measurement error transpose.
// Frozen from the previous seed-91 v48 traces.
static Matrix3d phaseCross(bool settled) {
    Matrix3d c;
    if (settled)
        c << -.0002,.0005,.0002, .0001,-.0019,-.0001, .0045,-.0008,.0055;
    else c << -.0629,-.0048,-.006, .0117,-.01,.0021, .0406,.0209,-.0087;
    return c;
}

void InvariantEKF::init() {
    if (momentumEnabled_) {
        RCLCPP_INFO(node_->get_logger(), "InEKF-MO Start dual prediction enabled");
    }
    initEngineering();
    stableTime_ = 0.;
    previousImuValid_ = false;
    feet_world_initialized_ = false;
    xHat_ = ESKFNominalState{};
    dx.setZero();
    P.setIdentity();
    P.diagonal().head<21>().setConstant(1e-2);
    P.diagonal().segment<6>(ESKFNominalState::BA_IDX).setConstant(1e-4);
    P.diagonal().segment<4>(ESKFNominalState::HEIGHT_IDX).setConstant(terrain_.floorSigma * terrain_.floorSigma);
    if (headingMode_ & 1) P(State::BG_IDX+2, State::BG_IDX+2) = 1e-8;
    Q.setIdentity();
    R.setIdentity();
}

vector_t InvariantEKF::update(const rclcpp::Time &time, const rclcpp::Duration &period) {
    const double dt = period.seconds();
    if (!(dt > 0.) || !std::isfinite(dt))
        return rbd_state_;
    if (!feet_world_initialized_)
        init();
    const auto in = readInput(dt);
    if (momentumEnabled_ && !shadow_) computeFootForces(dt);
    const bool ready = momentumEnabled_ && !in.acc.isZero(0.);
    if (!feet_world_initialized_) {
        Matrix3d initial = Matrix3d::Identity() * std::pow(0.03, 2);
        initial(2, 2) = std::pow(0.1, 2);
        const Matrix3d r = xHat_.q.toRotationMatrix();
        P.block<3, 3>(6, 6) = r.transpose() * initial * r;
    }

    const Eigen::Vector3d prior_acceleration = xHat_.q * (in.acc - xHat_.ba) + Eigen::Vector3d(0., 0., -9.81);
    if (feet_world_initialized_)
        predict(dt, in);
    previousImuValid_ = ready;
    if (ready) {
        previousImu_ = quat_;
        previousGyro_ = in.gyro;
    }
    auto previous_contact = contact_flag_;
    if (!feet_world_initialized_)
        previous_contact.fill(false);
    updateKinematics(time, period);
    stableTime_ = contact_flag_ == previous_contact ? stableTime_ + dt : 0.;
    // 初始化机体高度和足端世界坐标
    if (!feet_world_initialized_) {
        double base_height_sum = 0.0;
        int base_height_count = 0;
        for (int i = 0; i < 4; ++i) {
            if (contact_flag_[i]) {
                const scalar_t terrain_height = 0.0;
                base_height_sum += static_cast<double>(terrain_height) + foot_radius_ - foot_pos_[i].z();
                ++base_height_count;
            }
        }
        if (base_height_count == 0) {
            for (int i = 0; i < 4; ++i) {
                const scalar_t terrain_height = 0.0;
                base_height_sum += static_cast<double>(terrain_height) + foot_radius_ - foot_pos_[i].z();
            }
            base_height_count = 4;
        }
        xHat_.p.z() = base_height_sum / static_cast<double>(base_height_count);
        xHat_.v.setZero();

        for (int i = 0; i < 4; ++i) {
            xHat_.f[i] = xHat_.p + foot_pos_[i];
        }
        feet_world_initialized_ = true;
    }

    updateSupport(dt, previous_contact, prior_acceleration);
    const auto heightScale = prepareHeight();
    // The shared FK/terrain clones operate on physical position errors.
    // Re-enter the invariant chart at the updated (possibly rolling) anchors.
    invariant::changeChart(xHat_, P, true);
    contactNoise();
    // FK subtracts the nominal base rate from this cache. Rolling requires
    // the total angular velocity at the linearization point.
    if (momentumEnabled_)
        for (auto& rate : footAngularBody_) rate += xHat_.omega;
    observeFeet();
    gateTouchdown(previous_contact, heightScale);
    // Drop swing, touchdown and inactive height rows before factorization.
    std::vector<int> rows;
    rows.reserve(C.rows());
    for (int i = 0; i < C.rows(); ++i)
        if (!C.row(i).isZero(0.))
            rows.push_back(i);
    if (!rows.empty()) updateFeet(rows, dt);
    if (tiltMode_ > 0 && quat_.squaredNorm() > 1e-12) {
        Eigen::Matrix<double,3,ESKFNominalState::STATE_DIM> H =
            Eigen::Matrix<double,3,ESKFNominalState::STATE_DIM>::Zero();
        const Eigen::Vector3d worldUp = Eigen::Vector3d::UnitZ();
        const Eigen::Vector3d predictedUp = xHat_.q.conjugate() * worldUp;
        const Eigen::Vector3d measuredUp = quat_.normalized().conjugate() * worldUp;
        H.block<3,3>(0,ESKFNominalState::ROT_IDX) =
            xHat_.q.toRotationMatrix().transpose() * Sophus::SO3d::hat(worldUp);
        const double variance = imuTiltObservationVariance();
        if (std::isfinite(variance) && variance > 0. &&
            predictedUp.allFinite() && measuredUp.allFinite()) {
            Eigen::Matrix3d noise = variance * Eigen::Matrix3d::Identity();
            H *= tiltSensitivity(H * P * H.transpose(), variance);
            const Eigen::Matrix3d S = H * P * H.transpose() + noise;
            Eigen::LLT<Eigen::Matrix3d> solver(S);
            if (solver.info() == Eigen::Success) {
                const Eigen::Vector3d innovation = measuredUp - predictedUp;
                const double nis = innovation.dot(solver.solve(innovation));
                if (std::isfinite(nis) && nis <= 25.) {
                    correct(innovation, H, noise);
                    tiltAccepted_ = true;
                }
            }
        }
    }
    invariant::changeChart(xHat_, P, false); // local odometry covariance
    return finishCycle(time, period, in);
}

void InvariantEKF::setCovarianceQ(ProcessNoiseCov &Q, double dt, double accelDensity2) {

    Q.setZero();
    // 过程噪声协方差。配置参数按连续时间白噪声标准差理解，这里离散化为 Qd = Qc * dt。
    // [ n_g(3), n_a(3), n_f1(3), n_f2(3), n_f3(3), n_f4(3), n_ba(3), n_bg(3) ]
    Q.block(0, 0, 3, 3).setIdentity();
    Q.block(0, 0, 3, 3) *= (proc_noise_gyro_ * proc_noise_gyro_ * dt); // 角速度噪声（影响姿态积分）
    Q.block(3, 3, 3, 3).setIdentity();
    Q.block(3, 3, 3, 3) *= (accelDensity2 * dt); // 加速度噪声（影响位置/速度积分）
    Q.block(6, 6, 12, 12).setIdentity();
    Q.block(6, 6, 12, 12) *= (proc_noise_fpos_ * proc_noise_fpos_ * dt); // 足端过程噪声
    for (int i = 0; i < 4; ++i) {
        bool isContact = contact_flag_[i];
        if (terrain_.enabled && isContact && terrain_.age[i] > 4)
            Q(TerrainState::noise + i, TerrainState::noise + i) = terrain_.walk * terrain_.walk * dt;
        Q.block(6 + 3 * i, 6 + 3 * i, 3, 3) =
            (isContact ? 1.0 : high_suspect_number) * Q.block(6 + 3 * i, 6 + 3 * i, 3, 3);
    }
    Q.block(18, 18, 3, 3).setIdentity();
    Q.block(18, 18, 3, 3) *= (proc_noise_ba_ * proc_noise_ba_ * dt); // 偏置加速度噪声
    Q.block(21, 21, 3, 3).setIdentity();
    Q.block(21, 21, 3, 3) *= (proc_noise_bg_ * proc_noise_bg_ * dt); // 偏置陀螺仪噪声
    if (headingMode_ & 1) Q(23,23) = 1e-10 * dt;
}

void InvariantEKF::fuseMomentum(double dt, invariant::AccelerationInput& input) {
    const auto& mo = contact_estimator_->momentumEstimate();
    forceReady_ = mo.valid;
    if (!forceReady_) return;
    const Vector3d model = quat_.conjugate() * mo.baseSpecificWorld;
    const double qi = input.density2;
    const double cross = .25 * qi;
    const invariant::DualNoise noise(qi, .75 * qi, cross);
    // Two predictions have the same prior. Their body-frame difference
    // observes -delta_ba only. Condition once before propagating the
    // decorrelated blend with the updated bias and orientation.
    const Vector3d diff = model - input.body;
    const Vector3d oldBias = xHat_.ba;
    Eigen::Matrix<double, 3, State::STATE_DIM> H = Eigen::Matrix<double, 3, State::STATE_DIM>::Zero();
    H.block<3,3>(0, State::BA_IDX) = -Matrix3d::Identity();
    correct(diff, H, Matrix3d::Identity() * (noise.difference / dt));
    input.body += oldBias - xHat_.ba;
    const double weight = noise.weight;
    input.density2 = noise.fused;
    input.imuWeight = 1. - weight;
    input.body = input.imuWeight * input.body + weight * model;
}

void InvariantEKF::predict(double dt, const ESKFInput &u) {
    invariant::changeChart(xHat_, P, true);
    const Vector3d external = Vector3d(0., 0., -9.81) + u.dist_vel;
    invariant::AccelerationInput input{u.acc - xHat_.ba, proc_noise_acc_ * proc_noise_acc_, 1.};
    forceReady_ = false;
    const bool calibrated = previousImuValid_ && !u.acc.isZero(0.);
    if (calibrated) {
        const Vector3d lever = -imu_to_body_translation_;
        input.body -= ((u.gyro - previousGyro_) / dt).cross(lever)
                      + u.gyro.cross(u.gyro.cross(lever));
        fuseMomentum(dt, input);
    }
    const Matrix3d r = xHat_.q.toRotationMatrix();
    const Vector3d acceleration = r * input.body + external;
    Vector3d yawIncrement = Vector3d::Zero();
    if (calibrated) {
        // Recover the yaw increment of the 1 kHz six-axis integrator.
        const Vector3d up = previousImu_.conjugate() * Vector3d::UnitZ();
        const Vector3d integrated = SO3d(previousImu_.conjugate() * quat_).log();
        const Vector3d sampled = .5 * dt * (previousGyro_ + u.gyro);
        yawIncrement = up * up.dot(integrated - sampled);
    }
    const Vector3d endpoint = u.gyro - xHat_.bg;
    const Vector3d angle = (.5 * dt) * (xHat_.omega + endpoint) + yawIncrement;
    xHat_.p += dt * xHat_.v + .5 * dt * dt * acceleration;
    xHat_.v += dt * acceleration;
    xHat_.q = (xHat_.q * SO3d::exp(angle).unit_quaternion()).normalized();
    xHat_.omega = endpoint;
    invariant::transition(A, xHat_, r, angle, external, dt, input.imuWeight);

    accelerationVariance_ = input.density2 * dt;
    setCovarianceQ(Q, dt, input.density2);
    B.setZero();
    // Same Jacobian as the gyro bias, scaled for integrated white noise.
    B.leftCols<3>() = A.middleCols<3>(State::BG_IDX) / dt;
    B.block<3, 3>(State::BG_IDX, 0).setZero();
    B.block<3, 3>(3, 3) = -r;
    for (int i = 0; i < 4; ++i)
        B.block<3, 3>(9 + 3 * i, 6 + 3 * i) = r;
    B.block<6, 6>(State::BA_IDX, 18).setIdentity();
    B.block<4, 4>(State::HEIGHT_IDX, TerrainState::noise).setIdentity();
    const StateNoiseJacobian weighted = B * Q.diagonal().asDiagonal();
    StateCov process = multiplySparseTranspose(weighted, B);
    // Integrate continuous white accelerometer noise into position and
    // velocity, retaining their within-sample cross covariance.
    const Matrix3d accelCov = r * r.transpose() * input.density2;
    process.block<3,3>(0,0) += accelCov * (dt * dt * dt / 3.0);
    process.block<3,3>(0,3) += accelCov * (dt * dt / 2.0);
    process.block<3,3>(3,0) += accelCov * (dt * dt / 2.0);
    // Unified F31 injects STA in world acceleration only.
    addStaNoise(process, dt);

    P = propagateCovariance(A, P) + process;
    // Express the gyro-propagated covariance in the chart used by FK.
    invariant::changeChart(xHat_, P, false);
    limitBiasVariance();
}

void InvariantEKF::observeFeet() {
    y.setZero();
    C.setZero();
    const auto &x = xHat_;
    MeasJacobian local = MeasJacobian::Zero();
    const Matrix3d r = x.q.toRotationMatrix();
    for (int i = 0; i < 4; ++i) {
        if (!usableContact(i))
            continue;
        const int p = 3 * i, v = 12 + p, h = 24 + i, f = State::F1_IDX + p;
        // R_hat z_i - (f_hat - p_hat). Rotation cancels exactly to first order.
        y.segment<3>(p) = foot_pos_[i] - (x.f[i] - x.p);
        C.block<3, 3>(p, 0) = -Matrix3d::Identity();
        C.block<3, 3>(p, f).setIdentity();

        // Transform the complete local contact Jacobian to the invariant chart.
        // The gyro-driven rate remains a correlated state, not a second sensor.
        y.segment<3>(v) = -(x.v + foot_vel_[i]);
        linearizeVelocityObservation(i, StateVec::Zero(), local);
        C.block<3, 3>(v, 3) = r * local.block<3, 3>(v, 3);
        C.block<3, 3>(v, 6) = r * local.block<3, 3>(v, 6) * r.transpose() - SO3d::hat(x.v);
        C.block<3, 3>(v, 31) = r * local.block<3, 3>(v, 31);
        for (int j : {p, v}) {
            auto block = R.block<3, 3>(j, j);
            block = (r * block * r.transpose()).eval();
        }
        // df = rho_f - [f]x phi, while patch heights remain Euclidean.
        y(h) = (terrain_.enabled ? x.terrain[i] : support_.height[i]) + foot_radius_ - x.f[i].z();
        C(h, f + 2) = 1.;
        if (terrain_.enabled)
            C(h, State::HEIGHT_IDX + i) = -1.;
        C.block<1, 3>(h, 6) = -SO3d::hat(x.f[i]).row(2);
    }
}

void InvariantEKF::updateFeet(const std::vector<int>& rows, double dt) {
    if (!momentumEnabled_) {
        correct(y(rows), C(rows, Eigen::all), R(rows, rows));
        return;
    }
    // N^T couples the common velocity measurement mode to the current
    // acceleration increment. Never reuse it in the bias or tilt updates.
    Eigen::MatrixXd Nt = Eigen::MatrixXd::Zero(rows.size(), 6);
    const bool settled = stableTime_ >= .025;
    const bool correlated = forceReady_;
    if (correlated) {
        int axes = 0;
        for (int k : rows) if (k >= 12 && k < 24) ++axes;
        if (axes) {
            const Matrix3d r = xHat_.q.toRotationMatrix();
            Matrix3d cross = r * phaseCross(settled) * r.transpose();
            cross *= meas_noise_fvel_ * std::sqrt(3. * accelerationVariance_ / axes);
            for (size_t j = 0; j < rows.size(); ++j) {
                const int k = rows[j];
                if (k < 12 || k >= 24) continue;
                Nt.block<1,3>(j, 3) = cross.col(k % 3).transpose();
                Nt.block<1,3>(j, 0) = (.5 * dt) * Nt.block<1,3>(j, 3);
            }
        }
    }
    const Eigen::MatrixXd noise = R(rows, rows);
    const bool project = (headingMode_ & 2);
    for (int pass = 0; pass < 2; ++pass) {
        // Relative rows annihilate common XY shifts, so H(I-n u^T)
        // reduces to clearing the world-yaw column.
        if (project) C.col(8).setZero();
        const Eigen::MatrixXd H = C(rows, Eigen::all);
        Eigen::MatrixXd HP = H * P;
        Eigen::MatrixXd S = HP * H.transpose() + noise;
        if (correlated) {
            const Eigen::MatrixXd cross = H.leftCols(6) * Nt.transpose();
            S += cross + cross.transpose();
            HP.leftCols(6) += Nt;
        }
        const Eigen::LLT<Eigen::MatrixXd> factor(S);
        if (factor.info() != Eigen::Success) return;
        factor.matrixL().solveInPlace(HP);
        const auto& W = HP;
        Eigen::VectorXd white = y(rows);
        factor.matrixL().solveInPlace(white);
        Eigen::MatrixXd gain = W.transpose();
        if (project) {
            const Vector3d pivot = xHat_.p.cross(Vector3d::UnitZ());
            const Eigen::MatrixXd shift = pivot * gain.row(8);
            for (int j : {0,9,12,15,18}) gain.middleRows(j,3) -= shift;
            gain.row(8).setZero();
        }
        {
            const Eigen::MatrixXd dp = gain.topRows(3) - SO3d::hat(xHat_.p) * gain.middleRows(6,3);
            const Eigen::MatrixXd dv = gain.middleRows(3,3) - SO3d::hat(xHat_.v) * gain.middleRows(6,3);
            const Eigen::MatrixXd shift = dt * dv.topRows(2) - dp.topRows(2);
            for (int j : {0,9,12,15,18}) gain.middleRows(j,2) += shift;
        }
        {
            Vector3d u = Vector3d::UnitZ();
            // Retain only the whitened inter-foot contrast. No second
            // observation is introduced, and common translation cancels.
            Eigen::VectorXd a = Eigen::VectorXd::Zero(H.rows());
            Vector3d mean = Vector3d::Zero();
            int count = 0;
            for (int j = 0; j < H.rows(); ++j) {
                const int k = rows[j];
                if (k < 12 || k >= 24) continue;
                a(j) = H.block<1,3>(j, State::OMEGA_IDX).dot(u);
                mean(k % 3) += a(j);
                ++count;
            }
            auto bg = gain.middleRows<3>(State::BG_IDX);
            const Eigen::RowVectorXd old = u.transpose() * bg;
            Eigen::RowVectorXd keep = Eigen::RowVectorXd::Zero(H.rows());
            if (settled && count >= 6) {
                mean *= 3. / count;
                for (int j = 0; j < H.rows(); ++j)
                    if (rows[j] >= 12 && rows[j] < 24) a(j) -= mean(rows[j] % 3);
                const Eigen::VectorXd contrast = factor.matrixU() * a;
                if (contrast.squaredNorm() > 1.e-16)
                    keep = (old.dot(contrast) / contrast.squaredNorm()) * contrast.transpose();
            }
            bg += u * (keep - old);
            auto rate = gain.middleRows<3>(State::OMEGA_IDX);
            const Eigen::RowVectorXd excess = u.transpose() * rate + keep;
            rate -= u * excess;
        }
        StateVec d = gain * white;
        if (!d.allFinite()) return;
        if (!pass) {
            refineFeet(d);
            continue;
        }
        P.noalias() -= W.transpose() * W;
        const Eigen::MatrixXd rejected = gain - W.transpose();
        P.noalias() += rejected * rejected.transpose();
        injectCorrection(d);
    }
}

// One trial in the original chart. Gate, noise and prior stay frozen.
void InvariantEKF::refineFeet(const StateVec& d) {
    const Matrix3d r = xHat_.q.toRotationMatrix();
    const Vector3d phi = d.segment<3>(6);
    const Matrix3d turn = SO3d::exp(phi).matrix();
    const Matrix3d J = SO3d::leftJacobian(phi);
    // Pull the additive trial back into the invariant prior chart.
    auto shift = [&](const Vector3d& a, const Vector3d& rho, Matrix3d& derivative) -> Vector3d {
        derivative = -SO3d::hat(a);
        return rho + derivative * phi;
    };
    const Matrix3d T = turn.transpose();
    const Matrix3d B = T;
    StateVec local = d;
    local.segment<3>(6) = r.transpose() * phi;
    Matrix3d Dv;
    local.segment<3>(3) = shift(xHat_.v, d.segment<3>(3), Dv);
    MeasJacobian velocity = MeasJacobian::Zero();
    for (int i = 0; i < 4; ++i) {
        const int p = 3*i, v = p+12, f = p+9;
        if (!C.block<3,3>(p,0).isZero()) {
            const Vector3d a = xHat_.f[i] - xHat_.p;
            Matrix3d Da;
            const Vector3d next = a + shift(a, d.segment<3>(f) - d.head<3>(), Da);
            C.block<3,3>(p,0) = -B;
            C.block<3,3>(p,f) = B;
            C.block<3,3>(p,6) = T * (SO3d::hat(next) * J + Da);
            y.segment<3>(p) += C.middleRows<3>(p) * d - (T * next - a);
        }
        if (!C.block<3,3>(v,3).isZero()) {
            linearizeVelocityObservation(i, local, velocity);
            C.block<3,3>(v,3) = B;
            C.block<3,3>(v,6) = r * velocity.block<3,3>(v,6) * r.transpose() + T * Dv;
            C.block<3,3>(v,31) = r * velocity.block<3,3>(v,31);
            y.segment<3>(v) += C.middleRows<3>(v) * d - r * velocityObservationChange(i, local);
        }
    }
}

void InvariantEKF::correct(const Eigen::VectorXd &innovation, const Eigen::MatrixXd &H, const Eigen::MatrixXd &noise) {
    const Eigen::MatrixXd HP = H * P;
    const Eigen::LLT<Eigen::MatrixXd> llt(HP * H.transpose() + noise);
    if (llt.info() != Eigen::Success)
        return;
    const Eigen::MatrixXd W = llt.matrixL().solve(HP);
    StateVec d = W.transpose() * llt.matrixL().solve(innovation);
    if (!d.allFinite())
        return;
    P.noalias() -= W.transpose() * W;
    if (headingMode_ & 2) constrainHeading(d, W.transpose(), true);
    injectCorrection(d);
}

void InvariantEKF::injectCorrection(const StateVec& d) {
    invariant::preserveOrigin(d.segment<3>(6), P);
    invariant::retract(xHat_, d, P);
    xHat_.ba = xHat_.ba.cwiseMax(-.05).cwiseMin(.05);
    xHat_.bg = xHat_.bg.cwiseMax(-.05).cwiseMin(.05);
    P = (.5 * (P + P.transpose())).eval();
}
} // namespace ocs2::legged_robot
