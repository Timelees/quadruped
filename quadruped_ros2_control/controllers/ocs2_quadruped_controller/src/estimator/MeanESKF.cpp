#include "ocs2_quadruped_controller/estimator/MeanESKF.h"

namespace ocs2::legged_robot {

void MeanESKF::init() {
    initEngineering();
    feet_world_initialized_ = false;
    xHat_ = ESKFNominalState{};
    dx.setZero();
    P.setIdentity();
    P.diagonal().head<21>().setConstant(1e-2);
    P.diagonal().segment<6>(ESKFNominalState::BA_IDX).setConstant(1e-4);
    P.diagonal().segment<4>(ESKFNominalState::HEIGHT_IDX).setConstant(terrain_.floorSigma * terrain_.floorSigma);
    Q.setIdentity();
    R.setIdentity();
}

vector_t MeanESKF::update(const rclcpp::Time &time, const rclcpp::Duration &period) {
    const double dt = period.seconds();
    if (!feet_world_initialized_)
        init();
    const auto in = readInput(dt);
    if (!feet_world_initialized_) {
        xHat_.p.x() = support_.initialX;
        xHat_.p.y() = support_.initialY;
        xHat_.omega = angular_vel_local_;
        xHat_.q = quat_;
        xHat_.q.normalize();
    }

    const Eigen::Vector3d prior_acceleration = xHat_.q * (in.acc - xHat_.ba) + Eigen::Vector3d(0., 0., -9.81);
    if (feet_world_initialized_)
        predict(dt, in);
    const auto previous_contact = contact_flag_;
    updateKinematics(time, period);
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
    observeFeet();
    contactNoise();
    gateTouchdown(previous_contact, heightScale);
    const Eigen::Vector3d priorPosition = xHat_.p;
    updateDistribution(y, C, R);

    // IMU 姿态软约束：防止 ESKF 旋转估计偏离 IMU 的姿态信息
    fuseImuAttitude();
    if (supportSwitch_.record)
        supportSwitch_.correction = (xHat_.p - priorPosition).head<2>().norm();
    return finishCycle(time, period, in);
}

void MeanESKF::predict(double dt, const ESKFInput &u) {
    const auto prior = xHat_;
    readForces();
    // 设置过程噪声 Q
    setCovarianceQ(Q, dt);

    Eigen::Vector3d a_unbias = u.acc - xHat_.ba;      // 去偏置后的加速度（body系）
    Eigen::Vector3d omega_unbias = u.gyro - xHat_.bg; // 去偏置后的陀螺仪角速度（body系）
    Eigen::Matrix3d R = xHat_.q.toRotationMatrix();   // 当前姿态旋转矩阵
    Eigen::Vector3d g(0.0, 0.0, -9.81);               // 重力加速度 (世界系)
    Eigen::Vector3d a_world = R * a_unbias + g;       // 世界系下的加速度

    // =================== 名义状态传播 ===================
    xHat_.p = xHat_.p + xHat_.v * dt + 0.5 * a_world * dt * dt + u.dist_pos * dt;
    if (variant_ >= 'C')
        xHat_.p += 0.5 * u.dist_vel * dt * dt;
    xHat_.v = xHat_.v + a_world * dt + u.dist_vel * dt;
    Eigen::Vector3d delta_theta = (unified_ ? xHat_.omega : omega_unbias + u.dist_rot) * dt;
    Eigen::Quaterniond dq = Sophus::SO3d::exp(delta_theta).unit_quaternion();
    xHat_.q = xHat_.q * dq;
    xHat_.q.normalize();
    // 足端位置、偏置保持不变
    // =================== 误差状态协方差传播 ===================
    // 计算离散化的状态转移矩阵 A 和噪声雅可比 B
    // 误差状态布局: [δp, δv, δθ, δf1, δf2, δf3, δf4, δba, δbg]
    A = StateCov::Identity();
    A.block<3, 3>(ESKFNominalState::POS_IDX, ESKFNominalState::VEL_IDX) =
        Eigen::Matrix3d::Identity() * dt; // ∂δp_dot/∂δv = I
    A.block<3, 3>(ESKFNominalState::VEL_IDX, ESKFNominalState::ROT_IDX) =
        -R * Sophus::SO3d::hat(a_unbias) * dt; // ∂δv_dot/∂δθ = -R * [a_unbias]_x * dt
    A.block<3, 3>(ESKFNominalState::VEL_IDX, ESKFNominalState::BA_IDX) = -R * dt; // ∂δv_dot/∂δba = -R * dt
    A.block<3, 3>(ESKFNominalState::ROT_IDX, ESKFNominalState::ROT_IDX) =
        Sophus::SO3d::exp(-delta_theta).matrix(); // ∂δθ_dot/∂δθ = I - [ω_unbias]_x * dt ≈ Exp(-ω * dt)
    A.block<3, 3>(ESKFNominalState::ROT_IDX, ESKFNominalState::BG_IDX) =
        -Eigen::Matrix3d::Identity() * dt; // ∂δθ_dot/∂δbg = -I * dt

    // 噪声雅可比 B     噪声布局: [n_g(3), n_a(3), n_f1(3), n_f2(3), n_f3(3), n_f4(3), n_ba(3), n_bg(3)]
    B.setZero();
    B.block<3, 3>(ESKFNominalState::ROT_IDX, 0) = -Eigen::Matrix3d::Identity(); // 陀螺仪噪声 -> 姿态误差
    B.block<3, 3>(ESKFNominalState::POS_IDX, 3) = -0.5 * R * dt;                // 加速度噪声 -> 位置误差
    B.block<3, 3>(ESKFNominalState::VEL_IDX, 3) = -R;                           // 加速度噪声 -> 速度误差
    // 足端过程噪声 -> 足端位置误差
    B.block<3, 3>(ESKFNominalState::F1_IDX, 6) = R;
    B.block<3, 3>(ESKFNominalState::F2_IDX, 9) = R;
    B.block<3, 3>(ESKFNominalState::F3_IDX, 12) = R;
    B.block<3, 3>(ESKFNominalState::F4_IDX, 15) = R;
    // 偏置随机游走噪声
    B.block<3, 3>(ESKFNominalState::BA_IDX, 18) = Eigen::Matrix3d::Identity();
    B.block<3, 3>(ESKFNominalState::BG_IDX, 21) = Eigen::Matrix3d::Identity();

    if (terrain_.enabled)
        B.block<4, 4>(ESKFNominalState::HEIGHT_IDX, TerrainState::noise).setIdentity();

    if (unified_) {
        // Rate is replaced by gyro - bias. Rotation uses the preceding rate.
        xHat_.omega = omega_unbias;
        A.block<3, 3>(6, 24).setZero();
        A.block<3, 3>(6, 31) = Sophus::SO3d::leftJacobian(-delta_theta) * dt;
        A.block<3, 3>(31, 31).setZero();
        A.block<3, 3>(31, 24) = -Eigen::Matrix3d::Identity();
        A.block<3, 3>(0, 6) = 0.5 * dt * A.block<3, 3>(3, 6);
        A.block<3, 3>(0, 21) = 0.5 * dt * A.block<3, 3>(3, 21);
        B.block<3, 3>(6, 0).setZero();
        B.block<3, 3>(31, 0) = -Eigen::Matrix3d::Identity() / dt;
    }
    // 协方差传播: P_k = A * P_{k-1} * A^T + B * Q * B^T
    // Q is diagonal. Each noise column affects only one or two state blocks.
    StateCov process = StateCov::Zero();
    for (int j = 0; j < B.cols(); ++j) {
        for (int i = 0; i < B.rows(); ++i) {
            if (B(i, j) != 0.)
                process.col(i) += (Q(j, j) * B(i, j)) * B.col(j);
        }
    }
    addStaNoise(process, dt);
    predictDistribution(prior, u, dt, process);
    limitBiasVariance();
}

void MeanESKF::predictDistribution(const ESKFNominalState &prior, const ESKFInput &, double dt,
                                   const StateCov &process) {
    if (!hasForcePrediction()) {
        P = A * P * A.transpose() + process;
        return;
    }
    // Commanded GRFs predict centroidal acceleration, whereas the IMU moves
    // with the base. Bound their discrepancy before taking the midpoint.
    const auto force = predictForce(prior, dt);
    const Eigen::Vector3d dv = force.velocity - xHat_.v;
    const Eigen::Vector3d dw = force.omega - xHat_.omega;
    // Smooth vector saturation, with a 0.5 m/s^2 acceleration scale.
    // Its derivative affects both branch Jacobians and their noise maps.
    constexpr double commandScale = .5;
    const double radius = commandScale * dt;
    const double norm2 = radius * radius + dv.squaredNorm();
    const double scale = radius / std::sqrt(norm2);
    const Eigen::Matrix3d gain = .5 * scale * (Eigen::Matrix3d::Identity() - dv * dv.transpose() / norm2);
    const Eigen::Vector3d step = .5 * scale * dv;
    xHat_.p += .5 * dt * step;
    xHat_.v += step;
    // Centroidal torque also differs from base angular acceleration. A large
    // mismatch can otherwise enter leg velocities through the gyro bias.
    constexpr double angularScale = 2.;  // rad/s^2
    const double wr = angularScale * dt;
    const double wn = wr * wr + dw.squaredNorm();
    const double ws = wr / std::sqrt(wn);
    const Eigen::Matrix3d wg = .5 * ws * (Eigen::Matrix3d::Identity() - dw * dw.transpose() / wn);
    const Eigen::Matrix3d imuRate = Eigen::Matrix3d::Identity() - wg;
    const Eigen::Vector3d rateStep = .5 * ws * dw;
    xHat_.omega += rateStep;

    // Only p, v and omega differ from the IMU prediction. Both branches
    // share the prior. Their independent process noise enters separately.
    Eigen::Matrix<double, 3, 34> diff = -A.middleRows<3>(3);
    diff.block<3, 3>(0, 3).diagonal().array() += 1.;
    const Eigen::Matrix<double, 3, 34> deltaA = gain * diff;
    A.topRows<3>() += .5 * dt * deltaA;
    A.middleRows<3>(3) += deltaA;
    A.bottomRows<3>() = (imuRate * A.bottomRows<3>()).eval();
    A.block<3, 3>(31, 6) += wg * force.dOmegaDTheta;
    A.block<3, 3>(31, 31) += wg * force.dOmegaDOmega;
    StateCov noise = process;
    const auto left = (gain * noise.middleRows<3>(3)).eval();
    noise.topRows<3>() -= .5 * dt * left;
    noise.middleRows<3>(3) -= left;
    noise.bottomRows<3>() = (imuRate * noise.bottomRows<3>()).eval();
    const auto right = (noise.middleCols<3>(3) * gain.transpose()).eval();
    noise.leftCols<3>() -= .5 * dt * right;
    noise.middleCols<3>(3) -= right;
    noise.rightCols<3>() = (noise.rightCols<3>() * imuRate.transpose()).eval();
    const Eigen::Matrix3d qv = dt * ForcePrediction::velocityDensity2 * gain * gain.transpose();
    noise.block<3, 3>(0, 0) += .25 * dt * dt * qv;
    noise.block<3, 3>(0, 3) += .5 * dt * qv;
    noise.block<3, 3>(3, 0) += .5 * dt * qv;
    noise.block<3, 3>(3, 3) += qv;
    noise.bottomRightCorner<3, 3>() += dt * ForcePrediction::omegaDensity2 * wg * wg.transpose();
    StateVec spread = StateVec::Zero();
    spread.head<3>() = .5 * dt * step;
    spread.segment<3>(3) = step;
    spread.tail<3>() = rateStep;
    noise.noalias() += spread * spread.transpose();
    P = A * P * A.transpose() + noise;
}
void MeanESKF::updateDistribution(const MeasVec &innovation, const MeasJacobian &H, const MeasCov &noise) {
    correctLinearized(innovation, H, noise);
}
void MeanESKF::correctLinearized(const MeasVec &y, const MeasJacobian &C, const MeasCov &R) {
    // Swing and touchdown masks have zero Jacobian and independent noise.
    // Whiten the active innovation once, P+ = P - (L^-1 HP)^T (L^-1 HP).
    int rows[ESKFNominalState::MEAS_DIM], m = 0;
    for (int i = 0; i < C.rows(); ++i)
        if (!C.row(i).isZero(0.))
            rows[m++] = i;
    if (!m)
        return;
    Eigen::MatrixXd H(m, C.cols()), S(m, m);
    Eigen::VectorXd residual(m);
    for (int i = 0; i < m; ++i) {
        H.row(i) = C.row(rows[i]);
        residual[i] = y[rows[i]];
        for (int j = 0; j < m; ++j)
            S(i, j) = R(rows[i], rows[j]);
    }
    Eigen::MatrixXd HP = H * P;
    S.noalias() += HP * H.transpose();
    Eigen::LLT<Eigen::MatrixXd> factor(S);
    if (factor.info() != Eigen::Success)
        return;
    factor.matrixL().solveInPlace(HP);
    factor.matrixL().solveInPlace(residual);
    dx.noalias() = HP.transpose() * residual;
    if (!dx.allFinite())
        return;
    injectErrorState(dx);
    P.noalias() -= HP.transpose() * HP;

    // 5. 误差状态重置 (姿态部分)
    resetErrorState(dx);

    // 确保对称性
    P = (0.5 * (P + P.transpose())).eval();
}

void MeanESKF::fuseImuAttitude() {
    // ========================================================================
    // IMU 姿态软约束：以 IMU 自带的方向作为附加观测，柔性约束 ESKF 旋转。
    //
    // 与足端运动学观测保持一致，采用 body-frame 误差: q_true = q_eskf ⊗ Exp(δθ_body)
    //     y_att = Log(q_eskf^{-1} ⊗ q_imu)        (body frame)
    //     C_att = I (3x3) at ROT_IDX
    //
    // 噪声分离: roll/pitch 用 meas_noise_attitude_，yaw 用 meas_noise_attitude_yaw_。
    // 这两个值是 world-frame 下 zyx 上的标准差；为保持与 body-frame 残差一致，
    // 通过 R_att_body = R_wb^T * diag(rp, rp, yaw)^2 * R_wb 投影回 body frame。
    // ========================================================================

    // 1) body-frame 姿态残差
    Eigen::Quaterniond dq = xHat_.q.inverse() * quat_;
    dq.normalize();
    Eigen::Vector3d y_att = Sophus::SO3d(dq).log();

    // 3) world-frame 上 roll/pitch/yaw 噪声 → body frame
    const double sigma_rp2 = meas_noise_attitude_ * meas_noise_attitude_;
    const double sigma_yaw2 = meas_noise_attitude_yaw_ * meas_noise_attitude_yaw_;
    Eigen::Matrix3d R_att_world = Eigen::Matrix3d::Zero();
    R_att_world(0, 0) = sigma_rp2;
    R_att_world(1, 1) = sigma_rp2;
    R_att_world(2, 2) = sigma_yaw2;
    const Eigen::Matrix3d R_wb = xHat_.q.toRotationMatrix();
    Eigen::Matrix3d R_att = R_wb.transpose() * R_att_world * R_wb;

    // 4) 姿态创新鲁棒门控，避免滑移期间的瞬时不一致造成旋转跳变。
    Eigen::Matrix3d S_att = P.block<3, 3>(6, 6) + R_att;
    Eigen::LDLT<Eigen::Matrix3d> initial_ldlt(S_att);
    if (initial_ldlt.info() != Eigen::Success || !initial_ldlt.isPositive())
        return;
    const double attitude_nis = y_att.dot(initial_ldlt.solve(y_att));
    const double gate = std::max(1.0, attitude_innovation_gate_);
    if (!std::isfinite(attitude_nis) || attitude_nis > 16.0 * gate)
        return;
    if (attitude_nis > gate) {
        R_att *= std::clamp(attitude_nis / gate, 1.0, 16.0);
        initial_ldlt.compute(P.block<3, 3>(6, 6) + R_att);
    }

    // 5) 标准卡尔曼更新（约束在姿态子块上，避免 yaw 大噪声把别的状态也轻易拉走）
    Eigen::Matrix<double, ESKFNominalState::STATE_DIM, 3> K_att = initial_ldlt.solve(P.middleRows<3>(6)).transpose();
    StateVec dx_att = K_att * y_att;

    // 5) 单步姿态修正量限幅，避免大跳变
    const double max_att_correction = 0.05; // rad (~2.8°)
    for (int i = 0; i < 3; ++i) {
        dx_att(ESKFNominalState::ROT_IDX + i) =
            std::clamp(dx_att(ESKFNominalState::ROT_IDX + i), -max_att_correction, max_att_correction);
    }

    injectErrorState(dx_att);

    // H selects only the three rotation rows. Preserve cross covariance.
    const auto attitudeRows = P.middleRows<3>(6).eval();
    P.noalias() -= K_att * attitudeRows;

    resetErrorState(dx_att);

    P = (0.5 * (P + P.transpose())).eval();
}

void MeanESKF::setCovarianceQ(ProcessNoiseCov &Q, double dt) {

    Q.setZero();
    // 过程噪声协方差。配置参数按连续时间白噪声标准差理解，这里离散化为 Qd = Qc * dt。
    // [ n_g(3), n_a(3), n_f1(3), n_f2(3), n_f3(3), n_f4(3), n_ba(3), n_bg(3) ]
    Q.block(0, 0, 3, 3).setIdentity();
    Q.block(0, 0, 3, 3) *= (proc_noise_gyro_ * proc_noise_gyro_ * dt); // 角速度噪声（影响姿态积分）
    Q.block(3, 3, 3, 3).setIdentity();
    Q.block(3, 3, 3, 3) *= (proc_noise_acc_ * proc_noise_acc_ * dt); // 加速度噪声（影响位置/速度积分）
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
}

void MeanESKF::observeFeet() {
    y.setZero();
    C.setZero();
    const auto &x = xHat_;
    const Eigen::Matrix3d RwT = x.q.toRotationMatrix().transpose();
    const auto &p_k = x.p;
    const auto &v_k = x.v;
    for (int i = 0; i < 4; ++i) {
        if (!usableContact(i))
            continue;
        const int foot_state_idx = ESKFNominalState::F1_IDX + 3 * i;

        // ==================== 足端位置观测 ====================
        Eigen::Vector3d diff_world = x.f[i] - p_k;      // f - p (世界系)
        Eigen::Vector3d diff_body = RwT * diff_world;   // G^T(f - p) (体系)
        Eigen::Vector3d z_pos = RwT * foot_pos_[i];     // FK world-aligned 测量转到体系
        Eigen::Vector3d delta_ypos = z_pos - diff_body; // 残差 (体系)
        y.segment<3>(ESKFNominalState::MEAS_FPOS_IDX + 3 * i) = delta_ypos;
        C.block<3, 3>(ESKFNominalState::MEAS_FPOS_IDX + 3 * i, ESKFNominalState::POS_IDX) = -RwT;
        C.block<3, 3>(ESKFNominalState::MEAS_FPOS_IDX + 3 * i, ESKFNominalState::ROT_IDX) =
            Sophus::SO3d::hat(diff_body);
        C.block<3, 3>(ESKFNominalState::MEAS_FPOS_IDX + 3 * i, foot_state_idx) = RwT;
        y.segment<3>(ESKFNominalState::MEAS_FVEL_IDX + 3 * i) = -(RwT * (v_k + foot_vel_[i]));
        C.block<3, 3>(ESKFNominalState::MEAS_FVEL_IDX + 3 * i, ESKFNominalState::VEL_IDX) = RwT;
        const scalar_t terrain_height = terrain_.enabled ? x.terrain[i] : support_.height[i];
        if (terrain_.enabled)
            C(ESKFNominalState::MEAS_FHEIGHT_IDX + i, ESKFNominalState::HEIGHT_IDX + i) = -1.;
        y(ESKFNominalState::MEAS_FHEIGHT_IDX + i) = static_cast<double>(terrain_height) + foot_radius_ - x.f[i].z();
        C(ESKFNominalState::MEAS_FHEIGHT_IDX + i, foot_state_idx + 2) = 1.0;
    }
}

void MeanESKF::injectErrorState(const StateVec &dx) {
    if (unified_)
        xHat_.omega += dx.tail<3>();
    // 位置
    xHat_.p += dx.segment<3>(ESKFNominalState::POS_IDX);

    // 速度
    xHat_.v += dx.segment<3>(ESKFNominalState::VEL_IDX);

    // 姿态 (使用李群更新: q ← q ⊗ Exp(δθ))
    Eigen::Vector3d delta_theta = dx.segment<3>(ESKFNominalState::ROT_IDX);
    Eigen::Quaterniond dq = Sophus::SO3d::exp(delta_theta).unit_quaternion();
    xHat_.q = xHat_.q * dq;
    xHat_.q.normalize();

    // 足端位置
    xHat_.f[0] += dx.segment<3>(ESKFNominalState::F1_IDX);
    xHat_.f[1] += dx.segment<3>(ESKFNominalState::F2_IDX);
    xHat_.f[2] += dx.segment<3>(ESKFNominalState::F3_IDX);
    xHat_.f[3] += dx.segment<3>(ESKFNominalState::F4_IDX);

    // 偏置
    if (terrain_.enabled)
        xHat_.terrain += dx.segment<4>(ESKFNominalState::HEIGHT_IDX);
    xHat_.ba += dx.segment<3>(ESKFNominalState::BA_IDX);
    xHat_.bg += dx.segment<3>(ESKFNominalState::BG_IDX);

    const double ba_max = 0.05;
    const double bg_max = 0.05;
    xHat_.ba = xHat_.ba.cwiseMax(-ba_max).cwiseMin(ba_max);
    xHat_.bg = xHat_.bg.cwiseMax(-bg_max).cwiseMin(bg_max);
}

void MeanESKF::resetErrorState(const StateVec &dx) {
    Eigen::Vector3d delta_theta = dx.segment<3>(ESKFNominalState::ROT_IDX);

    // G is identity outside the rotation block. Transform rows then columns.
    const Eigen::Matrix3d G = Eigen::Matrix3d::Identity() - .5 * Sophus::SO3d::hat(delta_theta);
    P.middleRows<3>(6) = (G * P.middleRows<3>(6)).eval();
    P.middleCols<3>(6) = (P.middleCols<3>(6) * G.transpose()).eval();
}

} // namespace ocs2::legged_robot
