#include <initializer_list>
#include <map>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <utility>
#include <sstream>
#include <iomanip>
#include <cstring>

#include <ocs2_quadruped_controller/estimator/LinearKalmanFilter.h>
#include <ocs2_quadruped_controller/interface/SwitchedModelReferenceManager.h>
#include <ocs2_core/misc/LoadData.h>

#include <ocs2_robotic_tools/common/RotationDerivativesTransforms.h>
#include <ocs2_robotic_tools/common/RotationTransforms.h>

namespace
{
constexpr ocs2::scalar_t kTrotCycleDuration = 0.6;
constexpr int kTrotGaitSampleCount = 12;

bool isPureTrotGait(ocs2::scalar_t current_time,
                      const ocs2::ModeSchedule& mode_schedule)
{
    if (mode_schedule.modeSequence.empty())
    {
        return false;
    }

    const size_t current_mode = mode_schedule.modeAtTime(current_time);
    if (current_mode != ocs2::legged_robot::LF_RH && current_mode != ocs2::legged_robot::RF_LH)
    {
        return false;
    }

    bool has_lf_rh = false;
    bool has_rf_lh = false;
    for (int i = 0; i <= kTrotGaitSampleCount; ++i)
    {
        const ocs2::scalar_t sample_time =
            current_time +
            kTrotCycleDuration * static_cast<ocs2::scalar_t>(i) /
                static_cast<ocs2::scalar_t>(kTrotGaitSampleCount);
        const size_t mode = mode_schedule.modeAtTime(sample_time);
        if (mode != ocs2::legged_robot::LF_RH && mode != ocs2::legged_robot::RF_LH)
        {
            return false;
        }
        has_lf_rh |= mode == ocs2::legged_robot::LF_RH;
        has_rf_lh |= mode == ocs2::legged_robot::RF_LH;
    }

    return has_lf_rh && has_rf_lh;
}
}  // namespace

namespace ocs2::legged_robot
{
    KalmanFilterEstimate::KalmanFilterEstimate(PinocchioInterface pinocchio_interface,
                                               CentroidalModelInfo info,
                                               const PinocchioEndEffectorKinematics &ee_kinematics,
                                               CtrlInterfaces &ctrl_component,
                                               const rclcpp_lifecycle::LifecycleNode::SharedPtr &node)
        : StateEstimateBase(std::move(info), ctrl_component,
                            node),
          pinocchio_interface_(std::move(pinocchio_interface)),
          ee_kinematics_(ee_kinematics.clone()),
          numContacts_(info_.numThreeDofContacts + info_.numSixDofContacts),
          dimContacts_(3 * numContacts_),
          numState_(6 + dimContacts_),
          numObserve_(2 * dimContacts_ + numContacts_)
    {

        // 日志初始化
        logger_ = std::make_unique<quadruped::logs::LogSave>();
        if (is_logger_enabled_)
        {
            logger_->setEnabled(true);
        }
        else
        {
            logger_->setEnabled(false);
        }

        xHat_.setZero(numState_);
        ps_.setZero(dimContacts_);
        vs_.setZero(dimContacts_);
        a_.setIdentity(numState_, numState_);
        b_.setZero(numState_, 3);

        matrix_t c1(3, 6), c2(3, 6);
        c1 << matrix3_t::Identity(), matrix3_t::Zero();
        c2 << matrix3_t::Zero(), matrix3_t::Identity();
        c_.setZero(numObserve_, numState_);
        for (ssize_t i = 0; i < numContacts_; ++i)
        {
            c_.block(3 * i, 0, 3, 6) = c1;
            c_.block(3 * (numContacts_ + i), 0, 3, 6) = c2;
            c_(2 * dimContacts_ + i, 6 + 3 * i + 2) = 1.0;
        }
        c_.block(0, 6, dimContacts_, dimContacts_) = -matrix_t::Identity(dimContacts_, dimContacts_);

        q_.setIdentity(numState_, numState_);
        p_ = 100. * q_;
        r_.setIdentity(numObserve_, numObserve_);
        feet_heights_.setZero(numContacts_);

        ee_kinematics_->setPinocchioInterface(pinocchio_interface_);
        initPublishers();

        // 初始化 Ground Truth 发布器 (用于状态估计效果对比)
        if (sim_mode_)
        {
            ground_truth_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("Ground_Truth", 10);
            ground_truth_enabled_ = true; // 启用 Ground Truth 对比
        }
        // 初始化接触估计器
        if (use_contact_estimator_)
        {
            PinocchioInterface pinocchio_interface_copy(pinocchio_interface_);
            contact_estimator_ = std::make_unique<ContactEstimator>(std::move(pinocchio_interface_copy), info_,
                                                                    ee_kinematics, ctrl_component, node);
            RCLCPP_INFO(node_->get_logger(), "ContactEstimator initialized successfully.");
        }

        // TF2 初始化 (用于点云坐标变换)
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    }

    vector_t KalmanFilterEstimate::update(const rclcpp::Time &time, const rclcpp::Duration &period)
    {
 
        scalar_t dt = period.seconds(); // 控制器时间周期
        controller_time_ += dt;
        updateJointStates();            // 更新关节状态
        updateImu();
        // Contact force/height and KF observations must use the same current
        // sensor sample. The contact path previously read last tick's IMU/FK
        // together with this tick's joints, especially harmful at touchdown.
        computeForwardKinematics();
        const auto previous = contact_flag_;
        const auto eePos = ee_kinematics_->getPosition(vector_t());
        if (!is_initialized_) {
            xHat_(0) = support_.initialX;
            xHat_(1) = support_.initialY;
            // Start odometry at the base, with height from the support plane.
            for (int i=0; i<numContacts_; ++i)
                xHat_(2) += (foot_radius_ - eePos[i].z()) / numContacts_;
            p_ *= 1e-4;
            is_initialized_ = true;
        }

        // 使用 ContactEstimator 估计足端接触状态和足端力
        if (sharedContacts_)
            contact_flag_ = sharedContacts_->getContactFlags();
        else if (use_contact_estimator_ && contact_estimator_)
        {
            Eigen::Matrix<double, 12, 1> joint_torques;
            for (int i = 0; i < 12; ++i)
            {
                joint_torques(i) = ctrl_component_.joint_effort_state_interface_[i].get().get_value();
            }
            contact_estimator_->setJointTorques(joint_torques); // 设置关节力矩
            contact_estimator_->setRbdState(rbd_state_);        // 设置机器人状态
            contact_estimator_->updateAndComputeForce(dt);      // 更新动力学参数并计算足端力

            // 获取足端高度(坐标系方向与world对齐，值是相较于base)
            const auto eePosRelWorld = ee_kinematics_->getPosition(vector_t());
            std::array<double, 4> foot_heights;
            const vector3_t p_wb = xHat_.segment<3>(0); // base world position (来自 KF 估计)
            for (int i = 0; i < 4; ++i)
            {
                const scalar_t terrainHeight = 0.;  // Keep contact classification independent of the fitted anchor.
                foot_heights[i] = static_cast<double>(p_wb.z() + eePosRelWorld[i].z() - terrainHeight);
            }

            // 从 MPC 的 ModeSchedule 获取接触相位和摆动相位
            std::array<double, 4> contact_phase;
            std::array<double, 4> swing_phase;
            // 关键：MPC/ReferenceManager 使用的是从 0 累加的控制时间（与 ModeSchedule.eventTimes 一致），
            // 而不是 ROS 时间戳（可能是 epoch 秒）。两者混用会导致步态相位查询错位。
            const double current_time = controller_time_;
            getGaitPhaseFromMPC(current_time, contact_phase, swing_phase);

            // 获取估计的足端力
            auto foot_forces = contact_estimator_->getFootForces();

            const bool is_trot_gait =
                isPureTrotGait(controller_time_, executionModeSchedule());
            contact_estimator_->setControllerTime(controller_time_);
            contact_estimator_->setTrotGaitActive(is_trot_gait);
            // 更新接触估计
            contact_estimator_->update(foot_forces, foot_heights, contact_phase, swing_phase);

            // 获取接触标志并更新到状态估计
            contact_flag_ = contact_estimator_->getContactFlags();
        }
        else // 原生legged controll逻辑
        {
            updateContact(); // 使用原有的接触更新逻辑
        }

        a_.block(0, 3, 3, 3) = dt * matrix3_t::Identity();
        b_.block(0, 0, 3, 3) = 0.5 * dt * dt * matrix3_t::Identity();
        b_.block(3, 0, 3, 3) = dt * matrix3_t::Identity();
        q_.block(0, 0, 3, 3) = (dt / 20.f) * matrix3_t::Identity();
        q_.block(3, 3, 3, 3) = (dt * 9.81f / 20.f) * matrix3_t::Identity();
        q_.block(6, 6, dimContacts_, dimContacts_) = dt * matrix_t::Identity(dimContacts_, dimContacts_);

        // 从基座坐标系原点（世界系原点）到足端的向量（世界系），用于观测模型
        const auto eeVel = ee_kinematics_->getVelocity(vector_t(), vector_t());

        matrix_t q = matrix_t::Identity(numState_, numState_);
        q.block(0, 0, 3, 3) = q_.block(0, 0, 3, 3) * imu_process_noise_position_;
        q.block(3, 3, 3, 3) = q_.block(3, 3, 3, 3) * imu_process_noise_velocity_;
        q.block(6, 6, dimContacts_, dimContacts_) =
            q_.block(6, 6, dimContacts_, dimContacts_) * footProcessNoisePosition_;

        matrix_t r = matrix_t::Identity(numObserve_, numObserve_);
        r.block(0, 0, dimContacts_, dimContacts_) =
            r_.block(0, 0, dimContacts_, dimContacts_) * footSensorNoisePosition_;
        r.block(dimContacts_, dimContacts_, dimContacts_, dimContacts_) =
            r_.block(dimContacts_, dimContacts_, dimContacts_, dimContacts_) * footSensorNoiseVelocity_;
        r.block(2 * dimContacts_, 2 * dimContacts_, numContacts_, numContacts_) =
            r_.block(2 * dimContacts_, 2 * dimContacts_, numContacts_, numContacts_) * footHeightSensorNoise_;

        // Get contact probabilities from ContactEstimator (if available) to compute trust
        std::array<scalar_t, 4> contact_prob = {0., 0., 0., 0.};
        if (use_contact_estimator_ && contact_estimator_)
        {
            contact_prob = (sharedContacts_ ? sharedContacts_ : contact_estimator_.get())->getContactProbabilities();
        }

        const auto& schedule = executionModeSchedule();
        const bool standing = !schedule.modeSequence.empty() && schedule.modeAtTime(controller_time_) == STANCE;
        matrix_t H = c_;
        vector3_t g(0, 0, -9.81);
        const vector3_t accel = quat_ * linear_accel_local_ + g;
        xHat_ = a_ * xHat_ + b_ * accel;
        matrix_t pm = a_ * p_ * a_.transpose() + q;
        for (int i = 0; i < numContacts_; i++)
        {
            int i1 = 3 * i;

            int qIndex = 6 + i1;
            int rIndex1 = i1;
            int rIndex2 = dimContacts_ + i1;
            int rIndex3 = 2 * dimContacts_ + i;
            double trust = use_contact_estimator_ ? contact_prob[i] : 1.;
            if (!sharedContacts_ && standing && !contact_flag_[i] && ctrl_component_.foot_force_state_interface_.size()==4 &&
                ctrl_component_.foot_force_state_interface_[i].get().get_value() > feet_force_threshold_) {
                contact_flag_[i] = true;
                trust = .5;
            }
            const double heightScale = support_.observe(i, contact_flag_[i],
                xHat_(2) + eePos[i].z() - foot_radius_, trust);
            feet_heights_(i) = support_.height[i];
            r(rIndex3,rIndex3) *= heightScale;
            if (!contact_flag_[i]) {
                // A swinging foot supplies neither a stationary anchor nor a zero velocity.
                H.middleRows(rIndex1,3).setZero();
                H.middleRows(rIndex2,3).setZero();
                H.row(rIndex3).setZero();
                continue;
            }
            // Foot position observation (same as before)
            ps_.segment(3 * i, 3) = -eePos[i];
            ps_.segment(3 * i, 3)[2] += foot_radius_;
            // The state stores the point directly below the sphere centre,
            // reselected at every sample. Under no slip the centre rolls with
            // v_c = -omega x (0,0,-r), rather than remaining fixed. Use that
            // same velocity in BOTH the base observation and foot prediction.
            // The vertical normal matches the WBC contact/friction model.
            const auto footMotion = pinocchio::getFrameVelocity(pinocchio_interface_.getModel(),
                pinocchio_interface_.getData(), info_.endEffectorFrameIndices[i], pinocchio::LOCAL_WORLD_ALIGNED);
            const vector3_t rollingVelocity = -footMotion.angular().cross(vector3_t(0., 0., -foot_radius_));
            vs_.segment<3>(3 * i) = rollingVelocity - eeVel[i];
            if (!previous[i]) {
                // f = p - ps. Replace stale anchor and its cross covariance.
                xHat_.segment<3>(qIndex) = xHat_.head<3>() - ps_.segment<3>(i1);
                pm.middleRows(qIndex,3) = pm.topRows(3).eval();
                pm.middleCols(qIndex,3) = pm.leftCols(3).eval();
                pm.block<3,3>(qIndex,qIndex).diagonal().array() += footSensorNoisePosition_;
                H.middleRows(rIndex1,3).setZero();
                r.block<3,3>(rIndex2,rIndex2) *= high_suspect_number_;
            } else {
                xHat_.segment<3>(qIndex) += dt * rollingVelocity;
            }
            const double scale = 1. / std::pow(std::clamp(trust,.05,1.),2);
            const double slip = (xHat_.segment<3>(3)-vs_.segment<3>(i1)).squaredNorm()/.0225;
            r.block<3,3>(rIndex1,rIndex1) *= scale*(1.+slip);
            r.block<3,3>(rIndex2,rIndex2) *= scale*(1.+slip);
            r(rIndex3,rIndex3) *= scale;
        }
        vector_t y(numObserve_);
        y << ps_, vs_, feet_heights_;
        // Omit inactive feet. Their measurement blocks have independent noise.
        int m=0;
        for (int i=0;i<H.rows();++i) {
            if (H.row(i).isZero(0.)) continue;
            if (m!=i) {
                H.row(m)=H.row(i);
                y[m]=y[i];
                r(m,m)=r(i,i);
            }
            ++m;
        }
        p_=pm;
        if (m) {
            const auto active=H.topRows(m);
            matrix_t HP=active*pm;
            matrix_t S=HP*active.transpose();
            S.diagonal()+=r.diagonal().head(m);
            const Eigen::LLT<matrix_t> solver(S);
            vector_t residual=y.head(m)-active*xHat_;
            if (solver.info()==Eigen::Success && residual.allFinite()) {
                solver.matrixL().solveInPlace(HP);
                solver.matrixL().solveInPlace(residual);
                xHat_.noalias()+=HP.transpose()*residual;
                p_.noalias()-=HP.transpose()*HP;
                p_=(.5*(p_+p_.transpose())).eval();
            }
        }

        if (sim_mode_)
        {
            // 从 odom_state_interface_ 读取 Gazebo 真值，并发布到 "Ground_Truth" 话题
            updateGroundTruth();
            publishGroundTruth(time);
        }

        // 日志记录
        static int log_counter = 0;
        log_counter++;
        if (is_logger_enabled_ && (log_counter % 10 == 0))
        {
            // 状态估计值
            Eigen::Vector3d state_zyx = quatToZyx(quat_);    // 姿态
            Eigen::Vector3d state_pos = xHat_.segment<3>(0); // 位置估计值
            Eigen::Vector3d state_vel = xHat_.segment<3>(3); // 速度估计值

            const double log_time = controller_time_;

            logger_->saveDataToCSV("state_pos.csv", "pos_x, pos_y, pos_z", log_time, state_pos);
            logger_->saveDataToCSV("state_vel.csv", "vel_x, vel_y, vel_z", log_time, state_vel);
            logger_->saveDataToCSV("state_zyx.csv", "yaw, pitch, roll", log_time, state_zyx);

            
            // Ground Truth 对比日志仅在纯 trot 步态下写入，避免站立/切步态阶段污染评估数据
            const bool is_trot_gait =
                isPureTrotGait(controller_time_, executionModeSchedule());
            if (ground_truth_enabled_ && sim_mode_ && is_trot_gait)
            {
                const Eigen::Vector3d gt_rot_zyx = quatToZyx(gt_orientation_);

                const Eigen::Vector3d pos_error = state_pos - gt_position_;
                const Eigen::Vector3d vel_error = state_vel - gt_linear_velocity_;
                const Eigen::Vector3d rot_error = state_zyx - gt_rot_zyx;
                const Eigen::Vector3d angvel_error = angular_vel_local_ - gt_angular_velocity_;


                logger_->saveDataToCSV("pos_est_true_x.csv", "est_x, gt_x", log_time,
                                       std::initializer_list<double>{state_pos(0), gt_position_(0)});      
                logger_->saveDataToCSV("pos_est_true_y.csv", "est_y, gt_y", log_time,
                                       std::initializer_list<double>{state_pos(1), gt_position_(1)});
                logger_->saveDataToCSV("pos_est_true_z.csv", "est_z, gt_z", log_time,
                                       std::initializer_list<double>{state_pos(2), gt_position_(2)});
                logger_->saveDataToCSV("pos_error.csv", "pos_x, pos_y, pos_z", log_time, pos_error);

                logger_->saveDataToCSV("vel_est_true_x.csv", "est_vx, gt_vx", log_time,
                                        std::initializer_list<double>{state_vel(0), gt_linear_velocity_(0)});
                logger_->saveDataToCSV("vel_est_true_y.csv", "est_vy, gt_vy", log_time,
                                        std::initializer_list<double>{state_vel(1), gt_linear_velocity_(1)});
                logger_->saveDataToCSV("vel_est_true_z.csv", "est_vz, gt_vz", log_time,
                                        std::initializer_list<double>{state_vel(2), gt_linear_velocity_(2)});
                logger_->saveDataToCSV("vel_error.csv", "vel_x, vel_y, vel_z", log_time, vel_error);

                logger_->saveDataToCSV("rot_est_true_yaw.csv", "est_yaw, gt_yaw", log_time,
                                        std::initializer_list<double>{state_zyx(0), gt_rot_zyx(0)});
                logger_->saveDataToCSV("rot_est_true_pitch.csv", "est_pitch, gt_pitch", log_time,
                                        std::initializer_list<double>{state_zyx(1), gt_rot_zyx(1)});
                logger_->saveDataToCSV("rot_est_true_roll.csv", "est_roll, gt_roll", log_time,
                                        std::initializer_list<double>{state_zyx(2), gt_rot_zyx(2)});
                logger_->saveDataToCSV("rot_error.csv", "rot_x, rot_y, rot_z", log_time, rot_error);

                logger_->saveDataToCSV("angvel_est_true_wx.csv", "est_wx, gt_wx", log_time,
                                        std::initializer_list<double>{angular_vel_local_(0), gt_angular_velocity_(0)});
                logger_->saveDataToCSV("angvel_est_true_wy.csv", "est_wy, gt_wy", log_time,
                                        std::initializer_list<double>{angular_vel_local_(1), gt_angular_velocity_(1)});
                logger_->saveDataToCSV("angvel_est_true_wz.csv", "est_wz, gt_wz", log_time,
                                        std::initializer_list<double>{angular_vel_local_(2), gt_angular_velocity_(2)});
                logger_->saveDataToCSV("angvel_error.csv", "angvel_x, angvel_y, angvel_z", log_time, angvel_error);
            }
        }

        updateLinear(xHat_.segment<3>(0), xHat_.segment<3>(3));

        auto odom = getOdomMsg();
        odom.header.stamp = time;
        odom.header.frame_id = "odom";
        odom.child_frame_id = "base";
        if (!shadow_) publishMsgs(odom);

        return rbd_state_;
    }

    void KalmanFilterEstimate::computeForwardKinematics()
    {
        const auto &model = pinocchio_interface_.getModel();
        auto &data = pinocchio_interface_.getData();
        size_t actuatedDofNum = info_.actuatedDofNum;

        vector_t qPino(info_.generalizedCoordinatesNum);
        vector_t vPino(info_.generalizedCoordinatesNum);
        qPino.setZero();
        qPino.segment<3>(3) = rbd_state_.head<3>(); // Only set orientation, let position in origin.
        qPino.tail(actuatedDofNum) = rbd_state_.segment(6, actuatedDofNum);

        vPino.setZero();
        vPino.segment<3>(3) = getEulerAnglesZyxDerivativesFromGlobalAngularVelocity<scalar_t>(
            qPino.segment<3>(3),
            rbd_state_.segment<3>(info_.generalizedCoordinatesNum));
        // Only set angular velocity, let linear velocity be zero
        vPino.tail(actuatedDofNum) = rbd_state_.segment(6 + info_.generalizedCoordinatesNum, actuatedDofNum);

        forwardKinematics(model, data, qPino, vPino);
        updateFramePlacements(model, data);
    }

    void KalmanFilterEstimate::updateGroundTruth()
    {
        const size_t num_interfaces = ctrl_component_.odom_state_interface_.size();
        if (num_interfaces < 6)
        {
            return;
        }

        // Position (indices 0-2)
        gt_position_(0) = ctrl_component_.odom_state_interface_[0].get().get_value();
        gt_position_(1) = ctrl_component_.odom_state_interface_[1].get().get_value();
        gt_position_(2) = ctrl_component_.odom_state_interface_[2].get().get_value();

        // Linear velocity (indices 3-5)
        gt_linear_velocity_(0) = ctrl_component_.odom_state_interface_[3].get().get_value();
        gt_linear_velocity_(1) = ctrl_component_.odom_state_interface_[4].get().get_value();
        gt_linear_velocity_(2) = ctrl_component_.odom_state_interface_[5].get().get_value();

        // Orientation quaternion (indices 6-9)
        if (num_interfaces > 9)
        {
            gt_orientation_.x() = ctrl_component_.odom_state_interface_[6].get().get_value();
            gt_orientation_.y() = ctrl_component_.odom_state_interface_[7].get().get_value();
            gt_orientation_.z() = ctrl_component_.odom_state_interface_[8].get().get_value();
            gt_orientation_.w() = ctrl_component_.odom_state_interface_[9].get().get_value();
            gt_orientation_.normalize();
        }

        // Angular velocity (indices 10-12)
        if (num_interfaces > 12)
        {
            gt_angular_velocity_(0) = ctrl_component_.odom_state_interface_[10].get().get_value();
            gt_angular_velocity_(1) = ctrl_component_.odom_state_interface_[11].get().get_value();
            gt_angular_velocity_(2) = ctrl_component_.odom_state_interface_[12].get().get_value();
        }
    }

    void KalmanFilterEstimate::publishGroundTruth(const rclcpp::Time &time)
    {

        nav_msgs::msg::Odometry gt_msg;
        gt_msg.header.stamp = time;
        gt_msg.header.frame_id = "world";
        gt_msg.child_frame_id = "base";

        // Position (from Gazebo WorldPose)
        gt_msg.pose.pose.position.x = gt_position_(0);
        gt_msg.pose.pose.position.y = gt_position_(1);
        gt_msg.pose.pose.position.z = gt_position_(2);

        // Orientation (from Gazebo WorldPose)
        gt_msg.pose.pose.orientation.x = gt_orientation_.x();
        gt_msg.pose.pose.orientation.y = gt_orientation_.y();
        gt_msg.pose.pose.orientation.z = gt_orientation_.z();
        gt_msg.pose.pose.orientation.w = gt_orientation_.w();

        // Linear velocity (from Gazebo WorldLinearVelocity)
        gt_msg.twist.twist.linear.x = gt_linear_velocity_(0);
        gt_msg.twist.twist.linear.y = gt_linear_velocity_(1);
        gt_msg.twist.twist.linear.z = gt_linear_velocity_(2);

        // Angular velocity (from Gazebo AngularVelocity)
        gt_msg.twist.twist.angular.x = gt_angular_velocity_(0);
        gt_msg.twist.twist.angular.y = gt_angular_velocity_(1);
        gt_msg.twist.twist.angular.z = gt_angular_velocity_(2);

        ground_truth_pub_->publish(gt_msg);
    }
    nav_msgs::msg::Odometry KalmanFilterEstimate::getGroundTruthOdomMsg()
    {
        nav_msgs::msg::Odometry odom;

        // ===================== Pose (odom 坐标系下) =====================
        // 位置: 使用 Gazebo 真值位置
        odom.pose.pose.position.x = gt_position_.x();
        odom.pose.pose.position.y = gt_position_.y();
        odom.pose.pose.position.z = gt_position_.z();

        // 姿态: 使用 IMU 融合后的四元数 (与 getOdomMsg 保持一致)
        odom.pose.pose.orientation.x = quat_.x();
        odom.pose.pose.orientation.y = quat_.y();
        odom.pose.pose.orientation.z = quat_.z();
        odom.pose.pose.orientation.w = quat_.w();

        // ===================== Twist (base 坐标系下) =====================
        // ROS Odometry 规范: twist 应在 child_frame_id (base) 坐标系下
        // 线速度: world -> body 转换 (与 getOdomMsg 保持一致)
        vector_t twist_linear = getRotationMatrixFromZyxEulerAngles(quatToZyx(quat_)).transpose() * gt_linear_velocity_;
        odom.twist.twist.linear.x = twist_linear.x();
        odom.twist.twist.linear.y = twist_linear.y();
        odom.twist.twist.linear.z = twist_linear.z();

        // 角速度: 使用 IMU 的 body 系角速度 (与 getOdomMsg 保持一致)
        odom.twist.twist.angular.x = angular_vel_local_.x();
        odom.twist.twist.angular.y = angular_vel_local_.y();
        odom.twist.twist.angular.z = angular_vel_local_.z();

        return odom;
    }

    nav_msgs::msg::Odometry KalmanFilterEstimate::getOdomMsg()
    {
        nav_msgs::msg::Odometry odom;
        odom.pose.pose.position.x = xHat_.segment<3>(0)(0);
        odom.pose.pose.position.y = xHat_.segment<3>(0)(1);
        odom.pose.pose.position.z = xHat_.segment<3>(0)(2);
        odom.pose.pose.orientation.x = quat_.x();
        odom.pose.pose.orientation.y = quat_.y();
        odom.pose.pose.orientation.z = quat_.z();
        odom.pose.pose.orientation.w = quat_.w();
        for (int i = 0; i < 3; ++i)
        {
            for (int j = 0; j < 3; ++j)
            {
                odom.pose.covariance[i * 6 + j] = p_(i, j);
                odom.pose.covariance[6 * (3 + i) + (3 + j)] = orientationCovariance_(i * 3 + j);
            }
        }
        //  The twist in this message should be specified in the coordinate frame given by the child_frame_id: "base"
        vector_t twist = getRotationMatrixFromZyxEulerAngles(quatToZyx(quat_)).transpose() * xHat_.segment<3>(3);
        odom.twist.twist.linear.x = twist.x();
        odom.twist.twist.linear.y = twist.y();
        odom.twist.twist.linear.z = twist.z();
        odom.twist.twist.angular.x = angular_vel_local_.x();
        odom.twist.twist.angular.y = angular_vel_local_.y();
        odom.twist.twist.angular.z = angular_vel_local_.z();
        for (int i = 0; i < 3; ++i)
        {
            for (int j = 0; j < 3; ++j)
            {
                odom.twist.covariance[i * 6 + j] = p_.block<3, 3>(3, 3)(i, j);
                odom.twist.covariance[6 * (3 + i) + (3 + j)] = angularVelCovariance_(i * 3 + j);
            }
        }
        return odom;
    }

    void KalmanFilterEstimate::loadSettings(const std::string &task_file, const bool verbose)
    {
        boost::property_tree::ptree pt;
        read_info(task_file, pt);
        support_.configure(pt);
        const std::string prefix = "kalmanFilter.";
        if (verbose)
        {
            std::cerr << "\n #### Kalman Filter Noise:";
            std::cerr << "\n #### =============================================================================\n";
        }

        loadData::loadPtreeValue(pt, foot_radius_, prefix + "footRadius", verbose);
        loadData::loadPtreeValue(pt, is_logger_enabled_, prefix + "is_enabled_logger", verbose);
        loadData::loadPtreeValue(pt, sim_mode_, prefix + "sim_mode", verbose);
        if (node_->has_parameter("sim_mode"))
        {
            sim_mode_ = node_->get_parameter("sim_mode").as_bool();
        }
        ground_truth_enabled_ = sim_mode_;
        loadData::loadPtreeValue(pt, imu_process_noise_position_, prefix + "imuProcessNoisePosition", verbose);
        loadData::loadPtreeValue(pt, imu_process_noise_velocity_, prefix + "imuProcessNoiseVelocity", verbose);
        loadData::loadPtreeValue(pt, footProcessNoisePosition_, prefix + "footProcessNoisePosition", verbose);
        loadData::loadPtreeValue(pt, footSensorNoisePosition_, prefix + "footSensorNoisePosition", verbose);
        loadData::loadPtreeValue(pt, footSensorNoiseVelocity_, prefix + "footSensorNoiseVelocity", verbose);
        loadData::loadPtreeValue(pt, footHeightSensorNoise_, prefix + "footHeightSensorNoise", verbose);
        loadData::loadPtreeValue(pt, high_suspect_number_, prefix + "highSuspectNumber", verbose);

        if (use_contact_estimator_ && contact_estimator_)
        {
            contact_estimator_->loadSettings(task_file, verbose);
        }
    }

    const ModeSchedule& KalmanFilterEstimate::executionModeSchedule() const
    {
        // Called on the control thread, which also owns MRT policy activation.
        // A speculative MPC schedule can be delayed or rejected at activation.
        if (mpc_mrt_interface_) {
            try { return mpc_mrt_interface_->getPolicy().modeSchedule_; }
            catch (const std::runtime_error&) {} // First policy has not activated yet.
            static const ModeSchedule initialStance({}, {STANCE});
            return initialStance;
        }
        if (reference_manager_ptr_) return reference_manager_ptr_->getModeSchedule();
        static const ModeSchedule initialStance({}, {STANCE});
        return initialStance;
    }

    void KalmanFilterEstimate::getGaitPhaseFromMPC(scalar_t current_time,
                                                   std::array<scalar_t, 4> &contact_phase,
                                                   std::array<scalar_t, 4> &swing_phase)
    {
        // 使用 -1.0 表示"不在该相位"
        contact_phase.fill(0.5); // 支撑相中间值
        swing_phase.fill(-1.0);  // -1.0 表示不在摆动相

        const auto &modeSchedule = executionModeSchedule();

        // 获取每条腿的接触相位
        const auto contactPhasePerLeg = getContactPhasePerLeg(current_time, modeSchedule);

        // 获取每条腿的摆动相位
        const auto swingPhasePerLeg = getSwingPhasePerLeg(current_time, modeSchedule);

        for (size_t i = 0; i < 4; ++i)
        {
            if (!modeSchedule.modeSequence.empty() && modeSchedule.modeAtTime(current_time)==STANCE &&
                !std::isfinite(contactPhasePerLeg[i].duration)) continue;
            contact_phase[i] = contactPhasePerLeg[i].phase;
            swing_phase[i] = swingPhasePerLeg[i].phase;
        }
    }

} // namespace legged
