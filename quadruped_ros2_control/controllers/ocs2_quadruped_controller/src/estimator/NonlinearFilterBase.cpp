#include "ocs2_quadruped_controller/estimator/NonlinearFilterBase.h"
#include <initializer_list>
#include <chrono>
#include "ocs2_quadruped_controller/estimator/InvariantEKF.h"
#include "ocs2_quadruped_controller/estimator/IteratedEKF.h"
#include "ocs2_quadruped_controller/estimator/UKF.h"
#include "ocs2_quadruped_controller/estimator/MeanESKF.h"
#include "ocs2_quadruped_controller/estimator/OPESKF.h"

#include <std_msgs/msg/float64_multi_array.hpp>
#include "ocs2_quadruped_controller/estimator/LinearKalmanFilter.h"
#include <pinocchio/fwd.hpp>

#include "ocs2_quadruped_controller/estimator/ErrorStateKalmanFilter.h"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/centroidal.hpp>

#include <utility>
#include <algorithm>
#include <cmath>
#include <exception>
#include <stdexcept>

#include <ocs2_centroidal_model/AccessHelperFunctions.h>
#include <ocs2_centroidal_model/ModelHelperFunctions.h>
#include <ocs2_mpc/MPC_MRT_Interface.h>
#include <ocs2_quadruped_controller/interface/SwitchedModelReferenceManager.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_robotic_tools/common/RotationDerivativesTransforms.h>
#include <ocs2_robotic_tools/common/RotationTransforms.h>

namespace
{
constexpr ocs2::scalar_t kTrotCycleDuration = 0.6;
constexpr int kTrotGaitSampleCount = 12;

// 只读控制线程已激活的策略。参考管理器的下一版相位表可能正在由 MPC 更新。
const ocs2::ModeSchedule& executionSchedule(const ocs2::MPC_MRT_Interface* mrt)
{
    static const ocs2::ModeSchedule initial_stance({}, {ocs2::legged_robot::STANCE});
    if (mrt && mrt->initialPolicyReceived())
    {
        try { return mrt->getPolicy().modeSchedule_; }
        catch (const std::runtime_error&) {} // 初始策略已接收，控制线程尚未激活。
    }
    return initial_stance;
}

bool isPureTrotGait(ocs2::scalar_t current_time, const ocs2::ModeSchedule& mode_schedule)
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
    // Simulation only. No shadow publishes odometry or changes any controller input.
    std::unique_ptr<NonlinearFilterBase> NonlinearFilterBase::create(
        const std::string& type, const PinocchioInterface& pin, const CentroidalModelInfo& info,
        const PinocchioEndEffectorKinematics& feet, CtrlInterfaces& ctrl,
        const rclcpp_lifecycle::LifecycleNode::SharedPtr& node)
    {
        std::unique_ptr<NonlinearFilterBase> filter;
        if (type=="error_state_kalman" || type=="enhanced_eskf")
            filter=std::make_unique<ErrorStateKalmanFilter>(pin,info,feet,ctrl,node);
        else if (type=="invariant_ekf") filter=std::make_unique<InvariantEKF>(pin,info,feet,ctrl,node);
        else if (type=="iterated_ekf") filter=std::make_unique<IteratedEKF>(pin,info,feet,ctrl,node);
        else if (type=="ukf") filter=std::make_unique<UKF>(pin,info,feet,ctrl,node);
        else if (type=="eskf_mean") filter=std::make_unique<MeanESKF>(pin,info,feet,ctrl,node);
        else if (type=="opeskf") filter=std::make_unique<OPESKF>(pin,info,feet,ctrl,node);
        else throw std::invalid_argument("Unknown estimator "+type);
        filter->unified_=type!="error_state_kalman";
        return filter;
    }

    struct NonlinearFilterBase::Comparison
    {
        std::unique_ptr<KalmanFilterEstimate> kf, flatKf;
        Eigen::Matrix<double,3,4> bodyFeet;
        Eigen::Matrix3d inertia;
        std::vector<std::unique_ptr<NonlinearFilterBase>> filters;
        rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr publisher;
    };

    void NonlinearFilterBase::publishComparison(const rclcpp::Time& time, const rclcpp::Duration& period)
    {
        auto& c = *comparison_;
        std_msgs::msg::Float64MultiArray packet;
        auto& data = packet.data;
        data.reserve(225);
        data.push_back(static_cast<double>(time.nanoseconds()/1000000000LL));
        data.push_back(static_cast<double>(time.nanoseconds()%1000000000LL));
        const auto append = [&](const nav_msgs::msg::Odometry& msg) {
            const auto& p = msg.pose.pose.position;
            const auto& q = msg.pose.pose.orientation;
            data.insert(data.end(), {p.x,p.y,p.z,q.x,q.y,q.z,q.w});
        };
        if (compareUnified_) {
            // Version, primary mask and confidence, linear reference, then paired shadows.
            data.push_back(36.);
            data.push_back(double(getMode()));
            for (double prob:contact_prob_) data.push_back(prob);
            c.kf->setMpcMrtInterface(mpc_mrt_interface_);
            // Measure the identical update boundary for each shadow. Exclude serialization.
            std::vector<double> elapsed;
            elapsed.reserve(1+c.filters.size());
            auto measure = [&](auto& filter) {
                const auto begin = std::chrono::steady_clock::now();
                filter.update(time,period);
                const auto end = std::chrono::steady_clock::now();
                elapsed.push_back(std::chrono::duration<double,std::micro>(end-begin).count());
            };
            measure(*c.kf);
            append(c.kf->shadowOdometry());
            for (auto& filter:c.filters) {
                filter->setMpcMrtInterface(mpc_mrt_interface_);
                measure(*filter);
                append(filter->getOdomMsg());
                data.push_back(double(filter->getMode()));
                data.push_back(double(filter->forceReady_));
                data.push_back(filter->use_sta_observer_ ? filter->kinetic_.output.norm() : 0.);
            }
            data.insert(data.end(),elapsed.begin(),elapsed.end());
            c.publisher->publish(packet);
            return;
        }
        if (supportSwitch_.record) {
            // One shared policy epoch and sensor cycle. No truth input.
            double epoch=-1.;
            if (mpc_mrt_interface_ && mpc_mrt_interface_->initialPolicyReceived()) {
                try { epoch=mpc_mrt_interface_->getCommand().mpcInitObservation_.time; }
                catch (const std::runtime_error&) {}
            }
            const auto& schedule=executionSchedule(mpc_mrt_interface_);
            data.insert(data.end(),{controller_time_,epoch,double(schedule.modeAtTime(controller_time_))});
            for (double f:supportSwitch_.load) data.push_back(f);
            auto record=[&](const auto& filter) {
                const auto& tr=filter.supportSwitch_;
                data.insert(data.end(),{double(filter.getMode()),double(tr.classified),tr.acc,tr.correction});
                for (double v:tr.speed) data.push_back(v);
                for (double v:tr.prob) data.push_back(v);
            };
            record(*this);
            for (auto& filter:c.filters) {
                filter->setMpcMrtInterface(mpc_mrt_interface_);
                filter->update(time,period);
                append(filter->getOdomMsg());
                record(*filter);
            }
            c.publisher->publish(packet);
            return;
        }
        c.kf->setMpcMrtInterface(mpc_mrt_interface_);
        c.kf->update(time, period);
        append(c.kf->shadowOdometry());
        for (auto& estimator : c.filters)
        {
            estimator->setMpcMrtInterface(mpc_mrt_interface_);
            estimator->update(time, period);
            append(estimator->getOdomMsg());
            if (paper_) continue;
            const auto& k = estimator->kinetic_;
            const auto& d = estimator->sta_observer_.getDisturbance();
            const Eigen::Vector3d a = estimator->variant_ >= 'D' ? k.output : d.segment<3>(3).eval();
            data.insert(data.end(), {a.x(),a.y(),a.z(),k.nis,k.multiplier,k.slip.norm(),
                                     k.consistency,k.wrench.norm(),double(k.learning)});
        }
        if (paper_) {
            // Synchronized replay input, column-major matrices. No truth channel.
            auto add = [&](const auto& x) { data.insert(data.end(), x.data(), x.data()+x.size()); };
            add(linear_accel_local_);
            add(angular_vel_local_);
            add(c.bodyFeet);
            for (bool contact : contact_flag_) data.push_back(contact);
            const auto& input = ctrl_component_.mpc_input_;
            const bool valid = input.size()==info_.inputDim && mpc_mrt_interface_ &&
                               mpc_mrt_interface_->initialPolicyReceived();
            for (int i=0;i<12;++i) data.push_back(valid ? input[i] : 0.);
            add(c.inertia);
            data.insert(data.end(), {info_.robotMass, double(valid)});
            add(quat_.coeffs());
            c.publisher->publish(packet);
            return;
        }
        if (c.filters.size()==12 || c.filters.size()==9) {
            for (size_t j=6;j<c.filters.size();++j) {
                const auto& m=c.filters[j]->motion_;
                data.insert(data.end(),{m.normal.head<2>().norm(),m.common.norm(),
                    *std::max_element(m.shock.begin(),m.shock.end()),m.usage});
            }
        }
        if (c.flatKf) {
            c.flatKf->setMpcMrtInterface(mpc_mrt_interface_);
            c.flatKf->update(time,period);
            append(c.flatKf->shadowOdometry());
            for (int i=0; i<4; ++i) data.push_back(terrain_.enabled ? xHat_.terrain[i] : support_.height[i]);
        }
        c.publisher->publish(packet);
    }

    NonlinearFilterBase::NonlinearFilterBase(PinocchioInterface pinocchio_interface, CentroidalModelInfo info,
                                                   const PinocchioEndEffectorKinematics &ee_kinematics,
                                                   CtrlInterfaces &ctrl_component,
                                                   const rclcpp_lifecycle::LifecycleNode::SharedPtr &node)
        : StateEstimateBase(std::move(info), ctrl_component, node),
          pinocchio_interface_(std::move(pinocchio_interface)),
          sta_pinocchio_interface_(pinocchio_interface_),
          ee_kinematics_(ee_kinematics.clone()),
          ee_frame_ids_{}
    {
        // 日志保存器初始化
        logger_ = std::make_unique<quadruped::logs::LogSave>();
        if (is_logger_enabled_)
        {
            logger_->setEnabled(true);
        }
        else
        {
            logger_->setEnabled(false);
        }

        ee_kinematics_->setPinocchioInterface(pinocchio_interface_);

        // 初始化话题发布
        initPublishers();

        // 初始化 Ground Truth 发布器 (用于与状态估计对比)
        ground_truth_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("Ground_Truth", 10);

        ground_truth_enabled_ = true; // 启用 Ground Truth 对比

        // 初始化接触估计器
        if (use_contact_estimator_)
        {
            PinocchioInterface pinocchio_interface_copy(pinocchio_interface_);
            contact_estimator_ = std::make_shared<ContactEstimator>(std::move(pinocchio_interface_copy), info_,
                                                                    ee_kinematics, ctrl_component, node);
            RCLCPP_INFO(node_->get_logger(), "ContactEstimator initialized successfully.");
        }
    }

    NonlinearFilterBase::~NonlinearFilterBase() = default;

    void NonlinearFilterBase::initEngineering()
    {
        const auto &model = pinocchio_interface_.getModel();
        const Eigen::Index nv = static_cast<Eigen::Index>(model.nv); // 广义速度维度 (18)

        // 缓存足端帧索引
        for (int i = 0; i < 4; i++)
        {
            const auto frameId = model.getFrameId(foot_frame_names_[i]);
            ee_frame_ids_[i] = frameId;
        }

        J_full_.resize(6, nv);
        J_full_.setZero();
        Jc.resize(4);
        for (auto &Ji : Jc)
        {
            Ji.resize(3, nv);
            Ji.setZero();
        }
        // 初始化 STA 观察器
        sta_prev_mpc_joint_velocities_.setZero(static_cast<Eigen::Index>(info_.actuatedDofNum));
        sta_has_prev_mpc_joint_velocities_ = false;
        terrain_.age.fill(0);
        terrain_.supportZ = terrain_.noSupport = 0.;
        configureStaObserver();
        sta_observer_.init(0.0, 0.0);
    }


    ESKFInput NonlinearFilterBase::readInput(double dt)
    {
        controller_time_ += dt;
        // 更新基础状态（关节、接触、IMU）
        updateJointStates();
        updateImu();

        // ESKF 输入
        ESKFInput in;

        in.acc = linear_accel_local_;
        in.gyro = angular_vel_local_;
        if (variant_ >= 'D')
        {
            if (use_sta_observer_) in.dist_vel = kinetic_.output;
        }
        else if (use_sta_observer_)
        {
            const STADisturbanceVec disturbance = sta_observer_.getDisturbance();
            in.dist_pos.setZero();
            in.dist_vel.setZero();
            in.dist_rot.setZero();
            if (sta_pos_params_.enable_learning)
            {
                in.dist_pos = disturbance.segment<3>(STADisturbance::POS_IDX);
            }
            if (sta_vel_params_.enable_learning)
            {
                in.dist_vel = disturbance.segment<3>(STADisturbance::VEL_IDX);
            }
            if (sta_rot_params_.enable_learning)
            {
                in.dist_rot = disturbance.segment<3>(STADisturbance::ROT_IDX);
            }
        }
        return in;
    }

    void NonlinearFilterBase::updateKinematics(const rclcpp::Time& time, const rclcpp::Duration& period)
    {
        // 运动学计算
        // qPino 布局: [position(3), orientation(3), joint_angles(12)]
        // vPino 布局: [linear_vel(3), angular_vel(3), joint_velocities(12)]
        // 使用 ESKF 姿态作为 FK 姿态源，避免 raw IMU 姿态与滤波状态混用。
        const auto &model = pinocchio_interface_.getModel();
        auto &data = pinocchio_interface_.getData();
        const Eigen::Index actuatedDofNum = static_cast<Eigen::Index>(info_.actuatedDofNum); // 12
        const Eigen::Index generalizedCoordinatesNum =
            static_cast<Eigen::Index>(info_.generalizedCoordinatesNum);
        // 构建 Pinocchio 需要的状态向量
        vector_t qPino(generalizedCoordinatesNum); // 18维
        vector_t vPino(generalizedCoordinatesNum); // 18维

        qPino.setZero();
        const vector3_t zyx_for_kinematics = quatToZyx(xHat_.q);
        const Eigen::Vector3d omega_world_for_kinematics =
            xHat_.q.toRotationMatrix() * (angular_vel_local_ - xHat_.bg);
        qPino.segment<3>(3) = zyx_for_kinematics;                           // Only set orientation, let position in origin.
        qPino.tail(actuatedDofNum) = rbd_state_.segment(6, actuatedDofNum); // 关节角度

        vPino.setZero();
        vPino.segment<3>(3) = getEulerAnglesZyxDerivativesFromGlobalAngularVelocity<scalar_t>(
            qPino.segment<3>(3),
            omega_world_for_kinematics);
        vPino.tail(actuatedDofNum) = rbd_state_.segment(6 + generalizedCoordinatesNum, actuatedDofNum); // 关节速度

        // Pinocchio 正运动学计算
        forwardKinematics(model, data, qPino, vPino);
        computeJointJacobians(model, data, qPino);
        updateFramePlacements(model, data);

        // 获取足端位置和速度, 返回从基座坐标系原点（世界系原点）到足端的向量（世界系）
        foot_pos_ = ee_kinematics_->getPosition(vector_t());
        foot_vel_ = ee_kinematics_->getVelocity(vector_t(), vector_t());

        // 足端接触雅可比矩阵提取
        for (int i = 0; i < 4; i++)
        {
            J_full_.setZero();
            const auto frameId = static_cast<pinocchio::FrameIndex>(ee_frame_ids_[i]);
            pinocchio::getFrameJacobian(model, data, frameId, pinocchio::LOCAL_WORLD_ALIGNED, J_full_);
            Jc[i] = J_full_.topRows<3>();
        }

        // Cache the beginning-of-interval geometry for the next MPC prediction.
        if (needsDynamics()) {
            const Eigen::Matrix3d rotation=xHat_.q.toRotationMatrix();
            for (int i=0;i<4;i++) modelFeet_.col(i)=rotation.transpose()*foot_pos_[i];
            pinocchio::ccrba(model,data,qPino,vPino);
            modelInertia_=rotation.transpose()*data.Ig.inertia().matrix()*rotation;
        }
        if (paper_ && !shadow_) {
            const Eigen::Matrix3d R = xHat_.q.toRotationMatrix();
            for (int i=0;i<4;++i) comparison_->bodyFeet.col(i) = R.transpose()*foot_pos_[i];
            pinocchio::ccrba(model, data, qPino, vPino);
            comparison_->inertia = R.transpose()*data.Ig.inertia().matrix()*R;
        }
        if (use_contact_estimator_ && contact_estimator_)
        {
            if ((paper_ || unified_) && shadow_) {
                contact_flag_ = contact_estimator_->getContactFlags();
                contact_prob_ = contact_estimator_->getContactProbabilities();
            } else footStateEstimation(time, period);
        }
        else
        {
            updateContact();        // 使用足端力阈值进行接触状态更新
            for (int i = 0; i < 4; ++i)
            {
                contact_prob_[i] = contact_flag_[i] ? 1.0 : 0.0;
            }
        }

    }

    void NonlinearFilterBase::updateSupport(double dt, const contact_flag_t& previous_contact,
                                             const Eigen::Vector3d& prior_acceleration)
    {
        const auto& model = pinocchio_interface_.getModel();
        auto& data = pinocchio_interface_.getData();
        if (supportSwitch_.record) supportSwitch_.acc=prior_acceleration.head<2>().norm();
        ContactMotion::Feet forces=ContactMotion::Feet::Zero();
        if (motion_.mask) {
            if (contact_estimator_) {
                const auto f=contact_estimator_->getFootForceVectors();
                for (int i=0;i<4;++i) forces.col(i)=f[i];
            }
            if (motion_.mask & 1) {
                for (int i=0;i<4;++i) {
                    if (contact_flag_[i] && previous_contact[i] && terrain_.age[i]>4 &&
                        contact_prob_[i]>=.65 && std::abs(xHat_.terrain[i])<=.025 &&
                        xHat_.f[i].allFinite()) {
                        motion_.patches.col(i)=xHat_.f[i];
                        motion_.patches(2,i)=xHat_.terrain[i];
                        motion_.ttl[i]=.28;
                    }
                }
                motion_.plane(dt);
                if (motion_.mask==31) meas_noise_fvel_=motion_.sigma(dt);
            }
        }
        KinematicSTA::Feet contactVelocity = KinematicSTA::Feet::Zero();
        Eigen::Vector4d weights = Eigen::Vector4d::Zero(), frictionUsage = Eigen::Vector4d::Zero();
        const Eigen::Matrix3d R_pred = xHat_.q.toRotationMatrix();
        for (int i = 0; i < 4; ++i)
        {
            if (!contact_flag_[i])
            {
                motion_.contact(i,dt,false,0.);
                kinetic_.slip.col(i).setZero();
                kinetic_.slipRate.col(i).setZero();
                continue;
            }
            // Sphere centre velocity = omega x (radius * support normal).
            const auto motion = pinocchio::getFrameVelocity(
                model, data, ee_frame_ids_[i], pinocchio::LOCAL_WORLD_ALIGNED);
            const vector3_t rolling = motion.angular().cross(foot_radius_*motion_.normal);
            foot_vel_[i] -= rolling;
            if (supportSwitch_.record)
                supportSwitch_.speed[i]=(xHat_.v+foot_vel_[i]).head<2>().norm();
            if (motion_.mask) motion_.contact(i,dt,true,xHat_.v.z()+foot_vel_[i].z());
            if (previous_contact[i])
            {
                if (variant_ >= 'D')
                {
                    contactVelocity.col(i) = -foot_vel_[i];
                    const double trust = contact_prob_[i];
                    if (trust >= min_contact_trust_)
                        weights[i] = trust*trust / (1. + (xHat_.v + foot_vel_[i]).squaredNorm()/.0225);
                    if (variant_ >= 'F')
                    {
                        if (contact_estimator_)
                        {
                            const auto force = contact_estimator_->getFootForceVectors()[i];
                            if (force.allFinite() && std::abs(force.z()) > 5.)
                                frictionUsage[i] = force.head<2>().norm() / (friction_ * std::abs(force.z()));
                        }
                        // Use only last tick's slip for this measurement.
                        vector3_t slip=kinetic_.slip.col(i);
                        if ((motion_.mask & 4) && motion_.age[i]>.025 && weights[i]>0.)
                            slip+=motion_.common;
                        foot_vel_[i] -= slip;
                        xHat_.f[i] += dt * slip;
                    }
                }
                xHat_.f[i] += rolling * dt;
                if ((motion_.mask & 1) && terrain_.age[i]>4)
                    xHat_.terrain[i]+=rolling.z()*dt;
                continue;
            }

            // 落足时替换上一支撑期的锚点。δf = δp - R[r_body]×δθ + R J δq。
            xHat_.f[i] = xHat_.p + foot_pos_[i];
            const int idx = ESKFNominalState::F1_IDX + 3*i;
            Eigen::Matrix<double, 3, ESKFNominalState::STATE_DIM> J;
            J.setZero();
            J.block<3,3>(0, ESKFNominalState::POS_IDX).setIdentity();
            J.block<3,3>(0, ESKFNominalState::ROT_IDX) =
                -Sophus::SO3d::hat(foot_pos_[i]) * R_pred;
            const auto cross = (J * P).eval();
            const Eigen::Matrix3d J_leg = Jc[i].middleCols<3>(6 + 3*i);
            P.middleRows<3>(idx) = cross;
            P.middleCols<3>(idx) = cross.transpose();
            P.block<3,3>(idx, idx) = cross * J.transpose()
                + meas_noise_encoder_ * meas_noise_encoder_ * J_leg * J_leg.transpose()
                + meas_noise_fpos_ * meas_noise_fpos_ * Eigen::Matrix3d::Identity();
        }

        if (variant_ >= 'D')
        {
            if (variant_ == 'G')
            {
                // Compute the wrench and centroidal momentum at the same prior.
                if (!computeStaDynamicsModel(dt).valid)
                {
                    kinetic_.momentumReady = false;
                    kinetic_.consistency = 1.;
                }
            }
            if (motion_.mask & 4)
                motion_.update(dt,xHat_.v,contactVelocity,forces,weights,friction_);
            kinetic_.update(dt, variant_, xHat_.v, prior_acceleration,
                            P.block<3,3>(ESKFNominalState::VEL_IDX, ESKFNominalState::VEL_IDX),
                            contactVelocity, weights, frictionUsage, meas_noise_fvel_,
                            sta_vel_params_.bandwidth, sta_vel_params_.max_disturbance,
                            sta_vel_params_.output_gain, sta_dist_lpf_);
        }
    }

    std::array<double,4> NonlinearFilterBase::prepareHeight()
    {
        std::array<double,4> heightScale{1.,1.,1.,1.};
        for (int i=0; i<4; ++i) {
            if (terrain_.enabled) {
                terrain_.prepare(i, contact_flag_[i], contact_prob_[i],
                    xHat_.f[i].z()-foot_radius_, support_.threshold,
                    ESKFNominalState::F1_IDX+3*i+2, xHat_.terrain[i], P);
            } else {
                heightScale[i] = support_.observe(i, contact_flag_[i],
                    xHat_.p.z() + foot_pos_[i].z() - foot_radius_, contact_prob_[i]);
            }
        }
        return heightScale;
    }

    void NonlinearFilterBase::gateTouchdown(const contact_flag_t& previous_contact,
                                            const std::array<double,4>& heightScale)
    {
        for (int i=0; i<4; ++i) {
            const int row = ESKFNominalState::MEAS_FHEIGHT_IDX + i;
            R(row,row) *= heightScale[i];
            // Skip the activation sample. Its information is already in the clone.
            if (terrain_.enabled && terrain_.age[i] <= 4) {
                y(row) = 0.;
                C.row(row).setZero();
                if (terrain_.age[i]==4) ++terrain_.age[i];
            }
        }
        for (int i = 0; i < 4; ++i)
        {
            if (contact_flag_[i] && !previous_contact[i])
            {
                // 本帧 FK 已用于初始化，避免重复计入；落足冲击时降低速度权重。
                C.middleRows<3>(ESKFNominalState::MEAS_FPOS_IDX + 3*i).setZero();
                const int v = ESKFNominalState::MEAS_FVEL_IDX + 3*i;
                R.block<3,3>(v,v) *= swing_inflate_;
            }
        }
    }

    vector_t NonlinearFilterBase::finishCycle(const rclcpp::Time& time, const rclcpp::Duration& period,
                                               const ESKFInput& in)
    {
        const double dt=period.seconds();
        const auto generalizedCoordinatesNum=info_.generalizedCoordinatesNum;
        terrain_.updateSupport(xHat_.terrain, contact_prob_, dt);

        if (variant_ == 'B' || variant_ == 'C')
        {
            const STADynamicsInput dynamics = computeStaDynamicsModel(dt);
            STAGatingInput gating = computeStaGatingInput();
            gating.dynamics_valid = dynamics.valid;
            sta_observer_.update(dt, xHat_, dynamics, gating);
        }

        if (sim_mode_)
        {
            // 从 odom_state_interface_ 读取 Gazebo 真值，用于仿真日志对比。
            updateGroundTruth();
        }

        // ==================== 把 ESKF 估计结果写回 rbd_state_ ====================
        // rbd_state_ 布局: [姿态 zyx(3) | base 位置(3) | 关节位置(12)
        //                  | base 角速度(3) | base 线速度(3) | 关节速度(12)]
        // 注意 base 角速度采用 OCS2 的 "global angular velocity"（Euler ZYX 导数变换出来的全局形式）。
        // 这里直接用 R_wb * (gyro - bg) 即可，等价但少一次中间转换。
        Eigen::Matrix3d R_wb_out = xHat_.q.toRotationMatrix();
        Eigen::Vector3d omega_body_out = in.gyro - xHat_.bg;
        Eigen::Vector3d omega_world_out = R_wb_out * omega_body_out;

        const Eigen::Vector3d p_body = xHat_.p;
        const Eigen::Vector3d v_body = xHat_.v;
        const vector3_t zyx_eskf = quatToZyx(xHat_.q);

        rbd_state_.segment<3>(0) = zyx_eskf;                                                      // 姿态(ESKF)
        rbd_state_.segment<3>(3) = p_body;                                                        // base 位置
        rbd_state_.segment<3>(generalizedCoordinatesNum) = omega_world_out;                       // base 角速度(ESKF, world)
        rbd_state_.segment<3>(generalizedCoordinatesNum + 3) = v_body;                            // base 线速度

        auto odom = getOdomMsg();
        odom.header.stamp = time;
        odom.header.frame_id = "odom";
        odom.child_frame_id = "base";
        if (!shadow_) publishMsgs(odom);
        if (comparison_) publishComparison(time, period);

        if (sim_mode_)
        {
            publishGroundTruth(time);
        }

        return rbd_state_;
    }

    NonlinearFilterBase::ForcePrediction NonlinearFilterBase::predictForce(
        const ESKFNominalState& prior, double dt) const
    {
        const Eigen::Matrix3d Rt = prior.q.toRotationMatrix().transpose();
        Eigen::Vector3d torque = Eigen::Vector3d::Zero();
        Eigen::Matrix3d jac = Eigen::Matrix3d::Zero();
        for (int i = 0; i < 4; ++i) {
            const Eigen::Vector3d force = Rt * modelForces_.col(i);
            torque += modelFeet_.col(i).cross(force);
            jac += Sophus::SO3d::hat(modelFeet_.col(i)) * Sophus::SO3d::hat(force);
        }
        const Eigen::Vector3d w = prior.omega;
        const Eigen::Matrix3d D = modelInertia_.ldlt().solve(Eigen::Matrix3d::Identity()) * dt;
        ForcePrediction result;
        result.velocity = prior.v + dt * (modelForces_.rowwise().sum() / info_.robotMass
                                          + Eigen::Vector3d(0, 0, -9.81));
        result.omega = w + D * (torque - w.cross(modelInertia_ * w));
        result.dOmegaDTheta = D * jac;
        result.dOmegaDOmega = Eigen::Matrix3d::Identity() +
            D * (Sophus::SO3d::hat(modelInertia_ * w) - Sophus::SO3d::hat(w) * modelInertia_);
        return result;
    }

    void NonlinearFilterBase::readForces()
    {
        if (needsDynamics()) {
            const auto& input=ctrl_component_.mpc_input_;
            forceReady_=input.size()==info_.inputDim && mpc_mrt_interface_ &&
                        mpc_mrt_interface_->initialPolicyReceived();
            if (forceReady_) {
                for (int j=0;j<12;++j) modelForces_.data()[j]=input[j];
                forceReady_=modelForces_.allFinite();
            }
        }
    }

    void NonlinearFilterBase::addStaNoise(StateCov& process,double dt) const
    {
        if (use_sta_observer_ && sta_use_qd_)
        {
            Eigen::Matrix<double, ESKFNominalState::STATE_DIM, STADisturbance::DISTURBANCE_DIM> Bd;
            Bd.setZero();
            STADisturbanceCov Qd;
            if (variant_ >= 'D')
            {
                Qd.setZero();
                Qd.block<3,3>(3,3).diagonal() =
                    (kinetic_.variance.array() + sta_qd_regularization_).min(sta_qd_max_).matrix();
            }
            else Qd = sta_observer_.getDisturbanceCovariance();
            if (variant_ >= 'C')
                Bd.block<3,3>(ESKFNominalState::POS_IDX, STADisturbance::VEL_IDX) =
                    0.5 * dt * dt * Eigen::Matrix3d::Identity();
            const auto disableStaCovBlock = [&](const int idx)
            {
                Qd.block<3, STADisturbance::DISTURBANCE_DIM>(idx, 0).setZero();
                Qd.block<STADisturbance::DISTURBANCE_DIM, 3>(0, idx).setZero();
            };

            if (sta_pos_params_.enable_learning)
            {
                Bd.block<3, 3>(ESKFNominalState::POS_IDX, STADisturbance::POS_IDX) = Eigen::Matrix3d::Identity() * dt;
            }
            else
            {
                disableStaCovBlock(STADisturbance::POS_IDX);
            }
            if (sta_vel_params_.enable_learning)
            {
                Bd.block<3, 3>(ESKFNominalState::VEL_IDX, STADisturbance::VEL_IDX) = Eigen::Matrix3d::Identity() * dt;
            }
            else
            {
                disableStaCovBlock(STADisturbance::VEL_IDX);
            }
            if (sta_rot_params_.enable_learning)
            {
                Bd.block<3, 3>(ESKFNominalState::ROT_IDX, STADisturbance::ROT_IDX) = Eigen::Matrix3d::Identity() * dt;
            }
            else
            {
                disableStaCovBlock(STADisturbance::ROT_IDX);
            }
            process += Bd * Qd * Bd.transpose();
        }
    }

    void NonlinearFilterBase::limitBiasVariance()
    {
        // 偏置可观测性较弱，但不要把 P 的 ba/bg 行列整体清零——那等价于
        // 把交叉协方差也抹掉，会让姿态观测 (fuseImuAttitude / 足端运动学) 失去
        // 通过 A(ROT, BG) = -I*dt 反推 bg 的能力，长期 yaw / pitch 漂移得不到修正。
        // 这里只对 ba/bg 的方差做下限/上限，防止数值爆炸或过度自信。
        const double bias_var_min = 1e-8;
        const double bias_var_max = 1.0;
        auto clampDiag = [&](int idx)
        {
            for (int i = 0; i < 3; ++i)
            {
                double &v = P(idx + i, idx + i);
                if (!std::isfinite(v) || v < bias_var_min) v = bias_var_min;
                if (v > bias_var_max) v = bias_var_max;
            }
        };
        clampDiag(ESKFNominalState::BA_IDX);
        clampDiag(ESKFNominalState::BG_IDX);

        // 确保P对称正定
        P = 0.5 * (P + P.transpose());
    }

    vector_t NonlinearFilterBase::computeStaCentroidalState(
        const vector_t& q_pino, const vector_t& v_pino,
        const Eigen::Matrix<scalar_t, 6, Eigen::Dynamic>& centroidal_momentum_matrix) const
    {
        vector_t state(static_cast<Eigen::Index>(info_.stateDim));
        state.setZero();
        centroidal_model::getNormalizedMomentum(state, info_).noalias() =
            centroidal_momentum_matrix * v_pino / static_cast<double>(info_.robotMass);
        centroidal_model::getGeneralizedCoordinates(state, info_) = q_pino;
        return state;
    }

    bool NonlinearFilterBase::computeStaMpcInput(const vector_t& current_state, vector_t& mpc_input)
    {
        if (mpc_mrt_interface_ != nullptr && mpc_mrt_interface_->initialPolicyReceived() &&
            current_state.size() == static_cast<Eigen::Index>(info_.stateDim) && current_state.allFinite())
        {
            try
            {
                // 控制器负责切换策略，估计器只读取当前策略。
                vector_t policy_state;
                size_t planned_mode = 0;
                mpc_mrt_interface_->evaluatePolicy(controller_time_, current_state, policy_state,
                                                   mpc_input, planned_mode);
                if (mpc_input.size() == static_cast<Eigen::Index>(info_.inputDim) && mpc_input.allFinite())
                {
                    return true;
                }
            }
            catch (const std::exception&)
            {
                // 回退到 StateOCS2 最近一次写入的 MPC 输入。
            }
        }

        if (ctrl_component_.mpc_input_.size() != info_.inputDim)
        {
            return false;
        }

        mpc_input.resize(static_cast<Eigen::Index>(info_.inputDim));
        for (size_t i = 0; i < info_.inputDim; ++i)
        {
            mpc_input(static_cast<Eigen::Index>(i)) = ctrl_component_.mpc_input_[i];
        }
        return mpc_input.allFinite();
    }

    STADynamicsInput NonlinearFilterBase::computeStaDynamicsModel(const double dt)
    {
        STADynamicsInput out;
        const Eigen::Matrix3d R_wb = xHat_.q.normalized().toRotationMatrix();
        out.omega_body_fallback = angular_vel_local_ - xHat_.bg;

        if (dt <= 0.0 || !std::isfinite(dt))
        {
            out.delta_theta_body.setZero();
            return out;
        }

        out.delta_theta_body = out.omega_body_fallback * dt;
        const Eigen::Index actuated_dof = static_cast<Eigen::Index>(info_.actuatedDofNum);
        const Eigen::Index generalized_dim = static_cast<Eigen::Index>(info_.generalizedCoordinatesNum);
        if (rbd_state_.size() < 2 * generalized_dim)
            return out;

        vector_t q_pino(generalized_dim);
        vector_t v_pino(generalized_dim);
        q_pino.setZero();
        v_pino.setZero();

        const vector3_t zyx = quatToZyx(xHat_.q.normalized());
        const Eigen::Vector3d omega_world = R_wb * out.omega_body_fallback;

        q_pino.head<3>() = xHat_.p;
        q_pino.segment<3>(3) = zyx;
        q_pino.tail(actuated_dof) = rbd_state_.segment(6, actuated_dof);

        v_pino.head<3>() = xHat_.v;
        v_pino.segment<3>(3) =
            getEulerAnglesZyxDerivativesFromGlobalAngularVelocity<scalar_t>(zyx, omega_world);
        v_pino.tail(actuated_dof) =
            rbd_state_.segment(6 + generalized_dim, actuated_dof);

        const auto &model = sta_pinocchio_interface_.getModel();
        auto &data = sta_pinocchio_interface_.getData();
        updateCentroidalDynamics(sta_pinocchio_interface_, info_, q_pino);
        const auto &A_centroidal = getCentroidalMomentumMatrix(sta_pinocchio_interface_);
        if (A_centroidal.rows() != 6 || A_centroidal.cols() < generalized_dim ||
            !A_centroidal.allFinite())
            return out;

        const vector_t current_centroidal_state =
            computeStaCentroidalState(q_pino, v_pino, A_centroidal);
        vector_t mpc_input;
        if (!computeStaMpcInput(current_centroidal_state, mpc_input))
            return out;

        vector_t joint_accel = vector_t::Zero(actuated_dof);
        const vector_t mpc_joint_velocities =
            centroidal_model::getJointVelocities(mpc_input, info_);
        if (sta_prev_mpc_joint_velocities_.size() != actuated_dof)
        {
            sta_prev_mpc_joint_velocities_.setZero(actuated_dof);
            sta_has_prev_mpc_joint_velocities_ = false;
        }
        if (variant_ != 'G' && sta_has_prev_mpc_joint_velocities_)
        {
            joint_accel = (mpc_joint_velocities - sta_prev_mpc_joint_velocities_) / dt;
        }
        sta_prev_mpc_joint_velocities_ = mpc_joint_velocities;
        sta_has_prev_mpc_joint_velocities_ = true;

        const Eigen::Matrix<double, 6, 6> A_base = A_centroidal.leftCols<6>();
        const Eigen::Matrix<double, 6, 6> A_base_inv =
            computeFloatingBaseCentroidalMomentumMatrixInverse(A_base);
        if (!A_base_inv.allFinite())
            return out;

        if (variant_ == 'G') pinocchio::updateFramePlacements(model, data);
        else pinocchio::dccrba(model, data, q_pino, v_pino);
        Eigen::Matrix<double, 6, 1> centroidal_momentum_rate;
        centroidal_momentum_rate << static_cast<double>(info_.robotMass) *
                                        Eigen::Vector3d(0.0, 0.0, -9.81),
            Eigen::Vector3d::Zero();

        const bool can_use_measured_contact_force =
            use_contact_estimator_ && contact_estimator_ != nullptr &&
            info_.numThreeDofContacts <= NUM_LEGS;
        const auto measured_forces =
            can_use_measured_contact_force ? contact_estimator_->getFootForceVectors()
                                           : std::array<Eigen::Vector3d, NUM_LEGS>{};

        for (size_t i = 0; i < info_.numThreeDofContacts; ++i)
        {
            Eigen::Vector3d force_world;
            bool use_measured_force = false;
            if (can_use_measured_contact_force)
            {
                const double trust = std::clamp(contact_prob_[i], 0.0, 1.0);
                if (measured_forces[i].allFinite() &&
                    (contact_flag_[i] && trust >= min_contact_trust_))
                {
                    const auto planned = centroidal_model::getContactForces(mpc_input, i, info_);
                    force_world = trust * measured_forces[i] + (1.0 - trust) * planned;
                    use_measured_force = true;
                }
            }
            if (!use_measured_force)
            {
                force_world = centroidal_model::getContactForces(mpc_input, i, info_);
            }

            const Eigen::Vector3d position_com_to_contact =
                data.oMf[info_.endEffectorFrameIndices[i]].translation() - data.com[0];
            centroidal_momentum_rate.template head<3>() += force_world;
            centroidal_momentum_rate.template tail<3>().noalias() +=
                position_com_to_contact.cross(force_world);
        }

        for (size_t i = info_.numThreeDofContacts;
             i < info_.numThreeDofContacts + info_.numSixDofContacts; ++i)
        {
            const auto force_world = centroidal_model::getContactForces(mpc_input, i, info_);
            const auto torque_world = centroidal_model::getContactTorques(mpc_input, i, info_);
            const Eigen::Vector3d position_com_to_contact =
                data.oMf[info_.endEffectorFrameIndices[i]].translation() - data.com[0];
            centroidal_momentum_rate.template head<3>() += force_world;
            centroidal_momentum_rate.template tail<3>().noalias() +=
                position_com_to_contact.cross(force_world) + torque_world;
        }

        if (variant_ == 'G')
        {
            kinetic_.updateMomentum(dt, A_centroidal * v_pino, centroidal_momentum_rate, info_.robotMass);
            out.valid = kinetic_.momentumReady;
            return out;
        }
        const auto& A_dot = data.dAg;
        centroidal_momentum_rate.noalias() -= A_dot * v_pino;
        centroidal_momentum_rate.noalias() -=
            A_centroidal.rightCols(actuated_dof) * joint_accel;

        const Eigen::Matrix<double, 6, 1> qbase_ddot =
            A_base_inv * centroidal_momentum_rate;
        if (!qbase_ddot.allFinite())
            return out;

        out.accel_world = qbase_ddot.head<3>();
        const Eigen::Vector3d angular_acc_world =
            getGlobalAngularAccelerationFromEulerAnglesZyxDerivatives<scalar_t>(
                zyx, v_pino.segment<3>(3), qbase_ddot.tail<3>());
        const Eigen::Vector3d angular_acc_body = R_wb.transpose() * angular_acc_world;

        out.delta_theta_body += 0.5 * angular_acc_body * dt * dt;
        out.valid = true;

        return out;
    }

    STAGatingInput NonlinearFilterBase::computeStaGatingInput() const
    {
        STAGatingInput gating;
        gating.allow_update = feet_world_initialized_;

        double trust_sum = 0.0;
        gating.stance_leg_count = 0;
        for (int i = 0; i < 4; ++i)
        {
            const double trust = std::clamp(contact_prob_[i], 0.0, 1.0);
            if (contact_flag_[i] && trust >= min_contact_trust_)
            {
                ++gating.stance_leg_count;
                trust_sum += trust;
            }
        }

        if (gating.stance_leg_count > 0)
        {
            gating.contact_trust = trust_sum / static_cast<double>(gating.stance_leg_count);
        }

        gating.allow_update =
            gating.allow_update && gating.stance_leg_count >= sta_min_stance_legs_ &&
            gating.contact_trust >= min_contact_trust_;

        return gating;
    }

    void NonlinearFilterBase::configureStaObserver()
    {
        sta_observer_.setChannelParameters(sta_pos_params_, sta_vel_params_, sta_rot_params_, sta_qd_window_,
                                           sta_epsilon_, sta_qd_regularization_, sta_qd_max_, sta_dist_lpf_,
                                           sta_gated_decay_);
    }

    bool NonlinearFilterBase::usableContact(int i) const
    {
        return contact_flag_[i] && (!supportSwitch_.mode || contact_prob_[i]>0.);
    }

    void NonlinearFilterBase::contactNoise()
    {
        const auto& x=xHat_;
        R.setIdentity();

        Eigen::Matrix3d Rw = x.q.toRotationMatrix(); // G: body->world
        Eigen::Matrix3d RwT = Rw.transpose();        // G^T: world->body

        Eigen::Matrix3d R_fpos = Eigen::Matrix3d::Identity() * (meas_noise_fpos_ * meas_noise_fpos_);
        Eigen::Matrix3d R_fvel = Eigen::Matrix3d::Identity() * (meas_noise_fvel_ * meas_noise_fvel_);
        double R_fheight = meas_noise_fheight_ * meas_noise_fheight_;
        Eigen::Matrix3d R_phi = Eigen::Matrix3d::Identity() * (meas_noise_encoder_ * meas_noise_encoder_);

        Eigen::Vector3d v_k = x.v; // body速度 (世界系)

        for (int i = 0; i < 4; ++i)
        {
            // 腾空时不能把四条摆动腿作为零速观测。对可疑滑移连续降权。
            const double trust = std::clamp(contact_prob_[i], 0.05, 1.0);
            const double slip = (v_k + foot_vel_[i]).norm() / std::max(0.15, 3.0 * meas_noise_fvel_);
            const double noise_scale = (1.0 + slip * slip) / (trust * trust);
            const bool isContact = usableContact(i);
            Eigen::Matrix3d R_pos_i = R_fpos;

            if (isContact) {
                // 编码器噪声传播
                Eigen::Matrix3d Jc_leg_body = RwT * Jc[i].middleCols<3>(6 + 3 * i);
                R_pos_i += Jc_leg_body * R_phi * Jc_leg_body.transpose();
                R_pos_i *= noise_scale;
                // 将 F 的切向滑移作为有方向的位置量测不确定度传播，
                // 避免滑移足的位置残差继续把姿态拉偏。
                if (variant_ >= 'F') {
                    const Eigen::Vector3d slip_body = RwT * kinetic_.slip.col(i);
                    const Eigen::Vector3d slip_position = slip_position_time_ * slip_body;
                    R_pos_i += slip_position * slip_position.transpose();
                }
            } else {
                R_pos_i *= swing_inflate_;
            }

            // ==================== 足端速度观测 ====================
            Eigen::Matrix3d R_vel_i = R_fvel;
            if (isContact) {
                R_vel_i *= noise_scale;
                // A large velocity error shared by the loaded feet after impact
                // need not be slip. Avoid locking out the first reliable velocity.
                if (supportSwitch_.mode==2 && supportSwitch_.feet[i].age>=.020 &&
                    supportSwitch_.load[i]>=15. && std::abs(v_k.z()+foot_vel_[i].z())<.15)
                    R_vel_i *= (1.+std::min(1.,slip*slip))/(1.+slip*slip);
                // Vertical impact makes the no-slip hypothesis unreliable.
                // Inflate the world tangential subspace in body coordinates.
                const double impact = terrain_.tangentInflation(v_k.z()+foot_vel_[i].z(),i)
                    + ((motion_.mask & 2) ? 3.*motion_.shock[i] : 0.);
                if (impact>0.) {
                    const Eigen::Vector3d n = RwT*motion_.normal;
                    R_vel_i += (meas_noise_fvel_*meas_noise_fvel_*noise_scale*impact) *
                        (Eigen::Matrix3d::Identity()-n*n.transpose());
                }
                if (variant_ >= 'F')
                    R_vel_i.diagonal().array() += kinetic_.slip.col(i).squaredNorm();
            } else {
                R_vel_i *= swing_inflate_;
            }

            // ==================== 足端高度观测 ====================
            double R_height_i = R_fheight;
            if (isContact) {
                R_height_i /= trust * trust;
            } else {
                R_height_i *= swing_inflate_;
            }

            // ==================== 观测噪声矩阵更新 ====================
            R.block<3, 3>(ESKFNominalState::MEAS_FPOS_IDX + 3 * i, ESKFNominalState::MEAS_FPOS_IDX + 3 * i) = R_pos_i;
            R.block<3, 3>(ESKFNominalState::MEAS_FVEL_IDX + 3 * i, ESKFNominalState::MEAS_FVEL_IDX + 3 * i) = R_vel_i;
            R(ESKFNominalState::MEAS_FHEIGHT_IDX + i, ESKFNominalState::MEAS_FHEIGHT_IDX + i) = R_height_i;
        }
    }

    void NonlinearFilterBase::footStateEstimation(const rclcpp::Time &time, const rclcpp::Duration &period)
    {
        (void)time;
        double dt = period.seconds();
        Eigen::Matrix<double, 12, 1> joint_torques;
        for (int i = 0; i < 12; ++i)
        {
            joint_torques(i) = ctrl_component_.joint_effort_state_interface_[i].get().get_value();
        }
        contact_estimator_->setJointTorques(joint_torques); // 设置关节力矩
        contact_estimator_->setRbdState(rbd_state_);        // 设置机器人状态
        contact_estimator_->updateAndComputeForce(dt);      // 更新动力学参数并计算足端力

        // 获取足端高度(坐标系方向与world对齐，值是相较于base)
        std::array<double, 4> foot_heights{};
        const vector3_t p_wb = xHat_.p; // base world position (来自 KF 估计)
        for (int i = 0; i < 4; ++i)
        {
            const scalar_t terrainHeight = 0.;  // Keep contact classification independent of the fitted anchor.
            foot_heights[i] = static_cast<double>(p_wb.z() + foot_pos_[i].z() - terrainHeight);
        }

        // 从 MPC 的 ModeSchedule 获取接触相位和摆动相位
        std::array<double, 4> contact_phase = {0.5, 0.5, 0.5, 0.5};
        std::array<double, 4> swing_phase = {-1.0, -1.0, -1.0, -1.0};
        // 与 MPC/ReferenceManager 的时间基准保持一致（使用从 0 累加的控制时间，而非 ROS 时间戳）。
        const double current_time = controller_time_;
        const auto &modeSchedule = executionSchedule(mpc_mrt_interface_);
        const bool standing = !modeSchedule.modeSequence.empty() && modeSchedule.modeAtTime(current_time) == STANCE;
        const auto contactPhasePerLeg = getContactPhasePerLeg(current_time, modeSchedule);
        const auto swingPhasePerLeg = getSwingPhasePerLeg(current_time, modeSchedule);

        for (size_t i = 0; i < 4; ++i)
        {
            // 无限长站立相没有可归一化的进度，不能将它视作离地边界。
            if (standing && !std::isfinite(contactPhasePerLeg[i].duration)) continue;
            contact_phase[i] = contactPhasePerLeg[i].phase;
            swing_phase[i] = swingPhasePerLeg[i].phase;
        }

        // 获取估计的足端力
        auto foot_forces = contact_estimator_->getFootForces();

        const bool is_trot_gait =
            isPureTrotGait(controller_time_, modeSchedule);
        contact_estimator_->setControllerTime(controller_time_);
        contact_estimator_->setTrotGaitActive(is_trot_gait);
        // 更新接触估计
        contact_estimator_->update(foot_forces, foot_heights, contact_phase, swing_phase);

        contact_prob_ = contact_estimator_->getContactProbabilities();

        // 获取接触标志并更新到状态估计
        auto contact_flags = contact_estimator_->getContactFlags();
        for (int i = 0; i < 4; ++i)
        {
            if (supportSwitch_.record || supportSwitch_.mode) {
                auto& tr=supportSwitch_;
                tr.load[i]=ctrl_component_.foot_force_state_interface_.at(i).get().get_value();
                tr.feet[i].update(dt,tr.load[i]);
                tr.speed[i]=0.;
                tr.prob[i]=contact_prob_[i];
                tr.classified=stanceLeg2ModeNumber(contact_flags);
                if (tr.mode>=3) {
                    const auto frame=pinocchio::getFrameVelocity(pinocchio_interface_.getModel(),
                        pinocchio_interface_.getData(),ee_frame_ids_[i],pinocchio::LOCAL_WORLD_ALIGNED);
                    const Eigen::Vector3d residual=xHat_.v+foot_vel_[i]-
                        frame.angular().cross(foot_radius_*motion_.normal);
                    const double trust=SupportTransition::trust(tr.mode,contact_flags[i],contact_prob_[i],
                        tr.feet[i],tr.load[i],residual.head<2>().norm(),residual.z());
                    contact_flag_[i]=trust>0.;
                    contact_prob_[i]=trust;
                    continue;
                }
                if (tr.mode) {
                    contact_flag_[i]=tr.feet[i].loaded;
                    contact_prob_[i]=tr.feet[i].confidence;
                    continue;
                }
            }
            contact_flag_[i] = contact_flags[i];
            // 起立时高度漂移可能持续压低接触概率。仅在计划四足站立且足力实测
            // 确认承重时恢复弱支撑，不改变 trot 的接触切换或无载足的判断。
            if (!paper_ && !unified_ && !compareUnified_ && standing && !contact_flag_[i] && ctrl_component_.foot_force_state_interface_.size() == 4)
            {
                const double force = ctrl_component_.foot_force_state_interface_[i].get().get_value();
                if (std::isfinite(force) && force > feet_force_threshold_)
                {
                    contact_flag_[i] = true;
                    contact_prob_[i] = 0.5;
                }
            }
        }
    }

    nav_msgs::msg::Odometry NonlinearFilterBase::getOdomMsg()
    {
        nav_msgs::msg::Odometry odom;

        odom.pose.covariance.fill(0.0);
        odom.twist.covariance.fill(0.0);

        // xHat_.p/v 在 ESKF 中统一表示 base_link 在 world 系下的位置/速度。
        Eigen::Vector3d p_body = xHat_.p;
        Eigen::Vector3d v_body = xHat_.v;

        // 角速度 (body系，去偏后)
        Eigen::Vector3d omega_body = angular_vel_local_ - xHat_.bg;

        odom.pose.pose.position.x = p_body.x();
        odom.pose.pose.position.y = p_body.y();
        odom.pose.pose.position.z = p_body.z();

        // 输出 ESKF 融合后的姿态，而不是裸 IMU 的 quat_
        const Eigen::Quaterniond q_out = xHat_.q.normalized();
        odom.pose.pose.orientation.x = q_out.x();
        odom.pose.pose.orientation.y = q_out.y();
        odom.pose.pose.orientation.z = q_out.z();
        odom.pose.pose.orientation.w = q_out.w();

        for (int i = 0; i < 3; ++i)
        {
            for (int j = 0; j < 3; ++j)
            {
                odom.pose.covariance[6 * i + j] = P(ESKFNominalState::POS_IDX + i, ESKFNominalState::POS_IDX + j);
                odom.pose.covariance[6 * (3 + i) + (3 + j)] = P(ESKFNominalState::ROT_IDX + i, ESKFNominalState::ROT_IDX + j);
            }
        }

        odom.twist.twist.linear.x = v_body.x();
        odom.twist.twist.linear.y = v_body.y();
        odom.twist.twist.linear.z = v_body.z();

        odom.twist.twist.angular.x = omega_body.x();
        odom.twist.twist.angular.y = omega_body.y();
        odom.twist.twist.angular.z = omega_body.z();

        for (int i = 0; i < 3; ++i)
        {
            for (int j = 0; j < 3; ++j)
            {
                odom.twist.covariance[6 * i + j] = P(ESKFNominalState::VEL_IDX + i, ESKFNominalState::VEL_IDX + j);
                odom.twist.covariance[6 * (3 + i) + (3 + j)] = P(ESKFNominalState::BG_IDX + i, ESKFNominalState::BG_IDX + j);
            }
        }
        return odom;
    }

    void NonlinearFilterBase::loadSettings(const std::string &task_file, const bool verbose)
    {
        boost::property_tree::ptree pt;
        read_info(task_file, pt);
        support_.configure(pt);
        terrain_.enabled = pt.get<bool>("odometry.estimateTerrain", false);
        terrain_.follow = pt.get<bool>("odometry.followSupport",false);
        terrain_.robust = pt.get<bool>("odometry.robustTouchdown",false);
        terrain_.walk = pt.get<double>("odometry.terrainWalk", .0005);
        terrain_.floorSigma = pt.get<double>("odometry.floorSigma", .0005);
        terrain_.patchSigma = pt.get<double>("odometry.patchSigma", .001);
        for (double sigma : {terrain_.walk, terrain_.floorSigma, terrain_.patchSigma})
            if (!std::isfinite(sigma) || sigma<=0.)
                throw std::invalid_argument("Invalid terrain standard deviation");
        const std::string prefix = "ErrorStateKalmanFilter.";
        if (verbose)
        {
            std::cerr << "\n #### ErrorStateKalmanFilter Noise:";
            std::cerr << "\n #### =============================================================================\n";
        }
        loadData::loadPtreeValue(pt, is_logger_enabled_, prefix + "is_enabled_logger", verbose);
        loadData::loadPtreeValue(pt, sim_mode_, prefix + "sim_mode", verbose);
        if (node_->has_parameter("sim_mode"))
        {
            sim_mode_ = node_->get_parameter("sim_mode").as_bool();
        }
        ground_truth_enabled_ = sim_mode_;
        const bool simulatedSensors = sim_mode_;

        loadData::loadPtreeValue(pt, swing_inflate_, prefix + "SwingInflate", verbose);

        loadData::loadPtreeValue(pt, proc_noise_acc_, prefix + "ProcessNoiseAcceleration", verbose);
        loadData::loadPtreeValue(pt, proc_noise_gyro_, prefix + "ProcessNoiseGyroscope", verbose);
        loadData::loadPtreeValue(pt, proc_noise_fpos_, prefix + "ProcessNoiseFootPosition", verbose);
        loadData::loadPtreeValue(pt, proc_noise_ba_, prefix + "ProcessNoiseBiasAcceleration", verbose);
        loadData::loadPtreeValue(pt, proc_noise_bg_, prefix + "ProcessNoiseBiasGyroscope", verbose);

        loadData::loadPtreeValue(pt, meas_noise_fvel_, prefix + "MeasurementNoiseFootVelocity", verbose);
        loadData::loadPtreeValue(pt, meas_noise_fpos_, prefix + "MeasurementNoiseFootPosition", verbose);
        loadData::loadPtreeValue(pt, meas_noise_fheight_, prefix + "MeasurementNoiseFootHeight", verbose);
        loadData::loadPtreeValue(pt, meas_noise_ba_, prefix + "MeasurementNoiseBiasAcceleration", verbose);
        loadData::loadPtreeValue(pt, meas_noise_bg_, prefix + "MeasurementNoiseBiasGyroscope", verbose);
        loadData::loadPtreeValue(pt, meas_noise_encoder_, prefix + "MeasurementNoiseEncoder", verbose);
        loadData::loadPtreeValue(pt, meas_noise_attitude_, prefix + "MeasurementNoiseAttitude", verbose);
        loadData::loadPtreeValue(pt, meas_noise_attitude_yaw_, prefix + "MeasurementNoiseAttitudeYaw", verbose);
        loadData::loadPtreeValue(pt, attitude_innovation_gate_, prefix + "AttitudeInnovationGate", verbose);
        loadData::loadPtreeValue(pt, slip_position_time_, prefix + "SlipPositionTime", verbose);
        loadData::loadPtreeValue(pt, foot_radius_, prefix + "FootRadius", verbose);
        loadData::loadPtreeValue(pt, min_contact_trust_, prefix + "MinContactTrust", verbose);

        loadData::loadPtreeValue(pt, use_sta_observer_, prefix + "useSTA", verbose);
        loadData::loadPtreeValue(pt, sta_qd_window_, prefix + "sta.qdWindow", verbose);
        loadData::loadPtreeValue(pt, sta_use_qd_, prefix + "sta.useDisturbanceCovariance", verbose);
        loadData::loadPtreeValue(pt, sta_epsilon_, prefix + "sta.epsilon", verbose);
        loadData::loadPtreeValue(pt, sta_qd_regularization_, prefix + "sta.qdRegularization", verbose);
        loadData::loadPtreeValue(pt, sta_qd_max_, prefix + "sta.maxCovariance", verbose);
        loadData::loadPtreeValue(pt, sta_dist_lpf_, prefix + "sta.distLpf", verbose);
        loadData::loadPtreeValue(pt, sta_gated_decay_, prefix + "sta.gatedDecay", verbose);
        loadData::loadPtreeValue(pt, sta_min_stance_legs_, prefix + "sta.minStanceLegs", verbose);

        const std::string sta_pos = prefix + "sta.pos.";
        loadData::loadPtreeValue(pt, sta_pos_params_.bandwidth, sta_pos + "bandwidth", verbose);
        loadData::loadPtreeValue(pt, sta_pos_params_.error_scale, sta_pos + "errorScale", verbose);
        loadData::loadPtreeValue(pt, sta_pos_params_.max_disturbance, sta_pos + "maxDisturbance", verbose);
        loadData::loadPtreeValue(pt, sta_pos_params_.output_gain, sta_pos + "distGain", verbose);
        loadData::loadPtreeValue(pt, sta_pos_params_.innovation_gate, sta_pos + "innovationGate", verbose);
        loadData::loadPtreeValue(pt, sta_pos_params_.enable_learning, sta_pos + "enableLearning", verbose);

        const std::string sta_vel = prefix + "sta.vel.";
        loadData::loadPtreeValue(pt, sta_vel_params_.bandwidth, sta_vel + "bandwidth", verbose);
        loadData::loadPtreeValue(pt, sta_vel_params_.error_scale, sta_vel + "errorScale", verbose);
        loadData::loadPtreeValue(pt, sta_vel_params_.max_disturbance, sta_vel + "maxDisturbance", verbose);
        loadData::loadPtreeValue(pt, sta_vel_params_.output_gain, sta_vel + "distGain", verbose);
        loadData::loadPtreeValue(pt, sta_vel_params_.innovation_gate, sta_vel + "innovationGate", verbose);
        loadData::loadPtreeValue(pt, sta_vel_params_.enable_learning, sta_vel + "enableLearning", verbose);

        const std::string sta_rot = prefix + "sta.rot.";
        loadData::loadPtreeValue(pt, sta_rot_params_.bandwidth, sta_rot + "bandwidth", verbose);
        loadData::loadPtreeValue(pt, sta_rot_params_.error_scale, sta_rot + "errorScale", verbose);
        loadData::loadPtreeValue(pt, sta_rot_params_.max_disturbance, sta_rot + "maxDisturbance", verbose);
        loadData::loadPtreeValue(pt, sta_rot_params_.output_gain, sta_rot + "distGain", verbose);
        loadData::loadPtreeValue(pt, sta_rot_params_.innovation_gate, sta_rot + "innovationGate", verbose);
        loadData::loadPtreeValue(pt, sta_rot_params_.enable_learning, sta_rot + "enableLearning", verbose);

        if (!shadow_)
        {
            const auto selected = pt.get<std::string>(prefix+"sta.variant", "B");
            if (selected.size()!=1 || selected[0]<'B' || selected[0]>'G')
                throw std::invalid_argument("sta.variant must be B through G");
            variant_ = use_sta_observer_ ? selected[0] : 'A';
        }
        else
        {
            use_sta_observer_ = variant_ != 'A';
            sim_mode_ = ground_truth_enabled_ = is_logger_enabled_ = false;
        }
        if (unified_) {
            variant_='F';
            motion_.mask=31;
            terrain_.enabled=true;
            if (!shadow_) use_sta_observer_=pt.get<bool>(prefix+"useSTA",false);
        }
        friction_ = pt.get<double>(prefix+"sta.friction", .6);
        if (variant_ >= 'C')
        {
            sta_pos_params_.enable_learning = sta_rot_params_.enable_learning = false;
            if (!sta_vel_params_.enable_learning || !(friction_>0.) ||
                !(sta_vel_params_.max_disturbance>0.) || !(sta_dist_lpf_>=0. && sta_dist_lpf_<1.))
                throw std::invalid_argument("Invalid velocity STA settings");
        }
        if (!shadow_) {
            supportSwitch_.mode=pt.get<int>("odometry.supportTransition",0);
            supportSwitch_.record=pt.get<bool>("odometry.compareTransition",false);
        }
        if (supportSwitch_.mode || supportSwitch_.record) {
            if (!sim_mode_ || variant_!='F' || !terrain_.enabled || !contact_estimator_ ||
                node_->get_parameter("foot_force_interfaces").as_string_array().size()!=4 ||
                supportSwitch_.mode<0 || supportSwitch_.mode>5)
                throw std::invalid_argument("Support transition tests require simulated F with terrain and four force interfaces");
            const auto names=node_->get_parameter("feet").as_string_array();
            for (int i=0;i<4;++i)
                if (node_->get_parameter("foot_force_interfaces").as_string_array()[i]!=names.at(i)+"_force")
                    throw std::invalid_argument("Force interface order mismatch");
            RCLCPP_INFO(node_->get_logger(),"Support transition mode=%d record=%d",supportSwitch_.mode,int(supportSwitch_.record));
        }
        if (!unified_ && !shadow_ && variant_=='F') motion_.mask=pt.get<int>("odometry.contactMotion",0);
        if (motion_.mask<0 || (motion_.mask>23 && motion_.mask!=31) || (motion_.mask && !terrain_.enabled))
            throw std::invalid_argument("Contact motion requires terrain estimation and mask 0..23 or 31");
        if (motion_.mask & 24) {
            meas_noise_attitude_*=.5;
            meas_noise_attitude_yaw_*=.5;
            if (motion_.mask==31) motion_.baseSigma=meas_noise_fvel_;
            else if (motion_.mask & 16) meas_noise_fvel_*=.7;
        }
        if (motion_.mask)
            RCLCPP_INFO(node_->get_logger(),"ESKF motion mask=%d shadow=%d",motion_.mask,int(shadow_));
        configureStaObserver();
        // Shadow mode disables publishers but retains the sensor profile.
        if (auto* op = dynamic_cast<OPESKF*>(this); op && simulatedSensors)
            op->configureImu(pt.get<double>(prefix+"opeskf.simImuPeriod",0.),
                             pt.get<double>(prefix+"opeskf.simAttitudeSigma",0.));
        if (!shadow_ && pt.get<bool>(prefix+"compareEstimators", false))
        {
            if (!sim_mode_ || (!supportSwitch_.record && variant_!='A'))
                throw std::invalid_argument("Comparison requires simulated baseline ESKF");
            compareUnified_=pt.get<bool>("odometry.compareUnified",false);
            paper_ = pt.get<bool>("odometry.comparePaper",false);
            if (paper_ && (!contact_estimator_ || supportSwitch_.mode || supportSwitch_.record || !terrain_.enabled))
                throw std::invalid_argument("Paper comparison needs ContactEstimator and joint terrain without force overrides");
            comparison_ = std::make_unique<Comparison>();
            auto& c = *comparison_;
            c.publisher = node_->create_publisher<std_msgs::msg::Float64MultiArray>("estimator_comparison", 10);
            if (compareUnified_) {
                if (paper_ || !contact_estimator_ || supportSwitch_.mode || supportSwitch_.record ||
                    !terrain_.enabled || terrain_.follow || terrain_.robust)
                    throw std::invalid_argument("Unified comparison requires plain joint terrain and ContactEstimator");
                c.kf=std::make_unique<KalmanFilterEstimate>(pinocchio_interface_,info_,*ee_kinematics_,ctrl_component_,node_);
                c.kf->loadSettings(task_file,false);
                c.kf->enableShadow();
                c.kf->shareContacts(*contact_estimator_);
                c.kf->shareImuSample(*this);
                for (auto type:{"enhanced_eskf","invariant_ekf","iterated_ekf","ukf","eskf_mean","opeskf"}) {
                    for (bool sta:{false,true}) {
                        auto f=create(type,pinocchio_interface_,info_,*ee_kinematics_,ctrl_component_,node_);
                        f->shadow_=true;
                        f->shareImuSample(*this);
                        f->variant_=sta?'F':'A';
                        f->loadSettings(task_file,false);
                        f->contact_estimator_=contact_estimator_;
                        RCLCPP_INFO(node_->get_logger(),"Unified %s STA=%d",type,int(f->use_sta_observer_));
                        c.filters.push_back(std::move(f));
                    }
                }
            } else if (supportSwitch_.record) {
                if (motion_.mask!=31 || terrain_.follow || terrain_.robust)
                    throw std::invalid_argument("Transition comparison requires plain F31");
                RCLCPP_INFO(node_->get_logger(),"Paired support transitions: 0 3 4 5");
                for (int mode : {0,3,4,5}) {
                    auto filter=std::make_unique<ErrorStateKalmanFilter>(pinocchio_interface_,info_,*ee_kinematics_,ctrl_component_,node_);
                    filter->shadow_=true;
                    filter->variant_='F';
                    filter->motion_.mask=31;
                    filter->loadSettings(task_file,false);
                    filter->supportSwitch_.mode=mode;
                    filter->supportSwitch_.record=true;
                    c.filters.push_back(std::move(filter));
                }
            } else {
                c.kf = std::make_unique<KalmanFilterEstimate>(pinocchio_interface_, info_, *ee_kinematics_, ctrl_component_, node_);
                c.kf->loadSettings(task_file, false);
                c.kf->enableShadow();
                if (paper_) c.kf->shareContacts(*contact_estimator_);
                const bool paired = pt.get<bool>("odometry.compareHeight", false);
                if (paired) {
                    if (!support_.enabled) throw std::invalid_argument("Height comparison requires localHeight");
                    c.flatKf = std::make_unique<KalmanFilterEstimate>(pinocchio_interface_, info_, *ee_kinematics_, ctrl_component_, node_);
                    c.flatKf->loadSettings(task_file,false);
                    c.flatKf->enableShadow();
                    c.flatKf->useFlatFloor();
                }
                const bool adaptiveTest=pt.get<bool>("odometry.compareAdaptive",false);
                const bool motionTest=adaptiveTest || pt.get<bool>("odometry.compareMotion",false);
                const bool impactTest = pt.get<bool>("odometry.compareImpact",false);
                if (motionTest && (impactTest || paired || !terrain_.enabled || terrain_.robust || terrain_.follow))
                    throw std::invalid_argument("Motion comparison requires plain joint terrain");
                if (impactTest && (paired || !terrain_.enabled))
                    throw std::invalid_argument("Impact comparison requires joint terrain without height comparison");
                // Extra shadow pairs share the same trajectory. Avoid comparing primary vs shadow.
                const std::string modes = paper_ ? "BCDEFGF" : adaptiveTest ? "BCDEFGFFF" : motionTest ? "BCDEFGFFFFFF" : impactTest ? "BCDEFGAAFF" : paired ? (terrain_.enabled ? "BCDEFGAFAF" : "BCDEFGAF") : "BCDEFG";
                for (char mode : modes)
                {
                    auto filter = std::make_unique<ErrorStateKalmanFilter>(pinocchio_interface_, info_, *ee_kinematics_, ctrl_component_, node_);
                    filter->shadow_ = true;
                    filter->variant_ = mode;
                    if (paper_ && c.filters.size()==6) filter->motion_.mask=31;
                    if (motionTest && c.filters.size()>=6) {
                        constexpr int masks[]={1,2,4,7,15,23};
                        constexpr int adaptiveMasks[]={15,23,31};
                        filter->motion_.mask=(adaptiveTest ? adaptiveMasks : masks)[c.filters.size()-6];
                    }
                    filter->loadSettings(task_file, false);
                    if (impactTest && c.filters.size() >= 6) {
                        filter->terrain_.robust = c.filters.size()%2 == 1;
                        RCLCPP_INFO(node_->get_logger(), "ESKF impact %c robust=%d", mode, int(filter->terrain_.robust));
                    } else if (paper_) {
                        filter->paper_ = true;
                        filter->contact_estimator_ = contact_estimator_;
                    } else if (!motionTest && c.filters.size() >= 6) {
                        filter->support_.enabled = c.filters.size() >= 8;
                        filter->terrain_.enabled = false;
                        RCLCPP_INFO(node_->get_logger(), "ESKF paired %c localHeight=%d", mode, int(filter->support_.enabled));
                    }
                    c.filters.push_back(std::move(filter));
                }
            }
        }
        if (!shadow_)
            RCLCPP_INFO(node_->get_logger(), "ESKF primary terrain state=%d", int(terrain_.enabled));
        RCLCPP_INFO(node_->get_logger(), "ESKF variant %c shadow=%d", variant_, int(shadow_));

        if (use_contact_estimator_ && contact_estimator_)
        {
            contact_estimator_->loadSettings(task_file, verbose);
        }
    }

    void NonlinearFilterBase::updateGroundTruth()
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

    void NonlinearFilterBase::publishGroundTruth(const rclcpp::Time &time)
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
}
