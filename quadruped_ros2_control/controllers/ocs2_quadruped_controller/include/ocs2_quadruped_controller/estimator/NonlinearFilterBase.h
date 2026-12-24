#pragma once

#include "StateEstimateBase.h"
#include "ContactEstimator.h"
#include "SupportHeight.h"
#include "ContactMotion.h"
#include "TerrainState.h"

#include <ocs2_centroidal_model/CentroidalModelPinocchioMapping.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematics.h>
#include <ocs2_legged_robot/gait/LegLogic.h>

#include <rclcpp/rclcpp.hpp>
#include <ocs2_core/misc/LoadData.h>
#include <nav_msgs/msg/odometry.hpp>

#include <sensor_msgs/msg/imu.hpp>

#include <memory>
#include <vector>
#include <array>
#include <optional>
#include <cstdint>
#include <string>
#include <functional>

#include <Eigen/Dense>

#include <sophus/so3.hpp>
#include "STAObserver.h"
#include "KinematicSTA.h"

#include "log_save.h"

// 前向声明
namespace ocs2::legged_robot {
    class SwitchedModelReferenceManager;
}
namespace ocs2 {
    class MPC_MRT_Interface;
}

namespace ocs2::legged_robot
{

    // 名义状态定义
    struct ESKFNominalState
    {
        Eigen::Vector3d p;    // body位置 (世界系)
        Eigen::Vector3d v;    // body速度 (世界系)
        Eigen::Quaterniond q; // body姿态 (机体系 -> 世界系 )
        Eigen::Vector3d f[4]; // 4个足端位置 (世界系)
        Eigen::Vector3d ba;   // 加速度计偏置
        Eigen::Vector3d bg;   // 陀螺仪偏置

        Eigen::Vector4d terrain = Eigen::Vector4d::Zero();

        ESKFNominalState()
        {
            p.setZero();
            v.setZero();
            q = Eigen::Quaterniond::Identity();
            for (int i = 0; i < 4; ++i)
                f[i].setZero();
            ba.setZero();
            bg.setZero();
        }

        // 状态维度定义
        static constexpr int POS_IDX = 0;
        static constexpr int VEL_IDX = 3;
        static constexpr int ROT_IDX = 6; // 误差状态中姿态转为旋转矩阵， 3*3 维
        static constexpr int F1_IDX = 9;
        static constexpr int F2_IDX = 12;
        static constexpr int F3_IDX = 15;
        static constexpr int F4_IDX = 18;
        static constexpr int BA_IDX = 21;
        static constexpr int BG_IDX = 24;

        static constexpr int HEIGHT_IDX = TerrainState::first;
        // The final angular-rate block is decoupled in legacy 31-state configurations.
        static constexpr int OMEGA_IDX = HEIGHT_IDX + 4;
        static constexpr int STATE_DIM = OMEGA_IDX + 3;
        Eigen::Vector3d omega = Eigen::Vector3d::Zero();
        static constexpr int NOMINAL_DIM = STATE_DIM + 1;
        static constexpr int PROCESS_NOISE_DIM = TerrainState::noise + 4;

        // 观测维度定义  [foot_pos(12), foot_vel(12), foot_height(4)]
        static constexpr int MEAS_FOOT_POS_DIM = 12;   // 足端位置观测维度
        static constexpr int MEAS_FOOT_VEL_DIM = 12;   // 足端速度观测维度
        static constexpr int MEAS_FOOT_HEIGHT_DIM = 4; // 足端高度观测维度
        static constexpr int MEAS_DIM = 28;            // 总观测维度

        // 观测向量索引
        static constexpr int MEAS_FPOS_IDX = 0;     // 足端位置起始索引
        static constexpr int MEAS_FVEL_IDX = 12;    // 足端速度起始索引
        static constexpr int MEAS_FHEIGHT_IDX = 24; // 足端高度起始索引
    };

    // ESKF输入结构体 (IMU 测量值 + STA 扰动)
    struct ESKFInput
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        Eigen::Vector3d acc;      // 加速度计测量 (机体系)
        Eigen::Vector3d gyro;     // 陀螺仪测量 (机体系)
        Eigen::Vector3d dist_pos; // 位置扰动 (STA)
        Eigen::Vector3d dist_vel; // 速度扰动 (STA)
        Eigen::Vector3d dist_rot; // 姿态扰动 (STA)

        ESKFInput()
        {
            acc.setZero();
            gyro.setZero();
            dist_pos.setZero();
            dist_vel.setZero();
            dist_rot.setZero();
        }
    };

    using StateVec = Eigen::Matrix<double, ESKFNominalState::STATE_DIM, 1>;
    using StateCov = Eigen::Matrix<double, ESKFNominalState::STATE_DIM, ESKFNominalState::STATE_DIM>;
    using ProcessNoiseCov = Eigen::Matrix<double, ESKFNominalState::PROCESS_NOISE_DIM, ESKFNominalState::PROCESS_NOISE_DIM>;
    using StateNoiseJacobian = Eigen::Matrix<double, ESKFNominalState::STATE_DIM, ESKFNominalState::PROCESS_NOISE_DIM>;
    using MeasVec = Eigen::Matrix<double, ESKFNominalState::MEAS_DIM, 1>;
    using MeasCov = Eigen::Matrix<double, ESKFNominalState::MEAS_DIM, ESKFNominalState::MEAS_DIM>;
    using MeasJacobian = Eigen::Matrix<double, ESKFNominalState::MEAS_DIM, ESKFNominalState::STATE_DIM>;

    /**
     * @brief 公用传感器接口、接触运动学、地形、滑移及仿真诊断。
     */
    class NonlinearFilterBase : public StateEstimateBase
    {
    public:
        NonlinearFilterBase(PinocchioInterface pinocchio_interface, CentroidalModelInfo info,
                               const PinocchioEndEffectorKinematics &ee_kinematics,
                               CtrlInterfaces &ctrl_component,
                               const rclcpp_lifecycle::LifecycleNode::SharedPtr &node);
        ~NonlinearFilterBase() override;

        vector_t update(const rclcpp::Time &time, const rclcpp::Duration &period) override = 0;

        virtual void init() = 0;
        double supportOffset() const { return terrain_.supportZ; }

        void loadSettings(const std::string &task_file, const bool verbose);

        void setReferenceManager(std::shared_ptr<SwitchedModelReferenceManager> reference_manager_ptr) {
            reference_manager_ptr_ = reference_manager_ptr;
        }

        void setMpcMrtInterface(MPC_MRT_Interface* mpc_mrt_interface) {
            mpc_mrt_interface_ = mpc_mrt_interface;
        }

        static std::unique_ptr<NonlinearFilterBase> create(
            const std::string& type, const PinocchioInterface& pin, const CentroidalModelInfo& info,
            const PinocchioEndEffectorKinematics& feet, CtrlInterfaces& ctrl,
            const rclcpp_lifecycle::LifecycleNode::SharedPtr& node);

        void useStartupHeading(const char* label = "MO") { startupLabel_ = label; }

    protected:
        // Conditional contact model. Terrain normal and the preceding slip
        // estimate are held fixed during this measurement update.
        Eigen::Vector3d velocityObservationChange(int leg, const StateVec& d) const;
        void linearizeVelocityObservation(int leg, const StateVec& d, MeasJacobian& H) const;
        std::array<Eigen::Vector3d, 4> footAngularBody_;
        bool unified_ = false;
        bool momentumEnabled_ = false;
        void computeFootForces(double dt);
        bool compareUnified_ = false;
        int headingMode_ = 0;
        // Apply after the optimal covariance update and before the reset.
        void constrainHeading(StateVec& delta, const Eigen::MatrixXd& whitenedGain,
                              bool invariantChart = false);
        int tiltMode_ = -1; // -1 legacy, 0 off, 1 independent, 2 shared IMU
        bool tiltAccepted_ = false;
        double tiltSensitivity(const Eigen::Matrix3d& projected, double variance) const;
        bool forceReady_ = false;
        Eigen::Matrix<double,3,4> modelFeet_, modelForces_;
        Eigen::Matrix3d modelInertia_;
        // Both fusion methods use the same force branch and process densities.
        struct ForcePrediction {
            Eigen::Vector3d velocity, omega;
            Eigen::Matrix3d dOmegaDTheta, dOmegaDOmega;
            static constexpr double velocityDensity2 = 1.0, omegaDensity2 = 16.0;
        };
        ForcePrediction predictForce(const ESKFNominalState& prior, double dt) const;
        bool hasForcePrediction() const { return forceReady_; }
        virtual bool needsDynamics() const { return false; }
        ESKFNominalState xHat_;                            // 滤波器状态估计值
        StateCov P = StateCov::Identity();                 // 误差协方差矩阵
        StateCov A = StateCov::Identity();                 // 状态转移矩阵
        PinocchioInterface pinocchio_interface_;
        PinocchioInterface sta_pinocchio_interface_;
        MPC_MRT_Interface* mpc_mrt_interface_ = nullptr;
        std::unique_ptr<PinocchioEndEffectorKinematics> ee_kinematics_; // 使用pinocchio接口计算运动学
        // 足端帧名称
        const std::array<std::string, 4> foot_frame_names_ = {
            "FL_foot", "FR_foot", "RL_foot", "RR_foot"
        };
        std::array<std::size_t, 4> ee_frame_ids_;  // 足端帧索引（缓存，避免在头文件包含 pinocchio）
        Eigen::Matrix<double, 6, Eigen::Dynamic> J_full_;  // 完整雅可比矩阵 (6×nv)
        std::vector<Eigen::Matrix<double, 3, Eigen::Dynamic>> Jc;                    // 足端接触雅可比矩阵 (3×nv)

        // 运动学计算的足端位置和速度（body frame）
        std::vector<vector3_t> foot_pos_;
        std::vector<vector3_t> foot_vel_;

        // body->world的姿态旋转矩阵
        Eigen::Matrix3d rotation_matrix_ = Eigen::Matrix3d::Identity();

        // imu_link->body 的变换矩阵（只有平移，没有旋转）
        Eigen::Vector3d imu_to_body_translation_{-0.033, 0.017, -0.051};        // cyberdog的imu和body的平移
        Eigen::Quaterniond imu_to_body_rotation_ = Eigen::Quaterniond::Identity();
        Eigen::Matrix3d R_imu_to_body_ = imu_to_body_rotation_.toRotationMatrix();

        // contact edge detection
        bool feet_world_initialized_ = false;
        // 接触估计器
        std::shared_ptr<ContactEstimator> contact_estimator_;
        bool use_contact_estimator_ = true;  // 是否使用接触估计器
        std::array<double, 4> contact_prob_ = {0.0, 0.0, 0.0, 0.0}; // 接触概率
        // 步态相位信息获取
        std::shared_ptr<SwitchedModelReferenceManager> reference_manager_ptr_;

        // 与 MPC/ModeSchedule 一致的控制时间
        double controller_time_ = 0.0;

        double proc_noise_acc_ = 0.017; // 加速度过程噪声
        double proc_noise_gyro_ = 0.002; // 角速度过程噪声
        double proc_noise_fpos_ = 0.05; // 足端位置过程噪声
        double proc_noise_ba_ = 0.0001; // 加速度偏置过程噪声
        double proc_noise_bg_ = 0.001; // 陀螺仪偏置过程噪声

        double meas_noise_fvel_ = 0.1;     // 足端速度测量噪声
        double meas_noise_fpos_ = 0.1;     // 足端位置测量噪声
        double meas_noise_fheight_ = 0.01; // 足端高度测量噪声
        double meas_noise_ba_ = 0.0001;    // 加速度偏置测量噪声
        double meas_noise_bg_ = 0.0001;    // 陀螺仪偏置测量噪声
        double meas_noise_encoder_ = 0.02; // 编码器测量噪声
        double meas_noise_att_tilt_ = 0.05; // Conservative six-axis AHRS tilt sigma, rad
        double opeskf_force_noise_scale_ = 10.0; // Down-weight commanded-force model uncertainty
        double slip_position_time_ = 0.02; // 滑移速度折算为位置量测不确定度的时间尺度
        double high_suspect_number = 100.0;

        // 足端参数
        double foot_radius_ = 0.019; // 足端半径，用于高度约束
        double min_contact_trust_ = 0.05; // 接触概率下限，避免观测被完全关闭
        double swing_inflate_ = 100.0; // 摆动相膨胀系数

        // STA Observer parameters
        struct Comparison;
        std::unique_ptr<Comparison> comparison_;
        void publishComparison(const rclcpp::Time& time, const rclcpp::Duration& period);
        ContactMotion motion_;
        TerrainState terrain_;
        SupportHeight support_;
        bool shadow_ = false;
        char variant_ = 'A';
        KinematicSTA kinetic_;
        double friction_ = 0.6;
        bool use_sta_observer_ = false;
        int sta_qd_window_ = 20;
        bool sta_use_qd_ = false;
        double sta_epsilon_ = 1e-6;
        double sta_qd_regularization_ = 1e-6;
        double sta_qd_max_ = 10.0;
        double sta_dist_lpf_ = 0.85;
        double sta_gated_decay_ = 0.92;
        int sta_min_stance_legs_ = 2;
        STAChannelParams sta_pos_params_{};
        STAChannelParams sta_vel_params_{};
        STAChannelParams sta_rot_params_{};

        StateVec dx;                                       // 误差状态
        ProcessNoiseCov Q = ProcessNoiseCov::Identity();   // 过程噪声协方差
        MeasVec y = MeasVec::Zero();                       // 观测残差
        MeasJacobian C = MeasJacobian::Zero();             // 观测雅可比
        MeasCov R = MeasCov::Zero();                       // 观测噪声协方差
        StateNoiseJacobian B = StateNoiseJacobian::Zero(); // 噪声雅可比矩阵 (34x28)

        void imuCorrect();  // IMU校正
        Eigen::Vector3d acc_correct;
        Eigen::Vector3d w_correct; // 角速度直接转换，无需补偿


        const char* startupLabel_ = nullptr;
        bool startupPending_ = false;
        Eigen::Matrix3d startupRotation_ = Eigen::Matrix3d::Identity();
        void applyStartupHeading();
        void initEngineering();
        ESKFInput readInput(double dt);
        void readForces();
        void addStaNoise(StateCov& process, double dt) const;
        void limitBiasVariance();
        void updateKinematics(const rclcpp::Time&, const rclcpp::Duration&);
        void updateSupport(double dt, const contact_flag_t&, const Eigen::Vector3d&);
        std::array<double,4> prepareHeight();
        void gateTouchdown(const contact_flag_t&, const std::array<double,4>&);
        vector_t finishCycle(const rclcpp::Time&, const rclcpp::Duration&, const ESKFInput&);

        /** 由 MPC 输入与 OCS2 质心动力学计算单步名义运动（与 ESKF 后验对比得到扰动） */
        STADynamicsInput computeStaDynamicsModel(double dt);
        vector_t computeStaCentroidalState(const vector_t& q_pino, const vector_t& v_pino,
                                           const Eigen::Matrix<scalar_t, 6, Eigen::Dynamic>&
                                               centroidal_momentum_matrix) const;
        bool computeStaMpcInput(const vector_t& current_state, vector_t& mpc_input);

        STAGatingInput computeStaGatingInput() const;

        void configureStaObserver();

        vector_t sta_prev_mpc_joint_velocities_;
        bool sta_has_prev_mpc_joint_velocities_ = false;


        bool usableContact(int i) const;
        double imuTiltObservationVariance() const;
        void fuseImuTilt(const std::function<void(const StateVec&)>& inject,
                         const std::function<void(const StateVec&)>& reset);
        void contactNoise();
        nav_msgs::msg::Odometry getOdomMsg();

        void footStateEstimation(const rclcpp::Time &time, const rclcpp::Duration &period);     // 足端力和接触状态估计

        // Ground Truth (从Gazebo获取真实位姿用于对比)
        void updateGroundTruth();
        void publishGroundTruth(const rclcpp::Time &time);
        rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr ground_truth_pub_;
        Eigen::Vector3d gt_position_ = Eigen::Vector3d::Zero();
        Eigen::Vector3d gt_linear_velocity_ = Eigen::Vector3d::Zero();
        Eigen::Quaterniond gt_orientation_ = Eigen::Quaterniond::Identity();
        Eigen::Vector3d gt_angular_velocity_ = Eigen::Vector3d::Zero();
        bool ground_truth_enabled_ = true; // 是否启用Ground Truth对比
        bool sim_mode_ = true;             // true:仿真，false:实机

        // STA Observer
        STAObserver sta_observer_;

        // 日志保存
        std::unique_ptr<quadruped::logs::LogSave> logger_;
        bool is_logger_enabled_ = true;

    };
}
