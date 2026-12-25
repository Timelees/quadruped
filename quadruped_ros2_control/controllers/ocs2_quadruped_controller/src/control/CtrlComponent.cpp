//
// Created by biao on 3/15/25.
//

#include <pinocchio/fwd.hpp>
#include "ocs2_quadruped_controller/control/CtrlComponent.h"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <angles/angles.h>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <cmath>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_core/cost/QuadraticStateCost.h>
#include <ocs2_core/thread_support/SetThreadPriority.h>
#include <ocs2_quadruped_controller/estimator/FromOdomTopic.h>
#include <ocs2_quadruped_controller/estimator/GroundTruth.h>
#include <ocs2_quadruped_controller/estimator/LinearKalmanFilter.h>
#include <ocs2_quadruped_controller/estimator/NonlinearFilterBase.h>

#include <ocs2_centroidal_model/CentroidalModelRbdConversions.h>
#include <ocs2_core/thread_support/ExecuteAndSleep.h>
#include <ocs2_legged_robot_ros/visualization/LeggedRobotVisualizer.h>
#include <ocs2_quadruped_controller/control/GaitManager.h>
#include <ocs2_quadruped_controller/perceptive/interface/PerceptiveLeggedInterface.h>
#include <ocs2_quadruped_controller/perceptive/interface/PerceptiveLeggedReferenceManager.h>
#include <ocs2_quadruped_controller/perceptive/synchronize/PlanarTerrainReceiver.h>
#include <ocs2_sqp/SqpMpc.h>

namespace ocs2::legged_robot
{
    CtrlComponent::CtrlComponent(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> &node,
                                 CtrlInterfaces &ctrl_interfaces, bool enable_perceptive) : node_(node), ctrl_interfaces_(ctrl_interfaces), enable_perceptive_(enable_perceptive)
    {
        robot_pkg_ = node_->get_parameter("robot_pkg").as_string();
        joint_names_ = node_->get_parameter("joints").as_string_array();
        feet_names_ = node_->get_parameter("feet").as_string_array();

        const std::string package_share_directory = ament_index_cpp::get_package_share_directory(robot_pkg_);
        urdf_file_ = package_share_directory + "/urdf/robot.urdf";
        task_file_ = package_share_directory + "/config/ocs2/task.info";
        reference_file_ = package_share_directory + "/config/ocs2/reference.info";
        gait_file_ = package_share_directory + "/config/ocs2/gait.info";

        loadData::loadCppDataType(task_file_, "legged_robot_interface.verbose", verbose_);
        swingReferencePublisher_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>("/swing_reference", 5);

        setupLeggedInterface(); // 建立机器人模型接口
        setupMpc();             // 配置MPC求解器
        setupMrt();             // 设置实时接口

        // 初始化运动学工具
        CentroidalModelPinocchioMapping pinocchio_mapping(legged_interface_->getCentroidalModelInfo());
        ee_kinematics_ = std::make_unique<PinocchioEndEffectorKinematics>(
            legged_interface_->getPinocchioInterface(), pinocchio_mapping,
            legged_interface_->modelSettings().contactNames3DoF);

        // 初始化模型转换器，
        rbd_conversions_ = std::make_unique<CentroidalModelRbdConversions>(legged_interface_->getPinocchioInterface(),
                                                                           legged_interface_->getCentroidalModelInfo());

        // Init visualizer
        visualizer_ = std::make_unique<LeggedRobotVisualizer>(
            legged_interface_->getPinocchioInterface(),
            legged_interface_->getCentroidalModelInfo(),
            *ee_kinematics_,
            node_);

        // Init observation
        observation_.state.setZero(static_cast<long>(legged_interface_->getCentroidalModelInfo().stateDim));
        observation_.input.setZero(
            static_cast<long>(legged_interface_->getCentroidalModelInfo().inputDim));
        observation_.mode = STANCE;
    }

    // 设置状态估计器
    void CtrlComponent::setupStateEstimate(const std::string &estimator_type)
    {
        if (estimator_type == "ground_truth")
        {
            estimator_ = std::make_unique<GroundTruth>(legged_interface_->getCentroidalModelInfo(),
                                                       ctrl_interfaces_,
                                                       node_);
            RCLCPP_INFO(node_->get_logger(), "Using Ground Truth Estimator");
        }
        else if (estimator_type == "linear_kalman")
        {
            auto kalman_estimator = std::make_unique<KalmanFilterEstimate>(
                legged_interface_->getPinocchioInterface(),
                legged_interface_->getCentroidalModelInfo(),
                *ee_kinematics_, ctrl_interfaces_,
                node_);
            kalman_estimator->loadSettings(task_file_, verbose_);

            // 设置 ReferenceManager 用于获取步态相位信息
            kalman_estimator->setReferenceManager(legged_interface_->getSwitchedModelReferenceManagerPtr());

            estimator_ = std::move(kalman_estimator);
            RCLCPP_INFO(node_->get_logger(), "Using Kalman Filter Estimator with MPC gait phase");
        }
        else if (estimator_type == "error_state_kalman" || estimator_type == "enhanced_eskf" ||
                 estimator_type == "invariant_ekf" || estimator_type == "invariant_ekf_mo" || estimator_type == "iterated_ekf" ||
                 estimator_type == "ukf" || estimator_type == "opeskf")
        {
            auto nonlinear_estimator = NonlinearFilterBase::create(estimator_type,
                legged_interface_->getPinocchioInterface(),
                legged_interface_->getCentroidalModelInfo(),
                *ee_kinematics_, ctrl_interfaces_,
                node_);

            nonlinear_estimator->loadSettings(task_file_, verbose_);
            nonlinear_estimator->setReferenceManager(legged_interface_->getSwitchedModelReferenceManagerPtr());
            nonlinear_estimator->setMpcMrtInterface(mpc_mrt_interface_.get());

            estimator_ = std::move(nonlinear_estimator);
            RCLCPP_INFO(node_->get_logger(), "Using %s estimator", estimator_type.c_str());
        }
        else
        { // 使用里程计话题数据
            estimator_ = std::make_unique<FromOdomTopic>(
                legged_interface_->getCentroidalModelInfo(), ctrl_interfaces_, node_);
            RCLCPP_INFO(node_->get_logger(), "Using Odom Topic Based Estimator");
        }
        observation_.time = 0;
    }

    // 状态更新
    void CtrlComponent::updateState(const rclcpp::Time &time, const rclcpp::Duration &period)
    {
        // Update State Estimation
        measured_rbd_state_ = estimator_->update(time, period);

        // 更新时间并处理偏航角连续性
        observation_.time += period.seconds();
        const scalar_t yaw_last = observation_.state(9);
        observation_.state = rbd_conversions_->computeCentroidalStateFromRbdModel(measured_rbd_state_);
        observation_.state(9) = yaw_last + angles::shortest_angular_distance(
                                               yaw_last, observation_.state(9));

        observation_.mode = estimator_->getMode();

        visualizer_->update(observation_);
        if (enable_perceptive_)
        {
            sphereVisualizationPtr_->update(observation_);
        }

        // Compute target trajectory
        // Perceptive mode already gets its height from the terrain map.
        const auto* filter = dynamic_cast<const NonlinearFilterBase*>(estimator_.get());
        target_manager_->update(observation_, !enable_perceptive_ && filter ? filter->supportOffset() : 0.);
        // Update the current state of the system
        mpc_mrt_interface_->setCurrentObservation(observation_);
        // Keep the policy aligned with simulation time when a solve overruns wall time.
        if (synchronous_simulation_mpc_ && mpc_running_ &&
            observation_.time + 1e-9 >= next_simulation_mpc_time_) {
            // Maintain the simulation-time phase across late ticks. One solve
            // per observation at most, never catch up using duplicate samples.
            const double hz = simulation_mpc_hz_;
            const double late=observation_.time-next_simulation_mpc_time_;
            next_simulation_mpc_time_+=(1.+std::floor((late+1e-9)*hz))/hz;
            try {
                advance_mpc_();
            } catch (const std::exception& e) {
                mpc_failed_=true;
                mpc_running_=false;
                RCLCPP_ERROR(node_->get_logger(), "Synchronous MPC failed: %s", e.what());
            }
        }
    }

    void CtrlComponent::init()
    {
        if (mpc_running_ == false)
        {
            // 设置目标轨迹
            const TargetTrajectories target_trajectories({observation_.time},
                                                         {observation_.state},
                                                         {observation_.input});

            // Set the first observation and command and wait for optimization to finish
            mpc_mrt_interface_->setCurrentObservation(observation_);
            mpc_mrt_interface_->getReferenceManager().setTargetTrajectories(target_trajectories);
            RCLCPP_INFO(node_->get_logger(), "Waiting for the initial policy ...");
            while (!mpc_mrt_interface_->initialPolicyReceived())
            {
                mpc_mrt_interface_->advanceMpc();
                if (!synchronous_simulation_mpc_)
                    rclcpp::WallRate(legged_interface_->mpcSettings().mrtDesiredFrequency_).sleep();
            }
            RCLCPP_INFO(node_->get_logger(), "Initial policy has been received.");

            if (synchronous_simulation_mpc_)
                next_simulation_mpc_time_ = observation_.time + 1. / simulation_mpc_hz_;
            mpc_running_ = true;
        }
    }

    // 机器人接口设置
    void CtrlComponent::setupLeggedInterface()
    {
        if (enable_perceptive_) // 感知
        {
            legged_interface_ = std::make_unique<PerceptiveLeggedInterface>(task_file_, urdf_file_, reference_file_);
        }
        else
        {
            legged_interface_ = std::make_unique<LeggedInterface>(task_file_, urdf_file_, reference_file_);
        }
        // 配置关节和足端，最优控制问题
        legged_interface_->setupJointNames(joint_names_, feet_names_);
        legged_interface_->setupOptimalControlProblem(task_file_, urdf_file_, reference_file_, verbose_);

        if (enable_perceptive_)
        {
            // 落足点可视化
            footPlacementVisualizationPtr_ = std::make_unique<FootPlacementVisualization>(
                *dynamic_cast<PerceptiveLeggedReferenceManager &>(*legged_interface_->getReferenceManagerPtr()).getConvexRegionSelectorPtr(),
                legged_interface_->getCentroidalModelInfo().numThreeDofContacts, node_);

            // 碰撞球体标记可视化
            sphereVisualizationPtr_ = std::make_unique<SphereVisualization>(
                legged_interface_->getPinocchioInterface(), legged_interface_->getCentroidalModelInfo(),
                *dynamic_cast<PerceptiveLeggedInterface &>(*legged_interface_).getPinocchioSphereInterfacePtr(), node_);

            // 地形安全走廊可视化（与规划器解耦：仅在规划器产出走廊时发布）
            terrainCorridorVisualizationPtr_ = std::make_unique<TerrainCorridorVisualization>(
                node_, legged_interface_->getCentroidalModelInfo().numThreeDofContacts);
        }
    }

    /**
     * Set up the SQP MPC, Gait Manager and Reference Manager
     */
    void CtrlComponent::setupMpc()
    {
        if (!node_->has_parameter("use_stair_trot"))
            node_->declare_parameter<bool>("use_stair_trot", false);
        const bool useStairTrot = enable_perceptive_ && node_->get_parameter("sim_mode").as_bool() &&
                                  node_->get_parameter("use_stair_trot").as_bool();
        if (!node_->has_parameter("synchronous_simulation_mpc"))
            node_->declare_parameter<bool>("synchronous_simulation_mpc", false);
        synchronous_simulation_mpc_ = node_->get_parameter("synchronous_simulation_mpc").as_bool();
        simulation_mpc_hz_ = legged_interface_->mpcSettings().mpcDesiredFrequency_;
        // Existing synchronous test harnesses select their own rate in task.info.
        if (useStairTrot && !synchronous_simulation_mpc_) {
            if (!node_->has_parameter("stair_simulation_mpc_hz"))
                node_->declare_parameter<double>("stair_simulation_mpc_hz", 0.);
            const auto hz = node_->get_parameter("stair_simulation_mpc_hz").as_double();
            if (!std::isfinite(hz) || hz < 0.)
                throw std::invalid_argument("stair_simulation_mpc_hz must be finite and nonnegative");
            if (hz > 0.) {
                synchronous_simulation_mpc_ = true;
                simulation_mpc_hz_ = hz;
            }
        }
        const auto positiveParameter = [this](const std::string& key, double fallback) {
            if (!node_->has_parameter(key)) node_->declare_parameter<double>(key, fallback);
            const double v = node_->get_parameter(key).as_double();
            if (!std::isfinite(v) || v <= 0.) throw std::invalid_argument(key + " must be finite and positive");
            return v;
        };
        auto settings = legged_interface_->mpcSettings();
        if (useStairTrot && !synchronous_simulation_mpc_) {
            settings.timeHorizon_ = positiveParameter("stair_async_horizon", settings.timeHorizon_);
            RCLCPP_INFO(node_->get_logger(), "Asynchronous stair MPC horizon %.3f s", settings.timeHorizon_);
        }
        if (useStairTrot) {
            if (!node_->has_parameter("stair_momentum_x_extra"))
                node_->declare_parameter<double>("stair_momentum_x_extra", 0.);
            const double extra = node_->get_parameter("stair_momentum_x_extra").as_double();
            if (!std::isfinite(extra) || extra < 0.)
                throw std::invalid_argument("stair_momentum_x_extra must be finite and nonnegative");
            if (extra > 0.) {
                // Normalized centroidal momentum is in world axes. X aligns
                // with roll on the straight, +X stair approach.
                const auto n = legged_interface_->getCentroidalModelInfo().stateDim;
                matrix_t weight = matrix_t::Zero(n,n);
                weight(3,3) = extra;
                legged_interface_->getOptimalControlProblem().stateCostPtr->add(
                    "stairMomentumX", std::make_unique<QuadraticStateCost>(std::move(weight)));
                RCLCPP_INFO(node_->get_logger(), "Stair MPC extra Lx weight %.1f", extra);
            }
        }
        mpc_ = std::make_shared<SqpMpc>(settings,
                                        legged_interface_->sqpSettings(),
                                        legged_interface_->getOptimalControlProblem(),
                                        legged_interface_->getInitializer());

        // Initialize the reference manager
        const auto gait_manager_ptr = std::make_shared<GaitManager>(
            ctrl_interfaces_,
            legged_interface_->getSwitchedModelReferenceManagerPtr()->getGaitSchedule());
        std::string trotName = "trot";
        if (useStairTrot) {
            if (!node_->has_parameter("stair_single_swing"))
                node_->declare_parameter<bool>("stair_single_swing", false);
            trotName = node_->get_parameter("stair_single_swing").as_bool() ? "stair_walk" : "stair_trot";
        }
        gait_manager_ptr->init(gait_file_, trotName);
        mpc_->getSolverPtr()->addSynchronizedModule(gait_manager_ptr);
        mpc_->getSolverPtr()->setReferenceManager(legged_interface_->getReferenceManagerPtr());

        target_manager_ = std::make_unique<TargetManager>(ctrl_interfaces_,
                                                          node_,
                                                          legged_interface_->getReferenceManagerPtr(),
                                                          settings.timeHorizon_,
                                                          reference_file_);
        // Perceptive mode uses the ramped-reference path (yaw-only rotation,
        // bounded acceleration, dense trajectory). Non-perceptive (blind) mode
        // keeps the original 3-point reference with full ZYX rotation.
        if (enable_perceptive_) {
            target_manager_->setUseRampedReference(true);
        }

        if (enable_perceptive_) // 地形感知
        {
            const auto planarTerrainReceiver =
                std::make_shared<PlanarTerrainReceiver>(
                    node_, dynamic_cast<PerceptiveLeggedInterface &>(*legged_interface_).getPlanarTerrainPtr(),
                    dynamic_cast<PerceptiveLeggedInterface &>(*legged_interface_).getSignedDistanceFieldPtr(),
                    "planar_terrain", "smooth_planar");
            auto& referenceManager = dynamic_cast<PerceptiveLeggedReferenceManager&>(
                *legged_interface_->getReferenceManagerPtr());
            if (useStairTrot) {
                stairTracking_ = true;
                for (const auto key : {"stair_capture_step", "stair_capture_timing", "stair_dynamic_support"})
                    if (!node_->has_parameter(key)) node_->declare_parameter<bool>(key, false);
                if (trotName == "stair_trot" && !synchronous_simulation_mpc_ &&
                    node_->get_parameter("stair_dynamic_support").as_bool()) {
                    referenceManager.balance = std::make_unique<StairBalance>();
                    RCLCPP_INFO(node_->get_logger(), "Dynamic stair support enabled");
                }
                if (referenceManager.balance || node_->get_parameter("stair_capture_step").as_bool()) {
                    referenceManager.captureTiming = node_->get_parameter("stair_capture_timing").as_bool();
                    // Dedicated Pinocchio data on the solver thread. State = [momentum/mass, q].
                    referenceManager.captureCom = [model = legged_interface_->getPinocchioInterface()]
                        (const vector_t& state) mutable -> vector3_t {
                        const vector_t q = state.tail(model.getModel().nq);
                        return pinocchio::centerOfMass(model.getModel(), model.getData(), q);
                    };
                    RCLCPP_INFO(node_->get_logger(), "Stair capture step enabled, timing=%d", referenceManager.captureTiming);
                }
                auto speed = std::make_shared<StairSpeed>();
                speed->uphill = positiveParameter("stair_up_speed", speed->uphill);
                speed->downhill = positiveParameter("stair_down_speed", speed->downhill);
                planarTerrainReceiver->setStairSpeed(speed);
                target_manager_->setStairSpeed(speed);
            }
            referenceManager.setTerrainReceiver(planarTerrainReceiver);
        }
    }

    void CtrlComponent::setupMrt()
    {
        mpc_mrt_interface_ = std::make_unique<MPC_MRT_Interface>(*mpc_);
        mpc_mrt_interface_->initRollout(&legged_interface_->getRollout());
        mpc_timer_.reset();

        advance_mpc_ = [&] {
            if (mpc_running_)
            {
                mpc_timer_.startTimer();
                mpc_mrt_interface_->advanceMpc();
                mpc_timer_.endTimer();
                if (enable_perceptive_) {
                    SystemObservation plannedObservation;
                    plannedObservation.time = mpc_->getSolverPtr()->getFinalTime() - mpc_->getTimeHorizon();
                    footPlacementVisualizationPtr_->update(plannedObservation);
                    // 走廊由参考管理器在上一轮规划中产出，这里只做发布。
                    std_msgs::msg::Header corridorHeader;
                    corridorHeader.frame_id = "odom";
                    const auto& planner = dynamic_cast<PerceptiveLeggedReferenceManager&>(
                        *legged_interface_->getReferenceManagerPtr())
                                          .getSwingTrajectoryPlanner();
                    if (swingReferencePublisher_->get_subscription_count() > 0) {
                        std_msgs::msg::Float64MultiArray reference;
                        // Sample on the MPC thread, which owns the planner. Each row:
                        // [observation time, LF p/v, RF p/v, LH p/v, RH p/v].
                        // Cover a complete .4 s trot swing plus policy delivery.
                        // A .2 s preview delays a crossing-based reveal trigger.
                        for (int sample = 0; sample <= 50; ++sample) {
                            const double t = plannedObservation.time + .01 * sample;
                            reference.data.push_back(t);
                            for (size_t leg = 0; leg < 4; ++leg) {
                                const auto p = planner->getPositionConstraint(leg, t);
                                const auto v = planner->getVelocityConstraint(leg, t);
                                reference.data.insert(reference.data.end(), p.data(), p.data() + 3);
                                reference.data.insert(reference.data.end(), v.data(), v.data() + 3);
                            }
                        }
                        swingReferencePublisher_->publish(reference);
                    }
                    const auto corridors = planner->getTerrainCorridors();
                    terrainCorridorVisualizationPtr_->update(
                        std::vector<TerrainSafetyCorridor>(corridors.begin(), corridors.end()),
                        corridorHeader);
                }
            }
        };
        if (synchronous_simulation_mpc_) {
            RCLCPP_INFO(node_->get_logger(), "MRT initialized. Synchronous simulation MPC at %.1f Hz.", simulation_mpc_hz_);
            return;
        }

        controller_running_ = true;
        mpc_thread_ = std::thread([&]
                                  {
            while (controller_running_)
            {
                try
                {
                    executeAndSleep(
                        [&]
                        {
                            advance_mpc_();
                        },
                        legged_interface_->mpcSettings().mpcDesiredFrequency_);
                }
                catch (const std::exception& e)
                {
                    mpc_failed_ = true;
                    mpc_running_ = false;
                    controller_running_ = false;
                    RCLCPP_ERROR(node_->get_logger(), "[Ocs2 MPC thread] Error : %s", e.what());
                }
            } });
        setThreadPriority(legged_interface_->sqpSettings().threadPriority, mpc_thread_);
        RCLCPP_INFO(node_->get_logger(), "MRT initialized. MPC thread started.");
    }
}
