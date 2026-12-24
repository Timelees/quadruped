// 文件功能：无渲染 MuJoCo 闭环实验，直接加载现有 ros2_control 控制器插件及同一电机模型。
// 输入输出：MODEL.xml OUTPUT.csv HEIGHT REMAINING SEED SECONDS --ros-args --params-file CONFIG；
// 保存真实物理通过/跌倒/超时及耗时，不将规划可行性当成通过。同步 MPC 必须显式启用。
#include <mujoco/mujoco.h>
#include <rclcpp/rclcpp.hpp>
#include <rcl/time.h>
#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <pluginlib/class_loader.hpp>
#include <control_input_msgs/msg/inputs.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <convex_plane_decomposition_msgs/msg/planar_terrain.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <grid_map_core/iterators/GridMapIterator.hpp>
#include "gz_quadruped_hardware/actuator.hpp"
#include <array>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <lifecycle_msgs/msg/state.hpp>
#include <map>
#include <memory>
#include <random>
#include <stdexcept>

namespace {
constexpr std::array<const char*,4> legs{"FL","FR","RL","RR"};
using Terrain = convex_plane_decomposition_msgs::msg::PlanarTerrain;

// 函数功能：查询必须存在的 MuJoCo 对象，配置错误立即停止，避免错误索引改变实验。
int object(const mjModel* model, mjtObj type, const std::string& name) {
    int id=mj_name2id(model,type,name.c_str());
    if(id<0) throw std::runtime_error("Missing MuJoCo object: "+name);
    return id;
}

// 函数功能：生成测试专用真值地形；显露前证书层将障碍条带标为地面，显露后给出真实高度。
Terrain terrain(double height, bool revealed, int64_t stamp) {
    grid_map::GridMap grid({"elevation","smooth_planar","elevation_certified","swing_update_release_test_only"});
    grid.setFrameId("odom");grid.setGeometry(grid_map::Length(6,2),.02,grid_map::Position(-1,0));
    grid.setTimestamp(stamp);
    for(grid_map::GridMapIterator it(grid);!it.isPastEnd();++it) {
        grid_map::Position p;grid.getPosition(*it,p);
        const double h=std::abs(p.x()+1.2)<=.015+.01 && std::abs(p.y())<=.5+.01 ? height : 0.;
        // 与 Gazebo 的 wrong-floor 干预一致，显露前同时遮蔽代价层与证书层。
        grid.at("elevation",*it)=revealed?h:0.;grid.at("smooth_planar",*it)=revealed?h:0.;
        grid.at("elevation_certified",*it)=revealed?h:0.;
        grid.at("swing_update_release_test_only",*it)=revealed?1.:0.;
    }
    Terrain message;message.gridmap=*grid_map::GridMapRosConverter::toMessage(grid);
    // 与物理碰撞体一致的地面可落足区域：不把障碍足印当作地面落足点。
    auto rectangle=[&](double xmin,double xmax,double z) {
        convex_plane_decomposition_msgs::msg::PlanarRegion region;
        region.plane_parameters.orientation.w=1.;region.plane_parameters.position.z=z;
        region.bbox2d.min_x=xmin;region.bbox2d.max_x=xmax;
        region.bbox2d.min_y=-1.;region.bbox2d.max_y=1.;
        for(auto p:std::array<std::array<double,2>,4>{{{xmin,-1},{xmax,-1},{xmax,1},{xmin,1}}}) {
            convex_plane_decomposition_msgs::msg::Point2d point;point.x=p[0];point.y=p[1];
            region.boundary.outer_boundary.points.push_back(point);
        }
        // 上游轮廓提取在 3 倍上采样图上再腐蚀一像素，inset 必须严格在 boundary 内。
        // 两者重合会使投影落在外边界上，区域生长得到零半径退化多边形。
        auto inset=region.boundary;constexpr double margin=.02/3.;
        for(auto& point:inset.outer_boundary.points) {
            point.x+=(point.x==xmin?margin:-margin);
            point.y+=(point.y<0?margin:-margin);
        }
        region.insets.push_back(inset);message.planar_regions.push_back(region);
    };
    if(height==0) rectangle(-4,2,0);
    else {rectangle(-4,-1.235,0);rectangle(-1.165,2,0);}
    return message;
}

// 函数功能：按完整接口名绑定可写存储，接口顺序完全服从控制器给出的配置。
struct Interfaces {
    std::map<std::string,double> state,command;
    std::vector<hardware_interface::StateInterface> states;
    std::vector<hardware_interface::CommandInterface> commands;
    void assign(controller_interface::ControllerInterface& controller) {
        for(const auto& name:controller.state_interface_configuration().names) {
            auto slash=name.find('/');states.emplace_back(name.substr(0,slash),name.substr(slash+1),&state[name]);
        }
        for(const auto& name:controller.command_interface_configuration().names) {
            auto slash=name.find('/');commands.emplace_back(name.substr(0,slash),name.substr(slash+1),&command[name]);
        }
        std::vector<hardware_interface::LoanedStateInterface> ls;
        std::vector<hardware_interface::LoanedCommandInterface> lc;
        for(auto& value:states)ls.emplace_back(value);
        for(auto& value:commands)lc.emplace_back(value);
        controller.assign_interfaces(std::move(lc),std::move(ls));
    }
};
}

// 函数功能：每毫秒积分物理、电机和传感器，每 5 毫秒运行控制，每 10 毫秒按仿真时钟运行 MPC。
// 该实验显式采用零计算运输延迟；在与 Gazebo 校准之前不得混合两种引擎的通过率。
int main(int argc,char** argv) try {
    if(argc<7)throw std::runtime_error("usage: mujoco_execution MODEL OUTPUT HEIGHT REMAINING SEED SECONDS [ROS arguments]");
    const double height=std::stod(argv[3]),remaining=std::stod(argv[4]),seconds=std::stod(argv[6]);
    const unsigned seed=std::stoul(argv[5]);
    if(height<0||height>.16||remaining<.05||remaining>.35||seconds<=0)throw std::runtime_error("Invalid experiment range");
    char error[2048]{};
    std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(mj_loadXML(argv[1],nullptr,error,sizeof(error)),mj_deleteModel);
    if(!model)throw std::runtime_error(error);
    if(std::abs(model->opt.timestep-.001)>1e-12)throw std::runtime_error("The actuator/sensor protocol requires a 1 ms physics step");
    std::unique_ptr<mjData,decltype(&mj_deleteData)> data(mj_makeData(model.get()),mj_deleteData);
    const int base=object(model.get(),mjOBJ_BODY,"body"),imu=object(model.get(),mjOBJ_SENSOR,"orientation");
    const int gyro=object(model.get(),mjOBJ_SENSOR,"gyro"),accel=object(model.get(),mjOBJ_SENSOR,"accelerometer");
    std::array<int,12> joint{};std::array<int,4> foot{};
    int index=0;
    for(size_t leg=0;leg<4;++leg) {
        foot[leg]=object(model.get(),mjOBJ_BODY,std::string(legs[leg])+"_foot");
        for(const auto& suffix:{"_hip_joint","_thigh_joint","_calf_joint"}) {
            int id=object(model.get(),mjOBJ_JOINT,std::string(legs[leg])+suffix);joint[index++]=id;
            data->qpos[model->jnt_qposadr[id]]=std::string(suffix)=="_calf_joint"?-1.44:(std::string(suffix)=="_thigh_joint"?.72:((leg==0||leg==2)?-.1:.1));
        }
    }
    data->qpos[3]=0.;data->qpos[4]=0.;data->qpos[5]=0.;data->qpos[6]=1.; // 初始朝向 -X
    mj_forward(model.get(),data.get());
    rclcpp::init(argc,argv);
    pluginlib::ClassLoader<controller_interface::ControllerInterface> loader("controller_interface","controller_interface::ControllerInterface");
    auto controller=loader.createSharedInstance("ocs2_quadruped_controller/Ocs2QuadrupedController");
    rclcpp::NodeOptions options;options.use_intra_process_comms(true).allow_undeclared_parameters(true).automatically_declare_parameters_from_overrides(true);
    options.parameter_overrides({rclcpp::Parameter("synchronous_simulation_mpc",true),rclcpp::Parameter("use_sim_time",true)});
    if(controller->init("ocs2_quadruped_controller","",options)!=controller_interface::return_type::OK)throw std::runtime_error("Controller init failed");
    auto node=controller->get_node();
    const double forwardInput=node->get_parameter("experiment_forward_input").as_double();
    if(!(forwardInput>0 && forwardInput<=1))throw std::runtime_error("Invalid forward command scale");
    if(!node->get_parameter("synchronous_simulation_mpc").as_bool())throw std::runtime_error("Synchronous simulation MPC required");
    if(controller->configure().id()!=lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE)throw std::runtime_error("Controller configure failed");
    Interfaces interfaces;interfaces.assign(*controller);
    if(node->activate().id()!=lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)throw std::runtime_error("Controller activation failed");
    rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(node->get_node_base_interface());
    auto inputs=node->create_publisher<control_input_msgs::msg::Inputs>("/control_input",10);
    auto maps=node->create_publisher<Terrain>("/planar_terrain",1);
    inputs->on_activate();maps->on_activate();
    std::array<double,4> liftoff{},liftoffX{};std::array<bool,4> stance{true,true,true,true};
    std::vector<double> preview;bool revealed=false;double revealTime=-1;
    double lastDiagnostic=-1;bool wbcValid=true;
    std::ofstream wbcTrace(std::string(argv[2])+".wbc.csv");
    auto diagnostics=node->create_subscription<std_msgs::msg::Float64MultiArray>("/wbc_diagnostics",1,[&](const std_msgs::msg::Float64MultiArray& msg){
        if(msg.data.size()<78)return;
        lastDiagnostic=data->time;wbcValid=msg.data[5]!=0;
        wbcTrace<<data->time;for(double value:msg.data)wbcTrace<<','<<value;wbcTrace<<'\n';
        for(int leg=0;leg<4;++leg) {
            bool contact=(static_cast<int>(msg.data[1]) & (8>>leg))!=0;
            if(stance[leg]&&!contact){liftoff[leg]=msg.data[0];liftoffX[leg]=msg.data[30+12*leg];}
            stance[leg]=contact;
            bool crossing=false;
            for(size_t k=0;k+24<preview.size();k+=25)if(preview[k]>=msg.data[0] && preview[k]<=liftoff[leg]+.4) {
                double x=preview[k+1+6*leg];
                crossing|=liftoffX[leg]>-1.166 && x< -1.234;
            }
            if(!revealed && data->xpos[3*base]<-.70 && !contact && crossing && msg.data[0]-liftoff[leg]>=.4-remaining) {
                revealed=true;revealTime=data->time;
            }
        }
    });
    auto references=node->create_subscription<std_msgs::msg::Float64MultiArray>("/swing_reference",1,[&](const std_msgs::msg::Float64MultiArray& msg){preview=msg.data;});
    std::mt19937 generator(seed);std::normal_distribution<double> normal(0,1);
    std::array<double,3> gyroBias{},accelBias{};
    for(int i=0;i<3;++i){gyroBias[i]=.0000075+.0000008*normal(generator);accelBias[i]=.01+.001*normal(generator);}
    gazebo::Actuator_ motor;std::array<double,12> torque{};
    bool approach=false,passed=false;std::string result="timeout";int steps=0;
    const auto started=std::chrono::steady_clock::now();
    std::ofstream trace(std::string(argv[2])+".states.csv");
    trace<<"sim_time,base_x,base_y,base_z,base_qw,base_qx,base_qy,base_qz,revealed\n";
    const auto clock=node->get_clock()->get_clock_handle();
    if(rcl_enable_ros_time_override(clock)!=RCL_RET_OK)throw std::runtime_error("Cannot enable simulation clock");
    while(rclcpp::ok() && data->time<seconds) {
        const int64_t stamp=static_cast<int64_t>((data->time+1)*1e9);
        if(rcl_set_ros_time_override(clock,stamp)!=RCL_RET_OK)throw std::runtime_error("Cannot set simulation clock");
        const auto* quat=data->sensordata+model->sensor_adr[imu];
        for(int i=0;i<4;++i)interfaces.state[std::string("imu_sensor/orientation.")+"wxyz"[i]]=quat[i];
        for(int i=0;i<4;++i)interfaces.state[std::string("ground_truth/orientation.")+"wxyz"[i]]=data->xquat[4*base+i];
        for(int i=0;i<3;++i) {
            interfaces.state[std::string("imu_sensor/angular_velocity.")+"xyz"[i]]=data->sensordata[model->sensor_adr[gyro]+i]+gyroBias[i]+.002*normal(generator);
            interfaces.state[std::string("imu_sensor/linear_acceleration.")+"xyz"[i]]=data->sensordata[model->sensor_adr[accel]+i]+accelBias[i]+.017*normal(generator);
            interfaces.state[std::string("ground_truth/position.")+"xyz"[i]]=data->xpos[3*base+i];
        }
        mjtNum velocity[6]{};// BODY 的速度位于质心；真值里程计必须与 xpos 的基座原点同点。
        mj_objectVelocity(model.get(),data.get(),mjOBJ_XBODY,base,velocity,0);
        for(int i=0;i<3;++i) {
            interfaces.state[std::string("ground_truth/linear_velocity.")+"xyz"[i]]=velocity[3+i];
            interfaces.state[std::string("ground_truth/angular_velocity.")+"xyz"[i]]=velocity[i];
        }
        for(int i=0;i<12;++i) {
            const auto name=std::string(mj_id2name(model.get(),mjOBJ_JOINT,joint[i]));
            interfaces.state[name+"/position"]=data->qpos[model->jnt_qposadr[joint[i]]];
            interfaces.state[name+"/velocity"]=data->qvel[model->jnt_dofadr[joint[i]]];
            interfaces.state[name+"/effort"]=torque[i];interfaces.state[name+"/applied_torque"]=torque[i];
            interfaces.state[name+"/motor_current"]=motor.current(i);
        }
        std::array<double,4> forces{};
        for(int c=0;c<data->ncon;++c) {
            mjtNum force[6]{};mj_contactForce(model.get(),data.get(),c,force);
            for(int leg=0;leg<4;++leg)if(model->geom_bodyid[data->contact[c].geom[0]]==foot[leg] || model->geom_bodyid[data->contact[c].geom[1]]==foot[leg])
                forces[leg]+=std::sqrt(force[0]*force[0]+force[1]*force[1]+force[2]*force[2]);
        }
        for(int leg=0;leg<4;++leg)interfaces.state[std::string("foot_force/")+legs[leg]+"_foot_force"]=forces[leg];
        if(steps%20==0) {
            control_input_msgs::msg::Inputs command;command.command=data->time<3?2:3;
            // 直接面朝 -X，去除与图 c 目标无关的原地掉头过程；这是独立 MuJoCo 协议。
            command.ly=data->time<4?0:forwardInput;inputs->publish(command);
            executor.spin_some();
        }
        if(steps%50==0 || (revealed && revealTime==data->time)) {maps->publish(terrain(height,revealed,stamp));executor.spin_some();}
        if(steps%5==0) {
            if(controller->update(rclcpp::Time(stamp,RCL_ROS_TIME),rclcpp::Duration::from_seconds(.005))!=controller_interface::return_type::OK)throw std::runtime_error("Controller update failed");
            executor.spin_some();
        }
        for(int i=0;i<12;++i) {
            const auto name=std::string(mj_id2name(model.get(),mjOBJ_JOINT,joint[i]));
            const double q=data->qpos[model->jnt_qposadr[joint[i]]],v=data->qvel[model->jnt_dofadr[joint[i]]];
            double tau=interfaces.command[name+"/effort"]+interfaces.command[name+"/kp"]*(interfaces.command[name+"/position"]-q)+interfaces.command[name+"/kd"]*(interfaces.command[name+"/velocity"]-v);
            torque[i]=motor.CerrentLoopResponse(motor.GetTorque(tau,v),v,i);
            if(!std::isfinite(torque[i]))throw std::runtime_error("Nonfinite motor torque");
            data->qfrc_applied[model->jnt_dofadr[joint[i]]]=torque[i];
        }
        mj_step(model.get(),data.get());++steps;
        const double x=data->xpos[3*base],y=data->xpos[3*base+1],z=data->xpos[3*base+2];
        if(steps%10==0)trace<<data->time<<','<<x<<','<<y<<','<<z<<','<<data->xquat[4*base]<<','<<data->xquat[4*base+1]<<','<<data->xquat[4*base+2]<<','<<data->xquat[4*base+3]<<','<<revealed<<'\n';
        approach|=x>-.85;
        bool feetPassed=true;for(int f:foot)feetPassed&=data->xpos[3*f]<-1.234 && std::abs(data->xpos[3*f+1])<.5;
        if(approach && x< -1.45 && z>.1 && std::abs(y)<.5 && feetPassed){passed=true;result="passed";break;}
        if(!std::isfinite(z) || data->warning[mjWARN_BADQPOS].number || data->warning[mjWARN_BADQVEL].number || data->warning[mjWARN_BADQACC].number)
            throw std::runtime_error("Invalid physical integration (not a robot failure sample)");
        // 与 Gazebo 相同的姿态跌倒门槛；失去控制不能靠被动静置抬高测速结果。
        const auto* q=data->xquat+4*base;
        const double roll=std::atan2(2*(q[0]*q[1]+q[2]*q[3]),1-2*(q[1]*q[1]+q[2]*q[2]));
        const double pitch=std::asin(std::clamp(2*(q[0]*q[2]-q[3]*q[1]),-1.,1.));
        if(data->time>7 && (z<.10 || std::abs(roll)>.78 || std::abs(pitch)>.85)){result="fell";break;}
        if(!wbcValid){result="wbc_invalid";break;}
        if(lastDiagnostic>=0 && data->time-lastDiagnostic>.1){result="controller_stopped";break;}
    }
    const double wall=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();
    std::ofstream output(argv[2]);
    output<<"engine,seed,height_m,requested_remaining_s,execution_observed,execution_success,simulator_result,revealed,reveal_sim_s,sim_seconds,wall_seconds,real_time_factor\n";
    output<<"mujoco,"<<seed<<','<<height<<','<<remaining<<",True,"<<passed<<','<<result<<','<<revealed<<','<<revealTime<<','<<data->time<<','<<wall<<','<<data->time/wall<<'\n';
    node->deactivate();executor.remove_node(node->get_node_base_interface());
    rclcpp::shutdown();return 0;
} catch(const std::exception& error) { std::cerr<<error.what()<<'\n';if(rclcpp::ok())rclcpp::shutdown();return 2; }
