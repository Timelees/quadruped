# 快速整机闭环验证

当前状态：控制器及实验包已获授权编译，完整 MPC/WBC、电机和接触动力学闭环已经运行。平地三种子均通过，独立障碍的 64 组历史条件校准已全部完成，64 次均触发显露。原图 c 保留 Gazebo 观测，两引擎单独绘制校准图，不混合分母。

## 验证的物理事件

`src/mujoco_execution.cpp` 通过 pluginlib 加载当前 `Ocs2QuadrupedController`，直接绑定原有 ros2_control 状态/命令接口。保留原 MPC、WBC、安全滤波与 `gz_quadruped_hardware/actuator.hpp` 的 TN 限幅、电流环模型。

物理积分及电机更新为 1 ms；WBC 为 5 ms；MPC 按配置的仿真时间频率执行（当前 100 Hz）。`synchronous_simulation_mpc` 默认关闭，只有新实验显式开启，同步实验不按墙钟休眠。该实验采用零计算运输延迟，因此不直接检验真实硬件的计算延迟容忍度。

通过判据沿用 Gazebo 采集的几何事件：曾进入接近区，随后机身越过障碍 0.25 m、机身高度大于 0.10 m，四足球全部越过障碍远侧并留在通道内。通过不表示之后持续稳定。跌倒、超时、WBC 不可行及控制器停机保留在分母；积分失效和程序错误不记为机器人失败。沿用 Gazebo 的 7 s 后姿态门槛：|roll| > 0.78、|pitch| > 0.85 或机身低于 0.10 m。WBC 诊断停止超过 100 ms 时记录 controller_stopped，立即结束，防止被动静置时间抬高实时倍率。

`prepare_mujoco.py` 从当前 URDF 转换质量、完整惯量、关节连接和限位、阻尼、干摩擦及碰撞几何，添加浮动基、地面和 3 cm 宽独立障碍。关闭碰撞体自动推算惯量，避免增加原模型没有的质量。接触求解器改为 MuJoCo Newton/implicitfast，因此接触刚度、摩擦响应仍需校准。

种子 `20261124+trial` 控制每毫秒的 IMU 噪声和每轮固定偏置，幅度取自当前 `gazebo.xacro`：角速度噪声标准差 0.002 rad/s，偏置均值 7.5e-6、标准差 8e-7；加速度噪声标准差 0.017 m/s²，偏置均值 0.01、标准差 0.001 m/s²。同种子在各条件中复用相同随机数序列。两引擎的随机数生成器及传感器实现不同，种子编号对应不意味着逐样本噪声完全相同。

## 与 Gazebo 的协议差异

为去掉无关启动成本，新实验直接面朝 -X，从站立进入 trot，0.25 m/s 前行，不重复原 Gazebo 的原地掉头。使用测试专用静态真值地形及两侧地面落足区域，不运行点云或平面分割；显露前高程代价层、平滑层和证书层均将障碍表示为错误地面，显露后给出真实障碍。人工落足区域的 inset 按现有轮廓提取的 2 cm/3 像素规则内缩，避免将外边界种子输入区域生长造成零半径多边形。显露仍要求机器人接近障碍、当前摆动预测跨越障碍，且经过请求相位。各轮 CSV 记录是否真的显露及真实显露时间，未触发的通过不能归因为在线修复。

这些差异意味着本实现首先是独立的快速整机闭环实验，并非已校准的 Gazebo 等价替代。应先检查站立/平地运动、8/10 cm 的同条件配对结果、机身高度及接触轨迹，再决定图 c 能否使用该引擎；若结果分布明显不同，应先定位协议、接触或控制时序差异，不能为了图形一致调整结果。

## 运行顺序

本次构建已获用户明确授权并完成；批量脚本和绘图脚本自身不执行构建。

需要构建的范围仅是 `ocs2_quadruped_controller`（同步实验开关）和 `fixed_touchdown_experience`（可选运行器），无需全工作空间构建。实验包的 CMake 参数为：

```text
-DFIXED_TOUCHDOWN_MUJOCO=ON
-DMUJOCO_ROOT=/home/lee/.local/lib/python3.10/site-packages/mujoco
```

获得授权并构建后，进入实验包，source ROS 和工作空间：

```bash
source /opt/ros/humble/setup.bash
source /home/lee/Code/quadruped_control_ws/install/setup.bash
export ROS_LOG_DIR=/tmp/fixed_touchdown_mujoco_ros
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1

# 先进行三种子平地闭环对照；不会混入障碍通过率。
/usr/bin/python3 scripts/run_mujoco_sweep.py --data data/current_20261127/mujoco_flat_control \
  --flat-control --replicates 3

# 再做一轮障碍冒烟检查；单轮通过或失败都是真实输出，不据此声称完成校准。
/usr/bin/python3 scripts/run_mujoco_sweep.py --data data/current_20261127/mujoco_calibration \
  --calibration --max-new-trials 1

# 再补齐原有 64 轮条件，用 comparison.csv 并列检查两引擎的事件。
/usr/bin/python3 scripts/run_mujoco_sweep.py --data data/current_20261127/mujoco_calibration \
  --calibration --resume

# 校准评估后才开展完整 420 轮，单独存放，不覆盖 Gazebo 原表。
/usr/bin/python3 scripts/run_mujoco_sweep.py --data data/current_20261127/mujoco_grid --replicates 10
```

主要原始数据为 `execution.csv`：包含物理事件、种子、显露、仿真/墙钟耗时、控制器/配置/运行器哈希和协议名。校准比较为 `comparison.csv`。`states/h*_t*_r*.csv` 是机身位姿原始表，供校准轨迹图读取。每轮临时模型、详细 WBC 调试表及日志保存在 `/tmp`，不放入正式 data。续采同时校验控制器、task、运行器、URDF、reference 和控制器 YAML 的哈希。

历史 Gazebo 64 轮中，42 轮没有种子及版本元数据，22 轮有记录。前者只能按条件与 trial 编号对应；绘图明确标注种子已核验的数量。不同引擎的随机数算法不同，即使编号相同，也不能声称逐时刻噪声一致。

## 已完成的验证

`test/test_mujoco_execution.py` 验证 URDF 总质量与转换模型一致（8.7234 kg）、12 个关节及四个足球半径保留、自由落体产生接触且状态有限，并检查配对统计不丢弃真实不一致。六项检查通过，包括独立正运动学核对、纯转动时基座原点/质心速度区别、已记录种子冲突拒绝和失败样本分母。真值线速度使用 `mjOBJ_XBODY`，与基座原点位置 `xpos` 同点；不能使用质心速度 `mjOBJ_BODY`。裸物理积分 10 秒约需 0.19 秒（约 52 倍实时），不包含控制器计算，也不是最终闭环加速比。

## 绘图及原始数据

```bash
/usr/bin/python3 scripts/plot_mujoco_calibration.py --data data/current_20261127 \
  --figure figure/current_20261127/calibration
# 或使用统一入口，一并重绘主图及已归档的校准图
/usr/bin/python3 scripts/run_suite.py --name current_20261127 --replot-only
```

- `calibration/mujoco_paired_calibration.{png,svg}`：相同条件/trial 编号的两引擎实际通过率，统一 0–1 色标，未观测留灰；不显示格内数字。输入两引擎 `execution.csv`，统计源表位于 `analysis/mujoco_calibration/`。
- `calibration/mujoco_closed_loop_traces.{png,svg}`：固定选择 trial=0、请求 350 ms 的平地及 2/8/10 cm 全部四条轨迹，展示机身进度和高度；圆点为显露时刻。输入逐轮 `state_file` 指向的 CSV。失败轨迹不删、不延长到成功。
- 主图 `remaining_time_feasibility` 的 c 仍读 `gazebo_grid/execution.csv`；校准结果不能无条件替换其解释。

## 2026-11-27 闭环结果

| 障碍高度 | Gazebo 历史通过 | MuJoCo 通过 |
|---|---:|---:|
| 2 cm | 14/14 | 14/14 |
| 4 cm | 14/14 | 9/14 |
| 6 cm | 13/14 | 10/14 |
| 8 cm | 4/8 | 3/8 |
| 10 cm | 0/7 | 0/7 |
| 12 cm | 1/7 | 0/7 |

相同条件/trial 编号的事件一致 48/64；其中种子元数据可核验 22/64。MuJoCo 共通过 36 次、控制器停机 25 次、跌倒 3 次，全部保留。4/6 cm 分布差异及 8 cm 的逐事件不一致表明，目前未达到替代 Gazebo 的校准条件，所以不启动 420 次正式成功率扫描，不将 MuJoCo 结果替换进图 c。

平地三轮均通过。固定接近区间 x∈[-0.7,-0.2] m 的平均机身高度：现有 Gazebo full 选例为 0.27024 m，MuJoCo 三轮为 0.27034–0.27054 m；这支持基础模型/控制接口检查，但不能证明障碍接触响应等价。

本批采用独立 ROS 域并发采样，单轮实时倍率中位数 0.249，范围 0.182–0.349，受到并发计算争用影响；不解释为单任务最优速度。完整 MPC 是主要计算开销，裸物理约 52 倍实时不代表闭环加速。历史 42 条 Gazebo 记录缺少墙钟耗时，且两种启动/地图协议不同，不能给出严格跨引擎加速倍数。

`mujoco_calibration/summary.csv` 保存逐高度样本数、通过数、显露数和实际运行耗时。`comparison.csv` 保留每个不一致事件及种子核验标记。下一步校准应对齐上游平面分割产生的落足区域和平滑代价层，再针对接触力/穿透量识别接触响应；当前手工真值区域和阶跃平滑层尚不是原感知链的等价输入。
