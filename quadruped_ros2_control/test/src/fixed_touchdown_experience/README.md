# 固定触地时刻实验包

本包调用控制器的生产 C++ 样条、在线重规划、MINVO 走廊与激活实例化实现，并驱动原 `stair10cm` Gazebo 世界。算法机制试验与整机试验独立记录。结论、逐图用途和未验收项见 [验收报告](VALIDATION.md)。

## 在 RViz 中观看实验

此前批量 Gazebo 采集使用无界面模式，`run_trial.py` 原先固定传入 `rviz:=false`。实验分为两类：机制试验/5600 格点扫描直接调用控制器算法，保存规划与认证结果；Gazebo 试验自动驱动机器人往返，记录触地、实际足端位姿、WBC、参考轨迹和重规划日志。离线成功率不等于机器人成功率。

### 观看新的 Gazebo 实验

在工作区根目录执行以下命令，无须为 Python/配置修改构建；需要此前已构建的控制器和 ROS 环境。输出名称必须是新的。关闭 RViz 不会中断采集，Ctrl+C 在启动终端结束整个试验；试验完成后自动关闭本轮 RViz 和 Gazebo。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
EXP=src/quadruped_ros2_control/test/src/fixed_touchdown_experience
python3 "$EXP/scripts/run_experiment.py"   --output "$EXP/data/my_rviz/h12_0" --height .12   --seconds 65 --domain 171 --rviz
```

`--height .10/.12/.14` 选择障碍高度，`--passes 3` 可往返采集，默认速度 0.25 m/s。这个入口仍执行同一套采集和隔离参数逻辑，仅开启可视化，不修改算法或放宽成功条件。默认使用感知地图；真值高度层诊断必须显式传入 `--reveal --truth-map --map-visible-from-start`，画面和 manifest 会标明来源。

RViz 默认 Fixed Frame 为 `odom`，可看到机器人、四腿参考轨迹、感知地图以及 `/terrain_safety_corridor`。新增 `/fixed_touchdown/trial_status` 文本位于障碍上方，显示最近一条在线重规划决策和拒绝原因；`CANDIDATE ADMITTED` 仅指规划候选，只有 `APPLIED at control boundary` 表示实际控制边界应用。文字保留最近事件，当前动作结合机器人和轨迹观察；无在线日志时明确显示等待，不能把它解读为所有未来摆动规划均未运行。显示选项过多时可先关闭点云和 signedDistanceField。

### 慢放已采集的机制实验

这个入口读取真实保存的算法输出，不重新求解，不是机器人执行录像。默认循环慢放，可随时 Ctrl+C；不需要 Gazebo。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
EXP=src/quadruped_ros2_control/test/src/fixed_touchdown_experience
ROS_DOMAIN_ID=172 python3 "$EXP/scripts/replay_rviz.py"   --events "$EXP/data/protocol_20261122_matched/mechanism/mechanism_events.jsonl"   --height .12 --index 3 --speed .05 --rviz
```

蓝色虚线为旧参考，橙色为已实例化的新参考，红色为沿参考运动的名义足端球；小蓝点和绿点分别标出发现与激活位置。障碍在记录的发现时刻显现，新参考在记录的激活时刻显示。球心按控制器定义从接触参考上移一个足端半径。顶部显示发现前/发现后/更新参考阶段及固定触地时刻。`--index` 按该高度在原始文件中的顺序选择事件，不按效果筛选；部分事件发现与激活相同，不存在中间等待阶段。`--speed .05` 把 0.4 s 摆动放慢到约 8 s，`--cycles 1` 仅播放一次。此入口不重放 WBC/HOCBF 或实测足端运动，也不发布 `/clock`，请与实时仿真使用不同 ROS_DOMAIN_ID。

## 构建与环境

从工作区根目录执行；仅在需要构建时运行下面的构建命令。构建与 Gazebo 仿真互斥，不修改用户的默认 task/gait/world 文件。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 \
  nice -n 10 colcon build --executor sequential --parallel-workers 1 \
  --packages-select ocs2_quadruped_controller fixed_touchdown_experience \
  --allow-overriding ocs2_quadruped_controller
source install/setup.bash
```

`src/fixed_touchdown_experience` 是本包的 colcon 发现软链接。Gazebo 驱动复用同级 `terrainSafetyCorridor_test` 的采集、真值及生命周期脚本。ROS2/Gazebo 依赖沿用 QUICK_START，绘图和机制复核使用 NumPy、Matplotlib，WBC 多面体分析使用 SciPy。绘图对齐检查使用 nature-figure skill，可通过 `NATURE_FIGURE_SKILL` 指定其根目录。PDF 碰撞审查另需 PyMuPDF。

## 生产算法机制试验

```bash
EXP=src/quadruped_ros2_control/test/src/fixed_touchdown_experience
TASK=src/quadruped_ros2_control/descriptions/cyberdog_description/config/ocs2/task.info
ros2 run fixed_touchdown_experience mechanism_experiment "$EXP/data/my_mechanism" "$TASK"
ros2 run fixed_touchdown_experience verify_data.py "$EXP/data/my_mechanism"
```

以新目录保存 84 个条件，由 10、12、14 cm 障碍高度、7 个发现时刻和 4 个交付延迟组成。参考轨迹的摆动区间为 `[0,0.4]` s，X 从 0 到 0.20 m，Y 为 0。障碍中心 x=0.15 m，宽 0.03 m、长 1 m。调用控制器的配置加载器，读取走廊、重规划和求解约束。末尾的可选参数可在 0.08–0.16 m 范围内改变障碍中心，便于记录位置敏感性。

机制试验把旧参考 p/v/a 作为给定的激活状态。轨迹 CSV、接受实例 JSONL 及全部拒绝状态分别保存。`verify_data.py` 用 NumPy 复算样条、终点残差和 MINVO 平面约束。整机执行与触地时间来自下节的 Gazebo 采集。

## Gazebo 单障碍试验

```bash
# 每次使用新前缀；脚本拒绝覆盖已有结果。
ros2 run fixed_touchdown_experience run_experiment.py \
  --output "$EXP/data/my_hocbf" --domain 181 --height .10 --speed .25

# 受控显露：冻结世界真值地图，在某条正在摆动的腿预测跨障时释放。
ros2 run fixed_touchdown_experience run_experiment.py \
  --output "$EXP/data/my_reveal" --domain 182 --height .10 --speed .25 \
  --reveal --truth-map --reveal-phase .025 --reveal-x -.60 --vertical-extent .15

# 用户允许的诊断消融；单独保存，不与 HOCBF 开启轮次混为一组。
ros2 run fixed_touchdown_experience run_experiment.py \
  --output "$EXP/data/my_reveal_off" --domain 183 --height .10 --speed .25 \
  --reveal --truth-map --reveal-phase 0 --reveal-x -.60 --vertical-extent .15 --safety off
```

默认 `--safety full` 开启 HOCBF 和误差管。`hocbf` 关闭误差管，`off` 关闭安全过滤。`--transport-delay .015` 注入真实 MRT 包等待，区别于仅修改预测时域。默认为 seed=42。异步调度可能造成运行间差异。`--speed` 以 m/s 提供，`--passes` 指定往返次数，`--spawn-x -2.05` 从障碍另一侧开始。

路线：原点站立→trot→转 180°→仅前进→远侧保持；前进阶段不输入偏航、俯仰或侧向修正。只测试原单障碍，不转到其他测试通道。世界写入隔离副本：`height` 表示障碍**真实顶面**，箱体中心设为 height/2；原文件箱体中心 .03、厚 .10 时真实顶面只有 .08，不能将其误报为 10 cm。未改动原 SDF。

受控显露释放前把障碍区域当平地，是人为打破地图保守性的压力干预，不能用于证明感知准确性或释放前安全。单障碍可由任一腿触发；记录 leg、观测摆动相位、原计划起止、地图发布和控制器提交时刻。低深度订阅优先及时触发，可能丢采样；分析使用真实时间戳和最大插值间隔，不填补长间断。

每轮保存 `.json/.csv`、`_wbc.csv`、`_gz_poses.csv`、`_reference.csv`、`.launch.log`、`.replans.json`、`.reveal.json`、`.protocol.json`、`.manifest.json`、`.world.sdf` 和隔离参数 profile。manifest 包含源文件、二进制、参数、世界 SHA256，跨版本不能合并成功率。`accepted=1` 的单腿准入日志不是整包激活，必须同时检查 `SWING_EVIDENCE` 和 `Swing replan applied`。

## 分析、绘图与回归

```bash
ros2 run fixed_touchdown_experience summarize_data.py "$EXP/data" \
  --output "$EXP/data/analysis/my_run_audit.json"
MPLCONFIGDIR=/tmp/fixed_touchdown_mpl ros2 run fixed_touchdown_experience plot_figures.py \
  --mechanism "$EXP/data/my_mechanism" --trials "$EXP/data/my_hocbf.json" \
  --output "$EXP/figure/my_figures"

build/ocs2_quadruped_controller/swing_replan_selfcheck
build/ocs2_quadruped_controller/execution_contract_selfcheck
build/ocs2_quadruped_controller/terrain_safety_corridor_selfcheck
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -p no:cacheprovider \
  src/quadruped_ros2_control/test/src/terrainSafetyCorridor_test/test
```

图件输出 PDF、SVG、600 dpi PNG 和图注。统一入口 `plot_figures.py` 接受 `--mechanism`、`--extended` 或两者。`--timing-trials` 可传入多轮单障碍 Gazebo 结果，`--execution-trials` 可传入名义、HOCBF 和完整方法三组轨迹。图 1 按高度输出，拒绝条件保留旧参考与障碍几何。触地分析用实测力传感器上升沿和计划转相时间，区分参考轨迹与障碍水平重叠的足端摆动和其余前进摆动。
`data/good_data/algorithm_only` 与 `figure/good_data/algorithm_only` 仅备份合格的算法层证据，资格和来源见各目录说明。整机成功避障且同次摆动真实换轨未验收前，不放入整机 good_data。

## 扩展实验

`ros2 run fixed_touchdown_experience run_extended.py --data 新目录 --figure 新目录` 运行 2–12 cm Gazebo 路线和 5600 条离线扫描，并使用独立参考轨迹比较两种凸包基。每个扫描格使用同一组 100 次固定种子的起落点平移。剩余摆动时间为 50 至 350 ms，步长 50 ms。障碍高度为 2 至 16 cm，步长 2 cm。真实输入、鲁棒 HOCBF、净空、触地和扫描结果的位置与验收见本轮[实验记录](figure/protocol_20261121/README.md)。旧协议的记录见 [扩展实验历史](EXTENDED_EXPERIMENTS.md)。

## 2026-11-22 修订

图件与诊断见 [本轮记录](figure/protocol_20261122/README.md)。`collect_timing.py --data 新目录` 串行运行 Gazebo，按 10、12、14 cm 各收集至少 100 个足端参考与障碍足印重叠的触地观测；保留失败轮次，按输入运行顺序选取前 100 个有效观测。图 2 仅使用这些观测，统计 ±15 ms，显示范围仍为 ±20 ms。该条件统计不代表整机越障成功率。

在线重规划与主规划器统一使用半段 Bernstein 导数界；候选 QP 提前保留激活不确定性导数余量。走廊采用摆动共享上限，另加 `corridorMaxHeight` 相对触地点的高度硬限制。CyberDog 配置的竖向搜索扩展为 0.12 m、控制点修正预算为 0.16 m、高度硬限制为 0.20 m、走廊细分数为 8、总轨迹速度上限为 3 m/s。跟踪收缩仍为 0.02 m，最短剩余时间仍为 0.12 s。离线和 Gazebo 均直接读取这份配置。

图 7 使用 `audit_sweep_clearance.py` 核验完整剩余曲线。生产 MINVO 规划的中段跟踪认证仍保持原定义。更新源码在控制器提交与离线实例化后复用 `SwingCollisionCertifier`，把无法证明全程无碰撞的候选计为失败。已采集批次对应的库版本和待构建变更见本轮记录。

`SWING_REPLAN_QP_DIAGNOSTICS=已存在的目录` 可导出每次候选 QP 的边界、分组不等式与求解状态，用于独立 LP 诊断。该开关只导出数据，不放宽任何约束。

## 构建授权后的继续验证

用户授权构建后，已构建控制器与实验包并验证全程碰撞提交检查。最新结果在 [状态拼接走廊实验记录](figure/protocol_20261122_matched/README.md)，中间仅加入提交检查的批次为 `data/protocol_20261122_certified`。各批次保留独立二进制哈希。

`SwingOnlineReplanner::buildStateMatchedCorridor()` 复用现有 Hermite 拼接和走廊构造，围绕固定的实测状态 XY 选避障面；选面包含准入比例和激活不确定性预留，仍用原 Z 向 QP、原跟踪收缩及导数上限。控制器、机制试验和热力图调用同一入口。`swing_replan_selfcheck` 包含旧水平面拒绝、状态匹配面可接受且触地点不变的回归案例。

隔离诊断可在 `run_experiment.py --reveal --truth-map` 后加 `--map-visible-from-start`，从启动起提供世界几何地图。此组明确标记为真值介入，不能报告为感知验证。默认实验继续使用感知地图。
