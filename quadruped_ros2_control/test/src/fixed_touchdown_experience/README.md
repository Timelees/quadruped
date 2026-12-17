# 固定触地时刻实验

本包调用当前已安装的控制器算法进行离线重放，并通过无界面 Gazebo 测量整机通过事件。脚本不主动构建。批次名同时对应 `data/<批次>/` 和 `figure/<批次>/`，图片只保存 PNG、SVG。

当前批次是 `current_20261127`。数据目录已清除以前批次，图片统一位于 `figure/current_20261127/`，不再分 `main/` 和 `paper_with_gazebo/`。取消三档高度的 `fig5_state_splicing`，共保留 21 张图。

## 使用入口

先进入本包目录。仿真或 C++ 实验需要先 source ROS 和工作空间；仅重绘不需要启动 ROS。

```bash
source /opt/ros/humble/setup.bash
source /home/lee/Code/quadruped_control_ws/install/setup.bash
cd /home/lee/Code/quadruped_control_ws/src/quadruped_ros2_control/test/src/fixed_touchdown_experience
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
```

只重绘当前已有数据，不启动仿真，不替换原始数据目录：

```bash
/usr/bin/python3 scripts/run_suite.py --name current_20261127 --replot-only
```

新采集完整实验，使用一个尚不存在的批次名：

```bash
/usr/bin/python3 scripts/run_suite.py --name new_20261127 --domain 218
```

新采集沿用 0.25 m/s、0.4 s 摆动和独立单障碍。Gazebo 串行无界面运行，不启动 RViz。完整协议包括 84 个机制条件、5600 次扩展扫描、23100 次论文机制计算、三个自然感知模式、一个 WBC 导出先导、420 次受控显露仿真，以及 10/12/14 cm 各至少 100 个合格触地观测。采集异常的中间记录保留在 `data/<批次>_incomplete/`。

## 各实验程序、数据和图片

以下数据路径均相对于 `data/current_20261127/`，图片路径均相对于 `figure/current_20261127/`。表中的 C++ 程序通过 `ros2 run fixed_touchdown_experience <程序名>` 调用；Python 脚本通过 `/usr/bin/python3 scripts/<脚本名>` 调用。

| 实验 | 数据生成程序 | 绘图输入 | 对应图片 |
|---|---|---|---|
| 固定终端的轨迹修复 | `mechanism_experiment` | `mechanism/mechanism_events.jsonl`、`mechanism_scan.csv` | `h10/`、`h12/`、`h14/` 下 `fig1_trajectory_update`、`fig3_continuous_safety`、`fig4_terminal_boundary` |
| 触地时序 | `collect_timing.py` → `run_experiment.py` | `timing/h*_repeat_*.json`、对应 `.manifest.json`、`.csv`、`_wbc.csv` | 三个高度目录下 `fig2_fixed_touchdown_timing` |
| 参考与真实执行 | `run_experiment.py --safety off/hocbf/full` | `execution/natural10_{off,hocbf,full}` 对应的结果、manifest、阶段 CSV、WBC CSV、真实位姿 CSV 和 `.world.sdf` | `fig6_reference_execution` |
| 完整剩余轨迹无碰撞率 | `feasibility_sweep` → `hull_export` → `audit_sweep_clearance.py` | `extended/sweep/full_clearance.csv` | `fig7_remaining_curve_safety_rate` |
| 重规划计算耗时 | `feasibility_sweep` 与 Gazebo 先导 | `extended/sweep/trials.csv`、`extended/gazebo_pilot.replans.json` | `fig8_replanning_latency` |
| MINVO/Bernstein 凸包 | `hull_export --reference` | `extended/reference_hulls.jsonl` | `fig9_minvo_bernstein` |
| 实际 WBC 模型输入可行域 | `run_experiment.py` 配合 `FIXED_TOUCHDOWN_EXPORT` → `analyze_extended.py` | `extended/selected_control.csv`、`input_bounds.csv`、`input_slice.json`、`selected_swing.json` | `fig10_real_input_feasibility` |
| HOCBF 及保持残差 | 同上 | `extended/selected_hocbf.csv`、`selected_hocbf_swing.json` | `fig11_hocbf_residual` |
| 剩余时间分层可行性 | `paper_mechanism_sweep` 的 `heatmap` 组；`run_gazebo_crossing_sweep.py` 补采整机部分 | `paper_mechanisms/trials.csv` 中 `experiment=heatmap`、`manifest.json`、`gazebo_grid/execution.csv` | `remaining_time_feasibility` |
| 延迟与激活时钟 | `paper_mechanism_sweep` 的 `delay` 组 | `paper_mechanisms/trials.csv` 中 `experiment=delay`、`manifest.json` | `planning_delay_activation` |
| Hermite 修正时长 | `paper_mechanism_sweep` 的 `hermite` 组 | `paper_mechanisms/trials.csv` 中 `experiment=hermite`、`manifest.json` | `hermite_duration_feasibility` |

主图使用 `scripts/plot_figures.py`，后三组机制图使用 `scripts/plot_paper_mechanisms.py`；统一入口调用二者。派生坐标表、图注和选样统计写入 `data/<批次>/analysis/`，扩展图的统计表写入 `extended/`。保留的 JSON/JSONL 是绘图需要的几何、样条、边界、投影或运行结果，不能按扩展名全部删除。

## 单独运行各实验

以下为单项采集接口。`D` 必须指向新的实验目录；C++ 程序不覆盖已存在的结果。单项记录可用于检查对应实验，完整批次通过统一入口整理及重绘。

```bash
EXP=/home/lee/Code/quadruped_control_ws/src/quadruped_ros2_control/test/src/fixed_touchdown_experience
TASK=/home/lee/Code/quadruped_control_ws/src/quadruped_ros2_control/descriptions/cyberdog_description/config/ocs2/task.info
D="$EXP/data/new_20261127"
mkdir -p "$D"

# 1. 轨迹修复、连续几何与固定终端
ros2 run fixed_touchdown_experience mechanism_experiment "$D/mechanism" "$TASK"

# 2. 触地时序：失败运行保留，按参考足印与障碍重叠条件收集
/usr/bin/python3 scripts/collect_timing.py --data "$D/timing" --target 100 --max-runs 80 --domain 218

# 3. 三模式参考/执行对比：每模式一次，不能解释为模式成功率
for mode in off hocbf full; do
  /usr/bin/python3 scripts/run_experiment.py --output "$D/execution/natural10_$mode" \
    --height .10 --speed .25 --seconds 65 --seed 194 --safety "$mode" --domain 218
done

# 4. 5600 次高度×剩余时间扫描、完整曲线复核和参考凸包
ros2 run fixed_touchdown_experience feasibility_sweep "$TASK" "$D/extended/sweep" .4
ros2 run fixed_touchdown_experience hull_export "$D/extended/sweep/accepted.jsonl" "$D/extended/sweep/hulls_instantiated.jsonl"
/usr/bin/python3 scripts/audit_sweep_clearance.py "$D/extended/sweep"
ros2 run fixed_touchdown_experience hull_export --reference "$D/extended/reference_hulls.jsonl"

# 5. 实际 WBC 模型导出及输入/HOCBF 分析
FIXED_TOUCHDOWN_EXPORT="$D/extended/wbc.jsonl" /usr/bin/python3 scripts/run_experiment.py \
  --output "$D/extended/gazebo_pilot" --height .10 --speed .25 --seconds 65 --seed 194 --safety full --domain 218
/usr/bin/python3 scripts/analyze_extended.py "$D/extended"

# 6. 三组离线机制：每条件 100 个配对种子；all 可换为 heatmap、delay 或 hermite
ros2 run fixed_touchdown_experience paper_mechanism_sweep "$TASK" "$D/paper_mechanisms" 100 all

# 7. 受控显露：6 高度×7 请求剩余时间，每格 10 次，可续采
/usr/bin/python3 scripts/run_gazebo_crossing_sweep.py --data "$D/gazebo_grid" --replicates 10 --domain 218
# 已有 execution.csv 时使用 --resume，跳过已完成的条件与种子
```

单轮跌倒或超时可能返回非零退出码；它们是实验结果，不能据此删除运行或只保留成功样本。统一入口已区分实验失败与基础设施失败。

## 十次样本的 Gazebo 热力图

本批次复用已完成的同条件样本，将 Gazebo 目标降为每格 10 次；离线 a/b 保留每格 100 次。补采并在采满后重绘：

```bash
/usr/bin/python3 scripts/run_gazebo_crossing_sweep.py \
  --data data/current_20261127/gazebo_grid --replicates 10 --resume --domain 218
/usr/bin/python3 scripts/run_suite.py --name current_20261127 --replot-only
```

`--max-new-trials N` 可限制一次新增轮数；之后仍用同一命令 `--resume` 续采。每格对应 `trial=0…9`，种子为 `20261124+trial`，不同条件复用同一组种子。基础设施失败不计为机器人失败，自动重试同一种子最多三次；仍无有效观测则停止并保存 `infrastructure_attempts.csv`。临时运行日志不会留在结果目录。

`remaining_time_feasibility` 的 a/b 每格已有 100 次离线尝试，c 的目标是每格 10 次独立启动的 Gazebo 仿真，共 420 次。当前采样已停止，保存 64 次有效样本。图 c 使用各格已有有效样本计算观测通过率，标题注明每格样本数范围与总数，仅无观测的格子留灰；这张预览不代表完成每格十次采样。各格实际分母见 `analysis/paper_mechanisms/execution_source.csv` 的 `n` 列，逐轮原始结果见 `gazebo_grid/execution.csv`。

三张子图与图 7 均使用 Viridis、0–100% 色标、方形单元格且不覆盖数字。图 7 表示完整剩余轨迹的名义几何无碰撞率；a 为规划门槛，b 为完整离线准入门槛，c 为真实整机通过事件。c 横轴为请求显露的剩余时间，真实提交时间另行记录，不能把请求时刻当作实际激活时刻。

## 图例与数据解释

- 图 6 每行是一组方法的 reference/actual：Nominal、HOCBF、HOCBF + tube。
- 图 8b 箱体为四分位区间，橙线为中位数，须线按 1.5 IQR。黑点是须线之外的全部离群耗时样本；相近值原先会重叠，现仅在水平方向确定性错开，纵向耗时不变。逐点原值与偏移量保存在 `extended/runtime_outliers.csv`；虚线是 5 ms WBC 周期，不是已验证的实时保证。
- 图 7 的几何通过率不等于整机稳定越障成功率。Gazebo 通过事件不要求此后持续稳定，后续跌倒与此前通过分别记录。

## MuJoCo 整机闭环校准

已获授权编译控制器和实验包，使用无渲染 MuJoCo 执行原 MPC/WBC、电机及接触动力学闭环。平地对照、独立障碍校准和历史 Gazebo 数据分开归档；物理失败及控制器停机都保留。接口、校准结果、协议差异和运行命令见 [MUJOCO_VALIDATION.md](MUJOCO_VALIDATION.md)。

| 实验/图片 | 运行/绘图脚本 | 原始数据（相对当前批次） |
|---|---|---|
| 平地三种子对照 | `run_mujoco_sweep.py --flat-control --replicates 3` | `mujoco_flat_control/execution.csv`、`states/*.csv` |
| 独立障碍历史条件校准 | `run_mujoco_sweep.py --calibration` | `mujoco_calibration/execution.csv`、`comparison.csv`、`states/*.csv` |
| `calibration/mujoco_paired_calibration` | `plot_mujoco_calibration.py` | 两引擎的 `execution.csv`；条件/trial 对应，缺失种子元数据的旧记录不声称严格种子配对 |
| `calibration/mujoco_closed_loop_traces` | 同上，固定 trial=0、350 ms 的平地/2/8/10 cm | 两个 MuJoCo 目录中 `state_file` 对应的机身 CSV |

统一重绘入口自动检测校准数据，额外输出上述 2 张图（PNG/SVG），主图仍是 21 张。图 c 的 Gazebo 分母保持独立；校准图不与其合并。

本次已完成 64 次 MuJoCo 障碍闭环及 3 次平地对照，事件一致 48/64。4/6 cm 与 Gazebo 通过率仍有差异，尚未满足替代校准条件，所以主图 c 保留原 Gazebo 64 次观测；不把两引擎混合，也未开展 420 次正式 MuJoCo 扫描。逐高度结果见 `mujoco_calibration/summary.csv` 和验证文档。

## fig6 同腿选样规则

`fig6_reference_execution` 三种配置均使用右前腿 RF。每轮只选转向结束后的前进阶段中，参考球心首次完整跨越障碍两侧、并计入19 mm足球半径的0.4 s摆动。选择依据为时间先后，不依据净空、误差或成败；缺少合格RF摆动时明确报错，不改用其他腿。三条曲线按各自起摆时刻对齐，保留原始物理时间，不拉伸时间轴。

重绘源表为 `analysis/execution_source.csv`；选样时刻、腿、规则和统计值保存在 `analysis/execution_selection.csv`。当前每配置均为81个时刻，三种配置来自独立运行；同腿/同事件规则提高可比性，但不表示实际激活状态完全相同，也不构成配对消融。

## 跟踪误差守界重复实验

`run_tracking_repeats.py` 使用已安装的控制器，默认在 10 cm 单障、0.175 m/s（当前配置 `ly=0.5`）下采集 Nominal、HOCBF 和 HOCBF+Tube 各 10 轮。每个种子块轮换模式顺序，保留所有物理结果。断点续采使用 `--resume`，并核对批次参数和已安装控制器的哈希。

```bash
D=data/tracking_repeats_new
/usr/bin/python3 scripts/run_tracking_repeats.py --data "$D" --replicates 10 --seed-start 300 --domain 218
/usr/bin/python3 scripts/analyze_tracking_repeats.py --data "$D"
/usr/bin/python3 scripts/plot_tracking_repeats.py --data "$D" --output figure/tracking_repeats_new
```

只采集 HOCBF+Tube 时，在采集命令中加 `--modes full` 并使用独立批次目录。绘图按该批次的模式和各面板有效轮数标注样本，保留失败轮次的有效观测。

分析和绘图包含四项指标，依次为逐轮峰值位置误差、逐轮位置误差 RMS、位置误差超过 20 mm 的有效采样比例、核心段联合误差判据超限比例。绘图输出 `tracking_repeatability_combined`（PDF、SVG、PNG）。箱内横线为中位数，箱体为四分位区间，箱须为观测最小值和最大值。前三幅在所有绘图值为正时使用对数纵轴，含零时使用线性纵轴。

位置误差取 Gazebo 足端球心相对实际 WBC 目标的欧氏距离，真值插值间隔上限为 20 ms。联合判据在排除接触过渡的核心段检查估计位置、速度、耦合界及测量预留，以已接受 B-Spline 为参考。未记录样条的历史批次以 WBC 目标为参考，`tube_reference` 字段记录这一口径。两类指标分别用各自有效样本作为分母。

`analysis/trials.csv` 和 `analysis/swings.csv` 保存四项指标及分母核查所需的计数。`analysis/samples.csv.gz` 保存前进阶段四腿的计划摆动样本及对应误差，包含未完成摆动和失败前的有效数据。原始采集日志和历史实验归档可用于追溯。

## 2026-12-01 当前控制器剩余时间重跑

已按 `mujoco_remaining_time_reference` 原协议完成420轮（42格×10种子，0.175 m/s），242轮通过。新数据及版本快照见 [data/mujoco_remaining_time_20261201/README.md](data/mujoco_remaining_time_20261201/README.md)。`figure/idea_dev_20261129/` 中 `remaining_time_feasibility` 与 `mujoco_remaining_time_reference` 的 PNG/SVG/PDF 已更新；前者 a/b 保留历史离线数据，c 使用本次闭环结果。旧图与旧源表已备份到新批次 `previous_outputs/`，历史原始数据不改写。
