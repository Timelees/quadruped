# 小腿避障开发后的 trot 稳定性回归（2026-11-23）

本文保留首轮配置消融及其失败结果。后续真实小腿运动学约束、连续路线复测
见 [小腿避障实现与复验](shin_collision_2026-11-23.md)，不同二进制批次分别统计。

本次针对“站立正常、进入 trot 后立即不稳定”修复。生产配置恢复
`swingHeight=0.085`、`terrainSubdivisionsPerSpan=4`。保留原有小腿/地形约束、
地形自适应摆高、走廊裕量、HOCBF、QP 修正预算和总轨迹导数硬界。
配置在启动时读取，须重新启动仿真才能生效。

## 工程选择

沿用配置驱动的 Planner → MINVO QP → MPC → WeightedWbc 链路；复用既有
`run_trial.py` / `scenario_probe.py`、C++ selfcheck 和 Python unittest。
不增加依赖或改变接口。对照表明首先恢复在线细分预算就能解决本轮平地回归，
因此没有再增加求解器、碰撞模型或控制增益改动。4 次细分仍对每段全部 MINVO
顶点施加连续约束；它不意味着稀疏时间采样。细分也会影响约束保守性，
这些物理试验不能把全部差异单独归因为计算时延。

## 物理对照

均为独立启动、原地图感知、默认启用 HOCBF 和在线重规划。
原地协议：出生原点 → 站立 → trot，运行到 35 s，要求连续稳定至少 15 s。
种子相同不代表异步 ROS 调度相同。

| 数据前缀 | 种子 | 名义摆高 m | 细分 | 结果 | 最大 roll / pitch rad |
|---|---:|---:|---:|---|---|
| baseline_9201_host | 9201 | .12 | 8 | 10.6 s 侧翻 | .798 / .342 |
| dense_only_9201 | 9201 | .085 | 8 | 12.0 s 侧翻 | .789 / .312 |
| high_lift_only_9201 | 9201 | .12 | 4 | 通过 | .069 / .091 |
| nominal_lift_9201 | 9201 | .085 | 4 | 通过 | .034 / .072 |
| fixed_9202 | 9202 | .085 | 4 | 通过 | .052 / .096 |
| fixed_9203 | 9203 | .085 | 4 | 通过 | .031 / .072 |

原配置单条摆动规划耗时中位数 10.19 ms，修复首轮 6.54 ms；一个 MPC
更新包含多条摆动规划。原配置有 103 次 QP 回退，修复首轮为 0。
这些是重复时域规划次数，不是独立摆动次数。修复的三轮未记录到无效 WBC 样本。
当前证据是指定协议下 3/3，通过率不外推到其他地形或机器负载。

## 12 cm 边界：未通过

`route_12cm_9202`：站立 → trot → 原地转向 180° → 归一化前进速度 .4，
目标 x=-3.8 m。世界副本只删除原世界 14/16 cm 两个模型，保留原 2–12 cm
障碍的位置、尺寸和其他场景元素。46.4 s 在 12 cm 附近失稳，未完成路线。

Gazebo 模型相对位姿与机器人位姿组合后，对左前小腿 URDF 的
16×16×183.41 mm 碰撞盒作 OBB 分离轴复核，10 cm、12 cm 障碍分别出现
5、12 个重叠采样（6 cm 也有 6 个）。这是采样碰撞证据，未覆盖其他三条小腿
及膝盖橡胶球。日志还有大量 `Unknown terrain interpolation patch.`，随后
进入未认证名义回退。不能把这次 trot 修复表述为全小腿安全或稳定通过 12 cm。
本次没有继续运行 14 cm 验收。

## 构建、检查和复现

用户本轮明确要求构建。串行单包 colcon 构建成功；沙箱内首次构建安装结束后
事件循环没有退出，中断后在宿主环境重跑成功。仿真与构建串行互斥。
以下检查通过：`swing_replan_selfcheck`、`execution_contract_selfcheck`、
`terrain_safety_corridor_selfcheck`，以及验证脚本 7 项 unittest。

验证脚本原来无条件访问旧 `thin_obstacle` 模型，导致新多障碍世界下连 trot
都无法启动。本次允许 manifest 的单障碍字段为 null；需要修改单障碍的试验
仍明确拒绝缺少该模型的世界，不会改写多障碍世界中的任意一个障碍。

从工作区根目录执行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ROS_LOG_DIR=/tmp/trot_shin_ros_logs PYTHONDONTWRITEBYTECODE=1 \
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python3 \
  src/quadruped_ros2_control/test/src/terrainSafetyCorridor_test/run_trial.py \
  --scenario trot --hold-seconds 15 --sim-seconds 35 --seed 9204 --domain 171 \
  --output log/trot_shin_fix_20261123/fixed_9204.json
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover \
  -s src/quadruped_ros2_control/test/src/terrainSafetyCorridor_test/test \
  -p test_trial_lifecycle.py
```

全部原始数据、配置/二进制哈希、构建日志、汇总 `summary.json` 和碰撞复核
`route_12cm_9202.shin_audit.json` 位于工作区 `log/trot_shin_fix_20261123/`。
早期两次因文件系统/socket 沙箱限制未启动的试验也保留，不计为物理失败。
