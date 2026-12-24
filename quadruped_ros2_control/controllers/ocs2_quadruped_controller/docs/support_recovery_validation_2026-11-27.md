# 连续障碍支撑与落脚一致性验证（2026-11-27）

**此前无界面试验中，已测保守工况连续路线 3/3 通过并保持 10 s；独立 12 cm 在 0.4 纯 trot 工况下 3/3 通过并保持 5 s。随后带界面演示中连续路线通过，独立 12 cm 越过后失衡，说明其稳定性仍有不足。原始 0.4 纯 trot 连续路线仍有失衡失败，残差预算也没有达标。**

## 修改内容

本次从用户报告的“越过障碍后没有明显碰撞但失衡”出发，保留以下默认生效的修复：

- 已起摆的落点作为联合落脚选择中的固定候选参与支撑评估，不再先优化另一落点、最后覆盖成已承诺落点。相邻腿的支撑评估因此使用真正将被执行的落点。
- 将“本次落地可以支撑，但下一次抬脚不可行”的期限放到该支撑相末端；不能把这个情况当成本次落地前就必须禁止起摆。
- Raibert 前馈、候选评分使用即将到来的支撑时长，并在支撑中点估计机身几何。末端补齐的支撑相没有已知下一次抬脚，继续使用有限步态预览，避免把时域补齐当作超长支撑。
- 小腿筛选中的下一次抬脚预览读取本次真正使用的接触时间线。现有起抬筛选仍是有界的 C2 分段运动筛选，并非完整下一摆动 QP 的可行性证明。
- 越障机身抬升参考在尾腿通过后用 0.5 s 平滑回落，并同步修改垂向动量参考；横向位置恢复需求限在当前机身位置附近 4 cm 内。
- KF 接触相位使用已激活的 MRT 策略，第一条策略激活前按站立处理，避免使用尚未执行或被拒绝的 MPC 接触计划。
- 感知 MPC 的 SQP 失败允许一次相同约束下的冷启动重试，重试间隔至少 1 s；持续失败仍进入原失败路径。

另实现了可选的参考减速、接触延长、恢复后速度渐增及电机约束下 WBC 支撑重分配。它们共用 `swing_trajectory_config.supportRecoveryEnabled`，**默认 false**。这些策略的静态回归通过，但多轮闭环试验仍会停滞或摔倒，所以没有作为已验证方案启用。可用测试参数 `--support-recovery on` 显式研究它们。

## 加速度残差与误差管

扰动预算仍为 **0.5 m/s²**，没有通过放大预算获得“通过”。在线诊断量为

```text
max(0, ||(v[k]-v[k-1])/dt - a_model[k-1]|| - 2*velocityMeasurementError/dt)
```

这是给定端点速度误差假设下，周期平均模型误差的下界，不是加速度传感器实测值。当前通过和失败试验的 p95 均超过预算，说明现有预算已被观测反例否定。

每腿第一次超预算后锁存到本次执行结束：撤回完整误差管的鲁棒保证，活动几何过滤使用新增 `ModelMismatch=17` 状态，严格在线重规划准入拒绝依赖该预算的认证。参考轨迹几何证书与执行误差管状态分开记录。该机制使诊断与证书一致，**没有修复模型误差，也没有建立新的确定性扰动界**。不同试验的残差取样集合不同，不将 p95 的小幅变化解释为建模精度改善。

## 构建与回归

按用户后续明确授权完成串行构建、安装及仿真，构建与仿真没有同时执行。最终控制器库 SHA256：

```text
d7b7bd16a6ca269d7f98b6727eb7da6059e72174a59ec6ad5f26d62e3792b1f3
```

- `minvo_test` 完整重编译后 CTest 12/12 通过。
- `swing_replan_selfcheck`、`execution_contract_selfcheck`、`terrain_safety_corridor_selfcheck` 通过。
- 测试脚本单元检查 4/4 通过，覆盖固定摆动时长、转换支撑、三足步态、正常收尾与故障被动切换的区分。
- 日志：工作区 `log/support_recovery_20261127/final_build.log`、`final_install.log`、`final_all_test_build.log`、`final_all_checks.log`、`final_trial_checks.log`。

重编译时曾发现两个旧回归程序使用旧的 ReferenceManager 布局，完整重编译后消失，最终测试无此崩溃。

## 仿真判据与复现

连续路线：`log/ab_delta_20261126/route10.sdf`。障碍高 2/4/6/8/10 cm，分别在 x=-1.5/-2.5/-3.5/-4.5/-5.5 m，厚 3 cm、横向范围 ±0.5 m；从原点转向负 x，到 -6.3 m。必须四足都在障碍跨度内越过每根障碍，并在终点稳定保持。独立 12 cm 使用 `log/swing_dynamics_20261126/isolated12.sdf`，到 -2.3 m，不启用长路线横向保持。

保守路线工况：归一化速度输入 **0.3**，不是 0.3 m/s；0.4 s 摆动后加入 **0.08 s 四足支撑**，周期 0.96 s。它给落地、承载和下一对角腿起摆之间留出固定转换时间。此设置在试验独立的 `gait.info` 中修改 trot 模板，不改变工作区原有纯 trot 配置。自动支撑恢复保持关闭。结论仅适用于明确记录的工况。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export MPLCONFIGDIR=/tmp/quadruped_matplotlib ROS_LOG_DIR=/tmp/quadruped_recovery_ros

# 使用未存在的输出名；seed 可替换为其他值，试验串行运行。
python3 src/quadruped_ros2_control/test/src/terrainSafetyCorridor_test/run_trial.py \
  --scenario obstacle --world log/ab_delta_20261126/route10.sdf \
  --target -6.3 --obstacle-lane-hold --speed .3 --support-duration .08 \
  --sim-seconds 150 --hold-seconds 10 --stop-on-passive \
  --seed 204 --domain 227 --output log/support_recovery_20261127/reproduce_route10_s204.json

python3 src/quadruped_ros2_control/test/src/terrainSafetyCorridor_test/run_trial.py \
  --scenario obstacle --world log/swing_dynamics_20261126/isolated12.sdf \
  --target -2.3 --speed .4 --sim-seconds 90 --hold-seconds 5 --stop-on-passive \
  --seed 204 --domain 228 --output log/support_recovery_20261127/reproduce_isolated12_s204.json
```

每个试验旁保留 JSON、机身/WBC/动态几何 CSV、源配置、世界及 manifest。manifest 校验实际加载的控制器库，记录二进制、关键源码和场景哈希。几何审计使用 Gazebo 真实姿态，不以控制器证书代替实物几何。`actuator_model_valid` 仅表示模型方程及约束的代数可行性，不是实测动力学正确性。

试验脚本现在会在主动发送结束命令前写入 `.probe_completed.json`，监督程序因此不再把正常收尾误判为控制器失效。旧 `release_route10_s201.json` 保留原始误报及 `result_before_passive_stop=passed`；该次无 MPC 错误、已完成路线和 5 s 保持，报告单独注明，不将原始日志改写为新的验收试验。

早期 `candidate9_route10_s201` 被旧版 5 s 数据落盘超时中断，JSON 为带 `capture_incomplete=true`、`metadata_recovered=true` 的恢复元数据，**不作为验收证据**。现在故障停止后允许 60 s 落盘，保留长试验原始数据。

## 试验结果

详细结果见工作区 `log/support_recovery_20261127/release_summary.json`。下表由原始结果及真实几何审计汇总。

| 试验名（`log/support_recovery_20261127/`） | 工况 | 结果 | 残差下界 p95 (m/s²) | 残差样本数 |
|---|---|---|---:|---:|
| baseline_route10_s201_host | 原版本，连续路线，0.4 纯 trot | 52.22 s 摔倒，未完成 10 cm | 5.945 | 见 early_summary.json |
| release_route10_s201 | 连续路线，0.4 纯 trot | 已完成 + 5 s，旧脚本收尾误报 | 5.638 | 5294 |
| release_route10_s202 | 连续路线，0.4 纯 trot | 47.35 s 失衡，x=-4.685 m | 5.985 | 3923 |
| release_route10_transfer008_s201 | 连续路线，0.3 + 80 ms 支撑 | 通过，保持 10 s | 5.790 | 6364 |
| release_route10_transfer008_s202 | 连续路线，0.3 + 80 ms 支撑 | 通过，保持 10 s | 5.775 | 6424 |
| release_route10_transfer008_s203 | 连续路线，0.3 + 80 ms 支撑 | 通过，保持 10 s | 6.512 | 3232 |
| release_isolated12_s201 | 独立 12 cm，0.4 纯 trot | 通过，保持 5 s | 5.730 | 2736 |
| release_isolated12_s202 | 独立 12 cm，0.4 纯 trot | 通过，保持 5 s | 6.020 | 1113 |
| release_isolated12_s203 | 独立 12 cm，0.4 纯 trot | 通过，保持 5 s | 5.880 | 3136 |

六个最终验收试验均核对了实际加载的同一控制器库。连续路线每次都有四足 × 五根障碍的 20 次跨度内越过记录；独立 12 cm 每次四足均越过。六次试验小腿最大几何穿入 0.548 mm、足端最大穿入 0.736 mm，均未检出 >1 mm 的穿入，动态帧缺失为 0。这里保留亚毫米接触/穿入记录，不宣称严格零碰撞。

三次保守连续路线在主动收尾之前均没有 MPC 异常；其中两次在通过、主动进入 passive 后的数据落盘阶段出现了 MPC 错误。汇总同时保留原始错误总数与收尾前后分项，不将收尾后的错误归因于越障阶段。审计见 `final_acceptance_audit.json`。

## 当前边界

- 推荐复现实测保守工况，不把三个种子的通过率外推为所有场景或随机种子的稳定保证。工作区原来的纯 trot 模板仍然保留，直接按原工况行走仍可能复现失衡。

- 在失败的纯 trot 种子 202 中，四足越过 8 cm 后、10 cm 前失衡；几何未发现 >1 mm 的穿入。失衡前部分计划支撑足的测得承载很低，执行器预测的接触/摩擦可行性也退化。这支持继续关注接触承载恢复，尚不足以将失败唯一归因于某一个模块。

- 下一步起抬的有界筛选尚不能保证完整摆动 QP 一定可行。在线仍可能出现未观测地形列、摆动回退与认证拒绝。

- 残差下界 p95 约为预算的 11–13 倍，完整误差管鲁棒认证仍不成立。提高模型预测准确度、辨识触地和被动摩擦、建立经验证的扰动预算仍是未完成工作；本轮完成的是反例检测和认证撤回机制。

- 动态延长支撑与 WBC 支撑重分配的试验没有形成可重复的闭环收益，因此默认关闭。不能用它们的静态测试通过替代连续障碍验证。

本轮结果支持在所测保守工况下重复通过连续 10 cm，并确认所测独立 12 cm 可以通过；原速度连续路线和误差管预算问题仍需继续优化。

## 用户可视化演示补测

用户要求打开可视化后，使用同一控制器库、种子 201 重新运行，增加 `--gui --rviz`。这些是新的实时运行，不是先前数据的回放。

| 试验 | 设置 | 结果 |
|---|---|---|
| `visual_route10_s201` | 连续路线，速度输入 0.3、80 ms 支撑转换 | 通过，终点保持 10 s，结束时间 81.63 s |
| `visual_isolated12_s201` | 独立 12 cm，速度输入 0.4、纯 trot | 四足越过后失衡；31.061 s，x=-1.888 m、roll=0.795 rad，未到达目标 |

12 cm 演示的真实几何审计记录四足在 26.45–28.84 s 越过障碍；小腿最大穿入约 0.600 mm、足端最大约 0.592 mm，未检出超过 1 mm 的穿入。它复现了越过后失衡的问题。开启图形界面会改变计算负载，但没有建立其与失败的因果关系。此前无界面 3/3 通过不能替代该失败记录，也不能证明独立 12 cm 已稳定。

测试程序新增 `--gui` 打开 Gazebo，`--keep-open` 在结束时暂停物理并保留 Gazebo/RViz，关闭 Gazebo 或中断 runner 后才清理进程。以下命令与本次 12 cm 演示一致，复用时需换未存在的输出名：

```bash
python3 src/quadruped_ros2_control/test/src/terrainSafetyCorridor_test/run_trial.py \
  --scenario obstacle --world log/swing_dynamics_20261126/isolated12.sdf \
  --target -2.3 --speed .4 --sim-seconds 90 --hold-seconds 5 --stop-on-passive \
  --seed 201 --domain 228 --gui --rviz --keep-open \
  --output log/support_recovery_20261127/visual_isolated12_s201.json
```
