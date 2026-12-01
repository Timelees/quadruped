# 楼梯 HOCBF+Tube 诊断与部分修复（尚未完成）

**尚未达到“持续有效的完整 HOCBF+Tube 稳定上楼”要求。** 已复现约束冲突并修复独立可验证的 WBC 缺陷，但扩展参考/执行模型候选均未通过闭环验收。失败扩展已从生产源码撤回，保存在实验补丁中；不能把关闭过滤器或几何退化的通过结果当作完整契约成功。

## 环境与证据

工作区 `/home/lee/Code/quadruped_control_ws`，Git 根为 `src/`。GitHub `idea_dev` 的 `quadruped_ros2_control` 树与本地 HEAD 相同（`d863102d883ec7d2070828c93778e0baf34de100`）；工作区已有未提交修改，本轮在其上增量修改，未回滚无关文件。用户已授权定向构建、安装和仿真。

证据目录为工作区 `log/stairs_constraint_debug_20261130/`。七级 10 cm 楼梯、归一化速度 0.4（约 0.14 m/s）、原始 0.4 s 摆动、终点保持 3 s。构建与仿真串行，每轮独立启动。`trial_index.json` 按候选记录结果及库/配置哈希；不同候选不合并成功率。

初始安装库 SHA256 为 `925b920603c9ab86cc701e5f347a4b3fd0b3ac22892fb99bde678237762f5d79`。初始无 QP 导出的 `full_s144_uninstrumented` 在 38.046 s 跌倒，最大绝对 roll 为 0.791 rad；同栈关闭过滤器的 `off_s144` 完成路线。seed 相同仍受异步 MPC、地图和调度影响；这不是完整历史依赖栈复现。

## 可独立复现的错误与保留修复

调用链：`StateOCS2::applySafetyFilter` → `WeightedWbc::update` → `WbcBase::formulateSwingLegTask` → `SwingSafetyFilter`。执行和严格准入预演共用 WBC。

### 无必要的投影与无效预测认证

电机预测可满足接触动力学等式，却要求超出摩擦锥的支撑力。旧 `baselineSafe` 同时判断安全行、预测有效性和原始电流目标可达性，导致安全行已满足时也启动 QP，试图通过摆动腿运动修复支撑力。

`full_s144.projection_audit.json`：108 个导出的成功投影采样中有 6 个此类事件。在控制时间 36.58/36.94 s，安全行余量至少为 5，但摩擦约束违反约 1.52/1.10；活动障碍面只有 Z 法向，摆动足 X 加速度却被修正至 −5 m/s² 上限。

保留的修复：安全行是否满足只检查安全行；无效执行预测不再被投影“修复”为安全解，报告 `JointInfeasible` 并保留原电机命令。纯 Z 几何干预保持无约束水平轴及其他未保护摆动足，避免用它们补偿支撑约束。

### 电流保持模型的适用边界

首步仍受电流变化限制时，后续 1 kHz 电流会继续变化，不能用首步冻结扭矩认证整个 WBC hold。例如从 0 A 请求 10 Nm，后续扭矩约为 2.673/5.219/7.510/9.522/10 Nm，五步平均约 6.985 Nm，而非首步的 2.673 Nm。

保留的有效性检查要求初始目标在当前 3 A 变化范围内，且未被 TN 曲线裁剪。超出范围时不能认证冻结模型。该检查避免错误认证，不代表已经解决持续可行性。

## 尚未解决的核心问题

1. **参考仍不统一。** 普通 WBC/MPC 跟踪 MPC 足端 p/v，而 Tube 围绕接受样条 p/v/a。在线替换才采用完整样条。把普通 WBC 直接改成完整样条、统一关节阻尼目标或将 MPC 改为硬 XYZ，均未获得稳定闭环；这些候选已撤回。
2. **几何可行不等于 HOCBF 可行。** 原参考回放的 1263 个腿时刻中，增益 20 有 495 个入口失败，以及 291 个入口满足但名义加速度冲突。提高增益不能消除所有冲突。将连续 Bernstein HOCBF 条件前移至规划 QP、由 Tube 预算推导 jerk 上限的实验也未完成闭环。
3. **扰动预算未得到支持。** `joint_reference_s148` 连续安全片段中，相邻速度样本估计的加速度残差中位数约 2.65 m/s²、最大约 7.4 m/s²，高于配置的 0.5 m/s²。估计含测量和采样影响，不能直接当作确定性上界；1 ms 单步诊断扣除双端速度误差后接近零，也不能证明原预算成立。
4. **接触转换与参考下降速度。** 某扩展候选在 24.001 s 的右前脚已位于目标踏面、载荷 21.24 N，计划仍为摆动腿；模型预测竖直加速度约 −73 m/s²。真实触地切换及下降限速实验仍失败，不能据此宣布首发根因已完全解决。
5. **策略差分脉冲。** 机身任务将交付关节速度差除以 WBC 周期。用 WBC 关节加速度变量直接表达质心动量耦合的回归能在旧库上失败、新库上通过，但整机候选仍失败，故扩展未保留为默认。

`momentum_consistency_s148` 的真实几何采样审计有 1882 个完整帧、0 缺失帧，非接触足端未见超过 1 mm 侵入；后腿小腿约 0.44 mm 重叠出现在失稳末尾。这不支持把该轮首发问题简单归因为小腿碰撞，也不构成连续无碰撞证明。

## 代表性实验结果

完整清单、实际源码/配置/库哈希见证据目录内 `trial_index.json` 和逐轮 manifest。下面的失败全部保留，不能择优合并。

| 候选 | seed | 结果 |
|---|---:|---|
| 初始 full，无 QP 导出 |144|38.046 s 跌倒|
| 初始 off 消融 |144|通过；不计完整契约成功|
| 初版修复、gain40 |144–148|4/5；148 失败，且未证明持续 Tube|
| 完整 hard XYZ MPC |148|27.118 s 跌倒；同候选 off 亦失败|
| planned_contract（关闭摆动 PD） |148|11.247 s 跌倒|
| joint_reference（统一关节伺服目标） |148|11.070 s 跌倒|
| nominal_execution（名义净扭矩补偿） |148|9.811 s 跌倒；off 亦失败|
| calibrated_contract（扩大预算） |148|11.617 s 跌倒|
| mpc_alignment |148|26.323 s 跌倒|
| momentum_consistency |148|26.595 s 跌倒|
| physical_touchdown |148|26.921 s 跌倒|
| body_priority |148|28.923 s 跌倒|
| original_rate 对照 |148|12.441 s 跌倒|
| landing_approach（整段下降限速） |148|26.908 s 跌倒，规划 QP 不可行|
| landing_window |148|28.760 s 跌倒；同库 off 为 26.999 s 跌倒|
| reference_guard、隔离控制预算 |148|27.359 s 跌倒|

实际修正按 `command_accel-baseline_accel` 统计，不能使用可能已被拒绝的请求 correction。各轮 `.contract.json` 同时记录完整契约状态、不可用状态及跟踪误差，路线通过也不能替代这些检查。

## 工程状态与复跑

保留实现沿用 `WeightedWbc`、`Task` 约束拼接、显式状态和既有 executable selfcheck，无新依赖、控制层或构建系统改动。生产 MPC 权重、WBC 200 Hz、HOCBF/Tube 预算和落地参数已恢复扩展实验前的配置。没有以 `ReferenceMismatch` 主动禁用普通 Tube 作为最终解决方案；原有几何退化机制仍可能发生，持续完整契约要求尚未完成。

失败扩展源码快照：`log/stairs_constraint_debug_20261130/expanded_contract_candidate/`。相对保留修复的实验补丁：`expanded_contract_experiment.patch`。该补丁仅用于复核，不是已验证修复。

新增真实 Cyberdog WBC 回归覆盖两种对角模式、非绑定安全行保持电机命令、无效预测拒绝、可达电流下真实竖直修正、水平轴保持及电流 ramp 边界。此前同测试加载初始旧库时失败于 `nonbinding safety rows changed nominal motor commands`；修复库通过。保留修复的最终定向构建成功，两项 selfcheck 全通过，日志为 `build_retained_fixes_final.log`、`selfchecks_retained_fixes.log`。

## 保留修复的实际闭环结果

两轮使用相同安装库 `18be2aec794aea81005a529bd31b6eff22020b3bb162bd4d4ccd688241bf19c8`，实际参数哈希为 `05ecd03e3abaf241c81370eb0aecf350f1cf6da9246ba0cf346e1b973c63d526`。HOCBF 和 Tube 开关均开启，几何退化仍可能发生。

| 运行 | 路线结果 | 最大绝对 roll / pitch（rad） | 非接触认证区域的完整 HOCBF+Tube 腿采样 |
|---|---|---|---|
| `retained_fixes_s144` | 37.966 s 失衡 | 0.784 / 0.631 | 0 / 5193 |
| `retained_fixes_s148` | 50.171 s 完成路线与保持 | 0.039 / 0.340 | 3 / 3745 |

分母是 `certificate_state=1` 的采样；完整状态要求最终 WBC 状态为 `Solved/LandingSolved` 且 `tubeStatus=Solved`。这只是采样可用性统计，不是连续时间证明。seed 148 的路线通过伴随大量几何退化，不能计为完整契约验收通过。保留修复也未消除 seed 144 的失稳。

seed 144/148 分别有 213/127 个 WBC 采样发生实际加速度干预；统计使用最终 `command_accel-baseline_accel`。两轮执行残差诊断分别有 1261/828 个腿采样超过 0.5 m/s² 预算。诊断依赖已配置的速度测量误差界，不能将这些数值直接升级为真实动力学扰动的确定性上界；它们说明现有预测与测量预算仍未形成可验证的完整执行契约。

seed 144 的真实几何采样复核：足端有 2217 个时序匹配帧，活动非接触执行未见超过 1 mm 的侵入；小腿有 2169 个完整帧、0 缺失帧，仅右后小腿在失衡末尾出现最大约 0.168 mm 重叠。该结果不能证明连续无碰撞，也不支持直接把本轮首发失稳归因于小腿大幅撞阶。

![保留修复的姿态、路线、约束状态和跟踪误差](/home/lee/Code/quadruped_control_ws/log/stairs_constraint_debug_20261130/retained_fixes_diagnosis.png)

逐轮结果见 `retained_fixes_s144/148.json`、`.contract.json`、`.manifest.json`；当前汇总为 `final_evidence.json`，明确标记 `task_complete=false`。`trial_index.json` 共保留 49 个不同候选的运行记录。`session_changes.patch` 仅是有本轮前快照可核对的 WBC 实现和真实 WBC selfcheck 两个文件的增量，不代表工作区全部改动。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ctest --test-dir build/ocs2_quadruped_controller \
  -R '^(swing_replan|execution_contract)_selfcheck$' --output-on-failure
python3 log/stairs_constraint_debug_20261130/audit_projection.py \
  log/stairs_constraint_debug_20261130/full_s144.qp.jsonl
```

Python 执行残差/验收分析回归共 8 项通过。既有 `minvo_test/nominal_control_regression` 引用了已移除的 WBC API，定向构建该旧目标失败，见 `build_full_reference_regression.log`；没有为此恢复旧 API 或改写无关测试。

仍需完成参考统一及可认证执行模型后，再做同库同配置至少五次独立楼梯运行和 10 cm 单障回归。当前没有满足条件的最终候选，因此不生成“最终通过率”。
