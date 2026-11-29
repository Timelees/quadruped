# 当前工作区相对 idea_dev 的代码改动说明

日期：2026-11-26。工作区：`/home/lee/Code/quadruped_control_ws`，Git 根：`src/`。

## 1. 对比范围与结论

对比基线为 [Timelees/quadruped 的 idea_dev 分支](https://github.com/Timelees/quadruped/tree/idea_dev)在本地保存的提交：

```text
c07780257873af212019b6ca705bd632f259b900
固定触地时刻摆动相轨迹优化-融入小腿约束-最高通过10cm障碍
```

核对时本地 `HEAD` 和 `origin/idea_dev` 都指向该提交。本说明比较的是该固定提交与当前工作区文件，包含尚未提交的修改；没有在线刷新远端，若网页分支后来更新，应重新指定提交比较。本文不是单次对话的改动清单，也不把试验数据、生成图片、论文材料的全部 Git 差异当作控制算法改进。

当前新增内容集中在三个方面：在固定摆动窗口内增加水平运动自由度；把落足筛选扩展到下一次起飞及实际触地区域；改善规划参考与 MPC、WBC、关节伺服之间的一致性。另修复了世界行进线漂移和落足软约束尺度问题。

**代码实现的扩展不等于稳定性目标已达到。** 当前单根和连续 10 cm 横障仍未稳定通过；七级 10 cm 楼梯在 0.14、0.20 m/s 下各为 4/5，在 0.25 m/s 下为 2/5。

## 2. 基线已经具备的能力

以下能力在 `c077802` 中已存在，本轮是继续完善，不应描述为从零新增：

- 固定触地时刻的摆动优化、B 样条、总 jerk 目标及边界连续性处理。
- 地形安全走廊、MINVO/Bezier 凸包、足端球半径与跟踪裕量。
- 固定 XY、优化 Z 的 QP，以及另一条“先抬升再转移”的固定 XY 候选。
- 小腿/膝几何、IK、摆动小腿净空检查与未来落足的支撑检查。
- 在线摆动重规划、C2 接续、走廊认证、安全过滤和执行准入框架。
- MPC/WBC 摆动参考接口、基础执行契约检查及 Gazebo 测试工具。

上一条口头总结将部分基线功能与当前新增合并表述；本文以实际代码差异重新划定边界。

## 3. 摆动轨迹优化

涉及文件：

- [SwingTrajectoryQPOptimizer.cpp](../src/interface/constraint/SwingTrajectoryQPOptimizer.cpp)
- [SwingTrajectoryQPOptimizer.h](../include/ocs2_quadruped_controller/interface/constraint/SwingTrajectoryQPOptimizer.h)
- [SwingTrajectoryPlanner.cpp](../src/interface/constraint/SwingTrajectoryPlanner.cpp)
- [SwingTrajectoryPlanner.h](../include/ocs2_quadruped_controller/interface/constraint/SwingTrajectoryPlanner.h)

### 3.1 增加联合水平位置与高度优化

基线将参考 XY 控制点代入走廊后，仅优化 Z。当前先保留这条常规求解路径；固定 XY 失败时，对满足条件的同高起落跨杆摆动，再启用 XYZ 控制点联合优化。

具体变化：

1. QP 自由变量从单个 Z 控制点块扩展为多个坐标块；每个块仍固定首尾三个控制点，保持既定边界 p/v/a。
2. XYZ 分别加入跟踪和总 jerk 目标，以及速度、加速度、jerk 约束。
3. 水平运动限制在原起落点连线附近；允许起飞早期在既有跟踪裕量内小幅回撤，后半程沿前进方向保持单调，禁止越过终点。
4. 通过障碍角点附近的倾斜分离面，构造允许抬升、转移、下降相互过渡的空间约束。
5. 求解后重新构造完整走廊并检查，不能仅凭种子轨迹对应的线性约束宣告有效。

这使优化器具备推迟早期前移、先建立净空的自由度。它不是独立的标量 `s(t)` 优化器，也没有把全部摆动改为任意三维绕障：异高楼梯摆动仍保留原固定 XY 路径，常规可行圆弧优先。

### 3.2 改善 IK/小腿非线性细化

- 在进入完整 QP 前，提前拒绝不可达的固定起落边界，减少对无法由内部时序修复的问题重复求解。
- 联合优化时，工作空间高度截面随 XY 变化进行局部线性化，避免把某一 XY 位置的 Z 限制错误固定到整个运动过程。
- 每次细化重建当前候选的 IK/小腿切面，避免历史切面持续排除新的可行进度。
- 为候选相关的非线性切面增加恢复求解；足端几何、物理导数和端点仍保持硬约束。带松弛的中间迭代不能直接作为有效轨迹发布，必须重新通过原始检查。
- 非线性细化次数限制为两次，保留 41 点复核，避免失败候选耗尽 MPC 时间预算。离散复核仍不是连续全腿避碰证明。
- 当名义峰值已被整腿查询判为不可达时，不再把它作为额外硬下界；地形净空和边界约束仍保留。

### 3.3 改善种子、净空与失败续接

- 同高跨障名义峰值使用实际观测碰撞棱柱的最高点，减少细杆被稀疏插值遗漏的问题。
- 区分普通地面抬脚高度与障碍几何厚度，避免重复叠加净空导致峰值超出腿部工作空间。
- 对尚未起飞、起落事件一致的跨障摆动，复用上一轮已发现的内部时序，随新起落点变形后重新验证；不把已失败的未来续接直接冻结为触地承诺。
- 将抬升再转移候选集中在优化器管理，避免规划器再次重复相同的昂贵求解。
- 真实跨障失败时优先保留已有足端 QP 候选，减少退回更低名义圆弧的情况；该续接仍可能缺少完整小腿/地图证书，不能描述为“不可行回退已彻底解决”。

## 4. 落足选择与下一次起飞筛选

涉及文件：

- [PerceptiveLeggedReferenceManager.cpp](../src/perceptive/interface/PerceptiveLeggedReferenceManager.cpp)
- [ConvexRegionSelector.cpp](../src/perceptive/interface/ConvexRegionSelector.cpp)
- [ConvexRegionSelector.h](../include/ocs2_quadruped_controller/perceptive/interface/ConvexRegionSelector.h)

### 4.1 从支撑可行扩展到下一步可行

当前在原支撑起、中、末检查基础上进一步增加：

- 对候选落点检查地图实际表面高度，减少拟合平面向障碍外延伸造成的“悬空落足”。
- 即使附近无凸起障碍，也检查候选在支撑末端的 IK；无碰撞不代表可达。
- 为尚未承诺的未来落足预留足端与整腿跟踪误差，区分地面支撑接触和自由空间中的障碍净空。
- 根据下一次计划摆动的终止事件和预计落点，判断下一步是否真正会经过当前障碍，避免远处障碍过早拒绝有用的接近步。
- 在原固定摆动窗口内，枚举有限的抬升时间比例、水平 staging 位移和高度，检查 C2 抬升的导数界限、IK 和小腿净空。
- 用下游地面观测区分孤立横杆与持续抬升的楼梯，避免把横杆筛选策略无条件施加到楼梯踏面。

该检查是有界采样筛选，不是完整下一步轨迹优化，也不是动力学可行性保证。

### 4.2 避免“筛选点安全、执行区域不安全”

基线对候选点的筛选不能保证同一多边形内其他位置也安全。当前新增：

1. 对构造、收缩多边形后实际保留的投影点重新筛选。
2. 名义候选失败时搜索邻近平面区域，减少重复返回同一不可行区域的问题。
3. 对需要局部限制的落足，在选中点周围收缩区域，检查顶点和边中点；最多八次收缩，失败时不发布原始未筛选多边形。
4. 区分完整筛选可行与仅支撑可行，保留未解决下一次起飞的状态；不能把支撑通过等同于下一步通过。
5. 已准入摆动的实际终端优先于尚未准入的预测终端；必要时围绕既定终端重筛局部区域，避免执行中更换目标。
6. 超出有限目标轨迹时间范围时，落足预览按目标速度延续机身位置，与摆动工作空间预览保持一致。

局部区域仍是采样近似，没有证明整个凸多边形内的非线性 IK/小腿可行集合均成立。

### 4.3 增加机身净空预览

参考管理器加入跨障期间的机身高度引导：同时检查当前支撑腿、障碍上方的摆动姿态，以及落地后的支撑姿态；参考保持区间延续到对应支撑结束。该引导提供运动学上有依据的高度目标，最终是否实现仍由 MPC 接触动力学决定，不能视为独立的稳定性保证。

## 5. 地形与小腿几何处理

涉及 [TerrainGeometry.cpp](../src/interface/constraint/TerrainGeometry.cpp) 和 [TerrainSafetyCorridor.cpp](../src/interface/constraint/TerrainSafetyCorridor.cpp)。

| 改动 | 具体作用 |
|---|---|
| 新增方向相关的整腿跟踪净空计算 | 用足端到膝部的雅可比传递关系计算误差在分离面法向的投影，减少统一立方体膨胀在角点引入的额外保守性 |
| 新增胶囊有符号净空恢复 | 胶囊进入占据体时提供抬升方向，减少地图内部格子侧面产生不合理横向逃逸梯度 |
| 穿透区间裁剪 | 只考察小腿实际处于该障碍水平范围内的段，减少脚已越过但拖后膝部仍近障时的不合理整体抬升要求 |
| 新增线段最高观测地形查询 | 同高跨杆名义高度和 QP 使用一致的碰撞柱信息 |
| 等高相邻地图柱精确合并 | 不改变占据体积、不使用高度容差，减少重复分离面和 QP 行数；观测柱与未知柱分别保留 |
| 走廊增加倾斜角点分离面 | 对完整凸包顶点验证候选平面，允许圆滑轨迹绕过上角点 |
| 修正倾斜面垂直截面计算 | 计算上下界时纳入 XY 项及法向 Z 分量，避免沿用水平面的简化公式 |

这些改动提高几何表达的一致性并减少部分保守性。规划采用的几何近似与 Gazebo 实际 URDF 形状仍有区别，需保留真值几何审计。

## 6. MPC 落足与关节约束

涉及 [PerceptiveLeggedInterface.cpp](../src/perceptive/interface/PerceptiveLeggedInterface.cpp)、[FootPlacementConstraint.cpp](../src/perceptive/constraint/FootPlacementConstraint.cpp) 和 [PerceptiveLeggedPrecomputation.cpp](../src/perceptive/interface/PerceptiveLeggedPrecomputation.cpp)。

- 对启用地形及小腿约束的配置，增加 URDF 关节位置软约束，在运行、事件前和终端代价中使用一致关节范围。
- 增加 `JointPositionViability` 状态输入约束，用当前关节位置和 shooting 间隔内的 qdot 限制下一步运动；测量初态已越界时允许有限恢复，不强迫初态跳变。该约束在行走预览中启用，避免直接套到原蹲起初始化。
- 对标记为局部落足区域的触地事件增加硬区域约束，仅作用于该次落地腿，取消事件处的普通空间松弛；补充事件前预计算。
- 地形普通落足及触地半空间按法向长度归一化，距离使用米，避免多边形边长改变软代价尺度。
- 地形普通落足从 relaxed log barrier 改为 `SquaredHingePenalty(mu/delta², 0)`：合法区域内值、梯度、Hessian 为零，越界仍有有限恢复梯度。
- [task.info](../../../descriptions/cyberdog_description/config/ocs2/task.info) 的 `footPlacement.delta` 从 `1e-4` 改为 `0.005 m`，当前 `mu=1e-2`，对应平方惩罚参数 `mu/delta²=400`。

非地形分支仍用原对数障碍公式，但共享配置的 delta 已变化，本轮没有盲走闭环等价性结论。足端碰撞代价整体改为合法空间零代价的 candidate10 已撤回，不属于最终改动。

## 7. 从规划到执行的一致性

涉及 [NormalVelocityConstraintCppAd.cpp](../src/interface/constraint/NormalVelocityConstraintCppAd.cpp)、[WbcBase.cpp](../src/wbc/WbcBase.cpp)、[WeightedWbc.cpp](../src/wbc/WeightedWbc.cpp) 和 [StateOCS2.cpp](../src/FSM/StateOCS2.cpp)。

- 新增水平进度变化识别接口。对已重分配内部水平时序的摆动，MPC 使用三维约束，WBC 跟踪完整样条，减少 MPC 提前前移破坏抬升顺序的问题；普通摆动保留原水平自由度。
- 普通硬 Z 路径直接使用样条 p/v/a 构造竖直 WBC 跟踪，减少将策略插值残差转成加速度的问题。
- 高净空跨障摆动增加关节伺服目标补偿：在实测机身姿态下求解对应足端目标，经过 IK、关节位置和速度检查后平滑混合，减少关节 PD 与笛卡尔 WBC 目标冲突。
- 普通摆动补偿只作用于原先指定的竖直路径；已有重排进度或在线更新使用完整参考。支撑腿不采用此摆动补偿。
- 下发的关节 p/v 改为 WBC 生成的命令；净力矩预览中的硬件 PD 项使用相同命令。
- 新 MPC 策略到达，以及对缓冲策略做准入预览时，重置差分历史，避免把两个策略之间的跳变除以伺服周期误认为物理加速度。
- 增加计划关节、实测关节和实际下发关节目标等诊断字段。

这些实现扩大了执行一致性的检查范围，但横障试验仍失败，不能据此认定参考到实际的跟踪误差已消除。

## 8. 世界行进线保持

涉及 [TargetManager.cpp](../src/control/TargetManager.cpp) 和对应头文件。

- 用积分得到的世界平面行进线作为目标原点，只沿指令方向吸收实测进度，避免每轮横向漂移重新定义行进线。
- 持续直行时使用锁定 yaw 旋转速度指令，避免 yaw 扰动改变世界运动方向。
- 新起步采用当时航向，主动转弯沿用转向逻辑；停止后保持已计算的制动目标。

这属于参考生成修复，不是额外降低测试速度或驱动层强制车道纠偏。

## 9. 回归与验证工具

在原有测试目标中增加联合优化、边界连续性、生产装配、局部落足区域、关节可行性和执行一致性检查。新增检查包括：

- [command_ramp_regression.cpp](../../../test/src/minvo_test/src/command_ramp_regression.cpp)：直行期间 0.12 rad yaw 扰动不转动世界行进线。
- [nominal_control_regression.cpp](../../../test/src/minvo_test/src/nominal_control_regression.cpp)：半空间缩放后的值/Jacobian 一致；合法落足区域零代价、梯度、Hessian；越界有有限恢复梯度。
- [swing_qp_regression.cpp](../../../test/src/minvo_test/src/swing_qp_regression.cpp)：扩展摆动 QP 和连续性场景。
- 控制器原有走廊、在线重规划、执行契约自检补充相应边界案例。
- Gazebo 驱动、诊断和真值几何审计扩展，记录实际安装库及参数哈希，并将失败、超时保留在统计中。

本轮按 [QUICK_START.md](../../../../../QUICK_START.md) 的方式定向编译，六项 minvo CTest、两项在线接续/执行契约和走廊自检通过。本文仅做差异整理，没有再次构建或启动仿真。

## 10. 当前实测结果与未解决项

下表均为最终保留 candidate4 的相同安装库/参数，速度为指令速度，不能理解为全程实际恒速。

| 指令速度 | 单根 10 cm 横障 | 连续 2/4/6/8/10 cm 横障 | 七级 10 cm 楼梯 |
|---|---:|---:|---:|
| 0.14 m/s | 2/3 | 1/3 | 4/5 |
| 0.20 m/s | 2/3 | 0/1 | 4/5 |
| 0.25 m/s | 1/3 | 0/1 | 2/5 |

同转向平地对照三档各 1/1。楼梯通过轮次均完成终点三秒实际足端位置复核；15 轮楼梯小腿/膝审计缺失帧为 0。存在浅接触记录，离散采样不能证明连续无碰撞。

仍未解决：

1. 横障总体可靠性不足，尤其是 0.25 m/s；不能用单次四脚越线替代通过后的稳定保持。
2. 当前生产配置 `checkSwingReference=false`、`verifySwingOutput=false`，仍可能执行未完整认证的名义续接。
3. 下一次起飞、IK 和小腿筛选主要是局部线性化/采样检查，不是完整动力学可行性证明。
4. 在线改轨在这些路线中缺少足够实际准入样本，到达终点不能直接算作在线更新有效性验证。
5. 没有使用相同依赖、参数、三档速度和全部种子对 `c077802` 完成成套 A/B 复验，因此表中结果不能直接称为相对远端基线的成功率提升。

详细试验记录见 [10 cm 稳定性验证报告](stability_10cm_2026-11-26.md)。最终安装库 SHA256：

```text
106d03e4cbe5dd12d13dd956cd528485dcb8403f1fb9f54602837f168bf9387f
```

## 11. 审查与复现入口

从工作区根目录执行以下只读命令，可查看该固定基线到当前生产源码的差异：

```bash
git -C src diff c07780257873af212019b6ca705bd632f259b900 -- \
  quadruped_ros2_control/controllers/ocs2_quadruped_controller/src \
  quadruped_ros2_control/controllers/ocs2_quadruped_controller/include \
  quadruped_ros2_control/descriptions/cyberdog_description/config/ocs2/task.info
```

本次 10 cm 稳定性轮次的六文件增量另保存在 `log/stability_10cm_20261126/final_changes.patch`，它只比较本轮前快照，不代表相对 `idea_dev` 的全部差异。试验自动汇总为该目录下 `validation_summary.json`；原始 manifest、失败日志和撤回候选均保留。
