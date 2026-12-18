# CyberDog 六种估计器统一观测与配对消融

[构建与复算](../../../../../StateEstTestQuick_start.md) · [归档](../../../../../StateEstUnified36.zip) · [逐路线](unified36/metrics.csv) · [分组](unified36/summary.csv) · [STA 开减关](unified36/sta_delta.csv) · [独立闭环](unified36/solo.csv)

**建议优先验证关闭 STA 的 OPESKF。** 同步仿真中，它在 11 条路线上的位置 ATE 和 1 m 位置 RPE 均低于关闭 STA 的统一 ESKF。两项等权平均改善 9.22% 和 6.23%。起伏路仍最困难，位置 ATE 为 23.33 mm，位置 RPE 为 13.11 mm。等权融合的位置 ATE 达 44.19 mm，动力学目标力的权重对结果很重要。仅有一次匹配试验，未验证实机和多种子稳定性。

## 实现与公平性边界

各控制器类位于 ocs2::legged_robot。六种滤波器并列继承 [NonlinearFilterBase](../../../controllers/ocs2_quadruped_controller/src/estimator/NonlinearFilterBase.cpp)，共用控制器生命周期、IMU 名义推进、噪声构造、接触前处理和姿态软更新。各文件实现对应的预测分布和运动学更新，线性化更新相同的分支复用 Joseph 更新。没有 PaperFilter 调度器。第 15 节旧回放仅保留在 legacy35 测试目录。

- [ESKF](../../../controllers/ocs2_quadruped_controller/src/estimator/ErrorStateKalmanFilter.cpp) 的 enhanced_eskf 使用 34 维右扰动状态。顺序是位置、速度、姿态误差、四足、两组偏置、四个局部地形高度、角速度。旋转按上一拍角速度推进，当前陀螺减偏置更新角速度，位置含二阶加速度项。旧 error_state_kalman 的角速度附加块解耦，默认选择不变。
- [InEKF](../../../controllers/ocs2_quadruped_controller/src/estimator/InvariantEKF.cpp) 在右不变误差坐标中传播和更新，群左乘注入。与 ESKF 的一阶模型等价，在落足克隆、地形和姿态处理前转回公共坐标。
- [IterEKF](../../../controllers/ocs2_quadruped_controller/src/estimator/IteratedEKF.cpp) 固定先验和掩码，足位置最多重线性化六次，协方差只更新一次。
- [UKF](../../../controllers/ocs2_quadruped_controller/src/estimator/UKF.cpp) 使用 69 个切空间采样点，旋转在 SO(3) 求均值，加入过程噪声后重新采样。足速沿用 ESKF 冻结当前 FK 及旋转投影的线性残差，足高度线性，足位置使用非线性变换。姿态软约束在所有分支统一采用工程更新。
- [MEAN](../../../controllers/ocs2_quadruped_controller/src/estimator/MeanESKF.cpp) 与 [OPESKF](../../../controllers/ocs2_quadruped_controller/src/estimator/OPESKF.cpp) 都使用上一拍 MPC 世界系目标力和由 Pinocchio 计算的体坐标质心惯量。额外线、角加速度过程噪声系数为 1 和 4，方差乘 dt。MEAN 等权平均并保留共享先验，OPESKF 从 40 维联合预测中对六维分支差做条件化。缺策略时只用 IMU。力和 IMU 过程噪声按独立处理，未标定与闭环 MPC 的相关性。

主控是原工程 A。每拍 [ContactEstimator](../../../controllers/ocs2_quadruped_controller/src/estimator/ContactEstimator.cpp) 只判定一次，各旁路共用标志、概率和动力学估计力。临时配置 contactProcessNoise=0.48，关闭足力站立兜底及 T1–T5。所有 12 个分支使用相同的 F31 规则和噪声参数，包括地形法向、滚动、相对和共同滑移、冲击、落足克隆及地形高度。足位置、速度和高度共 28 行，另有 IMU 姿态三维软约束。各自的状态、创新、地形和滑移历史独立，因此实际权重允许不同。关闭 STA 时保留滑移处理，关闭扰动注入和附加协方差。仅 MEAN 与 OP 使用动力学预测，二者之间才是纯融合权重消融。

KF 直接使用 IMU 姿态，A 使用旧工程模型，表中末两行仅供参考。主控决定接触判定和 MPC，取样轨迹依赖 A。共同观测不代表输入完全独立。不能把本轮和旧版论文回放的差值归给某一种算法。

## 同轨迹指标

种子 42，200 Hz，同步 MPC。起立前首帧只对齐真值 XY 原点，计分从行走开始。ATE 使用三维位置距离和相对旋转角。RPE 在真值三维弧长相隔 1 m 处插值，比较局部相对位姿。先按路线求 RMSE，再等权平均。CSV 用 m、rad，下表用 mm、mrad。小数用于核查配对差值，无统计显著性含义。

|方法|ATE pos|ATE att|RPE pos|RPE att|
|---|---:|---:|---:|---:|
|ESKF|9.48802|0.06390|2.65088|0.09128|
|ESKF+STA|9.48696|0.06358|2.65018|0.09079|
|InEKF|9.48515|0.06348|2.65059|0.09063|
|InEKF+STA|9.48397|0.06339|2.64991|0.09050|
|IterEKF|9.48712|0.06331|2.65012|0.09037|
|IterEKF+STA|9.48606|0.06331|2.64978|0.09037|
|UKF|9.48715|0.06328|2.65019|0.09035|
|UKF+STA|9.48630|0.06326|2.64993|0.09032|
|MEAN|44.19067|0.05920|7.02657|0.08656|
|MEAN+STA|44.21566|0.05902|7.03232|0.08633|
|OPESKF|8.61295|0.04883|2.48563|0.06967|
|OPESKF+STA|8.61332|0.04883|2.48534|0.06967|
|KF|16.10980|0.01042|3.44029|0.01377|
|A|18.52263|0.08606|3.77113|0.11839|

同一 OPESKF 加 STA 后，位置 ATE 增加 0.00038 mm，位置 RPE 降低 0.00029 mm。这种差异不足以支持启用 STA。ESKF、InEKF、IterEKF 和 UKF 之间的位置 ATE 差距也不足 0.005 mm。

## 轨迹和真值

上下两排分别关闭和开启 STA，左侧叠加 XY，右侧显示三维位置偏离。

[straight](unified36/straight.png) · [left](unified36/left.png) · [right](unified36/right.png) · [circle](unified36/circle.png) · [curve](unified36/curve.png) · [slippery](unified36/slippery.png) · [friction](unified36/friction.png) · [payload](unified36/payload.png) · [imu](unified36/imu.png) · [uneven](unified36/uneven.png) · [push](unified36/push.png)

![直线](unified36/straight.png)

## 独立闭环

各方法开启 STA 单独控制，16 秒全程低摩擦，六次均完成。各自轨迹不同，不能作为配对排名。每种方法其余路线尚未独立闭环验证。

|方法|ATE pos|ATE att|RPE pos|RPE att|
|---|---:|---:|---:|---:|
|enhanced_eskf|13.10332|0.06529|1.40333|0.08162|
|invariant_ekf|12.51279|0.06529|1.12782|0.08335|
|iterated_ekf|10.79208|0.06356|1.07138|0.08132|
|ukf|11.01381|0.07913|1.06721|0.09479|
|eskf_mean|37.67076|0.08230|7.55402|0.10908|
|opeskf|11.72745|0.09661|1.08879|0.12473|

## 验证

单包构建通过。配对文件检查时间、四足模式、STA 开关、动力学有效性、姿态和真值订阅者，记录随归档保存。八项 Python 测试包含数据错配拒绝、34 维融合代数与指标检查。历史回放完成 GLS、雅可比和静止测试，旧表一致。新算法的直接验证来自 Gazebo，未测硬实时截止期。
