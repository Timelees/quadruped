# 第 4.5 节三组机制图的实现与运行

新入口 `paper_mechanism_sweep` 直接链接控制器库，调用 `buildStateMatchedCorridor`、`admit`、`instantiate`、`swingDerivativeBounds` 和 `SwingCollisionCertifier`。不复制优化器、不改生产控制参数、不修改已有历史数据。CMake 已增加目标和脚本安装规则。原 `feasibility_sweep` / `run_extended.py` 的数据格式与使用方式保留。

## 运行

遵守工作区约定，脚本不执行任何构建。请在用户明确发起构建、生成新目标之后，加载 ROS 和工作区环境运行。未安装新目标时，runner 明确报错；不会回退到旧二进制或伪造数据。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
EXP=src/fixed_touchdown_experience
TASK=src/quadruped_ros2_control/descriptions/cyberdog_description/config/ocs2/task.info
MPLCONFIGDIR=/tmp/fixed-touchdown-matplotlib python3 "$EXP/scripts/run_paper_mechanisms.py" \
  --task "$TASK" --data "$EXP/data/paper_mechanisms_001" \
  --figure "$EXP/figure/paper_mechanisms_001" --replicates 100 --mode all
```

`--data` 和 `--figure` 使用新目录；数据目录的父目录必须存在。`--executable /绝对路径/paper_mechanism_sweep` 可指定已构建目标。`--mode heatmap|delay|hermite` 单独扫描一组。建议先用 `--replicates 2` 验证新构建的运行链路，再开展正式扫描；两种规模分别存档，不能混合为同一批样本。

默认 100 个种子、每种子 231 次尝试，共 23100 次真实算法调用。runner 先采集、保存 task 配置和二进制 SHA256，再独立复核，最后绘图。每次尝试保存拒绝原因；未生成候选的指标为 NaN，失败样本仍保留在尝试总数内。

单独复核与绘图：

```bash
python3 "$EXP/scripts/verify_paper_mechanisms.py" "$EXP/data/paper_mechanisms_001"
python3 "$EXP/scripts/plot_paper_mechanisms.py" \
  --data "$EXP/data/paper_mechanisms_001" --figure "$EXP/figure/paper_mechanisms_replot"
MPLCONFIGDIR=/tmp/fixed-touchdown-matplotlib python3 -m pytest -q "$EXP/test/test_paper_mechanisms.py"
```

## 图 1：剩余时间与障碍高度

- 采用文稿的方案 A，高度 2–12 cm、间隔 2 cm；T 为 50–350 ms、间隔 50 ms。没有把高度和横向侵入合并为同一变量。
- 固定原摆动 `[0,0.4] s`、步长 0.2 m。每个 seed 的整体 X 平移在 ±1 cm 内；同一个 seed 在全部格点使用同一条旧参考的对应 p/v/a，不重新随机状态。
- `plan_pass`：生产参考轨迹规划门通过。**未接入机器人 IK 工作空间，不能直接称为式（22）全部约束的 P_plan**。
- `algorithm_accept`：规划、实际边界误差族认证、完整剩余曲线碰撞证书、终端 p/v/a、名义旧参考等待区间安全、最大运输年龄及起终点兼容检查均通过。**这是离线算法门，不是包含 WBC/HOCBF/执行管束的完整 P_adm**。
- 第三面板保留闭环执行成功率位置并明确标为 Not measured，不用离线认证率替代 P_exec。
- `baseline_curve_status`：旧参考剩余段的证书状态（0=ProvenSafe，1=CollisionDetected，2=Unknown），用于区分原本安全、碰撞修复和未决样本。`initial_compatible` / `terminal_compatible` 保存静态球–障碍距离检查；这些不兼容样本不被悄悄删除。
- `min_remaining_s` 来自真实配置，低于它的拒绝是配置门槛，不得解释成机器人动力学极限。无趋势强制、无事后挑选“最佳时间窗”。

输出 `remaining_time_feasibility.{pdf,svg,png}` 与逐格点分母、通过率、Wilson 区间 CSV。

## 图 2：规划延迟与激活时钟

配对控制变量：高度 4/8/12 cm，请求时刻 80/160/240 ms，注入运输延迟 0/20/40/60/80/100/140 ms。每对 A/B 使用相同旧参考、请求、实际激活时刻、残差符号和实际状态。

- A（request_clock）故意在请求时刻构造候选，误差预算不传播；B（activation_clock）在实际计划激活时刻构造候选，并按式（34）传播预算。两者最终都经过真实激活实例化门，避免为消融组故意绕过生产安全检查。
- 模型为**已知名义输入沿旧样条运动，叠加常值有界 Z 向加速度残差**。初始误差分别取配置界的正/负边界；位置残差 `ep + ell*ev + ell²*w/2`，速度残差 `ev + ell*w`。这是验证式（34）的受控回放模型，不是机器人状态预测精度实验，也没有把未来实测状态假装成在线观测。
- 名义输入已知时，B 的预测等于旧参考在激活时刻的名义状态；这与控制器生产流程中的常加速度近似不同。实验复用同一候选构造、QP 和认证算法，但不声称测到了控制器预测器的闭环误差。
- `prediction_*_error` 比较实际激活状态与各方法预测边界；`reference_*_error` 比较实际状态与优化候选在激活时刻的状态，二者独立保存。图中误差画中位数及 10–90% 范围，虚点线为式（34）界。
- `set_violation` 对 A 使用未传播误差集，对 B 使用传播误差集；不把已知模型残差超界和 QP 失败混为一谈。拒绝率条件分母为“误差集超界或超过配置运输年龄”的尝试；无此类尝试时为缺测，不是 0% 或 100%。激活实例化有可能安全修复 A 的偏差，因此不预设 A 必须全部拒绝。
- 终端保持率针对已成功规划的候选统计；离线接受率针对全部尝试统计，分别导出条件分母。
- `delay_s` 是注入的运输延迟；`solve_ms` 是实测 admit 调用耗时；`total_ms` 包括实验诊断耗时。**没有把求解墙钟叠加到注入延迟上，也不称为实测 MRT 延迟**。
- 等待期间只认证旧参考曲线，不含扰动运动管束及整机控制证书。

输出 `planning_delay_activation.{pdf,svg,png}`、聚合 CSV、条件分母 CSV 和完整逐尝试数据。

## 图 3：Hermite 修正时长

高度 4/8/12 cm，T 为 160/240/320 ms，η 为 0.05/0.10/0.20/0.35/0.50/0.75/1.0；δ=ηT。每个 seed 固定同一组 Z 向 Δp（2–6 mm）、Δv（0.01–0.05 m/s）、Δa（0.05–0.20 m/s²），遍历所有条件而不重复抽样。

- 原始 Hermite 候选从生产 `instantiate(old, ...)` 取得；即使返回认证拒绝，已构造的候选仍可用于解释几何和导数负担。候选不存在时不虚构指标。
- 准入候选来自生产 `admit`，采用同一个解析 Hermite 修正并检查剩余走廊、导数及固定触地状态。拒绝时若候选已构造，可保留它用于诊断，但不计入通过；CSV 单独导出 `n_attempted` 和 `n_available`。
- `geometric_margin_m` 为重新映射后 MINVO 顶点相对几何平面的最小余量，计入足球中心平移；这是走廊平面充分下界，不是到所有障碍的精确最短距离。`margin_m` 另保存收缩后规划平面的最小行松弛。
- 速度、加速度、jerk 使用与控制器一致的物理时间 Bernstein 包络最大绝对分量上界，不用离散采样最大值冒充连续时间证书。
- `evaluation_cost` 是统一的、无量纲的比较泛函：在剩余区间对“相对旧参考的位置差除以 0.06 m”及 1–3 阶导数差除以对应物理上界后的平方和取时间平均。对全部联合节点分段用 6 点 Gauss 积分，精确积分平方五次多项式（舍入误差除外）。**这是显式比较代价，不是生产 QP 的内部目标函数或式（20）数值**。
- 验证器用独立 Cox–de Boor 求值检查原始 Hermite 符合式（36）、激活 p/v/a、原终点 p/v/a、C2 连续性和导数上界；不是以候选存在推断认证通过。

输出 `hermite_duration_feasibility.{pdf,svg,png}`，原始/优化指标聚合 CSV，以及按高度和 T 分层的通过率 CSV。置信区间是配对场景尝试的描述性 Wilson 区间；这些种子不是独立机器人试次，不据此作闭环显著性推断。

## 验证与图稿边界

绘图时执行多面板对齐检查并输出 alignment JSON。真实 C++ 新数据生成后，PDF 仍需文字/碰撞审查和逐面板视觉检查；未运行真实新数据前，不生成用于论文的假图，不宣称导数趋势或接受率结论。三个图都附带 `scope.json` 明确未测的工作空间、WBC 和执行指标。

初次实现阶段遵照工作区要求未主动构建；随后用户明确授权构建和运行，现已完成构建、23100 次机制扫描、独立复核和 42 次整机 Gazebo 越障试验，最终结果见下节。

验证记录：新增 7 项测试通过；绘图源码预检无 FAIL。全包测试使用系统 Python 依赖后为 13 通过、1 失败；失败为旧 `test_isolated_reveal_preserves_selected_obstacle_geometry` 将障碍 X 硬编码为 -2.4，而当前世界中该值为 -4.5，与新增机制入口无关。默认用户 Python 还存在已有的 SciPy/NumPy ABI 冲突，采集后的独立复核和新绘图本身只使用 NumPy/Matplotlib，不依赖 SciPy。

## 整机 Gazebo 越障成功率（用户确认的简化判据）

`run_gazebo_crossing_sweep.py` 使用真实控制器驱动整机 Gazebo，不使用质点跟踪模型。成功只要求：机器人由障碍前方到达后方，四个足端球完全越过 3 cm 宽障碍、机身也到达后方且高度超过 0.10 m，四足与机身均位于障碍的 1 m 通道内。不要求 IK、WBC 诊断通过，不要求通过后站稳若干秒；通过后再摔倒也保留此前发生的通过事件。球心位置从 Gazebo 模型相对足端位姿与机身世界位姿组合得到，不能直接把 link 的局部 X 当成世界 X。真值位姿缺失是基础设施异常，不记为越障失败。

```bash
ROS_LOG_DIR=/tmp/paper-gazebo-ros-log ROS_HOME=/tmp/paper-gazebo-ros \
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONNOUSERSITE=1 \
python3 "$EXP/scripts/run_gazebo_crossing_sweep.py" \
  --data "$EXP/data/paper_gazebo_sweep_new" --replicates 1 --domain 193
# 用保存的 Gazebo 位姿重新汇总，无须重跑仿真：
python3 "$EXP/scripts/run_gazebo_crossing_sweep.py" \
  --data "$EXP/data/paper_gazebo_sweep_new" --analyze-existing
# 合并整机越障数据到机制图：
python3 "$EXP/scripts/plot_paper_mechanisms.py" \
  --data "$EXP/data/paper_mechanisms_001" --execution "$EXP/data/paper_gazebo_sweep_new/execution.csv" \
  --figure "$EXP/figure/paper_with_gazebo_new"
```

整机试验覆盖高度 2/4/6/8/10/12 cm，每高度设置 7 个障碍显露请求时刻（请求剩余时间 50–350 ms）。每组默认 1 次，共 42 次，用于跑通全部条件；**单格 1 次只能表示这一次成败，不能当成充分重复的概率估计**。`--replicates N` 用于后续增加配对种子重复。

实际地图释放与规划激活存在延迟，一部分试验没有针对被显露摆动的更新决策，或者依靠旧参考已经通过障碍。因此第三热力图按“请求显露时的剩余时间”统计，横轴明确写 Requested time at reveal；前两面板仍为算法的实际激活 T。两种时间不混为一个量。CSV 同时保留请求时刻、实测显露剩余时间、可匹配时的实际决策剩余时间和已应用更新数。没有决策时不拿下一个摆动的同腿决策充数，也不会把通过障碍归功于一个未应用的在线更新。`--execution` 可选，省略时第三面板仍为未测。

采集入口的 `run_trial.py` 原来把显露相位限制为 <=0.75，不能测试 50 ms 剩余摆动（相位 0.875）；现只在试验入口开放整个 `[0,1)` 摆动区间，不修改控制器的最小剩余时间或安全门。

PDF 审查需要 PyMuPDF；可通过独立临时依赖目录的 `PYTHONPATH` 提供，无须更改系统 Python。连续代价诊断已改为精确 Bernstein 分段导数，避免重复节点的通用导数基矩阵出现 0/0；非有限代价会直接报错，不输出空白面板。


## 2026-11-24 完成的实验与最终图稿

- 机制数据：`data/paper_mechanisms_20261124_final100/`，100 个配对种子，共 23100 次算法尝试。
- 整机数据：`data/paper_gazebo_sweep_20261124_run2/`，42 次真实 Gazebo 试验，6 个高度 × 7 个请求时刻，每格 1 次。
- 最终图稿：`figure/paper_comparison_20261124/`，三组 PDF/SVG/600 dpi PNG、逐图数据、面板对齐 JSON、PDF 字体与碰撞审查报告。
- 新增 7 项回归测试通过；独立样条复核检查 26145 条候选，代价复核检查 200 条配对原始/优化候选，最大积分误差约 2.84e-14。三组最终 PDF 碰撞审查均 PASS，无 FAIL/WARN。

| 障碍高度 | 整机实际通过 / 尝试 |
|---|---:|
| 2 cm | 7/7 |
| 4 cm | 7/7 |
| 6 cm | 7/7 |
| 8 cm | 1/7 |
| 10 cm | 2/7 |
| 12 cm | 0/7 |
| 合计 | 24/42 |

统计严格按实际障碍通过事件判定，没有 IK/WBC 认证成功条件。每个请求时刻仅一次，不能将这一轮单次网格当作充分重复的 P_exec 估计。42 次中没有记录到实际应用的在线更新（applied_updates=0），因此这里只支持“当前整机系统在这些条件下的障碍通过率”，不能把这些通过归因于成功应用的在线重规划。请求显露时间和真实激活时间分别记录；第三面板使用请求显露时间，并在坐标标题中明确说明。

`execution.csv` 与 `summary.json` 是从保存的原始 Gazebo 位姿重新解析的最终结果；最终解析器已进行模型相对足端到世界坐标的变换。采集初始进程中间打印的旧统计不作为论文数据。可用 `--analyze-existing` 随时从原始记录重算。

初始 `data/paper_mechanisms_20261124_100/` 使用了重复节点下未定义的代价求值，已添加 SUPERSEDED.json 标记；使用 final100 替代。预检、pilot、未完成的图稿和环境启动失败记录保留供追溯，不混入最终 42 次分母。
