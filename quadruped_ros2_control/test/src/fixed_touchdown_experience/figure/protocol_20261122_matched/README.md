# 构建授权后的固定触地实验验证

## 结果

本批使用实际重新构建的控制器和离线测试二进制。统一绘图入口为 `scripts/plot_figures.py`，输出 PDF、SVG、600 dpi PNG、图注和面板对齐记录。原始输入、失败试验及源代码/二进制哈希保存在 `data/protocol_20261122_matched`。

**全程名义几何通过率提高，12/14 cm 整机稳定通过仍未验收。** 离线规划率不作为机器人执行成功率。

## 算法与工程验证

1. 控制器候选提交和实际激活、两套离线入口均复用 `SwingCollisionCertifier`，检查完整剩余曲线。仅中段 MINVO 走廊通过不能触发全程安全结论。中间版本 `protocol_20261122_certified` 实际拦住此前 199 条末段碰撞候选，剩余 1720 条均独立核验通过。
2. Gazebo 日志显示，部分状态拼接后固定的 XY 曲线会离开按旧参考选出的水平避障面，Z 向 QP 无法修正这些面。新增共享的 `buildStateMatchedCorridor()`，以实测 p/v/a 的 Hermite 拼接参考选面，同时计入原准入余量比例和激活不确定性。随后保持原 Z 向 QP、固定触地 p/v/a、20 mm 跟踪收缩及物理导数上限。
3. `swing_replan_selfcheck` 的回归案例验证旧面拒绝、状态匹配面可准入，且起点状态和原触地点保留。实际 Gazebo 中仍存在其他固定边界/走廊限制，本修复没有消除所有拒绝。
4. 拒绝日志增加固定约束类别、走廊相位/法向量、位置偏差和速度偏差，便于区分不可调整几何面与动力学边界。真值地图隔离新增 `--map-visible-from-start`，启动时即提供世界几何地图，明确标为介入诊断；不能当作感知算法的结果。

生产 task.info 与正式上一批一致，SHA256 为 `4b23449161861fdef6137900dc4003fe2a14a4a34ea6415fe448ca2e89b9a545`。高度硬上限 20 cm、跟踪收缩 2 cm、最短剩余时间 120 ms、速度 3 m/s、加速度 80 m/s²和 jerk 12000 m/s³均保留。未通过放宽状态门限来制造准入。

## Fig. 7：整体与最佳剩余时间区间

[Fig. 7](fig7_feasibility_heatmap.pdf) 比较最初版本和本批。每版 56 格，每格 100 个配对起落点平移种子，所有失败留在分母。成功要求实际通过离线提交检查，且独立自适应 Bernstein 球体—障碍棱柱/地面包络检查完整剩余曲线。独立检查容差 1 nm，最大细分深度 20，无法证明分离计失败。

| 版本 | 全程几何通过 | 接受后独立核验碰撞 | 接受后无法判定 |
|---|---:|---:|---:|
| 最初版本，补做独立审查 | 1233/5600（22.0%） | 35 | 0 |
| 仅新增全程提交检查的中间版本 | 1720/5600（30.7%） | 0 | 0 |
| 本批状态匹配选面 | **2010/5600（35.9%）** | **0** | **0** |

本批与最初版逐条件配对，780 条由失败变成功，3 条由成功变失败，净增 777 条。相对仅新增提交检查的版本，净增 290 条。10 cm / 250 ms 的几何通过率从 0% 提升至 46%。

| 高度 | 剩余 250 ms | 剩余 300 ms | 剩余 350 ms |
|---|---:|---:|---:|
| 10 cm | 46% | 73% | 73% |
| 12 cm | 0% | 67% | 66% |
| 14 cm | 0% | 0% | 65% |
| 16 cm | 0% | 0% | 0% |

按用户确认，突出“最佳剩余时间区间”：对 10、12、14、16 cm 等权计算，选取平均率最高的两个相邻时间格，为 **300–350 ms，344/800（43.0%）**。这是观察数据后的探索性选择，同时展示完整网格。它不是独立确认试验，也不是 12/14 cm 整机成功率。当前提交接受率与独立全程核验率重合，图中省略重合曲线，图注明确说明。

独立敏感性扫描把接触过渡相位从 0.25 调为 0.235，其余参数不变，得到 2122/5600（37.9%），350 ms 的 10/12/14 cm 分别为 84%/75%/77%，接受后碰撞仍为零。此组保存在 `sensitivity/phase235`，正式 Fig. 7 保持默认 0.25。16 cm 仍受 20 cm 高度上限、收缩和严格几何间隙限制。

## Fig. 2、3、6 的来源

- **Fig. 2**：[10 cm](h10/fig2_fixed_touchdown_timing.pdf)、[12 cm](h12/fig2_fixed_touchdown_timing.pdf)、[14 cm](h14/fig2_fixed_touchdown_timing.pdf)。沿用先前同一二进制冻结采集的 67 轮 Gazebo 原始数据，各高度按采集顺序选前 100 个合格 overlap 触地事件。±15 ms 内分别为 64%、70%、68%。图中超出 ±20 ms 的观测仍在分母。该组描述旧采集版本，不宣称是本批控制器的重新测量。
- **Fig. 3**：[10 cm](h10/fig3_continuous_safety.pdf)、[12 cm](h12/fig3_continuous_safety.pdf)、[14 cm](h14/fig3_continuous_safety.pdf)。使用本批机制轨迹；3 个等距 X 检查点漏掉旧参考碰撞，30 点可检出。检查点数量按已披露的 3–30 后验搜索规则选取，只证明粗检查存在漏检。40 条实例化机制轨迹的完整剩余曲线均通过独立包络核验。
- **Fig. 6**：[参考与执行](fig6_reference_execution.pdf)。三种控制设置的参考虚线、实际实线及 20 mm 预算均有图例。沿用 `protocol_20261121` 的三条真实执行记录，不能作为本批稳定性证据。

## 构建和复核

用户已明确允许本阶段构建。控制器和实验包构建成功，构建日志及二进制 SHA256 见 `build_logs/`、`build_state.json`。最初沙箱内 colcon 在子进程完成后停留，已终止该调度进程，并在主机环境成功完成构建；后续构建与 Gazebo 运行互斥。

三个 C++ 自检通过，Python 为 **35 passed / 1 skipped**。独立样条重建最大误差约 3.05e-16，终点 p/v/a 最大残差约 1.85e-12。18 个最终 PDF 的碰撞审查全部 PASS，字体均不低于 5 pt；12 个多面板对齐 PASS，6 个单面板不适用。图 7 和机制图已逐面板目视检查。源代码预检 3 项提示已审阅，解释在 `qa/summary.json`。

复现：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
EXP=src/quadruped_ros2_control/test/src/fixed_touchdown_experience
D="$EXP/data/protocol_20261122_matched"
F="$EXP/figure/protocol_20261122_matched"
# 运行至新目录；原始批次不可覆盖。
ros2 run fixed_touchdown_experience feasibility_sweep "$D/task.info" "$D/new_sweep" .4
ros2 run fixed_touchdown_experience hull_export "$D/new_sweep/accepted.jsonl" "$D/new_sweep/hulls_instantiated.jsonl"
PYTHONNOUSERSITE=1 python3 "$EXP/scripts/audit_sweep_clearance.py" "$D/new_sweep"
PYTHONNOUSERSITE=1 python3 "$EXP/scripts/verify_extended.py" "$D"
MPLCONFIGDIR=/tmp/fixed_touchdown_mpl python3 "$EXP/scripts/plot_figures.py" \
  --mechanism "$D/mechanism" --extended "$D" \
  --timing-trials "$EXP/data/protocol_20261122"/timing/h{10,12,14}_repeat_???.json \
  --execution-trials "$EXP/data/protocol_20261121"/h10_{off,hocbf,full}.json --output "$F"
```

## 12/14 cm Gazebo 验证与未完成项

| 新控制器配置 | 12 cm | 14 cm | 整包重规划应用 |
|---|---|---|---:|
| 默认感知地图、默认参数 | 跌倒，0 次完成越障 | 跌倒，0 次完成越障 | 均为 0 |
| 从启动可见的真值地图、默认参数 | 跌倒，0 次完成越障 | 跌倒，0 次完成越障 | 均为 0 |
| 感知地图、相位 0.235、横向扩展 0.05 m | 跌倒，0 次完成越障 | 跌倒，0 次完成越障 | 均为 0 |

六轮结果全部保留，详见 `validation_summary.json` 和 `validation/`，每轮记录源代码、二进制、参数和世界哈希。真值地图组在启动约 1 s 即发布完整障碍，没有人为晚显露。默认感知组仍存在大量未知插值网格拒绝。真值组排除未知网格拒绝后，仍出现 IK 工作区间无效、QP 不可行、固定加速度边界超限、固定水平走廊面不满足以及足端速度偏差超过 0.4 m/s。不能把这些拒绝全归因于地图，也不能把位置误差较小视为状态门限通过。

状态匹配选面解决了回归案例中的旧水平面选择问题，未消除整机的全部几何和跟踪限制。它还会在激活/重接时刻增加准确分段，让 QP 有不同的局部自由度，因此本批零状态偏差离线扫描的变化也包含结点分段效应，不能把 290 条净增全部归因于实测 XY 纠偏。

扫描中，对剩余时间至少 120 ms 的 4000 条尝试，前一提交检查版本总耗时中位数/95 分位/最大值约为 0.66/3.83/5.02 ms，本批为 3.71/28.77/87.23 ms。这些是离线同机实测，未隔离系统负载，不构成硬实时基准；不过局部自由度和 QP 规模确有增加，当前不能承诺实时收益。详细值保存在 `validation_summary.json`。本批仍为实验改进版本，尚未达到用户要求的 12/14 cm 稳定越障。

追加朝向隔离试验 `validation/h12_aligned_oracle_0`：12 cm、真值高度层、初始 yaw=π、种子 20261123，保留相同控制参数；在仿真 8.886 s、机身 x=0.446 m 时跌倒，尚未接近 x=−1.2 m 的障碍，在线重规划应用 0 次。该试验不能用于评估障碍规划器的越障能力，也不能据此认定转向是此前六轮失败的根因。结果与清单已归档到 `validation_summary.json`，正式图与扫描数据不受影响。
