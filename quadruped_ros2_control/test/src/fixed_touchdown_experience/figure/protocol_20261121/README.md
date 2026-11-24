# 固定触地实验记录（2026-11-21）

本轮按《实验做法.md》运行生产算法机制试验、Gazebo 越障、凸包比较和 5600 次规划扫参。使用 CyberDog 参数，离线主试验的摆动时间为 0.4 s，水平位移为 0.20 m，参考中高参数为 0.085 m，起落脚竖直速度为 0.10 和 −0.03 m/s。走廊竖向扩展为 0.08 m，跟踪余量为 0.02 m，重规划最短剩余时间为 0.12 s。Gazebo 前进指令为 0.25 m/s。原始记录、运行时配置、世界和校验结果在 [数据目录](../../data/protocol_20261121/)。

| 图 | PDF | 本轮结果 |
| --- | --- | --- |
| 1 摆动中途更新 | [10 cm](h10/fig1_trajectory_update.pdf) · [12 cm](h12/fig1_trajectory_update.pdf) · [14 cm](h14/fig1_trajectory_update.pdf) | 每个高度 28 个发现时刻与传输延迟组合。10 cm 有 3 条实例化通过，所示实例在 20 ms 发现、35 ms 激活，仍在 400 ms 落脚。12 cm、14 cm 各 28 条均无走廊证书，图中保留旧参考和拒绝条件。障碍中心位置敏感性检验也只观察到 10 cm 激活通过。 |
| 2 触地时差 | [10 cm](h10/fig2_fixed_touchdown_timing.pdf) · [12 cm](h12/fig2_fixed_touchdown_timing.pdf) · [14 cm](h14/fig2_fixed_touchdown_timing.pdf) | 每个高度选取 100 个 Gazebo 接触观测。±10 ms 的占比分别为 53%、40%、47%。详见下表。 |
| 3 净空随 X 位置变化 | [PDF](h10/fig3_continuous_safety.pdf) | 10 cm 同一实例的认证区内，旧、新参考最小球面净空约为 −34 mm 与 +22 mm。30 个等距 X 检查点有 10 个测到负净空。本例显示了整段认证与更新效果，未复现检查点全部通过却在点间穿透的情况。 |
| 4 终端边界 | [PDF](h10/fig4_terminal_boundary.pdf) | 位置、速度、加速度残差范数分别约为 5.55×10⁻¹⁷ m、3.47×10⁻¹⁸ m/s、1.24×10⁻¹³ m/s²。 |
| 5 状态接续 | [PDF](h10/fig5_state_splicing.pdf) | 以旧参考 p/v/a 作为离线激活状态，放大显示连续接续。 |
| 6 足端执行 | [PDF](fig6_reference_execution.pdf) | 名义、HOCBF、HOCBF + 误差管各有一条真实 Gazebo 摆动，选取规则为距离障碍中心最近的完整前进摆动。三条摆动的实测最小净空约为 +20.57、−0.19、+18.37 mm，最大位置跟踪误差约为 37.35、218.79、42.71 mm。这是单轮对照。 |
| 7 可行性热力图 | [PDF](fig7_feasibility_heatmap.pdf) | 56 格，每格 100 次。候选认证通过 1360 条，最终实例化 1268 条。50/100 ms 均低于 120 ms 门槛。12–16 cm 的较长时间格均无走廊证书。10 cm 在 350 ms 达到 8% 实例化率。 |
| 8 重规划延迟 | [PDF](fig8_replanning_latency.pdf) | 按离线和 Gazebo 分别记录走廊、候选、实例化及在线时延。 |
| 9 MINVO 与 Bernstein | [PDF](fig9_minvo_bernstein.pdf) | 独立 0.4 s 五次 B 样条的两个区段中，MINVO 的 XZ 投影面积分别小 10.79% 和 7.56%。逐方向余量有正有负。机制轨迹的投影面积反而略大，凸包收益依赖曲线和方向。 |
| 10 WBC 控制输入可行性 | [PDF](fig10_real_input_feasibility.pdf) | 连续路线的有效硬约束见证距障碍足印约 0.942 m。独立校验的见证残差为 2.13×10⁻¹⁴（各行原始单位）。[隔离试验补图](wbc_isolated_h10/fig10_real_input_feasibility.pdf) 记录一次实际启用安全投影的样本，所在摆动距障碍足印 0.850 m，最大硬安全不等式残差 6.65×10⁻¹³。两轮均未在跨障摆动取得模型有效的硬约束见证。 |
| 11 HOCBF 安全函数和残差 | [PDF](fig11_hocbf_residual.pdf) | 选中摆动与障碍足印重叠，保留负鲁棒残差及失败状态。 |

图 2 以足端力上升沿为触地观测，以记录到的步态计划转相为时间零点。输入包括单障碍往返、单程和跌倒前的前进阶段。每组选取时优先保留足端参考与障碍足印重叠的观测，其余按运行和观测的输入顺序补齐。±20 ms 以外的点没有画在坐标范围内，仍计入 100 个观测的分母。

| 障碍高度 | 有效前进观测总数 | 图中与障碍足印重叠 | 全图在 ±10 ms 内 | 重叠样本在 ±10 ms 内 | 超出 ±20 ms |
| --- | ---: | ---: | ---: | ---: | ---: |
| 10 cm | 153 | 22 | 53/100 | 10/22 | 12 |
| 12 cm | 220 | 29 | 40/100 | 7/29 | 35 |
| 14 cm | 140 | 26 | 47/100 | 13/26 | 21 |

连续路线从 2 cm 逐级到 12 cm。两轮都在 12 cm 障碍前部跌倒，记录终点 X 分别为 −3.125170 m 和 −3.125003 m。两轮的重规划日志均未记录整包提交。隔离的 12 cm 单障碍有一轮越过后稳定保持，14 cm 未观察到满足稳定到达判据的运行。独立机制试验和整机运行的参考及激活状态不同。

热力图对同一格使用 100 个随机种子，将起落点等量平移在 ±1 cm 内，保留 0.20 m 步长。所有格共用同一组种子。随剩余时间变化的激活状态落在原参考的不同位置，实测规划可行率出现非单调变化。图表保留这些变化。扫参的所有格都没有物理触地观测。

- 状态、净空和走廊复算见 [机制原始表](../../data/protocol_20261121/mechanism/mechanism_scan.csv) 和 [独立校验](../../data/protocol_20261121/mechanism/independent_audit.json)。
- Gazebo 路线结果见 [首轮](../../data/protocol_20261121/gazebo_pilot.json)、[复跑](../../data/protocol_20261121/gazebo_route_repeat.json)、[12 cm 隔离试验](../../data/protocol_20261121/h12_full.json) 和 [14 cm 隔离试验](../../data/protocol_20261121/h14_full.json)。
- [触地源表](../../data/protocol_20261121/analysis/protocol_20261121/touchdown_source.csv) 和 [执行轨迹选择统计](../../data/protocol_20261121/analysis/protocol_20261121/execution_selection.json) 可追溯至各轮 Gazebo 原始位姿、命令参考和力采样。
- [热力图聚合](../../data/protocol_20261121/heatmap_aggregate.csv)、[5600 条试验](../../data/protocol_20261121/sweep/trials.csv) 和 [扩展数据复算](../../data/protocol_20261121/independent_verification.json) 保留每次拒绝的原因和分母。
- [WBC 见证](../../data/protocol_20261121/input_slice.json)、[隔离试验的投影见证](../../data/protocol_20261121/wbc_isolated_h10/input_slice.json)、[HOCBF 逐平面记录](../../data/protocol_20261121/hocbf_planes.csv) 和 [凸包面积](../../data/protocol_20261121/hull_metrics.csv) 支撑相应图表。

实验包构建通过。生产控制器的三个 C++ 自检通过。Python 回归 32 项通过，1 项跳过。各图提供 PDF、SVG、600 dpi PNG 和图注，PDF 碰撞检查未报告交叠，实际导出字体字号均达到 5 pt。绘图入口和复现用法见 [实验包 README](../../README.md)。

从工作区根目录用原始记录重新生成主图：

```bash
EXP=src/quadruped_ros2_control/test/src/fixed_touchdown_experience
DATA="$EXP/data/protocol_20261121"
python3 "$EXP/scripts/plot_figures.py" \
  --mechanism "$DATA/mechanism" --extended "$DATA" \
  --timing-trials "$DATA"/h{10,12,14}_full.json "$DATA"/h*_timing_?.json \
  --execution-trials "$DATA"/h10_{off,hocbf,full}.json \
  --output "$EXP/figure/protocol_20261121"
```
