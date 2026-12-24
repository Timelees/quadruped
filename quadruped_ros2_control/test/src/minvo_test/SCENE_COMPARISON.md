# 统一控制器摆动规划与论文视图（2026-11-24）

两个测试包现在共用 `config/{single,pillars,stairs}.yaml` 的地形、地图网格、起落点和名义参考。走廊 `bar` 对应 `single`。

## 楼梯图之前为什么不同

之前只统一了输入：MINVO 包仍使用默认 `SwingTrajectoryQpConfig`、5 mm 净空和虚拟跨越带；走廊包使用 task.info 中的 QP 与走廊配置。因此楼梯的地形、起落点和红色参考相同，蓝色优化轨迹不同。之前把两种优化配置作为独立方法保留，现在按本次要求统一为控制器完整规划入口。

## 当前算法与数据

两包通过 `include/minvo_test/scene_planner.h` 中的测试适配器，直接调用生产 `SwingTrajectoryPlanner::updateTerrain()`。地形自适应摆高、控制器地形模式的零起落垂直速度、MINVO QP、走廊、失败后的种子重试均由生产代码执行。测试适配器只设置单次摆动的模式时序和静态地图时间戳，读取规划器导出的样条并独立核验矩阵及连续碰撞证书。

优化配置均来自同一 `task.info`；不再覆盖横障的搜索高度和修正预算，不再用虚拟 crossing_bands 修改主实验地图。MINVO 包只导出控制器 MINVO 主输出，同时为同一输出保留 Bézier/MINVO 包络。YAML 的旧 optimizer 字段不再覆盖控制器参数；crossing_bands 只用于历史策略违背量的诊断。

这是静态地图、单足几何实验，没有机身/关节状态，未设置依赖机器人状态的 workspace、全腿 IK 碰撞回调；也未模拟执行中状态反馈重规划。它复用控制器规划入口，不等同于完整闭环机器人实验。

| 项目 | 统一输入 |
|---|---|
| 时长 / 名义摆高 / 高度时间尺度 | 0.4 s / 0.085 m / 0.25 s |
| 红色名义参考离地 / 触地速度 | +0.10 / −0.03 m/s |
| 蓝色控制器地形规划起落速度 | 0 / 0 m/s（生产算法定义） |
| 足半径 / 地图分辨率 | 0.019 m / 0.005 m |
| 单障碍 | x=0.145–0.175 m，高 0.06 m；起落 x=0.116→0.330 m |
| 四柱 | 起落 x=0.105→0.205→0.385→0.565→0.745 m；四柱高 0.06 m |
| 楼梯 | 起落 x=0.085→0.225→0.375→0.525 m；台阶高 0.10/0.20/0.30 m |

红色虚线是地形自适应和 QP 之前的名义参考，蓝色实线是完整地形规划输出，两者端点位置相同，起落速度依照上表分别定义。走廊 CSV 保留球心坐标，绘图减足半径；MINVO CSV 是接触参考坐标。

指标 `reference_deviation_sq` 是蓝色输出与红色参考在 2001 点处的位置差平方均值（m²），不是 QP 内部目标函数。完整规划器不导出内部每轮 QP 的目标值，因此不继续使用旧 objective/correction_cost 字段。

## 统一横轴

三维 overview_a 与二维 overview_b 均按全部参考/优化轨迹的 x 极值加前后各 55 mm 留白。三维地形多边形也实际裁剪到此窗口，避免旧版 Matplotlib 在坐标范围外继续绘制地形。走廊 XZ 面板采用完全相同范围和刻度规则。

| 场景 | x 范围 (m) | 主刻度间隔 (m) |
|---|---|---|
| single / bar | 0.061–0.385 | 0.05 |
| pillars | 0.050–0.800 | 0.10 |
| stairs | 0.030–0.580 | 0.10 |

视图范围与刻度分别保存在 result/*_viewport.json 和 figures/corridor_constraint_*.viewport.json；两包对应值已核对一致。图幅和走廊附加边界不同，纵轴仍按各图内容自适应。

## 已验证结果

两个包已重新构建。MINVO 主输出共 8 段，走廊含 flat 共 9 段，全部通过连续物理碰撞认证；三种场景地图逐格一致，名义参考和优化输出在每段 201 个共同采样时刻的 XYZ 差均小于 1e-8 m。三个 MINVO 场景 CTest、走廊综合 CTest 及相关 Python 回归通过。

PNG/SVG 与走廊 PDF 已重新生成；单障碍局部包络也已重绘。本次完整分段面积总和 MINVO/Bezier=1.213862，最佳分段比=1.007389，不应引用旧配置的局部面积优势。前一版数据和图片保存在工作区 log/controller_scene_alignment_20261124/previous_outputs.tar.gz。

## 重导出

在工作区根目录并加载 ROS 与 install/setup.bash 后执行：

```bash
MINVO=src/minvo_test
CORRIDOR=src/terrain_safety_corridor_test
TASK=src/quadruped_ros2_control/descriptions/cyberdog_description/config/ocs2/task.info
GAIT=src/quadruped_ros2_control/descriptions/cyberdog_description/config/ocs2/gait.info
for scene in single pillars stairs; do
  ros2 run minvo_test minvo_scene "$MINVO/config/$scene.yaml" "$MINVO/data/$scene" --task "$TASK" --export-only || break
done
ros2 run terrain_safety_corridor_test terrain_corridor_test --scene all \
  --task "$TASK" --gait "$GAIT" --scene-config-dir "$MINVO/config" --output "$CORRIDOR/data/swing_sequences"
PYTHONNOUSERSITE=1 /usr/bin/python3 "$MINVO/script/check_scene_alignment.py" --optimized
PYTHONNOUSERSITE=1 /usr/bin/python3 "$MINVO/script/check_scenes.py"
PYTHONNOUSERSITE=1 MPLCONFIGDIR=/tmp/paper-matplotlib /usr/bin/python3 "$MINVO/script/plot_scenes.py"
PYTHONNOUSERSITE=1 MPLCONFIGDIR=/tmp/paper-matplotlib /usr/bin/python3 "$MINVO/script/plot_local_envelopes.py"
PYTHONNOUSERSITE=1 MPLCONFIGDIR=/tmp/paper-matplotlib /usr/bin/python3 \
  "$CORRIDOR/plot_corridor_sections.py" "$CORRIDOR/data/swing_sequences" --output "$CORRIDOR/figures"
```
