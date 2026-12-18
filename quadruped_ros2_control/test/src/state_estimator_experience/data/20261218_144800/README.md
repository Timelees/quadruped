# OPESKF 同拍 IMU 配对实验

2026-12-18 14:48:00，Gazebo，种子 42，200 Hz。11 场均通过主控稳定性检查。每场一条真值，A 主控，九种算法共用主控本周期读取的原始 IMU 和接触估计。上一轮的旁路按顺序重新读取异步硬件接口，可能存在采样时刻差异。跨轮结果不能用于隔离本次算法改动的贡献。当前仅验证同源旁路，未测试实机或 OPESKF 独立接管 MPC。

OPESKF 和 OPESKF+STA 使用相同的 OPESKF 实现和配置。仿真中取 IMU 采样周期 1 ms，姿态标准差 0.00003 rad。硬件接口未提供 IMU 时间戳，通过陀螺角速度和相邻姿态增量推断是否缺一个采样周期，符合条件时向前补偿。强角加速度时按零阶保持近似的截断误差补充姿态过程协方差。真实硬件应单独标定。results/task.info 为实验配置。

results/summary.csv 对各场景等权。位置单位 m，姿态 rad，RPE 按真值弧长 1 m。图使用 mm、mrad。RunTime.csv 以微秒计每次旁路 update 耗时，不含共享接触计算和主控。九种算法各 70411 帧。OPESKF 姿态均值数值最低，与 +STA 在数值精度内持平。+STA 两项位置均值分别低 0.000160、0.000181 mm，单个种子无法确立稳定排名。

执行 /usr/bin/python3 -Bs scripts/paired_verify.py . 复算。使用 python3 -B scripts/paired_figures.py . 重绘。
