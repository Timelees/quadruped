# CyberDog 盲走落足减速

2026-12-18，OPESKF 独立闭环，同步 MPC，trot。按 MPC 已发布模式表，在触地前 25 ms 用三次平滑权重将 WBC 水平加速度目标过渡到球底切向速度负反馈，同时把电机速度目标过渡到 WBC 半步预测。竖向轨迹和支撑力约束保持原配置。感知规划分支不启用。参数按 200 Hz 控制周期测试，不应直接移植到其他频率或实机。

|场景|全接触平均 mm/s|承重平均 mm/s|全接触超过 100 mm/s 时间占比|
|---|---:|---:|---:|
|交替地面普通段|10.431 → 6.977|1.035 → 1.141|2.165% → 1.486%|
|交替地面低摩擦段|11.732 → 8.326|1.943 → 2.128|2.617% → 1.683%|
|全程低摩擦|9.760 → 6.960|1.603 → 1.673|2.502% → 1.783%|

箭头从原控制到启用。第一场 40 s、0.4 m/s、种子 42，用于选参。第二场 16 s、0.35 m/s、种子 43，用于验证。每组一次。低摩擦系数 0.22。两场全程的落足前切速中位数分别从 0.523、0.545 降到 0.351、0.139 m/s。两场承重平均滑移都有小幅回退。交替地面低摩擦段全接触 P95 从 7.059 增至 7.615 mm/s。

用 Gazebo 机身真值和关节角重建足球心，叠加小腿旋转引起的球底位移。相邻两帧足力都超过 3 N、球心高度低于 20 mm 才计入全接触，承重子集要求超过 15 N。按四足累计接触时间加权。切换处会受采样、足力延迟和接触判据影响，不能等同于物理引擎接触点的直接测量。

在已加载 ROS 和工作区环境的根目录执行以下命令。原配置可用 landingWindow 设为 0 复现。

```bash
T=src/quadruped_ros2_control/test/src/state_estimator_experience
R=$(mktemp -d /tmp/landing.XXXXXX)
for scenario in slippery friction; do
  seed=42
  if [ "$scenario" = friction ]; then seed=43; fi
  for mode in off on; do
    flags=()
    if [ "$mode" = off ]; then flags+=(--no-landing-brake); fi
    out="$R/$scenario/$mode"
    /usr/bin/python3 -Bs "$T/run.py" "$out" eskf --unified opeskf --terrain state --sync-mpc --stress "$scenario" --domain 181 --seed "$seed" "${flags[@]}" || exit 1
    /usr/bin/python3 -Bs "$T/stance_slip.py" "$out/eskf/$scenario.npy"
  done
done
```
