#!/usr/bin/env python3
# 文件功能：单轮独立障碍 Gazebo 实验入口，生成世界副本并统一速度、显露和安全模式参数。
# 输入输出：输入 --output 前缀与高度等选项；调用 run_trial.py 保存 CSV、运行结果、manifest 和 protocol，默认不启动 RViz。
"""Reproduce the single-bar route. Run after sourcing ROS and this workspace."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import re
import xml.etree.ElementTree as ET


# 函数功能：从当前脚本路径向上定位包含控制器源码的工作空间。
def workspace():
    return next(p for p in Path(__file__).resolve().parents
                if (p/'src/quadruped_ros2_control/controllers').is_dir())


# 函数功能：解析单轮参数，生成隔离世界和启动命令，写入协议并调用底层 run_trial.py，返回其退出状态。
def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', type=Path, required=True, help='New run stem; existing data cannot be overwritten')
    p.add_argument('--spawn-x',type=float,default=0.)
    p.add_argument('--spawn-yaw',type=float,default=0.,help='Initial heading, radians; recorded per trial')
    p.add_argument('--passes', type=int, default=1, help='Alternate crossing directions after stable arrival')
    p.add_argument('--domain', type=int, default=171)
    p.add_argument('--rviz', action='store_true', help='Watch the live experiment in RViz; closes when the trial ends')
    p.add_argument('--height', type=float, default=.10)
    p.add_argument('--speed', type=float, default=.25,help='Physical forward speed in m/s')
    p.add_argument('--seconds', type=float, default=65.)
    p.add_argument('--reveal', action='store_true', help='Controlled late certificate reveal; not perception validation')
    p.add_argument('--reveal-phase', type=float, default=.10)
    p.add_argument('--reveal-x', type=float, default=-.65)
    p.add_argument('--truth-map', action='store_true', help='Labelled world-geometry oracle intervention')
    p.add_argument('--map-visible-from-start', action='store_true', help='Diagnostic world-truth map throughout the run')
    p.add_argument('--safety', choices=['hocbf','full','off'], default='full')
    p.add_argument('--transport-delay', type=float)
    p.add_argument('--vertical-extent', type=float)
    p.add_argument('--lateral-extent', type=float, help='Override only in the isolated trial profile')
    p.add_argument('--contact-phase', type=float, help='Override only in the isolated trial profile')
    p.add_argument('--seed', type=int, default=42)
    a=p.parse_args()
    if not .02 <= a.height <= .16: p.error('Obstacle height must be 2–16 cm')
    if not -2.7<=a.spawn_x<=0 or abs(a.spawn_x+1.2)<.4:p.error('Spawn must be outside the obstacle approach footprint')
    if a.truth_map and not a.reveal: p.error('--truth-map requires --reveal')
    if a.map_visible_from_start and not (a.truth_map and a.reveal):p.error('--map-visible-from-start requires --truth-map --reveal')
    if a.passes<1 or (a.passes>1 and a.reveal):p.error('Repeat passes require no controlled reveal')
    root=workspace(); source=root/'src/quadruped_ros2_control/test/src/terrainSafetyCorridor_test/run_trial.py'
    a.output.parent.mkdir(parents=True,exist_ok=True)
    if a.output.with_suffix('.json').exists() or a.output.with_suffix('.protocol.json').exists():p.error('Run already exists')
    world=root/'src/quadruped_ros2_control/libraries/gz_quadruped_playground/worlds/stair10cm.sdf'
    tree=ET.parse(world);scene=tree.getroot().find('world')
    obstacles=[m for m in scene.findall('model') if m.get('name','').startswith('thin_obstacle')]
    if not obstacles:raise ValueError('No source obstacle')
    obstacles[0].set('name','thin_obstacle')
    for model in obstacles[1:]:scene.remove(model)
    frozen=a.output.with_suffix('.input.sdf');tree.write(frozen,encoding='unicode')
    reference=root/'src/quadruped_ros2_control/descriptions/cyberdog_description/config/ocs2/reference.info'
    scale=float(re.search(r'(?m)^targetDisplacementVelocity\s+([0-9.]+)',reference.read_text())[1])
    if not 0<a.speed<=scale:p.error('Physical speed exceeds configured command scale')
    cmd=[sys.executable,str(source),'--scenario','obstacle','--domain',str(a.domain),
         '--x',str(a.spawn_x),'--yaw',str(a.spawn_yaw),'--output',str(a.output.resolve()),'--world',str(frozen.resolve()),'--obstacle-height',str(a.height),'--speed',str(a.speed/scale),
         '--sim-seconds',str(a.seconds),'--obstacle-passes',str(a.passes),'--safety-filter',a.safety,'--online-replan','on','--seed',str(a.seed)]
    if a.passes>1:cmd+=['--stop-on-passive']
    if a.reveal:
        cmd+=['--controlled-reveal','--reveal-at-x',str(a.reveal_x),'--reveal-phase',str(a.reveal_phase),
              '--reveal-require-crossing','--controlled-map-source','world-truth' if a.truth_map else 'perception']
    if a.map_visible_from_start:cmd+=['--map-visible-from-start']
    if a.rviz:cmd+=['--rviz']
    if a.transport_delay is not None:cmd+=['--mrt-transport-delay',str(a.transport_delay)]
    if a.vertical_extent is not None:cmd+=['--corridor-vertical-extent',str(a.vertical_extent)]
    if a.lateral_extent is not None:cmd+=['--corridor-lateral-extent',str(a.lateral_extent)]
    if a.contact_phase is not None:cmd+=['--corridor-contact-phase',str(a.contact_phase)]
    protocol=a.output.with_suffix('.protocol.json')
    protocol.write_text(json.dumps(dict(argv=cmd,route='single obstacle; turn before changing direction; forward only',passes=a.passes,spawn_x_m=a.spawn_x,safety=a.safety,
        evidence='Gazebo',physical_speed_mps=a.speed,command_scale_mps=scale,hocbf=a.safety!='off',controlled_reveal=a.reveal,
        map_visible_from_start=a.map_visible_from_start,
        rviz=a.rviz,
        sensor_claim='truth-map intervention' if a.truth_map else 'perception'),indent=2)+'\n')
    return subprocess.call(cmd,env=dict(os.environ),cwd=root)

if __name__=='__main__':sys.exit(main())
