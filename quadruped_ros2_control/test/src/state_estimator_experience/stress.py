"""Gazebo-only perturbations in an isolated description overlay."""
import re
from xml.etree import ElementTree as ET

CASES = ('friction', 'payload', 'imu', 'uneven', 'push')


def prepare(root, case):
    from ament_index_python.packages import get_package_share_directory
    xacro = root/'share/cyberdog_description/xacro'
    if case in ('imu','payload'):
        if case == 'imu':
            path = xacro/'gazebo.xacro'
            s = path.read_text()
            if s.count('<stddev>1.7e-2</stddev>') != 3:
                raise ValueError('Unexpected IMU configuration')
            path.write_text(s.replace('<stddev>1.7e-2</stddev>', '<stddev>0.085</stddev>')
                            .replace('<bias_mean>0.01</bias_mean>', '<bias_mean>0.05</bias_mean>'))
        else:
            path = xacro/'const.xacro'
            s, count = re.subn(r'(name="body_(?:mass|i[xyz][xyz])" value=")([-.\d]+)',
                               lambda m:m[1]+str(float(m[2])*1.1), path.read_text())
            if count != 7:
                raise ValueError('Unexpected body inertia')
            path.write_text(s)
        return 'default'
    tree = ET.parse(get_package_share_directory('gz_quadruped_playground')+'/worlds/default.sdf')
    world = tree.find('world')
    if case == 'slippery':
        world.remove(world.find("model[@name='ground_plane']"))
        edges = [-10, 2, 3, 5, 6, 8, 9, 11, 12, 30]
        for i,(a,b) in enumerate(zip(edges,edges[1:])):
            mu = .22 if i%2 else 1.
            world.append(ET.fromstring(f"""<model name="tile{i}"><static>true</static>
              <pose>{(a+b)/2} 0 -0.05 0 0 0</pose><link name="tile">
              <collision name="surface"><geometry><box><size>{b-a} 12 0.1</size></box></geometry>
              <surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface>
              </collision></link></model>"""))
    elif case == 'friction':
        collision = world.find('./model/link/collision')
        collision.append(ET.fromstring('<surface><friction><ode><mu>0.22</mu><mu2>0.22</mu2></ode></friction></surface>'))
    elif case == 'uneven':
        for i in range(7):
            h = (.008,.015,.01)[i%3]
            world.append(ET.fromstring(f"""<model name="strip{i}"><static>true</static>
              <pose>{1+i*.63} 0 {h/2} 0 0 0</pose><link name="strip">
              <collision name="surface"><geometry><box><size>0.32 5 {h}</size></box></geometry></collision>
              <visual name="surface"><geometry><box><size>0.32 5 {h}</size></box></geometry></visual>
              </link></model>"""))
    elif case == 'push':
        for lib, name in [('physics','Physics'),('user-commands','UserCommands'),
                          ('scene-broadcaster','SceneBroadcaster'),('apply-link-wrench','ApplyLinkWrench')]:
            ET.SubElement(world,'plugin',filename=f'gz-sim-{lib}-system',name=f'gz::sim::systems::{name}')
    path = root/(case+'.sdf')
    tree.write(path,encoding='unicode')
    return str(path.with_suffix(''))


class Pulse:
    def __init__(self, file):
        from gz.transport13 import Node
        from gz.msgs10.entity_wrench_pb2 import EntityWrench
        from gz.msgs10.entity_pb2 import Entity
        from gz.msgs10.pose_v_pb2 import Pose_V
        self.node = Node()
        self.force = self.node.advertise('/world/empty/wrench/persistent', EntityWrench)
        self.clear = self.node.advertise('/world/empty/wrench/clear', Entity)
        self.msg = EntityWrench()
        self.msg.entity.type = Entity.MODEL
        self.msg.entity.name = 'robot'
        self.msg.wrench.force.y = 10.
        self.events = []
        self.file = file
        self.node.subscribe(Pose_V, '/world/empty/dynamic_pose/info', self.poses)

    def poses(self, msg):
        for p in msg.pose:
            if p.name == 'robot':
                self.msg.entity.id = p.id

    def step(self,t):
        n = len(self.events)
        if n>=2 or t < (5. if n==0 else self.events[0]+.15):
            return
        if not self.msg.entity.id:
            raise RuntimeError('Missing model id')
        ok = self.force.publish(self.msg) if not n else self.clear.publish(self.msg.entity)
        if not ok:
            raise RuntimeError('Wrench publish failed')
        self.events.append(t)
        self.file.write_text(str(self.events))
