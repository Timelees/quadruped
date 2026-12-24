#!/usr/bin/env python3
# 文件功能：从当前 URDF 的惯量、关节及碰撞体生成无渲染 MuJoCo 模型；不加载视觉网格或 Gazebo 插件。
# 输入输出：--output 输出 MJCF；--benchmark 仅测物理积分速度，不产生整机通过率。
import argparse
from pathlib import Path
import time
import xml.etree.ElementTree as ET
import numpy as np


# 函数功能：读取 URDF 的 xyz/rpy，缺省为零；MJCF 使用弧度欧拉角。
def pose(element):
    if element is None:
        return dict(pos='0 0 0', euler='0 0 0')
    return dict(pos=element.get('xyz','0 0 0'),euler=element.get('rpy','0 0 0'))


# 函数功能：严格转换本机器人使用的盒、球和圆柱碰撞几何，尺寸由全长转为 MuJoCo 半长。
def geometry(collision):
    shape=list(collision.find('geometry'))[0]
    if shape.tag=='box':return dict(type='box',size=' '.join(str(float(v)/2) for v in shape.get('size').split()))
    if shape.tag=='sphere':return dict(type='sphere',size=shape.get('radius'))
    if shape.tag=='cylinder':return dict(type='cylinder',size=f"{shape.get('radius')} {float(shape.get('length'))/2}")
    raise ValueError(f'Unsupported collision geometry: {shape.tag}')


# 函数功能：逐链保留固定连接、完整质量惯量、关节限位和摩擦阻尼，添加浮动基、地面及独立障碍。
def build(urdf, height=.1):
    source=ET.parse(urdf).getroot()
    links={x.get('name'):x for x in source.findall('link')}
    children={j.find('child').get('link') for j in source.findall('joint')}
    root_name=next(iter(set(links)-children))
    joints={name:[] for name in links}
    for j in source.findall('joint'):joints[j.find('parent').get('link')].append(j)
    model=ET.Element('mujoco',model='cyberdog_execution')
    ET.SubElement(model,'compiler',angle='radian',balanceinertia='false',fusestatic='false',inertiafromgeom='false')
    ET.SubElement(model,'option',timestep='.001',gravity='0 0 -9.81',integrator='implicitfast',solver='Newton',iterations='50',tolerance='1e-10')
    world=ET.SubElement(model,'worldbody')
    ET.SubElement(world,'geom',name='floor',type='plane',size='10 10 .1',friction='.7 .005 .0001',condim='3')
    if height>0:ET.SubElement(world,'geom',name='obstacle',type='box',pos=f'-1.2 0 {height/2}',size=f'.015 .5 {height/2}',friction='.7 .005 .0001',condim='3')

    # 函数功能：递归转换一个 URDF 链节；惯量先旋转到链节坐标系，避免轴向约定不一致。
    def add_link(parent,name,joint=None):
        body=ET.SubElement(parent,'body',name=name,**(pose(joint.find('origin')) if joint is not None else dict(pos='0 0 .34')))
        if joint is None:ET.SubElement(body,'freejoint',name='floating_base_mj')
        elif joint.get('type')!='fixed':
            if joint.get('type')!='revolute':raise ValueError('Only revolute/fixed joints are supported')
            limit=joint.find('limit');dyn=joint.find('dynamics')
            ET.SubElement(body,'joint',name=joint.get('name'),type='hinge',axis=joint.find('axis').get('xyz'),
                          range=f"{limit.get('lower')} {limit.get('upper')}",limited='true',
                          damping=dyn.get('damping','0') if dyn is not None else '0',
                          frictionloss=dyn.get('friction','0') if dyn is not None else '0')
        link=links[name];inertial=link.find('inertial')
        if inertial is not None:
            frame=pose(inertial.find('origin'));i=inertial.find('inertia')
            tensor=np.array([[float(i.get('ixx')),float(i.get('ixy')),float(i.get('ixz'))],
                             [float(i.get('ixy')),float(i.get('iyy')),float(i.get('iyz'))],
                             [float(i.get('ixz')),float(i.get('iyz')),float(i.get('izz'))]])
            roll,pitch,yaw=np.fromstring(frame['euler'],sep=' ')
            cr,cp,cy=np.cos([roll,pitch,yaw]);sr,sp,sy=np.sin([roll,pitch,yaw])
            rotation=np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],
                               [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])
            tensor=rotation@tensor@rotation.T
            values=[tensor[0,0],tensor[1,1],tensor[2,2],tensor[0,1],tensor[0,2],tensor[1,2]]
            ET.SubElement(body,'inertial',mass=inertial.find('mass').get('value'),pos=frame['pos'],fullinertia=' '.join(map(str,values)))
        if name=='imu_link':ET.SubElement(body,'site',name='imu',size='.001')
        for k,c in enumerate(link.findall('collision')):
            ET.SubElement(body,'geom',name=f'{name}_collision_{k}',**pose(c.find('origin')),**geometry(c),
                          friction=('.7 .005 .0001' if name.endswith('_foot') else '.2 .005 .0001'),condim='3')
        for j in joints[name]:add_link(body,j.find('child').get('link'),j)
    add_link(world,root_name)
    # 相邻/固定连接部件不应互相碰撞；其他自碰撞保持启用。
    contact=ET.SubElement(model,'contact')
    for j in source.findall('joint'):
        ET.SubElement(contact,'exclude',body1=j.find('parent').get('link'),body2=j.find('child').get('link'))
    sensors=ET.SubElement(model,'sensor')
    ET.SubElement(sensors,'gyro',name='gyro',site='imu')
    ET.SubElement(sensors,'accelerometer',name='accelerometer',site='imu')
    ET.SubElement(sensors,'framequat',name='orientation',objtype='site',objname='imu')
    return model


# 函数功能：生成模型并可选进行裸物理积分测速，同时检查状态有限；不替代闭环控制验证。
def main():
    p=argparse.ArgumentParser(description=__doc__)
    ws=next(x for x in Path(__file__).resolve().parents if (x/'src/quadruped_ros2_control/controllers').is_dir())
    p.add_argument('--urdf',type=Path,default=ws/'src/quadruped_ros2_control/descriptions/cyberdog_description/urdf/robot.urdf')
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--height',type=float,default=.1)
    p.add_argument('--benchmark',action='store_true')
    a=p.parse_args()
    if not .02<=a.height<=.16:p.error('height must be 0.02–0.16 m')
    a.output.parent.mkdir(parents=True,exist_ok=True)
    ET.ElementTree(build(a.urdf,a.height)).write(a.output,encoding='unicode')
    import mujoco
    model=mujoco.MjModel.from_xml_path(str(a.output));data=mujoco.MjData(model)
    print(f'MuJoCo {mujoco.__version__}: nq={model.nq}, nv={model.nv}, mass={model.body_mass.sum():.6f} kg')
    if a.benchmark:
        start=time.perf_counter()
        for _ in range(10000):mujoco.mj_step(model,data)
        elapsed=time.perf_counter()-start
        if not np.isfinite(data.qpos).all():raise RuntimeError('Nonfinite physical state')
        print(f'Bare physics only: 10 simulated seconds / {elapsed:.3f} wall seconds = {10/elapsed:.2f}x; no controller or passage claim')


if __name__=='__main__':main()
