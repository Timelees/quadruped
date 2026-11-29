# 文件功能：检查 MuJoCo 转换后的物理模型与原 URDF 质量、关节、足端形状及动力学有效性。
# 输入输出：只生成临时 XML、运行裸物理积分；不构建、不运行整机控制器、不声称通过率。
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from prepare_mujoco import build


# 函数功能：验证模型保留全部质量、12 个关节及四个足球半径，且自由落体积分有限并产生地面接触。
def test_mujoco_preserves_robot_and_contacts(tmp_path):
    mujoco=pytest.importorskip('mujoco')
    ws=next(x for x in ROOT.parents if (x/'src/quadruped_ros2_control/controllers').is_dir())
    urdf=ws/'src/quadruped_ros2_control/descriptions/cyberdog_description/urdf/robot.urdf'
    source=ET.parse(urdf).getroot();model_path=tmp_path/'model.xml'
    xml=build(urdf,.1);ET.ElementTree(xml).write(model_path,encoding='unicode')
    model=mujoco.MjModel.from_xml_path(str(model_path));data=mujoco.MjData(model)
    mass=sum(float(x.get('value')) for x in source.findall('./link/inertial/mass'))
    assert model.nq==19 and model.nv==18
    assert model.body_mass.sum()==pytest.approx(mass,abs=1e-8)
    assert sorted(x.get('name') for x in source.findall('joint') if x.get('type')=='revolute')==sorted(x.get('name') for x in xml.findall('.//joint'))
    for leg in ('FL','FR','RL','RR'):
        sphere=source.find(f"./link[@name='{leg}_foot']/collision/geometry/sphere")
        geom=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,leg+'_foot_collision_0')
        assert model.geom_size[geom,0]==pytest.approx(float(sphere.get('radius')))
    contacted=False
    for _ in range(2000):
        mujoco.mj_step(model,data);contacted|=data.ncon>0
    assert contacted and np.isfinite(data.qpos).all()
    assert not any(data.warning[i].number for i in (mujoco.mjtWarning.mjWARN_BADQACC,mujoco.mjtWarning.mjWARN_BADQVEL,mujoco.mjtWarning.mjWARN_BADQPOS))


# 函数功能：检查跨引擎校准只比较同条件同试次的有效观测，保留真正的不一致结果。
def test_calibration_uses_observed_paired_events():
    from run_mujoco_sweep import compare
    gazebo=[dict(height_m='.1',requested_remaining_s='.2',trial='0',execution_observed='True',execution_success='0')]
    mujoco=[dict(height_m='.1',requested_remaining_s='.2',trial='0',execution_observed='True',execution_success='1',seed='20261124',real_time_factor='2.5')]
    rows=compare(gazebo,mujoco)
    assert len(rows)==1 and rows[0]['agreement']==0
    mujoco[0]['execution_observed']='False'
    assert not compare(gazebo,mujoco)


# 函数功能：用 URDF 的固定轴 RPY 与关节轴独立计算四足正运动学，核对 MuJoCo 的坐标系及关节顺序。
def test_mujoco_foot_kinematics_match_urdf(tmp_path):
    mujoco=pytest.importorskip('mujoco')
    ws=next(x for x in ROOT.parents if (x/'src/quadruped_ros2_control/controllers').is_dir())
    urdf=ws/'src/quadruped_ros2_control/descriptions/cyberdog_description/urdf/robot.urdf'
    source=ET.parse(urdf).getroot();path=tmp_path/'model.xml'
    ET.ElementTree(build(urdf,.1)).write(path,encoding='unicode')
    model=mujoco.MjModel.from_xml_path(str(path));data=mujoco.MjData(model)
    positions={j.get('name'):(-.1 if '_hip_' in j.get('name') else (.72 if '_thigh_' in j.get('name') else -1.44))
               for j in source.findall('joint') if j.get('type')=='revolute'}
    for name,value in positions.items():
        joint=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,name)
        data.qpos[model.jnt_qposadr[joint]]=value
    mujoco.mj_forward(model,data)
    transforms={'base_link':np.eye(4)};transforms['base_link'][2,3]=.34
    pending=list(source.findall('joint'))
    while pending:
        progressed=False
        for joint in pending[:]:
            parent=joint.find('parent').get('link')
            if parent not in transforms:continue
            origin=joint.find('origin');transform=np.eye(4)
            if origin is not None:
                transform[:3,3]=np.fromstring(origin.get('xyz','0 0 0'),sep=' ')
                r,p,y=np.fromstring(origin.get('rpy','0 0 0'),sep=' ')
                rx=np.array([[1,0,0],[0,np.cos(r),-np.sin(r)],[0,np.sin(r),np.cos(r)]])
                ry=np.array([[np.cos(p),0,np.sin(p)],[0,1,0],[-np.sin(p),0,np.cos(p)]])
                rz=np.array([[np.cos(y),-np.sin(y),0],[np.sin(y),np.cos(y),0],[0,0,1]])
                transform[:3,:3]=rz@ry@rx
            if joint.get('type')=='revolute':
                axis=np.fromstring(joint.find('axis').get('xyz'),sep=' ');x,y,z=axis
                cross=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
                angle=positions[joint.get('name')]
                transform[:3,:3]=transform[:3,:3]@(np.eye(3)+np.sin(angle)*cross+(1-np.cos(angle))*(cross@cross))
            transforms[joint.find('child').get('link')]=transforms[parent]@transform
            pending.remove(joint);progressed=True
        assert progressed,'URDF link graph must be connected'
    for leg in ('FL','FR','RL','RR'):
        name=leg+'_foot';body=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,name)
        np.testing.assert_allclose(data.xpos[body],transforms[name][:3,3],atol=1e-10)
        np.testing.assert_allclose(data.xmat[body].reshape(3,3),transforms[name][:3,:3],atol=1e-10)


# 函数功能：验证纯转动时基座原点速度为零而质心速度非零，固定 MuJoCo BODY/XBODY 的真值接口语义。
def test_mujoco_ground_truth_velocity_point(tmp_path):
    mujoco=pytest.importorskip('mujoco')
    ws=next(x for x in ROOT.parents if (x/'src/quadruped_ros2_control/controllers').is_dir())
    path=tmp_path/'model.xml'
    ET.ElementTree(build(ws/'src/quadruped_ros2_control/descriptions/cyberdog_description/urdf/robot.urdf',.1)).write(path,encoding='unicode')
    model=mujoco.MjModel.from_xml_path(str(path));data=mujoco.MjData(model)
    data.qvel[5]=1.;mujoco.mj_forward(model,data)
    body=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'body')
    origin=np.zeros(6);com=np.zeros(6)
    mujoco.mj_objectVelocity(model,data,mujoco.mjtObj.mjOBJ_XBODY,body,origin,0)
    mujoco.mj_objectVelocity(model,data,mujoco.mjtObj.mjOBJ_BODY,body,com,0)
    np.testing.assert_allclose(origin,[0,0,1,0,0,0],atol=1e-12)
    np.testing.assert_allclose(com[3:],np.cross([0,0,1],data.xipos[body]-data.xpos[body]),atol=1e-12)
    assert np.linalg.norm(com[3:])>.02


# 函数功能：拒绝已知种子不一致的伪配对，并将旧表未记录种子显式标记为未核验。
def test_calibration_checks_recorded_seed():
    from run_mujoco_sweep import compare
    gazebo=[dict(height_m='.02',requested_remaining_s='.35',trial='0',execution_observed='True',execution_success='1',seed='')]
    mujoco=[dict(height_m='.02',requested_remaining_s='.35',trial='0',execution_observed='True',execution_success='1',seed='20261124',real_time_factor='.3')]
    assert compare(gazebo,mujoco)[0]['seed_pair_verified']==0
    gazebo[0]['seed']='20261125'
    with pytest.raises(ValueError,match='seeds differ'):
        compare(gazebo,mujoco)


# 函数功能：校准聚合按实际观测数计算分母，保留失败及跨引擎事件不一致。
def test_calibration_rates_keep_failed_trials():
    from plot_mujoco_calibration import summarize
    pairs=[dict(height_m=.08,remaining_s=.35,gazebo_pass=1,mujoco_pass=value,agreement=value) for value in (0,1)]
    row=summarize(pairs)[0]
    assert row['n']==2 and row['mujoco_pass']==.5 and row['gazebo_pass']==1 and row['agreement']==.5
    assert 0<row['mujoco_low']<.5<row['mujoco_high']<1
