# 文件功能：论文机制协议回归测试：统计分母、配对网格、Hermite 边界和 Gazebo 时序。
# 输入输出：使用受控样例或既有记录核对协议；这些测试不启动 Gazebo，也不提供新的整机成功率。
"""Protocol regressions: denominators, paired grids and exact Hermite boundaries."""
import copy
from pathlib import Path
import sys
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from plot_paper_mechanisms import aggregate, rate, validate, wilson
from verify_paper_mechanisms import check_curve, hermite_value


# 函数功能：生成仅用于测试的完整高度×剩余时间条件网格及 manifest，不作为实验测量。
def fixture_grid():
    rows=[]
    for h in range(1,7):
        for b in range(1,8):
            rows.append(dict(id=str(len(rows)),experiment='heatmap',trial='0',height_m=str(h*.02),
                remaining_s=str(b*.05),request_s=str(.4-b*.05),activation_s=str(.4-b*.05),delay_s='0',
                method='activation_clock',eta='0',algorithm_accept='0',plan_pass='0',activation_pass='0',
                curve_safe='0',terminal_preserved='0',waiting_safe='1',delay_allowed='1'))
    return rows,dict(rows=42,replicates=1,mode='heatmap',swing_s=.4)


# 函数功能：验证拒绝项保留在统计分母，空值和未知值不会被当作零成功。
def test_all_attempts_in_denominator_and_unknown_not_zero():
    summary=aggregate([dict(t='1',ok='1'),dict(t='1',ok='0')],['t'],['ok'])[0]
    assert summary['n']==2 and summary['ok']==.5
    assert summary['ok_low']<.5<summary['ok_high']
    with pytest.raises(ValueError):rate([dict(ok='nan')],'ok')
    with pytest.raises(ValueError):rate([],'ok')
    assert wilson(0,100)[1]<.04


# 函数功能：验证网格核对能拒绝缺行、重复配对条件和绕过准入门槛。
def test_grid_validator_catches_missing_and_duplicate_conditions():
    rows,manifest=fixture_grid();validate(rows,manifest)
    with pytest.raises(ValueError):validate(rows[:-1],manifest)
    duplicate=copy.deepcopy(rows);duplicate[-1]=dict(rows[-2],id=rows[-1]['id'])
    with pytest.raises(ValueError,match='duplicate paired'):validate(duplicate,manifest)
    wrong=copy.deepcopy(rows);wrong[0]['algorithm_accept']='1'
    with pytest.raises(ValueError,match='bypassed'):validate(wrong,manifest)


# 函数功能：核对 Bernstein 控制点与论文 Hermite 公式一致，并检测被破坏的终端边界。
def test_hermite_bernstein_controls_match_equation_36_and_terminal():
    # Controlled test fixture, not experimental measurements or paper figure data.
    lo,delta,end=.1,.12,.4
    dp=np.array([.003,0,.002]);dv=np.array([.01,0,-.02]);da=np.array([0,.1,.2])
    controls=np.array([dp,dp+delta*dv/5,dp+2*delta*dv/5+delta**2*da/20,
                       np.zeros(3),np.zeros(3),np.zeros(3)])
    # C0 concatenation of Bezier pieces represents a C2 correction rejoining zero.
    curve=dict(knots=[lo]*6+[lo+delta]*5+[end]*6,controls=np.vstack([controls,np.zeros((5,3))]).tolist())
    old=dict(knots=[0]*6+[end]*6,controls=np.zeros((6,3)).tolist())
    from plot_figures import evaluate
    times=np.linspace(lo,end,83)
    np.testing.assert_allclose(evaluate(curve,times),hermite_value(times,lo,delta,dp,dv,da),atol=1e-14)
    check_curve(curve,old,[dp,dv,da])
    damaged=copy.deepcopy(curve);damaged['controls'][-1][2]=.01
    with pytest.raises(ValueError,match='terminal'):check_curve(damaged,old)


# 函数功能：验证实验程序缺失时入口报错退出，既不构建也不创建实验数据目录。
def test_runner_never_builds_when_executable_is_missing(tmp_path):
    import subprocess
    task=tmp_path/'task.info';task.write_text('test fixture')
    result=subprocess.run([sys.executable,str(Path(__file__).resolve().parents[1]/'scripts/run_paper_mechanisms.py'),
        '--task',str(task),'--data',str(tmp_path/'data'),'--figure',str(tmp_path/'figure'),
        '--executable',str(tmp_path/'absent')],capture_output=True,text=True)
    assert result.returncode==2 and 'No build was attempted' in result.stderr
    assert not (tmp_path/'data').exists()


# 函数功能：验证相对足位姿转到世界系后可判定通道内通过，且通过事件不依赖 WBC 文件。
def test_gazebo_passage_composes_model_relative_feet_and_ignores_wbc(tmp_path):
    import csv
    from run_gazebo_crossing_sweep import observed_passage,analyze
    path=tmp_path/'trial_gz_poses.csv'
    # 函数功能：生成具有 180 度机身朝向的合成 Gazebo 位姿帧，供坐标组合测试。
    def frame(t,base,feet):
        # 180 degree heading; local front feet point toward negative world X.
        return [dict(sim_time=t,name=name,x=p[0],y=p[1],z=p[2],qx=0,qy=0,qz=1,qw=0)
                for name,p in [('robot',base)]+[(name,feet) for name in ('FL_foot','FR_foot','RL_foot','RR_foot')]]
    rows=frame(0,(0,0,.27),(.2,0,-.25))+frame(1,(-1.8,0,.27),(.2,0,-.25))
    with path.open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    assert observed_passage(path)[:2]==(True,1.)
    # No WBC file, IK certificate, or post-crossing hold is needed.
    assert analyze(tmp_path/'trial',.04,.25,0,1)['execution_success']==1
    for row in rows:
        row['y']=.9
    with path.open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    assert observed_passage(path)[0] is False  # passing outside the lane is bypassing


# 函数功能：验证含重复节点的曲线代价使用物理时间导数，零偏差代价为零。
def test_comparison_cost_uses_physical_derivatives_with_repeated_knots():
    from verify_paper_mechanisms import evaluation_cost
    lo,delta,end=.1,.12,.4
    dp=np.array([0,0,.004]);dv=np.array([0,0,.02]);da=np.array([0,0,.1])
    controls=np.array([dp,dp+delta*dv/5,dp+2*delta*dv/5+delta**2*da/20,
                       np.zeros(3),np.zeros(3),np.zeros(3)])
    curve=dict(knots=[lo]*6+[lo+delta]*5+[end]*6,controls=np.vstack([controls,np.zeros((5,3))]).tolist())
    old=dict(knots=[0]*6+[end]*6,controls=np.zeros((6,3)).tolist())
    assert evaluation_cost(old,old,[.2,3,80,12000])==0
    value=evaluation_cost(curve,old,[.2,3,80,12000])
    assert np.isfinite(value) and value>0


# 函数功能：验证下一摆动的激活不能冒充当前显露摆动的实际激活。
def test_activation_matching_does_not_use_next_swing_as_current(tmp_path):
    import json
    from run_gazebo_crossing_sweep import analyze
    stem=tmp_path/'trial'
    stem.with_suffix('.reveal.json').write_text(json.dumps([dict(event='trigger',leg=0,
        controller_time=1.2,liftoff=1.,swing_duration_s=.4,observed_phase=.5)]))
    stem.with_suffix('.replans.json').write_text(json.dumps(dict(decisions=[dict(leg=0,
        activation=1.5,remaining=.3,outcome=4)])))  # next swing ends at 1.8, not 1.4
    row=analyze(stem,.1,.2,0,0)
    assert row['remaining_s'] is None and row['reveal_remaining_s']==.2
    assert row['execution_observed'] is False and row['execution_success']==''


# 函数功能：验证每格 100 个不同 trial 的真实通过统计，缺样不补零，重复身份必须拒绝。
def test_gazebo_rates_use_distinct_hundred_trials_without_padding():
    from plot_paper_mechanisms import execution_rates
    rows=[dict(height_m='.10',requested_remaining_s='.25',trial=str(i),
               execution_observed='True',execution_success=str(int(i<73))) for i in range(100)]
    result=execution_rates(rows,100)[0]
    assert result['n']==100 and result['execution_success']==.73
    assert execution_rates(rows[:-1],100)[0]['n']==99
    with pytest.raises(ValueError,match='distinct trial'):
        execution_rates(rows[:-1]+[rows[0]],100)
    rows[-1]['execution_observed']='False'
    assert execution_rates(rows,100)[0]['n']==99


# 函数功能：验证十次采样默认目标的通过比例及未采满时的真实计数。
def test_gazebo_ten_trial_default():
    from plot_paper_mechanisms import execution_rates
    rows=[dict(height_m='.1',requested_remaining_s='.2',trial=str(i),
               execution_observed='True',execution_success=str(int(i<7))) for i in range(10)]
    result=execution_rates(rows)[0]
    assert result['n']==10 and result['execution_success']==.7
    assert execution_rates(rows[:-1])[0]['n']==9


# 函数功能：验证从 CSV 续采得到的字符串与本轮布尔值可联合汇总，缺测不被当成失败或通过。
def test_gazebo_summary_accepts_resumed_csv_values(tmp_path):
    from run_gazebo_crossing_sweep import summarize
    rows=[dict(height_m='.1',execution_observed='True',execution_success='1',
               applied_updates='0',remaining_s=''),
          dict(height_m=.1,execution_observed=True,execution_success=0,
               applied_updates=1,remaining_s=.2),
          dict(height_m='.1',execution_observed='False',execution_success='',
               applied_updates='0',remaining_s='')]
    result=summarize(tmp_path,rows)
    assert result['observed_trials']==2 and result['successes']==1
    assert result['timing_matched_trials']==1 and result['infrastructure_failures']==1
    assert len(result['heights'])==1 and result['heights'][0]['success_rate']==.5
    assert not (tmp_path/'summary.json').exists()
