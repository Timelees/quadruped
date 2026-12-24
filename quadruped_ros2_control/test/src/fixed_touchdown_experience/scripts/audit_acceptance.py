#!/usr/bin/env python3
# 文件功能：审计 Gazebo 验收记录，分别检查轨迹、显露时序、执行误差和 QP 失败原因。
# 输入输出：输入运行前缀及世界几何；输出独立诊断，规划准入、实际激活和整机通过分别统计。
"""Audit route completion, actual commit boundaries and independently observed foot geometry."""
import argparse
import csv
import importlib.util
import json
import math
from pathlib import Path
import re

import numpy as np
from scipy.interpolate import BSpline
from scipy.optimize import linprog


# 函数功能：将日志中的节点和控制点恢复为五次 SciPy B 样条。
def spline(record):
    return BSpline(np.array(record['knots']), np.array(record['controls']), 5, extrapolate=False)


# 函数功能：对真实足位姿差分并插值到控制器时刻，与估计足速交叉核对；结果属于近似诊断。
def approximate_velocity_check(rows, ros_times, pose_times, feet, forward_times, legs, budget):
    """Compare estimator output to differentiated, clock-matched Gazebo poses."""
    if len(pose_times) < 4 or not forward_times or budget is None:
        return None
    speeds = np.gradient(feet, pose_times, axis=0)
    right = np.searchsorted(pose_times, ros_times)
    valid = ((right >= 2) & (right <= len(pose_times)-2)
             & (ros_times >= forward_times[0]) & (ros_times <= forward_times[-1]))
    right = np.clip(right, 2, len(pose_times)-2)
    for offset in (-2, -1, 0):
        valid &= pose_times[right+offset+1]-pose_times[right+offset] <= .010
    mode = np.array([int(float(row['mode'])) for row in rows])
    differences = []
    for index, (leg, bit) in enumerate(zip(legs, (8, 4, 2, 1))):
        force = np.array([float(row.get('sensor_'+leg, 'nan')) for row in rows])
        mask = valid & ((mode & bit) == 0) & (force < 1.0)
        if not mask.any():
            continue
        estimated = np.array([[float(row[f'{leg}_v_{axis}']) for axis in 'xyz'] for row in rows])[mask]
        approximate = np.column_stack([np.interp(ros_times[mask], pose_times, speeds[:, index, axis])
                                       for axis in range(3)])
        differences.extend(np.linalg.norm(estimated-approximate, axis=1))
    errors = np.asarray(differences)
    return dict(samples=len(errors), budget_mps=budget, above_budget=int((errors > budget).sum()),
                median_mps=float(np.median(errors)) if len(errors) else None,
                p95_mps=float(np.quantile(errors, .95)) if len(errors) else None,
                note='Differentiated Gazebo poses are an approximate cross-check, not direct velocity measurements.')


# 函数功能：按非均匀采样窗口的三角积分权重，对比位姿平均加速度与分段保持的 WBC 输入。
def pose_acceleration_check(rows, ros_times, pose_times, feet, forward_times, legs, budget, max_period):
    """Compare the held WBC input to a weighted acceleration average from poses."""
    if len(pose_times) < 3 or len(rows) < 3 or not forward_times or budget is None:
        return None
    if 'LF_command_accel_x' not in rows[0]:
        return None
    right = np.searchsorted(pose_times, ros_times).clip(1, len(pose_times)-1)
    nearest = np.where(abs(pose_times[right]-ros_times) < abs(pose_times[right-1]-ros_times), right, right-1)
    matched = np.flatnonzero((abs(pose_times[nearest]-ros_times) <= 1e-7)
                             & (ros_times >= forward_times[0]) & (ros_times <= forward_times[-1]))
    mode = np.array([int(float(row['mode'])) for row in rows])
    valid = np.array([float(row['valid']) == 1 for row in rows])
    errors = []
    for start, middle, end in zip(matched, matched[1:], matched[2:]):
        t0, t1, t2 = ros_times[[start, middle, end]]
        before, after = t1-t0, t2-t1
        steps = np.diff(ros_times[start:end+1])
        if not (0 < before <= .060 and 0 < after <= .060 and (steps > 0).all()
                and (steps <= max_period+1e-9).all() and valid[start:end+1].all()
                and (mode[start:end+1] == mode[start]).all()):
            continue
        # The difference of the two secant velocities is the integral of a
        # triangular kernel times acceleration. Integrate that kernel over
        # each WBC hold, then normalize by its area (t2-t0)/2.
        left_weights = np.diff((ros_times[start:middle+1]-t0)**2)/(2*before)
        right_weights = -np.diff((t2-ros_times[middle:end+1])**2)/(2*after)
        weights = np.r_[left_weights, right_weights]
        for index, (leg, bit) in enumerate(zip(legs, (8, 4, 2, 1))):
            if mode[start] & bit or not all(float(row.get('sensor_'+leg, 'nan')) < 1.0
                                            for row in rows[start:end+1]):
                continue
            held_input = np.array([[float(row[f'{leg}_command_accel_{axis}']) for axis in 'xyz']
                                   for row in rows[start:end]])
            if not np.isfinite(held_input).all():
                continue
            p0, p1, p2 = feet[nearest[[start, middle, end]], index]
            secant_change = (p2-p1)/after-(p1-p0)/before
            errors.append(2*np.linalg.norm(secant_change-weights@held_input)/(t2-t0))
    values = np.asarray(errors)
    return dict(windows=len(values), budget_mps2=budget, above_budget=int((values > budget).sum()),
                median_mps2=float(np.median(values)) if len(values) else None,
                max_mps2=float(values.max()) if len(values) else None,
                note='Uses equal pose/control timestamps, valid WBC, same mode and foot force <1 N. '
                     'Interpretation assumes the pose and the start of the input hold share the recorded clock.')


# 函数功能：在接触模式不变的相邻控制周期，对比预测力矩和下一次读取的施加力矩。
def next_tick_torque_check(rows, times, ros_times, forward_times, period):
    if len(rows) < 2 or not forward_times or period <= 0.0 or 'predicted_torque_0' not in rows[0]:
        return None
    # Gazebo exposes the last written actuator torque to the next controller
    # read. Compare just adjacent ticks without crossing a planned mode switch.
    contiguous = np.abs(np.diff(times)-period) <= 1e-7
    mode = np.array([int(float(row['mode'])) for row in rows])
    valid = np.array([float(row['valid']) == 1 and float(row['actuator_model_valid']) == 1 for row in rows])
    keep = (contiguous & (mode[:-1] == mode[1:]) & valid[:-1] & valid[1:]
            & (ros_times[:-1] >= forward_times[0]) & (ros_times[1:] <= forward_times[-1]))
    slots = np.flatnonzero(keep)
    errors = []
    for i in slots:
        predicted = np.array([float(rows[i][f'predicted_torque_{j}']) for j in range(12)])
        applied = np.array([float(rows[i+1][f'applied_torque_{j}']) for j in range(12)])
        if np.isfinite(predicted).all() and np.isfinite(applied).all():
            errors.append(float(np.max(abs(applied-predicted))))
    return dict(samples=len(errors), median_nm=float(np.median(errors)) if errors else None,
                p95_nm=float(np.quantile(errors, .95)) if errors else None, max_nm=max(errors, default=None),
                note='Largest joint torque difference per adjacent tick. Gazebo can update PD and motor '
                     'state within one controller hold. This is a model diagnostic, not an actuator bound.')


# 函数功能：逐节点区间细分 Bernstein 包络，检查球形足与地面、旋转障碍盒是否全程分离；未能证明时返回 False。
def reference_proven_clear(reference, start, end, boxes, radius=.019):
    """Independent world check via Bernstein bounds on every knot interval."""
    boundaries = [start, *np.unique(reference.t[(reference.t > start) & (reference.t < end)]), end]
    # BSpline.derivative(k) rejects multiple knots with low continuity. Use a
    # local interpolation of each degree-five polynomial in Bernstein form.
    sample = np.linspace(0., 1., 6)
    basis = np.array([[math.comb(5, i)*u**i*(1-u)**(5-i) for i in range(6)] for u in sample])
    pending = []
    for left, right in zip(boundaries, boundaries[1:]):
        points = reference(left+(right-left)*sample)+[0, 0, radius]
        pending.append((np.linalg.solve(basis, points), 0))
    while pending:
        hull, depth = pending.pop()
        safe = hull[:, 2].min() >= radius-1e-8
        for centre, rotation, half in boxes:
            projected = (hull-centre) @ rotation
            gaps = np.maximum(np.maximum(projected.min(axis=0)-half, -half-projected.max(axis=0)), 0.)
            if np.linalg.norm(gaps) < radius-1e-8:
                safe = False
                break
        if safe:
            continue
        if depth >= 12:
            return False  # Includes inconclusive bounds near arbitrary grazing contact.
        left, right = [hull[0]], [hull[-1]]
        for _ in range(5):
            hull = (hull[:-1]+hull[1:])/2
            left.append(hull[0])
            right.append(hull[-1])
        pending.extend(((np.asarray(left), depth+1), (np.asarray(right[::-1]), depth+1)))
    return True


# 函数功能：读取被拒绝 QP 的约束快照，区分单行不可能、工作集冲突与完整约束冲突。
def rejected_qp_diagnosis(snapshot):
    if not snapshot.exists():
        return None
    with snapshot.open() as stream:
        rows = csv.reader(stream)
        limits = np.array(next(rows), dtype=float)
        failures = []
        coefficients, lower_bounds, upper_bounds, working = [], [], [], []
        for count, (origin, time, loaded, lower, upper, *values) in enumerate(rows, 1):
            row = np.array(values, dtype=float)
            lower, upper = float(lower), float(upper)
            coefficients.append(row)
            lower_bounds.append(lower)
            upper_bounds.append(upper)
            working.append(loaded == '1')
            support = float(np.abs(row) @ limits)
            deficit = max(lower-support, -support-upper)
            if deficit > 1e-6:
                failures.append(dict(origin=origin, time=float(time), selected=loaded == '1',
                                     row=count, lower=lower, upper=upper,
                                     maximum_absolute_value=support, deficit=deficit))
    matrix = np.asarray(coefficients).reshape(-1, len(limits))
    lower, upper = np.asarray(lower_bounds), np.asarray(upper_bounds)

    # 函数功能：对所选约束行执行纯可行性 LP，忽略原 QP 目标，以诊断约束本身是否冲突。
    def check(mask):
        # qpOASES uses +/-1e20 to encode absent bounds. Ignore the objective:
        # feasibility of the exact saved inequalities separates model conflict
        # from a feasible QP that the online solver did not finish in time.
        lo, hi = mask & (lower > -1e19), mask & (upper < 1e19)
        a = np.vstack((matrix[hi], -matrix[lo]))
        b = np.r_[upper[hi], -lower[lo]]
        result = linprog(np.zeros(len(limits)), A_ub=a, b_ub=b,
                         bounds=np.column_stack((-limits, limits)), method='highs')
        return dict(status=int(result.status), message=result.message)

    failures.sort(key=lambda row: row['deficit'], reverse=True)
    return dict(variables=len(limits), rows=len(matrix), individually_impossible=len(failures),
                largest_deficits=failures[:5], full_feasibility=check(np.ones(len(matrix), dtype=bool)),
                working_set_feasibility=check(np.asarray(working, dtype=bool)))


# 函数功能：提取带完整地图时间戳的显露提交记录，兼容被并发日志打断的一种格式。
def reveal_map_commit_time(log):
    number = r'([0-9]+(?:\.[0-9]+)?(?:[eE][+-]?[0-9]+)?)'
    prefix = 'Swing reveal map committed controller_time='
    suffix = r' map_stamp_ns=\d+'
    direct = re.search(prefix + number + suffix, log)
    if direct:
        return float(direct[1])
    # A concurrent ROS logger can interrupt the chained stderr insertions.
    # Only recover the timestamp from the very next Gazebo line, which also
    # has to carry the map stamp. An incomplete record cannot pass the gate.
    interrupted = re.search(prefix + r'[^\n]*\n\[ruby [^\n\]]+\] ' + number + suffix, log)
    return float(interrupted[1]) if interrupted else None


# 函数功能：联合运行结果、日志、真值几何和 WBC 记录完成单轮审计，并返回诊断字典。
def audit(prefix, geometry_module, world):
    route = json.loads(prefix.with_suffix('.json').read_text())
    log = prefix.with_suffix('.launch.log').read_text(errors='replace')
    footprints = geometry_module.world_boxes(prefix.with_suffix('.world.sdf'))

    # 函数功能：在指定时间段密集采样参考足球与世界障碍净空，作为碰撞诊断而非连续证明。
    def reference_clearance(reference, start, end):
        points = reference(np.linspace(start, end, 2001)) + [0, 0, .019]
        return float(geometry_module.signed_clearance(points, footprints).min())

    reveal = None
    records = prefix.with_suffix('.reveal.json')
    swings = prefix.with_suffix('.wbc.jsonl.swings.jsonl')
    if records.exists() and swings.exists():
        trigger = next((event for event in json.loads(records.read_text()) if event['event'] == 'trigger'), None)
        if trigger is not None:
            reveal = dict(trigger)
            time = trigger['controller_time']
            archived = [item for line in swings.read_text().splitlines() if (item := json.loads(line))['leg'] == trigger['leg']
                        and item['start'] <= time < item['end'] and item['now'] <= time + 1e-9]
            if archived:
                old = max(archived, key=lambda event: event['now'])
                reveal['original_reference_min_clearance_m'] = reference_clearance(spline(old), time, old['end'])
                reveal['scheduled_touchdown'] = old['end']
            committed_time = reveal_map_commit_time(log)
            if committed_time is not None:
                reveal['map_commit_controller_time'] = committed_time
                reveal['trigger_to_map_commit_s'] = committed_time - time
                if 'predicted_collision_time' in reveal:
                    reveal['map_commit_to_predicted_collision_s'] = reveal['predicted_collision_time'] - committed_time
    commits = []
    committed_references = []
    for line in log.splitlines():
        if 'SWING_EVIDENCE ' not in line:
            continue
        event = json.JSONDecoder().raw_decode(line.split('SWING_EVIDENCE ', 1)[1])[0]
        if event.get('event') != 'commit':
            continue
        new, old = spline(event['new']), spline(event['old'])
        now, end = event['now'], event['end']
        boundary = max(now, new.t[0])
        errors = dict(position=float(np.linalg.norm(new(boundary)+[0, 0, .019]-event['boundary_position_centre'])),
                      velocity=float(np.linalg.norm(new(boundary, 1)-event['boundary_velocity'])),
                      acceleration=float(np.linalg.norm(new(boundary, 2)-event['boundary_acceleration'])))
        terminal = [float(np.linalg.norm(new(end, order)-old(end, order))) for order in range(3)]
        same_tf = abs(event['new']['knots'][-1]-event['old']['knots'][-1]) < 1e-9
        covered = event.get('full_coverage', False) and event.get('certificate_start', 1) <= (now-event['start'])/(end-event['start'])+1e-8 and event.get('certificate_end', 0) >= 1-1e-10
        applied = any(int(leg) == event['leg'] and abs(float(activation)-now) < 1e-7
                      for leg, activation in re.findall(r'Swing replan applied leg=(\d+) activation=([0-9.eE+-]+)', log))
        aligned = abs(new.t[0]-now) <= 1e-8 and event['start'] <= now < end
        matches_reveal = bool(reveal and event['leg'] == reveal['leg']
                              and abs(event['start']-reveal.get('active_swing_start', math.inf)) <= 1e-8
                              and abs(end-reveal.get('scheduled_touchdown', math.inf)) <= 1e-8
                              and reveal.get('map_commit_controller_time', math.inf) <= now
                              < reveal.get('predicted_collision_time', -math.inf))
        old_clearance = reference_clearance(old, now, end)
        new_clearance = reference_clearance(new, boundary, end)
        independent = reference_proven_clear(new, boundary, end, footprints)
        ok = (aligned and same_tf and covered and independent and applied
              and errors['position'] < 1e-8 and errors['velocity'] < 1e-7
              and errors['acceleration'] < 1e-5 and max(terminal) < 1e-5
              and event['gate_seconds'] <= .004)
        commits.append(dict(leg=event['leg'], time=now, touchdown_time=end, errors=errors, terminal_errors=terminal,
                            fixed_tf=same_tf, full_coverage=covered, independent_world_certificate=independent,
                            aligned_to_activation=aligned, matches_controlled_reveal=matches_reveal,
                            applied=applied, passed=ok,
                            old_reference_min_clearance_m=old_clearance, new_reference_min_clearance_m=new_clearance))
        committed_references.append(new)
    geometry = geometry_module.analyze(prefix.with_suffix('.json'), world)
    pose_times, feet = geometry_module.true_feet(prefix.with_name(prefix.name+'_gz_poses.csv'))
    scene = json.loads((prefix.parent/'protocol.json').read_text())
    controlled_reveal = scene.get('controlled_reveal_height_cm') is not None
    crossings = []
    for obstacle in scene['obstacles']:
        x, y = obstacle['pose'][:2]
        sx, sy, _ = obstacle['size']
        per_foot = []
        for leg in range(4):
            points = feet[:, leg]
            near = np.abs(points[:, 0]-x) <= sx/2+.019
            through = near & (np.abs(points[:, 1]-y) < sy/2-.019)
            crossed = bool(np.any(points[:, 0] > x+sx/2+.019) and np.any(points[:, 0] < x-sx/2-.019) and np.any(through))
            per_foot.append(crossed)
        crossings.append(dict(height_m=obstacle['top_m'], four_feet_crossed=all(per_foot), feet=per_foot))
    observed = sum(v['scheduled_swing']['samples'] for v in geometry['legs'].values())
    penetration = sum(v['scheduled_swing']['penetration_below_minus_1mm_samples'] for v in geometry['legs'].values())
    # Empty or missing status evidence cannot count as full safety operation.
    counts, residuals = {}, []
    with prefix.with_name(prefix.name+'_wbc.csv').open() as stream:
        wbc_rows = list(csv.DictReader(stream))
    controller_times = np.array([float(row['sim_time']) for row in wbc_rows])
    ros_times = np.array([float(row['ros_time']) for row in wbc_rows])
    config_text = prefix.with_suffix('.task.info').read_text()
    bound_match = re.search(r'^\s*safetyFilterDisturbanceBound\s+(\S+)', config_text, re.MULTILINE)
    disturbance_budget = float(bound_match[1]) if bound_match else None
    period_match = re.search(r'^\s*safetyFilterMaxPeriod\s+(\S+)', config_text, re.MULTILINE)
    max_period = float(period_match[1]) if period_match else 0.0
    control_period_match = re.search(r'^\s*swingReplanControlPeriod\s+(\S+)', config_text, re.MULTILINE)
    control_period = float(control_period_match[1]) if control_period_match else 0.0
    velocity_match = re.search(r'^\s*safetyFilterVelocityMeasurementError\s+(\S+)', config_text, re.MULTILINE)
    velocity_budget = float(velocity_match[1]) if velocity_match else None
    with prefix.with_suffix('.csv').open() as stream:
        forward_times = [float(row['sim_time']) for row in csv.DictReader(stream) if row['phase'] == 'forward']
    acceleration_residuals = []
    forward_residuals = []
    forward_no_contact_residuals = []
    for index, row in enumerate(wbc_rows):
        mode = int(float(row['mode']))
        for leg, bit in zip(geometry_module.LEGS, (8, 4, 2, 1)):
            if mode & bit:
                continue
            status = int(float(row[leg+'_safety_status']))
            counts[status] = counts.get(status, 0)+1
            tube = int(float(row[leg+'_tube_status']))
            if status in (1, 13) and tube == 1:
                residuals.append(float(row[leg+'_wbc_safety_residual']))
            lower = float(row.get(leg+'_residual_bound_lower', 'nan'))
            if math.isfinite(lower):
                acceleration_residuals.append(lower)
                if forward_times and forward_times[0] <= float(row['ros_time']) <= forward_times[-1]:
                    forward_residuals.append(lower)
                    if index:
                        previous = wbc_rows[index-1]
                        dt = controller_times[index] - controller_times[index-1]
                        sensor = 'sensor_'+leg
                        if (0 < dt <= max_period+1e-9 and int(float(previous['mode'])) == mode
                                and float(previous.get(sensor, 'nan')) < 1.0
                                and float(row.get(sensor, 'nan')) < 1.0):
                            forward_no_contact_residuals.append(lower)

    # 函数功能：汇总已筛选残差的样本数、最大值和超预算数量；无预算时不推断超界。
    def residual_summary(values):
        return dict(samples=len(values), budget_mps2=disturbance_budget, max_mps2=max(values, default=None),
                    above_budget=sum(r > disturbance_budget for r in values)
                    if disturbance_budget is not None else None)

    for commit, reference in zip(commits, committed_references):
        start, end = commit['time'], commit['touchdown_time']
        if not (controller_times[0] <= start < end <= controller_times[-1]):
            commit['execution'] = dict(sampled_pass=False, reason='missing WBC clock coverage')
            continue
        ros_start, ros_end = np.interp([start, end], controller_times, ros_times)
        window = (pose_times >= ros_start) & (pose_times <= ros_end)
        geometry_times = pose_times[window]
        measured = geometry_module.signed_clearance(feet[window, commit['leg']], footprints)
        window_gap = np.max(np.diff(np.r_[ros_start, geometry_times, ros_end]))
        leg = geometry_module.LEGS[commit['leg']]
        bit = (8, 4, 2, 1)[commit['leg']]
        control_rows = np.flatnonzero((controller_times >= start-1e-8) & (controller_times < end-1e-8))
        certified_rows = [i for i in control_rows
                          if not int(float(wbc_rows[i]['mode'])) & bit
                          and float(wbc_rows[i]['valid']) == 1
                          and float(wbc_rows[i].get('actuator_model_valid', 'nan')) == 1
                          and int(float(wbc_rows[i][leg+'_safety_status'])) in (1, 13)
                          and int(float(wbc_rows[i][leg+'_tube_status'])) == 1
                          and float(wbc_rows[i][leg+'_wbc_safety_residual']) >= -1e-6]
        # Match WBC's desired p/v/a to the committed spline on the activation
        # tick. A policy commit or a log message by itself does not prove the
        # reference actually reached the execution task.
        activation_errors = None
        if certified_rows and abs(controller_times[certified_rows[0]]-start) <= 1e-7:
            sample = wbc_rows[certified_rows[0]]
            desired = [np.array([float(sample.get(f'{leg}_{field}_{axis}', 'nan')) for axis in 'xyz'])
                       for field in ('pd', 'vd', 'reference_accel')]
            expected = [reference(start)+[0, 0, .019], reference(start, 1), reference(start, 2)]
            activation_errors = [float(np.linalg.norm(a-b)) if np.isfinite(a).all() else None
                                 for a, b in zip(desired, expected)]
        commit['execution'] = dict(samples=len(measured), maximum_pose_gap_s=float(window_gap),
            minimum_clearance_m=float(measured.min()) if len(measured) else None,
            sampled_pass=len(measured) >= 2 and window_gap <= .025 and bool((measured >= -.001).all()),
            activation_wbc_reference_errors=activation_errors,
            activation_wbc_verified=activation_errors is not None and
                all(error is not None and error <= tolerance for error, tolerance in
                    zip(activation_errors, (1e-6, 1e-5, 1e-4))),
            control_rows=len(control_rows), full_safety_rows=len(certified_rows))
    result = dict(route=route['result'], obstacle_crossings=crossings, actual_commits=commits, reveal=reveal,
                  scheduled_swing_geometry_samples=observed, full_safety_samples=len(residuals),
                  penetration_over_1mm_samples=penetration, safety_status_counts=counts,
                  full_safety_min_wbc_residual=min(residuals) if residuals else None,
                  acceleration_residual_lower_bound=residual_summary(acceleration_residuals),
                  forward_acceleration_residual_lower_bound=residual_summary(forward_residuals),
                  forward_low_force_acceleration_residual_lower_bound=residual_summary(forward_no_contact_residuals),
                  approximate_forward_velocity_check=approximate_velocity_check(wbc_rows, ros_times,
                      pose_times, feet, forward_times, geometry_module.LEGS, velocity_budget),
                  forward_pose_acceleration_check=pose_acceleration_check(wbc_rows, ros_times, pose_times, feet,
                      forward_times, geometry_module.LEGS, disturbance_budget, max_period),
                  forward_next_tick_torque_check=next_tick_torque_check(wbc_rows, controller_times,
                      ros_times, forward_times, control_period),
                  first_rejected_qp=rejected_qp_diagnosis(prefix.with_suffix('.replan_qp.csv')),
                  route_and_sampled_geometry_pass=route['result'] == 'passed' and observed > 0 and penetration == 0 and all(c['four_feet_crossed'] for c in crossings),
                  online_update_pass=bool(commits) and all(c['passed'] for c in commits),
                  collision_repair_pass=any(c['passed'] and c['old_reference_min_clearance_m'] < -.001
                                            and (not controlled_reveal or c['matches_controlled_reveal'])
                                            and c['execution']['sampled_pass']
                                            and c['execution'].get('activation_wbc_verified', False) for c in commits),
                  note='Sampled geometry can falsify safety, but does not prove continuous execution safety. Status counts include turning and holds; inspect approach-only records separately.')
    prefix.with_suffix('.acceptance.json').write_text(json.dumps(result, indent=2)+'\n')
    return result


# 函数功能：解析待审计运行前缀，加载真实几何分析模块，逐轮审计并保存验收诊断。
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('data', type=Path)
    parser.add_argument('--require', choices=('route', 'collision-repair'),
                        help='Return nonzero when the selected acceptance gate fails')
    args = parser.parse_args()
    workspace = next(parent for parent in Path(__file__).resolve().parents
                     if (parent/'src/quadruped_ros2_control/controllers').is_dir())
    root = workspace/'src/quadruped_ros2_control/test/src/terrainSafetyCorridor_test'
    spec = importlib.util.spec_from_file_location('true_geometry', root/'analyze_true_geometry.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    results = [audit(path.with_suffix(''), module, args.data/'five_heights.sdf')
               for path in sorted(args.data.glob('route_[0-9][0-9][0-9].json'))]
    if not results:
        raise RuntimeError('No route data; prepared scenes are not simulation evidence')
    (args.data/'acceptance.json').write_text(json.dumps(results, indent=2)+'\n')
    print(json.dumps(results, indent=2))
    if args.require == 'route' and not all(result['route_and_sampled_geometry_pass'] for result in results):
        raise SystemExit(1)
    if args.require == 'collision-repair' and not any(result['collision_repair_pass'] for result in results):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
