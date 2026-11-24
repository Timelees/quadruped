#!/usr/bin/env python3
"""Evidence plots: real Gazebo observations and separately labelled production-algorithm computations."""
import argparse
import csv
import json
import os
from pathlib import Path
import re
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib as mpl
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon
from matplotlib.ticker import FuncFormatter, NullFormatter
import numpy as np

BLUE, ORANGE, GREEN = '#1f77b4', '#ff7f0e', '#16836f'
LEGS = ('LF','RF','LH','RH')
SOURCE_OUTPUT = None
SKILL = Path(os.environ.get('NATURE_FIGURE_SKILL',str(Path.home()/'.codex/skills/nature-figure')))/'scripts'
sys.path.insert(0, str(SKILL))
from audit_panel_alignment import require_matplotlib_panel_alignment
mpl.rcParams.update({'font.family':'sans-serif','font.sans-serif':['DejaVu Sans'],'font.size':9,'axes.titlesize':11,
    'axes.labelsize':10,'xtick.labelsize':9,'ytick.labelsize':9,'legend.fontsize':8,
    'pdf.fonttype':42,'ps.fonttype':42,'svg.fonttype':'none','savefig.dpi':600,
    'axes.spines.top':False,'axes.spines.right':False,'axes.grid':True,
    'grid.color':'.91','grid.linewidth':.7,'lines.linewidth':1.8})


def rows(path):
    with Path(path).open() as f:return list(csv.DictReader(f))


def evaluate(value, time, derivative=0):
    # Cox–de Boor recurrence, independently evaluated from logged production
    # control points. Avoid mixing incompatible system/user SciPy binaries.
    knots=np.asarray(value['knots'],dtype=float)
    controls=np.asarray(value['controls'],dtype=float);degree=5
    for _ in range(derivative):
        denominator=knots[degree+1:-1]-knots[1:-degree-1]
        controls=np.divide(degree*np.diff(controls,axis=0),denominator[:,None],
                           out=np.zeros((len(controls)-1,3)),where=denominator[:,None]>0)
        knots=knots[1:-1];degree-=1
    t=np.clip(np.atleast_1d(time),knots[0],np.nextafter(knots[-1],knots[0]))
    basis=((t[:,None]>=knots[:-1])&(t[:,None]<knots[1:])).astype(float)
    for order in range(1,degree+1):
        count=len(knots)-order-1
        dl=knots[order:order+count]-knots[:count]
        dr=knots[order+1:order+1+count]-knots[1:count+1]
        left=np.divide(t[:,None]-knots[:count],dl,out=np.zeros((len(t),count)),where=dl>0)
        right=np.divide(knots[order+1:order+1+count]-t[:,None],dr,out=np.zeros((len(t),count)),where=dr>0)
        basis=left*basis[:,:count]+right*basis[:,1:count+1]
    return basis@controls


def clearance(points, height, centre=-1.2, radius=.019):
    p=np.atleast_2d(points)
    q=np.abs(p-np.array([centre,0,height/2]))-np.array([.015,.5,height/2])
    d=np.linalg.norm(np.maximum(q,0),axis=1)+np.minimum(np.max(q,axis=1),0)-radius
    return np.minimum(p[:,2]-radius,d)


def save(fig, target, note):
    # Dedicated legend strips keep text outside the data area and grid paths.
    for ax in fig.axes:
        handles,labels=ax.get_legend_handles_labels()
        if handles:
            if ax.get_legend() is not None:ax.get_legend().remove()
            ax.legend(handles,labels,loc='lower right',bbox_to_anchor=(1,1.03),ncol=2,
                      fontsize=8,frameon=False,borderaxespad=0)
    fig.canvas.draw()
    save_extended(fig,target,note)


def panels(n,title):
    fig,axs=plt.subplots(n,1,figsize=(7.2,3.7 if n==1 else 2.3*n+.6),sharex=True)
    if n==1:axs=np.array([axs])
    fig.subplots_adjust(left=.14,right=.98,bottom=.19 if n==1 else .11,top=.77 if n==1 else .86,hspace=.65)
    fig.suptitle(title,fontsize=12,y=.98)
    if n>1:
        for i,ax in enumerate(axs):ax.text(-.105,1.08,chr(97+i),transform=ax.transAxes,weight='bold',va='bottom',fontsize=10)
    return fig,axs


def event_score(e):
    t=np.linspace(max(e['now'],e['start']+.25*(e['end']-e['start'])),e['start']+.75*(e['end']-e['start']),1201)
    old=clearance(evaluate(e['old'],t)+[0,0,.019],e['height'],e.get('centre',-1.2)).min()
    new=clearance(evaluate(e['new'],t)+[0,0,.019],e['height'],e.get('centre',-1.2)).min()
    return bool(old<0 and new>0),old,new


def trajectory_figures(e,out):
    t=np.linspace(e['start'],e['end'],4001);active=t>=e['now']
    old=evaluate(e['old'],t);new=old.copy();new[active]=evaluate(e['new'],t[active]);
    prefix='Gazebo activation' if e.get('physical_commit') else 'Offline production algorithm'
    duration=e['end']-e['start'];tau=t-e['start'];ta=e['now']-e['start']
    fig,(ax,zoom)=make(2,f"In-swing obstacle discovery and safe trajectory replanning | {100*e['height']:.0f} cm")
    fig.set_size_inches(7.2,3.7);fig.subplots_adjust(left=.11,right=.96,bottom=.21,top=.75,wspace=.50)
    fig.text(.11,.035,f"Discovery $t_k$ = {e.get('reveal',e['now'])-e['start']:.3f} s    |    Activation $t_k^a$ = {ta:.3f} s    |    Touchdown $t_f$ = {duration:.3f} s",fontsize=8)
    ax.add_patch(Rectangle((e.get('centre',-1.2)-.015,0),.03,e['height'],facecolor=BLUE,alpha=.32,label='Obstacle'))
    ax.plot(old[:,0],old[:,2],'--',color=BLUE,label='Original')
    ax.plot(new[:,0],new[:,2],color=ORANGE,label='Instantiated')
    envelope=active&(t>=e['start']+.25*duration)&(t<=e['start']+.75*duration)
    ax.fill_between(new[envelope,0],new[envelope,2]-.02,new[envelope,2]+.02,
                    color=ORANGE,alpha=.12,label='±20 mm allowance')
    trigger=evaluate(e['old'],[e.get('reveal',e['now'])])[0]
    ax.axvline(trigger[0],color=BLUE,ls=':',lw=.8)
    at=evaluate(e['old'],[e['now']])[0]
    ax.axvline(at[0],color=GREEN,ls='--',lw=.8)
    ax.set(xlabel='Foot reference x (m)',ylabel='Foot reference z (m)',ylim=(-.01,max(e['height']+.05,float(new[:,2].max())+.03)))
    ax.set_xlim(old[:,0].min()-.008,old[:,0].max()+.008)
    mask=(t>=max(e['start'],e['now']-.025))&(t<=e['now']+.065)
    zoom.plot(new[mask,0],new[mask,2],color=ORANGE,lw=1.5)
    zoom.plot(old[mask,0],old[mask,2],'--',color=BLUE,lw=1)
    zoom.axvline(trigger[0],color=BLUE,ls=':',lw=.8,label='Discovery')
    zoom.axvline(at[0],color=GREEN,ls='--',lw=.8,label='Activation')
    zoom.scatter([at[0]],[at[2]],color='.15',s=15,zorder=5)
    zoom.set(xlabel='Foot reference x (m)',ylabel='Foot reference z (m)')
    if old[-1,0]<old[0,0]:
        ax.invert_xaxis();zoom.invert_xaxis()
    for axis in (ax,zoom):axis.legend(loc='lower left',bbox_to_anchor=(0,1.02),ncol=2,fontsize=7,frameon=False)
    save_extended(fig,out/'fig1_trajectory_update',prefix+'. Panel a shows the full reference and obstacle; b magnifies the activation point. Both splines share the same scheduled touchdown. Shading shows the 20 mm planning allowance only in the certified noncontact interval.')
    # Continuous curves here are dense diagnostic evaluation. The actual certificate is the MINVO control inequality.
    centre=e.get('centre',-1.2)
    co=clearance(old+[0,0,.019],e['height'],centre)
    cn=clearance(new+[0,0,.019],e['height'],centre)
    fig,(ax,)=panels(1,'Signed clearance along the swing reference')
    fig.text(.98,.035,prefix,ha='right',color='.35',fontsize=8)
    ax.plot(old[:,0],co,'--',color=BLUE,label='Original clearance')
    ax.plot(new[:,0],cn,color=ORANGE,label='Updated clearance')
    x_order=np.argsort(old[:,0])
    def uniform_checks(count):
        x=np.linspace(old[0,0],old[-1,0],count)
        time=np.interp(x,old[x_order,0],t[x_order])
        return x,clearance(evaluate(e['old'],time)+[0,0,.019],e['height'],centre)
    # Deliberately coarse diagnostic: disclose the search and retain the old
    # 30-point result. Do not move the obstacle or discard colliding samples.
    candidates=[n for n in range(3,31) if np.all(uniform_checks(n)[1]>=-1e-8)]
    sparse_count=max(candidates) if candidates else 30
    sample_x,cs=uniform_checks(sparse_count)
    ax.scatter(sample_x,cs,color=GREEN,s=20,zorder=5,label=f'Uniform x checks ({sparse_count})')
    ax.fill_between(old[:,0],co,0,where=co<0,color=BLUE,alpha=.18)
    ax.axhline(0,color='.25',lw=.8,label='Collision boundary')
    ax.set(xlabel='Foot reference x (m)',ylabel='Signed sphere clearance (m)')
    if old[-1,0]<old[0,0]:ax.invert_xaxis()
    save(fig,out/'fig3_continuous_safety',prefix+f'. Illustrative coarsening of the same trajectory: choose the largest count from 3–30 uniform X checks with no detected penetration; use 30 if none exist. Selected {sparse_count} checks detect {int(np.sum(cs<-1e-8))} penetrations; the original 30 checks detect {int(np.sum(uniform_checks(30)[1]<-1e-8))}. This is an existence example, not a random-sampling failure rate. Endpoints touch the ground by design. Dense evaluation is diagnostic; the continuous certificate uses production MINVO half-space inequalities.')
    np.savetxt(SOURCE_OUTPUT/'clearance_source.csv',np.column_stack((t,old[:,0],co,new[:,0],cn)),delimiter=',',header='time_s,old_x_m,old_clearance_m,new_x_m,new_clearance_m',comments='')
    np.savetxt(SOURCE_OUTPUT/'sparse_clearance_source.csv',np.column_stack((sample_x,cs)),delimiter=',',header='x_m,clearance_m',comments='')
    fig,axs=panels(3,'Terminal boundary preservation at fixed touchdown time')
    fig.text(.98,.025,prefix,ha='right',color='.35',fontsize=8)
    names=['Position z (m)','Velocity z (m/s)','Acceleration z (m/s²)']
    end_res=[]
    for order,ax in enumerate(axs):
        before=evaluate(e['old'],t,order)[:,2];after=before.copy();after[active]=evaluate(e['new'],t[active],order)[:,2]
        ax.plot(tau,before,'--',color=BLUE,label='Original boundary reference')
        ax.plot(tau,after,color=GREEN,label='Boundary-preserving update')
        terminal=evaluate(e['old'],[e['end']],order)[0,2]
        ax.axhline(terminal,color='.5',ls=':',lw=.8);ax.axvline(duration,color='.3',ls=':',lw=1)
        ax.scatter([duration],[after[-1]],s=22,color=GREEN,zorder=4);ax.set_ylabel(names[order])
        end_res.append(float(np.linalg.norm(evaluate(e['new'],[e['end']],order)-evaluate(e['old'],[e['end']],order))))
    axs[0].legend(loc='upper right');axs[-1].set_xlabel('Time since lift-off (s)')
    save(fig,out/'fig4_terminal_boundary',prefix+f'. Original and updated terminal p/v/a residual norms: {end_res}. The dashed reference is not an unconstrained ablation.')
    fig,axs=panels(3,'State matching at actual activation')
    fig.text(.98,.025,prefix,ha='right',color='.35',fontsize=8)
    for order,ax in enumerate(axs):
        before=evaluate(e['old'],t,order)[:,2]
        ax.plot(tau,before,color=BLUE,label='Old reference')
        if 'planned' in e:
            ok=t>=max(e['planned']['knots'][0],e['now']);ax.plot(tau[ok],evaluate(e['planned'],t[ok],order)[:,2],color=ORANGE,label='Received candidate (unaligned)')
        ax.plot(tau[active],evaluate(e['new'],t[active],order)[:,2],color=GREEN,label='Matched update')
        ax.axvline(ta,color=BLUE,ls=':',lw=1.2)
        boundary=evaluate(e['new'],[e['now']],order)[0,2]
        ax.scatter([ta],[boundary],s=22,color='black',zorder=5)
        ax.set_ylabel(names[order])
    axs[0].legend(loc='upper right');axs[-1].set_xlabel('Time since lift-off (s)')
    save(fig,out/'fig5_state_splicing',prefix+'. Black points denote the selected activation boundary. Matching measured state does not imply old/new reference C2 continuity across the switch. Acceleration source is last valid allocated WBC input in Gazebo; old reference acceleration is a declared controlled input in the offline experiment.')
    boundaries=([np.array(e['boundary_position_centre'])-[0,0,.019],
                 np.array(e['boundary_velocity']),np.array(e['boundary_acceleration'])]
                if e.get('physical_commit') else [evaluate(e['old'],[e['now']],k)[0] for k in range(3)])
    boundary_residuals=[float(np.linalg.norm(evaluate(e['new'],[e['now']],k)[0]-boundaries[k])) for k in range(3)]
    report=dict(physical_commit=e.get('physical_commit',False),start=e['start'],activation=e['now'],end=e['end'],
        old_min_clearance_m=float(co.min()),new_min_clearance_m=float(cn.min()),
        sparse_count=sparse_count,sparse_all_safe=bool(np.all(cs>=-1e-8)),sparse_negative=int(np.sum(cs<-1e-8)),baseline_30_negative=int(np.sum(uniform_checks(30)[1]<-1e-8)),terminal_residuals=end_res,activation_residuals=boundary_residuals)
    (SOURCE_OUTPUT/'trajectory_metrics.json').write_text(json.dumps(report,indent=2)+'\n')
    with (SOURCE_OUTPUT/'trajectory_source.csv').open('w') as f:
        series=[];fields=['time_s']
        for key in ('old','planned','new'):
            if key not in e:continue
            for order,quantity in enumerate(('p','v','a')):
                values=evaluate(e['old'],t,order)
                use=t>=e[key]['knots'][0]
                values[use]=evaluate(e[key],t[use],order)
                series.append(values);fields.extend(f'{key}_{quantity}_{axis}' for axis in 'xyz')
        w=csv.writer(f);w.writerow(fields);w.writerows(np.column_stack((t,*series)))


def rejected_trajectory(template,height,reports,out):
    fig,(ax,)=panels(1,f'In-swing trajectory update | {height*100:.0f} cm obstacle')
    t=np.linspace(template['start'],template['end'],1201);old=evaluate(template['old'],t)
    centre=template.get('centre',-1.2)
    ax.add_patch(Rectangle((centre-.015,0),.03,height,facecolor=BLUE,alpha=.30,label='Obstacle'))
    ax.plot(old[:,0],old[:,2],'--',color=BLUE,label='Original reference')
    ax.set(xlabel='Foot reference x (m)',ylabel='Foot reference z (m)',ylim=(-.01,height+.025))
    fig.text(.14,.035,f'0/{len(reports)} updates instantiated    |    Scheduled touchdown: 0.400 s',fontsize=8)
    reasons=sorted({r['reason'] for r in reports})
    save(fig,out/'fig1_trajectory_update',f'Production controller configuration. All {len(reports)} reveal/transport combinations were rejected. Reasons: {reasons}. Original reference remains in effect.')


def read_commits(trial):
    events=[]
    text=trial.with_suffix('.launch.log').read_text(errors='replace')
    for line in text.splitlines():
        if 'SWING_EVIDENCE ' not in line:continue
        e=json.loads(line.split('SWING_EVIDENCE ',1)[1]);e['physical_commit']=True
        manifest=json.loads(trial.with_suffix('.manifest.json').read_text());o=manifest['trial.obstacle']
        e['height']=o['pose'][2]+o['collision_box_size'][2]/2
        e['trial']=str(trial)
        events.append(e)
    return events


def forward_intervals(trial):
    samples=rows(trial.with_suffix('.csv'))
    intervals=[]
    for i,r in enumerate(samples):
        if r['phase']!='forward':continue
        t=float(r['sim_time'])
        if i==0 or samples[i-1]['phase']!='forward':intervals.append([t,t])
        else:intervals[-1][1]=t
    return intervals


def collect_touchdown(trials,helper):
    by_height={};selection=[]
    for trial in trials:
        data=rows(trial.with_name(trial.stem+'_wbc.csv'))
        geometry=json.loads(trial.with_suffix('.manifest.json').read_text())['trial.obstacle']
        centre,cy,cz=geometry['pose'][:3];width,length,height=geometry['collision_box_size']
        if 'pilot' in trial.stem:continue # Multi-obstacle route is a separate experiment.
        cm=round(100*(cz+height/2))
        if cm not in (10,12,14):continue
        ct=columns(data,'sim_time');ros=columns(data,'ros_time')
        if not len(ct):continue
        modes=columns(data,'mode').astype(int);intervals=forward_intervals(trial)
        detected=helper.touchdown_events(data);eligible=[]
        for event in detected:
            leg=event['leg'];bit=(8,4,2,1)[LEGS.index(leg)]
            switch=np.searchsorted(ct,event['scheduled_s']);swing=(modes&bit)==0
            starts=np.flatnonzero(~swing[:-1]&swing[1:])+1
            preceding=starts[starts<switch]
            if not len(preceding):continue
            first=preceding[-1];last=np.searchsorted(ct,event['observed_s'])
            if not any(lo<=ros[first] and ros[max(last,switch)]<=hi for lo,hi in intervals):continue
            if abs(event['scheduled_s']-ct[first]-.4)>.025:continue
            # Distinguish swings whose reference overlaps the expanded obstacle
            # footprint from the remaining forward steps of the crossing run.
            ref=np.array([[float(r[f'{leg}_pd_{axis}']) for axis in 'xy'] for r in data[first:switch]])
            crossing=bool(np.any((np.abs(ref[:,1]-cy)<=length/2+.019)&
                                  (np.abs(ref[:,0]-centre)<=width/2+.019)))
            eligible.append(dict(event,trial=trial.name,height_cm=cm,liftoff_s=float(ct[first]),obstacle_overlap=crossing))
        selection.append(dict(trial=trial.name,height_cm=cm,detected_all=len(detected),forward_swing_events=len(eligible),
                              crossing_swing_events=sum(e['obstacle_overlap'] for e in eligible)))
        by_height.setdefault(cm,[]).extend(eligible)
    return by_height,selection


def timing_figure(trials,out,helper):
    by_height,selection=collect_touchdown(trials,helper)
    trial_names={row['trial']:row['height_cm'] for row in selection}
    version=set()
    run_summaries={}
    for trial in trials:
        if trial.name not in trial_names:
            continue
        manifest=json.loads(trial.with_suffix('.manifest.json').read_text())
        versions=[value for path,value in manifest.items() if path.endswith('/libocs2_quadruped_controller.so')]
        if len(versions)!=1:
            raise ValueError(f'{trial}: missing unique controller binary hash')
        version.add((manifest['trial.task.info'],versions[0]))
        result=json.loads(trial.read_text())
        cm=trial_names[trial.name]
        stats=run_summaries.setdefault(cm,dict(runs=0,results={},completed_crossings=0,
                                               runs_with_crossing=0,replans_applied=0))
        stats['runs']+=1
        outcome=result['result']
        stats['results'][outcome]=stats['results'].get(outcome,0)+1
        passes=result.get('completed_obstacle_passes',0)
        stats['completed_crossings']+=passes
        stats['runs_with_crossing']+=int(passes>0)
        stats['replans_applied']+=result.get('replan_applied',0)
    if len(version)!=1:
        raise ValueError('Timing trials must use one frozen controller binary and task configuration')
    events=[]
    summary={}
    for cm,detected in sorted(by_height.items()):
        detected=[e for e in detected if e['obstacle_overlap']]
        if len(detected)<100:
            raise ValueError(f'{cm} cm: need 100 obstacle-overlap observations, found {len(detected)}')
        shown=detected[:100];events.extend(dict(e,plotted=i<100) for i,e in enumerate(detected))
        fig,(ax,)=panels(1,f'Fixed touchdown timing | {cm} cm obstacle')
        x=np.array([e['timing_ms'] for e in shown]);y=np.arange(1,len(shown)+1)
        ax.axvspan(-15,15,color=BLUE,alpha=.10,label='±15 ms reference interval')
        ax.axvline(0,color='black',ls='--',lw=1.2,label='Scheduled contact switch')
        visible=np.abs(x)<=20
        ax.scatter(x[visible],y[visible],c=BLUE,s=7,label='Obstacle overlap',zorder=3)
        outside=int(np.sum(np.abs(x)>20));inside=int(np.sum(np.abs(x)<=15+1e-9))
        pct=100*inside/len(shown)
        summary[cm]=dict(eligible=len(detected),selected=len(shown),within_15_ms=inside,
                         within_15_percent=pct,outside_20_ms=outside,**run_summaries[cm])
        ax.set(xlabel='Detected contact minus scheduled switch (ms)',ylabel='Observation ID',xlim=(-20,20),ylim=(-2,len(shown)+3))
        ax.xaxis.set_ticks([-20,-15,0,15,20]);ax.set_clip_on(True)
        ax.yaxis.set_label_coords(-.11,.5)
        fig.text(.14,.035,f'Within ±15 ms: {inside}/{len(shown)} ({pct:.1f}%)   |   Obstacle overlap only   |   |Δt| > 20 ms: {outside}',fontsize=8)
        destination=out/f'h{cm:02d}';destination.mkdir(exist_ok=True)
        save(fig,destination/'fig2_fixed_touchdown_timing',f'Only Gazebo 0.4 s forward swings whose commanded foot reference overlaps the inflated obstacle footprint are eligible. First 100 of {len(detected)} force onsets in supplied run and observation order; 3 N onset threshold, −100 to +80 ms event window and at most 25 ms brackets. No outcome filtering; observations before a fall remain eligible. Scheduled switch is bracketed from the observed gait mode. The ±15 ms denominator includes observations outside ±20 ms display range. Within-run observations are correlated.')
    if events:
        with (SOURCE_OUTPUT/'touchdown_source.csv').open('w') as f:
            w=csv.DictWriter(f,fieldnames=list(events[0]));w.writeheader();w.writerows(events)
    (SOURCE_OUTPUT/'touchdown_selection.json').write_text(json.dumps(selection,indent=2)+'\n')
    task_hash,binary_hash=next(iter(version))
    (SOURCE_OUTPUT/'touchdown_summary.json').write_text(json.dumps(dict(
        task_sha256=task_hash,controller_sha256=binary_hash,heights=summary),indent=2)+'\n')
    return events


def execution_figure(trial,e,out,geometry):
    data=rows(trial.with_name(trial.stem+'_wbc.csv'));leg=LEGS[e['leg']]
    controller=np.array([float(r['sim_time']) for r in data]);ros=np.array([float(r['ros_time']) for r in data]);
    mask=(controller>=max(e['now'],e['start']+.25*(e['end']-e['start'])))&(controller<=e['start']+.75*(e['end']-e['start']))
    if mask.sum()<3:raise ValueError('Too few execution samples in committed noncontact interval')
    ts=controller[mask];rr=ros[mask];stamps,feet=geometry.true_feet(trial.with_name(trial.stem+'_gz_poses.csv'))
    assert np.all(np.diff(stamps)>0), 'Truth timestamps must increase'
    ix=np.searchsorted(stamps,rr);ix=np.clip(ix,1,len(stamps)-1)
    if np.max(stamps[ix]-stamps[ix-1])>.020:raise ValueError('Truth pose interpolation gap >20ms')
    truth=np.column_stack([np.interp(rr,stamps,feet[:,e['leg'],k]) for k in range(3)])
    desired=evaluate(e['new'],ts)+[0,0,.019]
    boxes=geometry.world_boxes(trial.with_suffix('.world.sdf'))
    cr=geometry.signed_clearance(desired,boxes);ca=geometry.signed_clearance(truth,boxes)
    error=np.linalg.norm(truth-desired,axis=1)
    fig,axs=panels(2,'Reference clearance and actual foot execution')
    t=ts-e['start'];axs[0].plot(t,cr,color=BLUE,label='Activated reference')
    axs[0].plot(t,ca,color=ORANGE,label='Gazebo foot truth')
    axs[0].axhline(0,color='black',lw=1.2,label='Collision boundary');axs[0].set_ylabel('Signed clearance (m)')
    axs[0].legend(loc='upper right')
    axs[1].plot(t,error,color=ORANGE,label='Truth-to-reference position error')
    axs[1].axhline(.02,color=BLUE,ls='--',label='Planning tracking allowance (20 mm)')
    axs[1].set(ylabel='Position error (m)',xlabel='Time since lift-off (s)');axs[1].legend(loc='upper right')
    save(fig,out/'fig6_reference_execution',f'Gazebo {leg}: sphere radius 19 mm, exact world boxes. Truth link poses composed with robot pose; interpolated only across <=20 ms. Reference time uses each WBC sample controller timestamp. One HOCBF-enabled run; no unsupported HOCBF ablation. Planning allowance is a configured budget, not a proven error tube. Observed min actual clearance={ca.min():.8g} m, max error={error.max():.8g} m.')
    with (SOURCE_OUTPUT/'execution_source.csv').open('w') as f:
        w=csv.writer(f);w.writerow(['controller_time_s','ros_time_s','reference_clearance_m','true_clearance_m','tracking_error_m']);w.writerows(np.column_stack((ts,rr,cr,ca,error)))


def sampled_execution_figure(trials,out,geometry):
    fig,axs=panels(2,'Reference clearance and actual foot execution')
    fig.subplots_adjust(top=.75,hspace=.85)
    source=[];selection=[]
    for trial,color in zip(trials,(BLUE,ORANGE,GREEN)):
        data=rows(trial.with_name(trial.stem+'_wbc.csv'))
        if not data:continue
        ct=columns(data,'sim_time');ros=columns(data,'ros_time')
        modes=columns(data,'mode').astype(int)
        manifest=json.loads(trial.with_suffix('.manifest.json').read_text())['trial.obstacle']
        centre=manifest['pose'][0];intervals=forward_intervals(trial)
        candidates=[]
        for li,(leg,bit) in enumerate(zip(LEGS,(8,4,2,1))):
            swinging=(modes&bit)==0
            starts=np.flatnonzero(~swinging[:-1]&swinging[1:])+1
            ends=np.flatnonzero(swinging[:-1]&~swinging[1:])+1
            for first in starts:
                later=ends[ends>first]
                if not len(later):continue
                last=later[0]
                if not any(lo<=ros[first] and ros[last]<=hi for lo,hi in intervals):continue
                span=ct[last]-ct[first]
                if abs(span-.4)>.035:continue
                ix=np.arange(first,last+1)
                x=columns(data[first:last+1],leg+'_pd_x')
                candidates.append((float(np.min(np.abs(x-centre))),li,leg,ix,ct[first]))
        if not candidates:continue
        nearest,li,leg,ix,start=min(candidates,key=lambda c:c[0])
        stamps,feet=geometry.true_feet(trial.with_name(trial.stem+'_gz_poses.csv'))
        interp=np.clip(np.searchsorted(stamps,ros[ix]),1,len(stamps)-1)
        valid=(stamps[interp]-stamps[interp-1]<=.020)&(ros[ix]>=stamps[0])&(ros[ix]<=stamps[-1])
        raw_n=len(ix);ix=ix[valid]
        if len(ix)<4:continue
        truth=np.column_stack([np.interp(ros[ix],stamps,feet[:,li,k]) for k in range(3)])
        desired=np.array([[float(data[j][f'{leg}_pd_{axis}']) for axis in 'xyz'] for j in ix])
        boxes=geometry.world_boxes(trial.with_suffix('.world.sdf'))
        cr=geometry.signed_clearance(desired,boxes,include_ground=False)
        ca=geometry.signed_clearance(truth,boxes,include_ground=False)
        error=np.linalg.norm(truth-desired,axis=1);time=ct[ix]-start
        mode=trial.stem.split('_')[-1]
        label={'off':'Nominal','hocbf':'HOCBF','full':'HOCBF + tube'}.get(mode,trial.stem)
        axs[0].plot(time,cr,'--',color=color,lw=1.1,label=label+' reference')
        axs[0].plot(time,ca,color=color,label=label+' actual')
        axs[1].plot(time,error,color=color)
        for i,k in enumerate(ix):
            source.append(dict(trial=trial.name,method=label,leg=leg,time_since_liftoff_s=time[i],controller_time_s=ct[k],ros_time_s=ros[k],reference_clearance_m=cr[i],true_clearance_m=ca[i],tracking_error_m=error[i]))
        selection.append(dict(trial=trial.name,leg=leg,closest_reference_x_m=nearest,retained=len(ix),native_samples=raw_n,actual_clearance_min_m=float(ca.min()),reference_clearance_min_m=float(cr.min()),tracking_error_max_m=float(error.max())))
    if not source:raise ValueError('No execution truth samples in complete forward swings')
    axs[0].set_ylabel('Obstacle clearance (m)');axs[0].axhline(0,color='.3',lw=.7)
    axs[1].axhline(.02,color='.3',ls=':',label='Planning allowance (20 mm)')
    axs[1].set(ylabel='Position error (m)',xlabel='Time since lift-off (s)')
    fig.subplots_adjust(bottom=.16)
    fig.text(.14,.018,'Solid: Gazebo foot truth. Dashed: executed reference.',fontsize=8)
    save(fig,out/'fig6_reference_execution','Each run contributes the complete post-turn forward swing with the smallest horizontal distance between its commanded foot reference and obstacle centre, regardless of its outcome. Source runs: '+', '.join(str(trial) for trial in trials)+'. The recordings retain their original controller version; this legend revision does not reclassify them as new-algorithm runs. Gazebo link poses use interpolation brackets up to 20 ms. Obstacle clearance measures signed distance between the 19 mm foot sphere and the box, excluding ground contacts. Dash: reference clearance. Solid: measured clearance. The 20 mm line denotes the planning allowance. One run per mode gives a descriptive comparison.')
    with (SOURCE_OUTPUT/'execution_source.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(source[0]));w.writeheader();w.writerows(source)
    (SOURCE_OUTPUT/'execution_selection.json').write_text(json.dumps(selection,indent=2)+'\n')

def columns(rows,key):return np.array([float(r[key]) if r[key] not in ('','None') else np.nan for r in rows])
def make(n,title,vertical=False):
    fig,axs=plt.subplots(n if vertical else 1,1 if vertical else n,figsize=(7.2,6.8 if vertical else 3.3))
    fig.subplots_adjust(left=.12 if vertical else .085,right=.97,bottom=.11 if vertical else .19,top=.90 if vertical else .78,
                        hspace=.62,wspace=.48)
    axs=np.atleast_1d(axs)
    fig.suptitle(title,y=.98,fontsize=11)
    for i,ax in enumerate(axs):
        ax.text(-.10,1.1,chr(97+i),weight='bold',transform=ax.transAxes,fontsize=9)
        ax.grid(alpha=.16)
    return fig,axs


def save_extended(fig,path,caption,exclude_axes=()):
    require_matplotlib_panel_alignment(fig,json_out=path.with_suffix('.alignment.json'),tolerance_pt=1.5,
        gutter_tolerance_pt=1.5,require_panel_labels=True,strict=True,exclude_axes=exclude_axes)
    for ext in ('.pdf','.svg','.png'):fig.savefig(path.with_suffix(ext),dpi=600)
    path.with_suffix('.caption.txt').write_text(caption+'\n')
    plt.close(fig)


def heatmap(root,out):
    # Success includes independent enclosure checks of the entire remainder.
    if not (root/'sweep/full_clearance.csv').exists():
        from audit_sweep_clearance import audit_sweep
        audit_sweep(root/'sweep')
    data=rows(root/'sweep/full_clearance.csv')
    remaining_bins=list(range(50,351,50))
    assert len(data)==5600
    def matrix(records,field):
        result=np.zeros((8,7))
        for i,height in enumerate(range(2,17,2)):
            for j,remaining in enumerate(remaining_bins):
                cell=[r for r in records if abs(float(r['height_m'])-height/100)<1e-8 and abs(float(r['remaining_s'])-remaining/1000)<1e-8]
                assert len(cell)==100 and {int(r['trial']) for r in cell}==set(range(100))
                result[i,j]=sum(int(r[field]) for r in cell)
        return result
    new=matrix(data,'full_curve_safe')
    instantiated=matrix(data,'instantiated')
    baseline_path=root/'baseline/full_clearance.csv'
    has_baseline=baseline_path.exists()
    baseline=matrix(rows(baseline_path),'full_curve_safe') if has_baseline else instantiated
    baseline_name='Previous algorithm' if has_baseline else 'Instantiated only'
    updated_name='Updated algorithm' if has_baseline else 'Complete curve'
    aggregate=[]
    series=[(baseline_name,baseline),(updated_name,new)]
    if has_baseline:
        series.append(('Updated instantiated only',instantiated))
    for method,values in series:
        for i,height in enumerate(range(2,17,2)):
            for j,remaining in enumerate(remaining_bins):
                aggregate.append(dict(method=method,height_cm=height,remaining_ms=remaining,n=100,success=int(values[i,j]),rate=values[i,j]/100))
    with (root/'heatmap_aggregate.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=aggregate[0]);w.writeheader();w.writerows(aggregate)
    # Exploratory two-bin segment, ranked by the mean over ALL four high
    # obstacle heights. Every unsuccessful attempt remains in the denominator.
    high=new[4:].mean(axis=0);prior=baseline[4:].mean(axis=0)
    scores=(high[:-1]+high[1:])/2;best=int(np.argmax(scores))
    lo,hi=remaining_bins[best]-25,remaining_bins[best+1]+25
    (root/'best_time_segment.json').write_text(json.dumps(dict(selection='Highest 10–16 cm mean over two adjacent remaining-time bins; tie favors shorter time',remaining_ms=remaining_bins[best:best+2],n=800,success=int(new[4:,best:best+2].sum()),rate_percent=float(scores[best]),overall_success=int(new.sum()),overall_n=5600,overall_percent=float(new.sum()/56),success_definition='Instantiated AND complete remaining sphere-prism curve enclosure passes',posthoc=True),indent=2)+'\n')
    fig=plt.figure(figsize=(7.2,6.3))
    grid=fig.add_gridspec(2,2,height_ratios=(1.25,1),left=.11,right=.97,bottom=.14,top=.87,hspace=.65,wspace=.28)
    axs=[fig.add_subplot(grid[0,0]),fig.add_subplot(grid[0,1]),fig.add_subplot(grid[1,:])]
    fig.suptitle('Fixed-touchdown planning | complete remaining-curve audit',fontsize=11,y=.98)
    for i,axis in enumerate(axs):
        axis.annotate(chr(97+i),xy=(0,1),xytext=(-15,10),textcoords='offset points',xycoords='axes fraction',weight='bold',fontsize=9)
    limits=(25,375,1,17)
    for ax,(title,values) in zip(axs[:2],series):
        ax.set(xlabel='Remaining swing time (ms)',xticks=remaining_bins,yticks=np.arange(2,17,2),xlim=limits[:2],ylim=limits[2:])
        ax.tick_params(axis='x',labelsize=7);ax.set_title(title,fontsize=9,pad=8);ax.grid(False)
        im=ax.imshow(values,origin='lower',vmin=0,vmax=100,cmap='viridis',aspect='auto',extent=limits)
        for i in range(8):
            for j,time in enumerate(remaining_bins):
                ax.text(time,2*(i+1),f'{values[i,j]:.0f}',ha='center',va='center',fontsize=7,color='.15' if values[i,j]>55 else 'white')
    axs[1].add_patch(Rectangle((lo,9),hi-lo,8,fill=False,edgecolor='#de8822',lw=1.7))
    ax=axs[2]
    ax.axvspan(lo,hi,color=ORANGE,alpha=.12)
    if has_baseline:
        ax.plot(remaining_bins,prior,'--o',color='.45',label=baseline_name,markersize=3)
    ax.plot(remaining_bins,high,'-o',color=GREEN,label='Updated: full curve' if has_baseline else 'Complete curve',markersize=3)
    has_post_commit_failures=bool(np.any(instantiated!=new))
    if has_post_commit_failures:
        ax.plot(remaining_bins,instantiated[4:].mean(axis=0),':',color=ORANGE,label='Updated: instantiated' if has_baseline else 'Instantiated only',lw=1.2)
    ax.set(xlabel='Remaining swing time (ms)',ylabel='Mean pass rate, 10–16 cm (%)',xticks=remaining_bins,ylim=(-3,103),xlim=(25,375))
    ax.tick_params(axis='x',labelsize=7)
    ax.set_title(f'Best segment: {remaining_bins[best]}–{remaining_bins[best+1]} ms',fontsize=9,pad=8,loc='left')
    ax.legend(loc='lower left',bbox_to_anchor=(.55,1.03),frameon=False,fontsize=7)
    axs[0].set_ylabel('Obstacle height (cm)')
    overall=f'{int(new.sum())}/5600 ({new.sum()/56:.1f}%)'
    if has_baseline:
        overall=f'{int(baseline.sum())}/5600 ({baseline.sum()/56:.1f}%) → {overall}'
    fig.text(.11,.055,f'Overall: {overall}. Cells: n = 100.',fontsize=8)
    fig.text(.11,.025,f'Best 10–16 cm segment: {scores[best]:.1f}% ({int(new[4:,best:best+2].sum())}/800). All rejected trials remain in n.',fontsize=8)
    commit_note=('The dotted line shows instantiation alone. ' if has_post_commit_failures else
                 'Every committed trajectory also passes the independent full-curve audit; the coincident instantiation series is omitted. ')
    save_extended(fig,out/'fig7_feasibility_heatmap','5600 production-algorithm trials per version; fixed 0.4 s touchdown. Cells count instantiated trajectories whose complete remaining curve passes an independent adaptive Bernstein-enclosure sphere-prism and ground nonpenetration audit (1 nm numerical tolerance, maximum depth 20); unresolved leaves fail. The production 20 mm tracking certificate covers its configured middle interval only. Full-curve nominal geometric safety does not extend that tracking certificate. '+commit_note+'All planning and full-curve rejections remain in the denominator. Both endpoints translate together uniformly within ±1 cm, with the same 100 seeds across cells and algorithm versions. Panels a/b retain the complete grid. Panel c averages the four heights 10, 12, 14 and 16 cm equally; shaded segment maximizes that mean over two adjacent time bins, selected after observing the data, with earlier ties preferred. This exploratory segment is not an independent confirmatory test. Proportions enumerate this deterministic paired seed set, with no independence assumption or confidence interval. No WBC, HOCBF or physical touchdown is evaluated in this sweep.')


def runtime(root,out):
    sweep_rows=rows(root/'sweep/trials.csv');fig,axs=make(2,'Online replanning computation | replay and Gazebo')
    fields=['corridor_ms','admission_ms','instantiate_ms','total_ms'];labels=['Corridor','Admission\n(QP + checks)','Activation','Total']
    values=[columns([r for r in sweep_rows if k!='instantiate_ms' or int(r['candidate_certified'])],k) for k in fields]
    stats={k:dict(n=len(v),p50=float(np.quantile(v,.5)) if len(v) else None,
        p95=float(np.quantile(v,.95)) if len(v) else None,p99=float(np.quantile(v,.99)) if len(v) else None) for k,v in zip(fields,values)}
    online=json.loads((root/'gazebo_pilot.replans.json').read_text())['decisions']
    online_times=np.array([r['compute_ms'] for r in online])
    if not len(online_times):return
    stats['gazebo_online_replan_ms']=dict(n=len(online_times),p50=float(np.quantile(online_times,.5)),p95=float(np.quantile(online_times,.95)),p99=float(np.quantile(online_times,.99)))
    with (root/'gazebo_online_latency.csv').open('w') as f:
        writer=csv.DictWriter(f,fieldnames=list(online[0]));writer.writeheader();writer.writerows(online)
    (root/'runtime_quantiles.json').write_text(json.dumps(stats,indent=2)+'\n')
    x=np.arange(4);med=[stats[k]['p50'] or 0 for k in fields];high=[stats[k]['p95'] or 0 for k in fields]
    axs[0].bar(x,med,color=BLUE,width=.55,label='P50')
    axs[0].scatter(x,high,color=ORANGE,marker='_',s=130,label='P95',zorder=4)
    axs[0].set(xticks=x,xticklabels=labels,ylabel='Computation time (ms)')
    axs[0].legend(loc='lower left',bbox_to_anchor=(0,1.03),frameon=False,ncol=2)
    groups=[columns([r for r in sweep_rows if lo<=float(r['height_m'])<=hi+1e-8],'total_ms') for lo,hi in [(.02,.06),(.08,.12),(.14,.16)]]
    groups.append(online_times)
    axs[1].boxplot(groups,labels=['Replay\n2–6 cm','Replay\n8–12 cm','Replay\n14–16 cm','Gazebo\nonline'],showfliers=True,
        flierprops=dict(marker='.',markersize=2,alpha=.35),medianprops=dict(color=ORANGE))
    axs[1].axhline(5,color='.4',ls='--',lw=.8,label='WBC period: 5 ms')
    axs[1].set(ylabel='End-to-end time (ms)');axs[1].legend(loc='lower left',bbox_to_anchor=(0,1.03),frameon=False)
    assert all(np.all(g>0) for g in groups),'Log time axis requires positive measurements'
    axs[1].set_yscale('log')
    axs[1].yaxis.set_major_formatter(FuncFormatter(lambda value,position:f'{value:g}'))
    axs[1].yaxis.set_minor_formatter(NullFormatter())
    fig.text(.97,.035,f"End-to-end P50 / P95 / P99: {stats['total_ms']['p50']:.3f} / {stats['total_ms']['p95']:.2f} / {stats['total_ms']['p99']:.2f} ms",ha='right',fontsize=7,color='.35')
    save_extended(fig,out/'fig8_replanning_latency','Wall-clock replay measurements on this host, including all failures and early exits; sequential CPU run. Corridor construction, whole production admission (QP and candidate certification combined), boundary instantiation and directly measured end-to-end time. Instantiation percentiles include only candidate-passing requests; an empty stage is explicitly absent. Map acquisition and MRT residence are excluded; these are not WBC timings or a real-time deadline guarantee. P50/P95/P99 and n in runtime_quantiles.json; end-to-end percentiles are measured directly, never sums of stage quantiles. The fourth box summarizes actual Gazebo online decision durations. Separate counts and quantiles are saved for the replay and Gazebo groups. Box: quartiles and median; whiskers 1.5 IQR; dots all outliers; logarithmic time axis in panel b.')


def hull(points):
    pts=sorted(set(map(tuple,points)))
    def cross(o,a,b):return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
    lower=[];upper=[]
    for p in pts:
        while len(lower)>=2 and cross(lower[-2],lower[-1],p)<=0:lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper)>=2 and cross(upper[-2],upper[-1],p)<=0:upper.pop()
        upper.append(p)
    return np.array(lower[:-1]+upper[:-1])
def area(p):return abs(np.sum(p[:,0]*np.roll(p[:,1],-1)-p[:,1]*np.roll(p[:,0],-1)))/2


def hull_figure(root,out):
    source=root/'reference_hulls.jsonl'
    if not source.exists():source=root/'sweep/hulls.jsonl'
    selected=[v for v in map(json.loads,source.read_text().splitlines()) if v['source']==0]
    assert selected
    metrics=[];direction_rows=[]
    fig,axs=make(3,'MINVO and Bernstein | complete swing reference')
    fig.set_size_inches(9.4,3.6);fig.subplots_adjust(left=.085,bottom=.19,top=.73,wspace=.50)
    for i,segment in enumerate(selected):
        for key,color,label in [('bernstein',ORANGE,'Bernstein'),('minvo',BLUE,'MINVO')]:
            points=np.array(segment[key])[:,[0,2]];polygon=hull(points)
            axs[0].add_patch(Polygon(polygon,fc=color,ec=color,alpha=.16,lw=1,label=label if i==0 else None))
            axs[0].scatter(points[:,0],points[:,1],color=color,s=8)
        ab=area(hull(np.array(segment['bernstein'])[:,[0,2]]))
        am=area(hull(np.array(segment['minvo'])[:,[0,2]]))
        metrics.append(dict(span=i,start=segment['start'],end=segment['end'],bernstein_area=ab,minvo_area=am,reduction=1-am/ab))
        theta=np.arange(361.)
        directions=np.column_stack((np.cos(np.deg2rad(theta)),np.sin(np.deg2rad(theta))))
        b_support=np.max(np.asarray(segment['bernstein'])[:,[0,2]]@directions.T,axis=0)
        m_support=np.max(np.asarray(segment['minvo'])[:,[0,2]]@directions.T,axis=0)
        # A common half-space offset cancels in the difference of the two margins.
        difference=1000*(b_support-m_support)
        axs[2].plot(theta,difference,color=(BLUE,GREEN)[i%2],label=f'Span {i+1}')
        direction_rows.extend(dict(span=i+1,angle_deg=a,bernstein_support_m=b,minvo_support_m=m,margin_difference_mm=d)
                              for a,b,m,d in zip(theta,b_support,m_support,difference))
    spline=selected[0]['spline'];time=np.linspace(0,.4,1201);curve=evaluate(spline,time)
    axs[0].plot(curve[:,0],curve[:,2],color='.15',label='Same quintic B-spline')
    axs[0].autoscale_view();axs[0].set(xlabel='Foot reference x (m)',ylabel='Foot reference z (m)')
    axs[0].legend(loc='lower left',bbox_to_anchor=(0,1.02),frameon=False)
    x=np.arange(len(metrics));width=.35
    axs[1].bar(x-width/2,[m['bernstein_area']*1e4 for m in metrics],width,color=ORANGE,label='Bernstein')
    axs[1].bar(x+width/2,[m['minvo_area']*1e4 for m in metrics],width,color=BLUE,label='MINVO')
    axs[1].set(xticks=x,xticklabels=[str(i+1) for i in x],xlabel='Polynomial span',ylabel='XZ hull area (cm²)')
    axs[1].legend(loc='lower left',bbox_to_anchor=(0,1.02),frameon=False)
    axs[2].set(xlabel='Half-space direction (°)',ylabel='MINVO minus Bernstein margin (mm)',xticks=[0,90,180,270,360])
    axs[2].axhline(0,color='.4',ls='--',lw=.8)
    axs[2].legend(loc='lower left',bbox_to_anchor=(0,1.02),ncol=2,frameon=False)
    with (root/'hull_direction_slack.csv').open('w') as f:
        writer=csv.DictWriter(f,fieldnames=list(direction_rows[0]));writer.writeheader();writer.writerows(direction_rows)
    (root/'hull_display_transform.json').write_text(json.dumps(dict(transform='identity',axes='world XZ',units='m'))+'\n')
    with (root/'hull_metrics.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=metrics[0]);w.writeheader();w.writerows(metrics)
    (root/'selected_hull.json').write_text(json.dumps(dict(source=0,selection=f'{source.name}: all polynomial spans of the complete first 0.4 s reference',segments=selected),indent=2)+'\n')
    save_extended(fig,out/'fig9_minvo_bernstein','Complete 0.4 s quintic B-spline and all its polynomial spans. The independent geometry reference uses equally spaced X controls. Production extractPolynomialSegments/hullMap gives both bases for each identical physical span. Areas are XZ projections, not 3D volumes. Panel c compares half-space margins for 361 diagnostic directions per span; common offsets cancel. Positive values mean that MINVO has more margin in that direction. The two bases represent the exact same curve and the display uses the original XZ axes.')


def inputs(root,out):
    selected=rows(root/'selected_control.csv');bounds=rows(root/'input_bounds.csv');snap=json.loads((root/'input_slice.json').read_text());sw=json.loads((root/'selected_swing.json').read_text());start=sw['start']
    location=f" Selected reference footprint distance to nearest barrier is {sw.get('footprint_distance_m',float('nan')):.3f} m." if 'footprint_distance_m' in sw else ''
    fig,axs=plt.subplots(2,2,figsize=(7.2,5.4));fig.subplots_adjust(left=.10,right=.97,bottom=.12,top=.87,hspace=.78,wspace=.48)
    fig.suptitle('Whole-body input feasibility | Gazebo controller data',y=.98,fontsize=11)
    for i,ax in enumerate(axs.flat):ax.text(-.12,1.1,chr(97+i),weight='bold',transform=ax.transAxes);ax.grid(alpha=.16)
    ax=axs[0,0];t=columns(selected,'time')-start;tb=columns(bounds,'time')-start
    ax.fill_between(tb,columns(bounds,'z_min'),columns(bounds,'z_max'),color=BLUE,alpha=.18,label='Physical WBC projection')
    ax.plot(t,columns(selected,'uz'),color=GREEN,label='Allocated input');ax.plot(t,columns(selected,'nominal_z'),ls='--',color=ORANGE,label='Nominal target')
    ax.set(xlabel='Swing time (s)',ylabel='Foot acceleration z (m/s²)')
    ax.legend(loc='lower left',bbox_to_anchor=(0,1.01),frameon=False,ncol=1,fontsize=6)
    ax=axs[0,1]
    for key,color,label in [('physical',BLUE,'Physical WBC'),('joint',GREEN,'Joint safety')]:
        p=np.array(snap[key]['points'])
        if len(p):ax.add_patch(Polygon(p,fc=color,ec=color,alpha=.22,label=label))
    nominal=np.array(snap['nominal']);actual=np.array(snap['actual'])
    ax.scatter(nominal[0],nominal[2],marker='x',color=ORANGE,s=35,label='Nominal target');ax.scatter(actual[0],actual[2],color=GREEN,s=22,label='Allocated input')
    ax.autoscale_view();ax.set(xlabel='Foot acceleration x (m/s²)',ylabel='Foot acceleration z (m/s²)')
    ax.legend(loc='lower left',bbox_to_anchor=(0,1.01),frameon=False,ncol=2,fontsize=6)
    ax=axs[1,0];ax.plot(t,columns(selected,'input_witness_ineq')/1e-5,color=BLUE,label='Inequality residual')
    ax.plot(t,columns(selected,'input_witness_eq')/1e-5,color=ORANGE,ls='--',label='Equality absolute residual')
    ax.axhline(1,color='.4',ls=':',lw=.8,label='Numerical tolerance');ax.set(xlabel='Swing time (s)',ylabel='Witness residual / tolerance')
    ax.legend(loc='lower left',bbox_to_anchor=(0,1.01),frameon=False,ncol=1,fontsize=6)
    ax=axs[1,1];ax.plot(t,columns(selected,'torque_usage'),color=GREEN);ax.axhline(1,color=ORANGE,ls='--',lw=.9)
    ax.set(xlabel='Swing time (s)',ylabel='Maximum net torque / 12 Nm')
    save_extended(fig,out/'fig10_real_input_feasibility','Actual Gazebo WBC model snapshots, not hardware measurements. Physical set uses full rigid-body/contact/friction/torque rows, instantaneous motor bounds, fixed baseline body acceleration, contact-force reserve and swing correction reserve. Panel a is a 1D projection (necessary only). Panel b is a ux/uz projection at actual uy, with complete feasible WBC witnesses; adaptive LP support tolerance 1e-6, intersection adds ALL exported safety rows including other legs and available tube/landing constraints. Empty joint set is retained as empty. Panel c reports complete WBC witness residuals in native mixed constraint units, NOT a falsely inferred 3D foot-only polytope residual. Positive residual beyond 1e-5 falsifies membership of this witness; passing is conditional on the model. Panel d uses net model torque before hardware PD compensation, 12 Nm source bound. Actual actuator mismatch and uncertainty calibration are separate requirements. Selection is fixed by selected_swing.json and input_slice.json.'+location)


def hocbf(root,out):
    separate=(root/'selected_hocbf.csv').exists()
    control_rows=rows(root/('selected_hocbf.csv' if separate else 'selected_control.csv'))
    sw=json.loads((root/('selected_hocbf_swing.json' if separate else 'selected_swing.json')).read_text())
    t=columns(control_rows,'time')-sw['start'];fig,axs=make(3,'HOCBF safety functions and robust hold residual | Gazebo',True)
    for ax,key,label,color in zip(axs,['h_min','psi1_min','R_min'],['Robust h (m)','Robust ψ₁ (m/s)','Hold residual (m/s²)'],[BLUE,GREEN,'#7654a3']):
        values=columns(control_rows,key)
        gaps=np.flatnonzero(np.diff(t)>.025)+1
        line_t=np.insert(t,gaps,np.nan);line_y=np.insert(values,gaps,np.nan)
        ax.fill_between(line_t,0,line_y,color=color,alpha=.10)
        ax.plot(line_t,line_y,color=color,marker='.',markersize=3);ax.axhline(0,color='.45',ls='--',lw=.9)
        failed=np.array([int(r['status']) not in [1,13,15,16] for r in control_rows]);
        ax.scatter(t[failed],columns(control_rows,key)[failed],facecolors='none',edgecolors='#ac3434',s=24,zorder=4,label='Safety entry / solve failed')
        ax.set(ylabel=label,xlabel='Swing time (s)',xlim=(0,sw['end']-sw['start']));ax.legend(loc='lower left',bbox_to_anchor=(0,1.02),frameon=False)
    save_extended(fig,out/'fig11_hocbf_residual','Selected swing is shown on its original time axis; intervals with no active diagnostic planes are unobserved, not zero. All exported plane states including entry and solve failures are retained. Minima across active geometric planes are envelopes and need not share the minimizing plane. Per-plane values and normals/offsets are in hocbf_planes.csv. The selected crossing swing is recorded separately from the WBC slice if available. h subtracts 1 mm state error, hdot subtracts 0.01 m/s, disturbance support uses 0.5 m/s² and gains 20/20. Panel c is the minimum of all three Bernstein coefficients for a 6 ms zero-order hold, including 20×0.006 sample reserve. Allocated acceleration is computed from full WBC q and Jq+Jdot v; model-valid status is recorded and does not prove applied actuator equivalence. Nonnegative samples cannot prove an uncalibrated global disturbance budget or continuous executed safety.')


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path,nargs='?',help='Extended experiment data directory');p.add_argument('--extended',type=Path);p.add_argument('--mechanism',type=Path);p.add_argument('--timing-trials',type=Path,nargs='*',default=[]);p.add_argument('--execution-trials',type=Path,nargs='*',default=[]);p.add_argument('--trials',type=Path,nargs='*',default=[]);p.add_argument('--output',type=Path,required=True);p.add_argument('--source-output',type=Path)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    global SOURCE_OUTPUT
    extended=a.extended or a.directory
    if not a.mechanism and not extended:p.error('Supply --mechanism and/or --extended')
    if extended:
        heatmap(extended,a.output);hull_figure(extended,a.output)
        if (extended/'gazebo_pilot.replans.json').exists():runtime(extended,a.output)
        if (extended/'selected_control.csv').exists():
            inputs(extended,a.output);hocbf(extended,a.output)
    if not a.mechanism:return
    SOURCE_OUTPUT=a.source_output or a.mechanism.parent/'analysis'/a.output.name
    SOURCE_OUTPUT.mkdir(parents=True,exist_ok=True)
    root=next(q for q in Path(__file__).resolve().parents if (q/'src/quadruped_ros2_control/controllers').is_dir())
    sys.path.insert(0,str(root/'src/quadruped_ros2_control/test/src/terrainSafetyCorridor_test'))
    import analyze_online_trial as helper
    import analyze_true_geometry as geometry
    offline=[json.loads(line) for line in (a.mechanism/'mechanism_events.jsonl').read_text().splitlines()]
    commits=[]
    for trial in a.trials:commits.extend(read_commits(trial))
    (SOURCE_OUTPUT/'commits.json').write_text(json.dumps(commits,indent=2)+'\n')
    eligible=[e for e in commits if 'old' in e and event_score(e)[0]]
    if eligible:
        chosen=eligible[0];trajectory_figures(chosen,a.output);execution_figure(Path(chosen['trial']),chosen,a.output,geometry)
    elif (a.mechanism/'mechanism_scan.csv').exists():
        scan=rows(a.mechanism/'mechanism_scan.csv')
        source_base=SOURCE_OUTPUT
        for height in (.10,.12,.14):
            cases=[e for e in offline if abs(e['height']-height)<1e-8]
            if not cases:
                destination=a.output/f'h{round(height*100):02d}';destination.mkdir(exist_ok=True)
                if offline:
                    reports=[r for r in scan if abs(float(r['height_m'])-height)<1e-8]
                    rejected_trajectory(offline[0],height,reports,destination)
                continue
            repairs=[e for e in cases if event_score(e)[0]]
            chosen=min(repairs or cases,key=lambda e:(abs(e['reveal']-.06),abs(e['now']-e['reveal']-.015)))
            destination=a.output/f'h{round(height*100):02d}';destination.mkdir(exist_ok=True)
            SOURCE_OUTPUT=source_base/destination.name;SOURCE_OUTPUT.mkdir(exist_ok=True)
            (SOURCE_OUTPUT/'selected_event.json').write_text(json.dumps(chosen,indent=2)+'\n')
            trajectory_figures(chosen,destination)
        SOURCE_OUTPUT=source_base
        if a.execution_trials or a.trials:sampled_execution_figure(a.execution_trials or a.trials[:1],a.output,geometry)
    else:raise ValueError('No accepted production-algorithm trajectory to plot')
    if a.timing_trials or a.trials:timing_figure(a.timing_trials or a.trials,a.output,helper)
    # If there is no physical repair, still expose actual clearance/error from a documented
    # swing using WBC desired trajectory; never relabel it as an activated update.
    print(json.dumps({'physical_commits':len(commits),'physical_collision_repairs':len(eligible),'offline_cases':len(offline)}))

if __name__=='__main__':main()
