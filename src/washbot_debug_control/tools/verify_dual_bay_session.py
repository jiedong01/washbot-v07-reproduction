#!/usr/bin/env python3
"""Independent monotonic-time/wire/database audit and measured-trajectory plot.

Reads completed artifacts only. Never loads ROS or sends actuator commands.
"""
import argparse
import json
import math
from pathlib import Path
import sqlite3
import struct
import sys
import numpy as np

# This is a read-only artifact auditor; it also works without sourcing ROS.
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src/washbot_mapping'))


def crc16(data):
    value=0xffff
    for b in data:
        value^=b
        for _ in range(8):value=(value>>1)^0xa001 if value&1 else value>>1
    return value


def audit(folder):
    session=json.loads((folder/'session.json').read_text())
    events=[json.loads(s) for s in (folder/'events.jsonl').read_text().splitlines()]
    wire=[json.loads(s) for s in (folder/'mcu.jsonl').read_text().splitlines()]
    feedback=[r for r in wire if r['direction']=='feedback'];times=np.array([r['t'] for r in feedback])
    result=dict(session=folder.name,simulation=True,physical_motion_accepted=False,checks={},points=[])
    checks=result['checks']
    def check(key,ok,**detail):checks[key]=dict(passed=bool(ok),**detail)
    check('workflow_executed',session['result']=='COMPLETED' and session['state']=='CLEANED',result=session['result'],failure=session.get('failure_reason'))
    turns=[r for r in events if r['event']=='HOME_full_turn_verified']
    check('measured_full_turn',bool(turns) and turns[0]['measured_yaw_rad']>=2*math.pi,measured_rad=turns[0]['measured_yaw_rad'] if turns else None)
    boundary=json.loads((folder/'boundary.json').read_text());coverage=json.loads((folder/'coverage.json').read_text())
    check('online_coverage',coverage['complete'] and not coverage['unknown'] and coverage['revision']>=2,revision=coverage['revision'],unknown=len(coverage['unknown']),unreachable=len(coverage['unreachable']))
    revisions=boundary['updates']
    check('coverage_progress_retained',len(revisions)>=2 and all(r['retained_observed_cells']>0 for r in revisions[1:]),
          retained_cells=[r['retained_observed_cells'] for r in revisions])
    frames=[r for r in events if r['event']=='camera_frame_accepted']
    resumed={r['pose'] for r in events if r['event']=='camera_resumed'}
    check('camera_acquisition_gate',bool(frames) and resumed=={'LEVEL','DOWN'} and all(r['stamp_ns']>r['resume_ns'] for r in frames),accepted=len(frames),mechanical_arrival='NOT_MEASURED',physical_extrinsics='LEVEL/DOWN BOTH MISSING; analytic fixtures used')
    confirms=[r for r in events if r['event']=='vehicle_30s_confirmed'];observations=[r for r in events if r['event']=='vehicle_observation']
    confirmation_ok=bool(confirms)
    for c in confirms:
        h=c['history'];raw=[o for o in observations if o['observation']['bay']==c['bay'] and h['start']<=o['observation']['stamp_ns']<=h['last']]
        stamps=[o['observation']['stamp_ns'] for o in raw]
        confirmation_ok&=len(raw)>=100 and len(stamps)==len(set(stamps)) and stamps[-1]-stamps[0]>=30e9
        confirmation_ok&=all(b-a<=800e6 for a,b in zip(stamps,stamps[1:]))
        confirmation_ok&=all(o['observation']['valid'] and o['observation']['confidence']>=.90 and o['age_s']<=.5 and o['observation']['identity']==h['identity'] and math.dist(o['observation']['position'],h['anchor'])<=.06 for o in raw)
    check('fresh_stationary_same_car_30s',confirmation_ok,durations_s=[r['duration_s'] for r in confirms],source='synthetic geometry/detection observations, NOT model inference')
    completed=[r for r in events if r['event']=='point_complete'];targets=json.loads((folder/'service-targets.json').read_text())['targets'];by_name={r['name']:r for r in targets}
    for point in completed:
        samples=np.array(point['samples'],dtype=float);dock=by_name[point['name']]['dock']
        # time, MCU sample ID, x,y,yaw,v,w,tracking,explicit mode
        elapsed=float(samples[-1,0]-samples[0,0]);indices=np.searchsorted(times,samples[:,0]);indices=np.clip(indices,1,len(times)-1)
        ids=np.where(np.abs(times[indices]-samples[:,0])<np.abs(times[indices-1]-samples[:,0]),indices,indices-1)
        fb=[feedback[i] for i in ids]
        age=np.abs(times[ids]-samples[:,0]);pos=np.linalg.norm(samples[:,2:4]-dock[:2],axis=1)
        yaw=np.abs(np.arctan2(np.sin(samples[:,4]-dock[2]),np.cos(samples[:,4]-dock[2])))
        ok=(elapsed>=10. and np.max(np.diff(samples[:,0]))<=.2 and np.all(np.diff(samples[:,1])>0) and max(pos)<=.08 and max(yaw)<=.06 and
            np.max(np.abs(samples[:,5]))<=.01 and np.max(np.abs(samples[:,6]))<=.015 and np.all(samples[:,7]==0) and np.all(np.isin(samples[:,8],[0,2,3])) and
            max(age)<=.2 and all(abs(x['v'])<=.01 and abs(x['w'])<=.015 and not x['tracking'] and x['mode'] in (0,2,3) for x in fb))
        result['points'].append(dict(name=point['name'],passed=bool(ok),duration_s=elapsed,distinct_feedback_samples=len(samples),max_recording_offset_s=float(max(age)),max_pose_error_m=float(max(pos)),max_yaw_error_rad=float(max(yaw)),dwell_resets=point['resets']))
    check('six_distinct_continuous_10s',len(completed)==6 and len({r['name'] for r in completed})==6 and all(r['passed'] for r in result['points']))
    tx=[r for r in wire if r['direction']=='host_to_mcu'];motion=[];badcrc=0
    for r in tx:
        frame=bytes.fromhex(r['hex']);badcrc+=crc16(frame[:-2])!=int.from_bytes(frame[-2:],'little')
        if frame[3]==0x62:motion.append(struct.unpack('<HHIhiHHBB',frame[8:-2]))
    check('p6_only_no_water',not badcrc and all(r['kind'] not in (1,0x15) for r in tx) and bool(motion),tx_frames=len(tx),bad_crc=badcrc,legacy_frames=sum(r['kind']==1 for r in tx),water_frames=sum(r['kind']==0x15 for r in tx),max_angular_rate_mrad_s=max((m[6] for m in motion),default=0))
    returns=[r for r in events if r['event']=='returned_HOME']
    check('returned_HOME_dedup',bool(returns) and math.hypot(*returns[-1]['pose'][:2])<=.08 and
          abs(math.atan2(math.sin(returns[-1]['pose'][2]),math.cos(returns[-1]['pose'][2])))<=.06 and
          any(r['event']=='same_car_deduplicated' for r in events))
    sweeps=[r for r in events if r['event']=='turn_complete' and r['name']=='watch_sweep']
    check('intermittent_watch_sweeps',len(sweeps)>=2,sweeps=len(sweeps))
    check('one_session_owned_cleanup',all(r.get('created_by_session')==folder.name and r.get('state') in ('stopped','exited') for r in session['processes']))
    writers=[r for r in session['processes'] if r['component']=='rtabmap']
    check('database_writer_clean_exit',len(writers)==1 and writers[0]['exit_code']==0 and writers[0].get('shutdown_signals')==[2],
          writers=[dict(exit_code=r['exit_code'],signals=r.get('shutdown_signals')) for r in writers])
    check('explicit_final_STOP_confirmed',any(r['event']=='final_STOP_confirmed' for r in events))
    check('map_artifacts',all((folder/name).is_file() and (folder/name).stat().st_size>20 for name in
          ('occupancy.pgm','occupancy.yaml','navigation.pgm','navigation.yaml','blindspots.json')))
    # The synthetic scene deliberately exposes the wall outside the open side.
    # This verifies actual RTAB observations there while motion stays inside.
    import yaml
    import cv2
    grid=cv2.imread(str(folder/'occupancy.pgm'),cv2.IMREAD_GRAYSCALE)[::-1]
    metadata=yaml.safe_load((folder/'occupancy.yaml').read_text())
    y,x=np.where(grid!=205)
    observed_x=metadata['origin'][0]+(x+.5)*metadata['resolution']
    outside_observations=int(np.sum(observed_x>max(p[0] for p in boundary['entrance'])+.2))
    from washbot_mapping.online_coverage import inside
    outside_motion=sum(not inside((r['x'],r['y']),boundary['polygon']) for r in feedback)
    check('open_entrance_outside_observed_excluded',outside_observations>0 and outside_motion==0,
          outside_observed_map_cells=outside_observations,outside_feedback_positions=outside_motion,
          scope='U-shaped analytic scene with exterior wall; raw MCU positions in startup HOME frame')
    with sqlite3.connect('file:'+str(folder/'rtab.db')+'?mode=ro',uri=True) as db:
        nodes=db.execute('select count(*) from Node where id>0').fetchone()[0]
        check('rtab_database_integrity',db.execute('pragma quick_check').fetchone()[0]=='ok' and nodes>10,observed_nodes=nodes)
    result['result']='PASS' if all(r['passed'] for r in checks.values()) else 'FAIL'
    (folder/'acceptance.json').write_text(json.dumps(result,indent=2,ensure_ascii=False))
    plot(folder,events,feedback,boundary,coverage,targets,result)
    return result


def plot(folder,events,feedback,boundary,coverage,targets,result):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    from matplotlib.patches import Polygon,Rectangle,Patch
    # Delivery-local font; no system font installation or robot image changes.
    font=folder.parent.parent/'render-assets/NotoSansCJKsc-Regular.otf'
    if font.is_file():font_manager.fontManager.addfont(str(font))
    plt.rcParams['font.family']=['Noto Sans CJK SC','DejaVu Sans']
    plt.rcParams['axes.unicode_minus']=False
    fig,ax=plt.subplots(figsize=(12,10));fig.patch.set_facecolor('#f4f7fa');ax.set_facecolor('#e7edf2')
    poly=np.array(boundary['polygon']);entry=np.array(boundary['entrance']);bounds=[poly[:,0].min(),poly[:,0].max(),poly[:,1].min(),poly[:,1].max()]
    ax.add_patch(Rectangle((bounds[0]-.4,bounds[2]-.5),bounds[1]-bounds[0]+2.,bounds[3]-bounds[2]+1.,fc='#dbe1e7',hatch='///',ec='#b4bcc5',label='禁行区 / 入口外'))
    ax.add_patch(Polygon(poly,fc='#ffffff',ec='#354e62',lw=2.))
    ax.plot(entry[:,0],entry[:,1],c='#18a999',lw=6,label='入口限界（不越界）')
    ax.text(entry[:,0].mean()+.2,0,'入\n口',color='#087d73',ha='center',va='center',size=13)
    sem=json.loads((folder/'semantic-map.json').read_text())
    for name,bay in sem['decision'].items():
        ax.add_patch(Polygon(bay['polygon'],fill=False,ls='--',ec='#3793bc',lw=1.5))
        ax.text(bay['center'][0],bay['center'][1]+1.15,f'工位 {name} · 3×6 m',ha='center',color='#297593',fontsize=11)
    planning=json.loads((folder/'service-planning.json').read_text())
    ax.add_patch(Polygon(planning['body_contour'],fc='#d1d8e0',ec='#555e6c',lw=1.4,label='车辆轮廓（测试输入）'))
    colors={'HOME_TURN':'#7c3aed','COVERAGE':'#078d75','WATCH':'#855acb','CONFIRM':'#855acb','SERVICE':'#ee862b','RETURN':'#2674ba'}
    phases=[r for r in events if r['event']=='phase']
    for i,p in enumerate(phases):
        stop=phases[i+1]['t'] if i+1<len(phases) else math.inf
        rows=[r for r in feedback if p['t']<=r['t']<stop]
        if rows and p['phase'] in colors:
            arr=np.array([[r['x'],r['y']] for r in rows]);ax.plot(arr[:,0],arr[:,1],c=colors[p['phase']],lw=1.8,alpha=.8,label=p['phase'])
    ax.scatter([0],[0],s=160,marker='*',c='#702db4',zorder=7);ax.text(-.05,.28,'HOME · 实测起点/航向零点',ha='left',color='#642a94',fontsize=10)
    ax.arrow(0,0,.55,0,width=.025,color='#702db4',length_includes_head=True)
    labels={'inner_end':'内侧端','entrance_end':'入口端','inner_left_wheel':'内侧左轮','inner_right_wheel':'内侧右轮','entrance_left_wheel':'入口左轮','entrance_right_wheel':'入口右轮'}
    for i,t in enumerate(targets,1):
        x,y,yaw=t['dock'];px,py=t['part']
        ax.plot([x,px],[y,py],c='#646d77',ls=':',lw=.9)
        ax.scatter([px],[py],s=48,c='#25394e',zorder=6)
        ax.scatter([x],[y],s=240,c='#f5af65',edgecolors='#b05f11',zorder=6)
        ax.text(x,y,str(i),ha='center',va='center',fontsize=9,zorder=8)
        ax.arrow(x,y,.32*math.cos(yaw),.32*math.sin(yaw),width=.018,color='#a74906',zorder=7,length_includes_head=True)
        ax.text(px,py+(.14 if py>-2 else -.27),labels[t['name']],ha='center',fontsize=8)
    for field,color,label in [('unknown','#e34d59','未观测'),('clearance_unobserved','#bf769f','净空带盲区')]:
        arr=np.array(coverage[field])
        if len(arr):ax.scatter(arr[:,0],arr[:,1],s=8,c=color,alpha=.55,label=label)
    ax.set_title('模拟闭环验收 · HOME / 双工位 / 六点停靠 / P6 实际反馈轨迹\n'+folder.name+' · '+result['result'],fontsize=13,pad=14)
    ax.set_xlabel('HOME 参考 X / m（入口端为正）');ax.set_ylabel('HOME 参考 Y / m');ax.set_aspect('equal');ax.grid(alpha=.16)
    ax.set_xlim(bounds[0]-.45,bounds[1]+1.4);ax.set_ylim(bounds[2]-.55,bounds[3]+.6)
    handles,labels_=ax.get_legend_handles_labels();unique=dict(zip(labels_,handles));ax.legend(unique.values(),unique.keys(),loc='upper right',fontsize=8,framealpha=.95)
    fig.text(.5,.025,'数据性质：隔离运动学 MCU + 几何/检测测试夹具；实际 RTAB、Nav2、ROS 驱动执行。轮位为估算，未做实机运动验收。',ha='center',fontsize=9,color='#526273')
    fig.tight_layout(rect=(0,.04,1,1));fig.savefig(folder/'acceptance.png',dpi=175);fig.savefig(folder/'acceptance.svg');plt.close(fig)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('session',type=Path);a=parser.parse_args()
    result=audit(a.session.resolve());print(json.dumps(result,indent=2,ensure_ascii=False))
    raise SystemExit(0 if result['result']=='PASS' else 2)

if __name__=='__main__':main()
