#!/usr/bin/env python3
"""Read-only fault audit. Replay injections are labelled, never actual motion."""
import argparse
import json
import math
from pathlib import Path
import struct
import sys
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'src/washbot_debug_control'))
sys.path.insert(0,str(ROOT/'src/washbot_mapping'))
from washbot_debug_control.dual_bay_core import Dwell


def rows(path):return [json.loads(line) for line in path.read_text().splitlines()]


def latest(root):
    candidates=[p for p in root.glob('*') if (p/'mcu.jsonl').exists() and json.loads((p/'session.json').read_text()).get('end_time')]
    return max(candidates,key=lambda p:p.name)


def wire_audit(folder):
    tx=[r for r in rows(folder/'mcu.jsonl') if r['direction']=='host_to_mcu']
    modes=[struct.unpack('<HHIhiHHBB',bytes.fromhex(r['hex'])[8:-2])[7] for r in tx if r['kind']==0x62]
    return dict(frames=len(tx),legacy=sum(r['kind']==1 for r in tx),water=sum(r['kind']==0x15 for r in tx),track=sum(m==1 for m in modes))


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--golden',type=Path,required=True)
    parser.add_argument('--fault-root',type=Path,required=True);parser.add_argument('--junit',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True);args=parser.parse_args();checks={}
    def check(name,passed,**detail):checks[name]=dict(passed=bool(passed),**detail)
    golden=args.golden.resolve();acceptance=json.loads((golden/'acceptance.json').read_text())
    check('open_entrance_outside_observation_excluded',acceptance['checks']['open_entrance_outside_observed_excluded']['passed'],
          scope='actual full ROS/RTAB/Nav2/P6 simulation',evidence=str(golden/'acceptance.json'),
          detail=acceptance['checks']['open_entrance_outside_observed_excluded'])
    junit=ET.parse(args.junit).getroot();cases=list(junit.iter('testcase'))
    names={case.attrib['name'] for case in cases if not any(child.tag in ('failure','error','skipped') for child in case)}
    semantic=[name for name in names if name.startswith('test_semantic_consumers_reject_previous_detent_cached_images')]
    check('camera_transition_and_queued_frames_excluded',
          'test_camera_old_transition_and_other_generation_frames_excluded' in names and len(semantic)==2 and 'test_common_floor_replay' in names,
          scope='policy + actual adapter method replay tests; analytic full-TF common-plane replay',
          evidence=str(args.junit.resolve()),semantic_consumers=semantic,
          physical_calibration_missing=['LEVEL','DOWN'],mechanical_arrival='NOT_MEASURED')
    blocked=latest(args.fault_root/'blocked_point');events=rows(blocked/'events.jsonl');session=json.loads((blocked/'session.json').read_text())
    attempts=[r for r in events if r['event']=='navigation_blocked' and r['name']=='inner_end']
    check('persistent_named_point_blocked',len(attempts)==3 and not any(r['event']=='point_complete' for r in events) and
          'PAUSED_POINT_UNREACHABLE:inner_end' in str(session['failure_reason']) and any(r['event']=='final_STOP_confirmed' for r in events),
          scope='same full workflow, fixture injects .45m obstacle at inner_end; C1 feedback and Nav2 actually replan',
          evidence=str(blocked),attempts=[dict(attempt=r['attempt'],reason=r['reason']) for r in attempts],
          completed=[],result=session['result'],failure=session['failure_reason'])
    gap=latest(args.fault_root/'detector_gap');events=rows(gap/'events.jsonl');observations=[r for r in events if r['event']=='vehicle_observation']
    confirms=[r for r in events if r['event']=='vehicle_30s_confirmed'];h=confirms[0]['history'] if confirms else {}
    stamps=sorted({r['observation']['stamp_ns'] for r in observations if r['observation']['stamp_ns']<=h.get('last',0)})
    longest=max(zip(stamps,stamps[1:]),key=lambda pair:pair[1]-pair[0])
    check('detector_gap_resets_continuous_confirmation',bool(confirms) and longest[1]-longest[0]>800_000_000 and
          h['start']>=longest[1] and h['last']-h['start']>=30_000_000_000,
          scope='same workflow, synthetic detection stream withheld during WATCH seconds 60..62; not model inference',
          evidence=str(gap),gap_s=(longest[1]-longest[0])/1e9,new_confirmation_s=(h.get('last',0)-h.get('start',0))/1e9,
          subsequent_workflow_result=json.loads((gap/'session.json').read_text())['result'],
          subsequent_failure=json.loads((gap/'session.json').read_text())['failure_reason'],
          subsequent_completed=[r['name'] for r in events if r['event']=='point_complete'])
    # Replay genuinely distinct recorded stationary frames at HOME. Override one
    # velocity sample to represent an explicit test disturbance. This is NOT a
    # claim that the original robot moved or that another physical run occurred.
    events=rows(golden/'events.jsonl');start=next(r['t'] for r in events if r['event']=='phase' and r['phase']=='CONFIRM')+.5
    source=[r for r in rows(golden/'mcu.jsonl') if r['direction']=='feedback' and start<=r['t']<=start+22.]
    target=(source[0]['x'],source[0]['y'],source[0]['yaw']);dwell=Dwell(target);origin=source[0]['t'];injected=None;done=None
    for row in source:
        elapsed=row['t']-origin;velocity=row['v']
        if injected is None and elapsed>=8.:
            injected=elapsed;velocity=.04
        finished=dwell.update((row['x'],row['y'],row['yaw']),velocity,row['w'],row['tracking'],row['mode'],row['stamp_ms'],elapsed,0.)
        if finished:done=elapsed;break
    check('movement_during_dwell_restarts_ten_seconds',injected is not None and done is not None and done-injected>=10. and dwell.resets==1,
          scope='Dwell input replay of recorded simulated-MCU stationary HOME feedback; ONE TEST-INJECTED velocity=.04m/s, not actual recorded motion',
          evidence=str(golden/'mcu.jsonl'),injected_at_s=injected,completed_at_s=done,resets=dwell.resets,
          final_continuous_s=dwell.samples[-1][0]-dwell.start)
    p5=latest(args.fault_root/'p5');audit=wire_audit(p5);session=json.loads((p5/'session.json').read_text())
    check('p5_peer_refused_before_motion',audit['track']==0 and audit['legacy']==0 and
          'P6_identity_or_odometry_not_ready' in str(session['failure_reason']),
          scope='same workflow with isolated MCU profile5 identity; no physical peer used',evidence=str(p5),wire=audit,failure=session['failure_reason'])
    wires={str(folder):wire_audit(folder) for folder in (golden,blocked,gap,p5)}
    check('all_audited_workflows_no_water_no_legacy',all(r['water']==r['legacy']==0 for r in wires.values()),wire=wires)
    result=dict(result='PASS' if all(v['passed'] for v in checks.values()) else 'FAIL',physical_motion_accepted=False,checks=checks)
    args.out.parent.mkdir(parents=True,exist_ok=True);args.out.write_text(json.dumps(result,ensure_ascii=False,indent=2));print(json.dumps(result,ensure_ascii=False,indent=2))
    return 0 if result['result']=='PASS' else 2


if __name__=='__main__':raise SystemExit(main())
