#!/usr/bin/env python3
"""Exercise the ACTUAL ROS C++ P6 driver against loopback MCU, never hardware.

No physical endpoint/serial argument exists. Uses a separate ROS domain >=180.
The primitive test intentionally bypasses Nav2 for transport-unit verification;
the dual_bay simulate workflow separately exercises the entire Nav2/safety chain.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import sys
import time
import yaml


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--scenario',choices=['p5','primitives'],required=True)
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args()
    if os.environ.get('ROS_LOCALHOST_ONLY')!='1' or not 180<=int(os.environ.get('ROS_DOMAIN_ID','0'))<=220:
        raise SystemExit('use isolated ROS_DOMAIN_ID 180..220 and ROS_LOCALHOST_ONLY=1')
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String,UInt8
    from geometry_msgs.msg import Twist
    from std_srvs.srv import Trigger
    from washbot_msgs.srv import SetBaseControlMode
    from washbot_msgs.msg import BaseLinkState,SystemState
    from protocol6_sim import decode,MOTION
    out=args.out.resolve();out.mkdir(parents=True,exist_ok=True)
    config=yaml.safe_load((Path(__file__).resolve().parents[1]/'config/base_driver_protocol6.yaml').read_text())
    config['base_driver_node']['ros__parameters'].update(local_ip='127.0.0.1',mcu_ip='127.0.0.1',local_port=36602,mcu_port=36601,cmd_topic='/p6_check/cmd')
    (out/'driver.yaml').write_text(yaml.safe_dump(config))
    processes=[];logs=[];report=dict(scenario=args.scenario,physical=False,source='actual_ROS_Cpp_driver+isolated_MCU_fixture',phases=[])
    rclpy.init();node=Node('protocol6_host_check');status={};link={};system={}
    node.create_subscription(String,'/base/p6_status',lambda m:status.update(json.loads(m.data)),10)
    node.create_subscription(BaseLinkState,'/base/link_state',lambda m:link.update(ready=m.communication_ready,reason=m.reason),10)
    node.create_subscription(SystemState,'/base/system_state',lambda m:system.update(mode=m.mode,state=m.state),10)
    cmd=node.create_publisher(Twist,'/p6_check/cmd',10);mode=node.create_publisher(UInt8,'/base/mode_command',10)
    def spin(seconds):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            if any(p.poll() is not None for p in processes):raise RuntimeError('owned_test_process_exited')
            rclpy.spin_once(node,timeout_sec=.01)
    def wait(predicate,timeout=10.):
        end=time.monotonic()+timeout
        while not predicate():
            if time.monotonic()>end:raise TimeoutError(str((status,link,system)))
            spin(.02)
    def call(topic,typ=Trigger,request=None):
        client=node.create_client(typ,topic)
        if not client.wait_for_service(timeout_sec=5.):raise TimeoutError(topic)
        future=client.call_async(request or typ.Request());wait(future.done,5.)
        result=future.result();node.destroy_client(client);return result
    def control(value):
        request=SetBaseControlMode.Request();request.mode=value
        result=call('/base/set_control_mode',SetBaseControlMode,request)
        if not result.accepted:raise RuntimeError(result.message)
    def phase(name,v,w,seconds):
        start=time.monotonic();initial=dict(status)
        msg=Twist();msg.linear.x=float(v);msg.angular.z=float(w)
        while time.monotonic()-start<seconds:cmd.publish(msg);spin(.025)
        control(2);spin(.15)
        report['phases'].append(dict(name=name,start=start,end=time.monotonic(),before=initial,after=dict(status)))
    try:
        commands=[([sys.executable,str(Path(__file__).with_name('protocol6_sim.py')),'--port','36601','--peer-port','36602','--profile','5' if args.scenario=='p5' else '6','--evidence',str(out/'mcu.jsonl')],'mcu.log'),
                  (['ros2','run','washbot_base_driver','base_driver_node','--ros-args','--params-file',str(out/'driver.yaml')],'driver.log')]
        for argv,name in commands:
            log=(out/name).open('w');logs.append(log);processes.append(subprocess.Popen(argv,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
        if args.scenario=='p5':
            wait(lambda:status.get('peer_profile')==5)
            phase('forbidden_P5_motion_intent',.12,.2,1.5)
            zero=call('/base/p6_set_home_zero')
            assert not zero.success and not status['identity_admitted'] and not status['zero_valid']
            report.update(identity=dict(status),zero_rejected=zero.message)
        else:
            wait(lambda:status.get('identity_admitted') and link.get('ready'))
            mode.publish(UInt8(data=3));wait(lambda:system.get('mode')==3 and system.get('state')==2 and link.get('ready'))
            zero=call('/base/p6_set_home_zero');assert zero.success
            wait(lambda:status.get('zero_valid'))
            epoch=status['epoch'];zero=call('/base/p6_set_home_zero');spin(.1)
            assert zero.success and status['epoch']==epoch
            for name,v,w,seconds in [('straight',.10,0,1.5),('curve',.10,.20,1.5),('reverse',-.10,0,1.5),('limit_turn',0,3.,1.5)]:
                control(1);phase(name,v,w,seconds)
            # Follow the actual continuous heading feedback through four turn
            # segments and both watch headings; every command is still Twist
            # converted AFTER the driver's final safety limits.
            origin=status['local_yaw']
            for name,target in [(f'full_turn_segment_{i}',origin+i*1.5707963267948966) for i in range(1,5)]+[('scan_plus15',origin+6.28318530718+.2617993878),('scan_minus15',origin+6.28318530718-.2617993878)]:
                control(1);start=time.monotonic()
                while abs(target-status['local_yaw'])>.015:
                    error=target-status['local_yaw'];msg=Twist();msg.angular.z=max(-.2,min(.2,1.5*error));cmd.publish(msg);spin(.025)
                    if time.monotonic()-start>20.:raise TimeoutError(name)
                control(2);spin(.15);report['phases'].append(dict(name=name,start=start,end=time.monotonic(),target=target,actual=status['local_yaw']))
            control(1);phase('zero_v_nonzero_heading_then_QUICK_STOP',0,.2,.8)
            assert not status['tracking']
            control(3);spin(.2);assert not status['tracking']
        report['result']='PASS'
    except Exception as error:
        report.update(result='FAIL',error=repr(error));raise
    finally:
        # Stop then clean only the two Popen-owned process groups.
        try:control(2);spin(.15)
        except Exception:pass
        for p in reversed(processes):
            if p.poll() is None:
                os.killpg(p.pid,signal.SIGINT)
                try:p.wait(timeout=5.)
                except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=2.)
        for log in logs:log.close()
        node.destroy_node();rclpy.shutdown()
        rows=[json.loads(s) for s in (out/'mcu.jsonl').read_text().splitlines()]
        frames=[r for r in rows if r['direction']=='host_to_mcu'];motions=[struct.unpack(MOTION,decode(bytes.fromhex(r['hex']))[2]) for r in frames if r['kind']==0x62]
        report['wire_audit']=dict(tx_frames=len(frames),legacy_CMD_VEL=sum(r['kind']==1 for r in frames),water=sum(r['kind']==0x15 for r in frames),track=sum(m[7]==1 for m in motions),max_rate=max((m[6] for m in motions),default=0))
        assert report['wire_audit']['legacy_CMD_VEL']==report['wire_audit']['water']==0
        assert report['wire_audit']['max_rate']<=200
        if args.scenario=='p5':assert report['wire_audit']['track']==0
        (out/'report.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
