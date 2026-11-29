"""Native Humble isolated integration; never usable on the production ROS domain."""
import json
import os
from pathlib import Path
import signal
import resource
import subprocess
import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger
from rcl_interfaces.srv import GetParameters
from action_msgs.msg import GoalStatusArray
from nav2_msgs.action import Spin, DriveOnHeading
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from mode48_nav2_simulator import isolated
from washbot_decision.vehicle_side_config import CONFIG as SIDE_POLICY


class Test(Node):
    def __init__(self, output_topic='/mode48/test/cmd'):
        super().__init__('mode48_integration_test')
        self.heading_stats={"samples":0,"invalid":0,"bridged_gaps":0};self.adjust_iterations=set();self.max_settle=0.;self.max_crossings=0
        self.create_subscription(String,"/workbay_mapping/heading_diagnostics",self.heading_diagnostic,10)
        self.status={}; self.commands=[]; self.owners={}; self.max_owners=0; self.overlap=[]
        self.action_events=[]; self.goal_statuses={}
        self.behavior_commands=[]; self.command_peak_v=0.; self.command_peak_w=0.; self.command_limit_violations=0
        self.envelope=None; self.last_pose=None; self.evaluations=[]
        if '--dwb-diagnostics' in sys.argv:
            from dwb_msgs.msg import LocalPlanEvaluation
            self.create_subscription(LocalPlanEvaluation,'/evaluation',self.on_evaluation,1)
        self.create_subscription(String,'/washbot/map/vehicle_envelope',self.on_envelope,
            rclpy.qos.QoSProfile(depth=1,durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL))
        self.samples={'odom':[], 'scan':[]};self.bt_samples=[];self.action_latency=[]
        self.create_subscription(String,'/workbay_mapping/geometry_status',self.on_status,10)
        self.create_subscription(Twist,output_topic,self.on_cmd,10)
        self.create_subscription(Twist,'/mode48/nav2/cmd_vel',self.on_behavior_cmd,10)
        self.create_subscription(Odometry,'/odom',lambda m:self.sensor('odom',m),10)
        self.create_subscription(LaserScan,'/scan',lambda m:self.sensor('scan',m),rclpy.qos.qos_profile_sensor_data)
        self.fault=self.create_publisher(String,'/mode48/test/fault',10)
        self.seen=[]
        self.subs=[]
        for name in ('spin','drive_on_heading','follow_path','follow_vehicle_side'):
            self.subs.append(self.create_subscription(GoalStatusArray,'/'+name+'/_action/status',
                lambda msg,name=name:self.on_action(name,msg),rclpy.qos.QoSProfile(depth=1,durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL)))

    def heading_diagnostic(self,msg):
        d=json.loads(msg.data);self.heading_stats["samples"]+=1
        self.heading_stats["invalid"]+=not d.get("heading_valid",False)
        self.heading_stats["bridged_gaps"]+=d.get("bridged_gap_count",0)

    def on_status(self,msg):
        self.status=json.loads(msg.data)
        if self.status.get("adjust_iteration",0):self.adjust_iterations.add((self.status.get("generation"),self.status["adjust_iteration"]))
        self.max_settle=max(self.max_settle,self.status.get("max_settle_time",0))
        self.max_crossings=max(self.max_crossings,self.status.get("overshoot_count",0))
        if self.status.get('bt_tick_count',0)>0:
            self.bt_samples.append((time.monotonic(),self.status['bt_tick_count']))
        key=(self.status.get('state'),self.status.get('action'),self.status.get('corner_count'))
        if not self.seen or self.seen[-1]['key']!=key:
            self.seen.append({'time':time.monotonic(),'key':key,'status':self.status})
            print(json.dumps(self.status),flush=True)

    def on_cmd(self,msg):
        self.command_peak_v=max(self.command_peak_v,abs(msg.linear.x))
        self.command_peak_w=max(self.command_peak_w,abs(msg.angular.z))
        if abs(msg.linear.x)>.0251 or abs(msg.angular.z)>.1501:self.command_limit_violations+=1
        self.commands.append((time.monotonic(),msg.linear.x,msg.angular.z))
        self.commands=self.commands[-1000:]

    def on_envelope(self,msg):
        self.envelope=json.loads(msg.data)

    def on_behavior_cmd(self,msg):
        self.behavior_commands.append((time.monotonic(),msg.linear.x,msg.angular.z))
        self.behavior_commands=self.behavior_commands[-1000:]

    def on_evaluation(self,msg):
        if not msg.twists:return
        best=msg.twists[msg.best_index]
        item={'time':time.monotonic(),'pose':self.last_pose,'feedback':self.status.get('feedback'),
              'best':{'v':best.traj.velocity.x,'w':best.traj.velocity.theta,'total':best.total,
                      'scores':{s.name:[s.raw_score,s.scale] for s in best.scores}},
              'rotation_candidates':[{'w':t.traj.velocity.theta,'total':t.total,
                      'scores':{s.name:[s.raw_score,s.scale] for s in t.scores}}
                      for t in msg.twists if t.traj.velocity.x==0]}
        self.evaluations.append(item); self.evaluations=self.evaluations[-100:]

    def sensor(self,name,msg):
        if name=='odom':
            p=msg.pose.pose.position;q=msg.pose.pose.orientation
            self.last_pose={'x':p.x,'y':p.y,'qz':q.z,'qw':q.w,'v':msg.twist.twist.linear.x,'w':msg.twist.twist.angular.z}
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        self.samples[name].append((time.monotonic(),self.get_clock().now().nanoseconds*1e-9-stamp))

    def performance(self):
        result={}
        for name,values in self.samples.items():
            if len(values)>1:
                result[name+'_hz']=(len(values)-1)/(values[-1][0]-values[0][0])
                result[name+'_mean_callback_latency_ms']=1000*sum(v[1] for v in values)/len(values)
        if len(self.bt_samples)>1:
            first,last=self.bt_samples[0],self.bt_samples[-1]
            result['bt_tick_hz']=(last[1]-first[1])/(last[0]-first[0])
        result['action_goal_acceptance_ms']=self.action_latency
        return result

    def on_action(self,name,msg):
        for item in msg.status_list:
            key=(name,bytes(item.goal_info.goal_id.uuid).hex())
            if self.goal_statuses.get(key)!=item.status:
                self.goal_statuses[key]=item.status
                self.action_events.append({'time':time.monotonic(),'action':name,'id':key[1],'status':item.status})
        self.owners[name]=sum(1 for s in msg.status_list if s.status in (1,2,3))
        count=sum(self.owners.values()); self.max_owners=max(self.max_owners,count)
        if count>1:self.overlap.append({'time':time.monotonic(),'owners':dict(self.owners)})

    def wait(self,predicate,timeout,label):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            rclpy.spin_once(self,timeout_sec=.05)
            if predicate():return
        raise AssertionError('Timeout '+label+': '+json.dumps(self.status))

    def service(self,name):
        client=self.create_client(Trigger,'/workbay_mapping/'+name)
        self.wait(client.service_is_ready,15,name+' ready')
        future=client.call_async(Trigger.Request()); self.wait(future.done,10,name+' response')
        result=future.result(); assert result.success,result.message
        return result

    def action(self,typ,name,goal,cancel=False):
        client=ActionClient(self,typ,name); self.wait(client.server_is_ready,45,name+' ready')
        sent_at=time.monotonic()
        sent=client.send_goal_async(goal);self.wait(sent.done,5,'goal response')
        self.action_latency.append({'action':name,'latency_ms':1000*(time.monotonic()-sent_at)})
        handle=sent.result();assert handle.accepted
        if cancel:
            until=time.monotonic()+.5;self.wait(lambda:time.monotonic()>until,1,'pre-cancel')
            response=handle.cancel_goal_async();self.wait(response.done,5,'cancel response')
            assert response.result().goals_canceling
        result=handle.get_result_async();self.wait(result.done,30,'action terminal')
        return result.result().status

    def parameters(self,node_name,names):
        client=self.create_client(GetParameters,node_name+'/get_parameters')
        self.wait(client.service_is_ready,10,'parameter service')
        future=client.call_async(GetParameters.Request(names=names))
        self.wait(future.done,5,'parameter values')
        fields={1:'bool_value',2:'integer_value',3:'double_value',4:'string_value',9:'string_array_value'}
        return {name:getattr(value,fields[value.type]) if value.type in fields else None
                for name,value in zip(names,future.result().values)}


def main():
    isolated()
    readiness_only='--production-readiness' in sys.argv
    output_topic='/cmd_vel_real_test' if readiness_only else '/mode48/test/cmd'
    path_stall='--path-stall' in sys.argv
    stall_bt='--stall-bt' in sys.argv
    third_corner='--corner-third' in sys.argv
    corner_test='--corner' in sys.argv or third_corner or path_stall
    full='--full' in sys.argv or stall_bt or corner_test
    report_name='production-readiness' if readiness_only else 'path-stall' if path_stall else 'corner-third' if third_corner else 'corner' if corner_test else 'stall-bt' if stall_bt else 'full' if full else 'primitives'
    directory=Path('/tmp/washbot_mode48_nav2_stage/test-results');directory.mkdir(parents=True,exist_ok=True)
    handles=[];processes=[];node=None
    report={'mode':report_name,'checks':{},'complete':False}
    wall_started=time.monotonic();cpu_started=resource.getrusage(resource.RUSAGE_CHILDREN)
    def spawn(argv,name):
        log=open(directory/(name+'.log'),'w');handles.append(log)
        process=subprocess.Popen(argv,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        processes.append(process)
    try:
        simulator=Path(__file__).with_name('mode48_nav2_simulator.py')
        simulation_args=[sys.executable,str(simulator),'--cmd-topic',output_topic if full else '/mode48/nav2/cmd_vel']
        if third_corner:simulation_args+=['--lateral','.172','--start-x','.9','--start-y','2.3235','--start-yaw','3.142588']
        elif corner_test:simulation_args+=['--lateral','.157','--start-x','3.05','--start-yaw','.0261799388']
        spawn(simulation_args,'simulator')
        spawn(['ros2','launch','washbot_bringup','washbot_navigation.launch.py',
               'protocol_profile:=5.0','start_protocol5_task_coordinator:=false','start_nav2:=true','autostart:=true',
               'mode48_1_nav2:=true','mode48_output_topic:='+output_topic,'max_nav_linear_speed:=0.025',
               'max_nav_angular_speed:=0.12','start_robot_state_publisher:=false','start_ekf:=false','rviz:=false'],'navigation')
        rclpy.init();node=Test(output_topic)
        node.wait(lambda:node.status.get('ready'),75,'lifecycle ACTIVE and action ready')
        report['checks']['lifecycle_and_action_readiness']=True
        # Exercise the production admission script, not only the runner's ready bit.
        admission_args=[sys.executable,'-m','washbot_decision.mode48_1_readiness']
        if not readiness_only:admission_args+=['--ros-args','-p','output_topic:='+output_topic]
        admission=subprocess.run(admission_args,
                                 capture_output=True,text=True,timeout=60)
        report['production_readiness']={'returncode':admission.returncode,
                                       'stdout':admission.stdout,'stderr':admission.stderr}
        print(admission.stdout,flush=True)
        expected=('mode48_1_bt_runner','mode48_native_actions','mode48_safety_gate',
                  'mode48_1_perception','controller_server','behavior_server','bt_navigator',
                  'planner_server','waypoint_follower','lifecycle_manager_navigation')
        graph=node.get_node_names()
        report['node_counts']={name:graph.count(name) for name in expected}
        report['duplicate_nodes']={name:graph.count(name) for name in set(graph) if graph.count(name)>1}
        report['observed_writers']=[x.node_name for x in node.get_publishers_info_by_topic(output_topic)]
        report['processes']=subprocess.check_output(['ps','-eo','pid,ppid,args'],text=True)
        assert admission.returncode==0,report
        assert all(count==1 for count in report['node_counts'].values()),report['node_counts']
        report['checks']['actual_production_readiness_and_unique_nodes']=True
        writers=node.get_publishers_info_by_topic(output_topic)
        assert len(writers)==1 and writers[0].node_name=='mode48_safety_gate'
        internal=node.get_publishers_info_by_topic('/mode48/nav2/cmd_vel')
        readers=node.get_subscriptions_info_by_topic('/mode48/nav2/cmd_vel')
        assert {'controller_server','behavior_server'} <= {x.node_name for x in internal}
        assert 'mode48_safety_gate' in {x.node_name for x in readers}
        report['cmd_graph']={'output_publishers':[x.node_name for x in writers],
                             'internal_publishers':[x.node_name for x in internal],
                             'internal_subscribers':[x.node_name for x in readers]}

        report['duplicate_conditions']={
            'node_count_gt_1':any(count>1 for count in report['node_counts'].values()),
            'writer_count_gt_1':len(writers)>1,
            'writer_owner_mismatch':any(x.node_name!='mode48_safety_gate' for x in writers)}
        assert not any(report['duplicate_conditions'].values())
        if readiness_only:
            # No START service or Action goal is sent in this regression mode.
            report['checks']['no_start_or_action_goal']=True
            for label,args in [('nodes',['node','list']),
                               ('final-topic',['topic','info','/cmd_vel_real_test','-v']),
                               ('internal-topic',['topic','info','/mode48/nav2/cmd_vel','-v'])]:
                result=subprocess.run(['ros2']+args+['--no-daemon','--spin-time','3'],
                                      capture_output=True,text=True,timeout=30)
                (directory/(report_name+'-'+label+'.log')).write_text(result.stdout+result.stderr)
                assert result.returncode==0,result.stderr
        elif path_stall:
            node.service('start')
            node.wait(lambda:node.status.get('action')=='follow_path' and node.status.get('action_status')=='RUNNING',30,'path running')
            generation=node.status['generation'];node.fault.publish(String(data='stall'))
            node.wait(lambda:any(e['action']=='follow_path' and e['status']==6 for e in node.action_events),35,'progress checker ABORTED')
            node.wait(lambda:node.status.get('phase')=='RECOVERY',5,'path failure recovery')
            node.wait(lambda:len(node.commands)>=3 and all(v==0 and w==0 for _,v,w in node.commands[-3:]),3,'path stall zero')
            node.fault.publish(String(data='clear'))
            node.wait(lambda:node.status.get('generation',0)>generation and node.status.get('action')=='follow_path',30,'new EDGE transaction')
            node.service('abort');node.wait(lambda:node.status.get('phase')=='ABORTED',10,'stop')
            report['checks']['native_progress_checker_recovery_new_path']=True
        elif corner_test:
            node.service('start')
            node.wait(lambda:node.status.get('action')=='follow_path' and node.status.get('action_status')=='RUNNING',30,'corner path')
            if not third_corner:
                generation=node.status['generation']
                until=time.monotonic()+2
                node.wait(lambda:time.monotonic()>until,3,'corner approach')
                node.fault.publish(String(data='deny'))
                node.wait(lambda:node.status.get('execution_state')=='PAUSED_SAFETY',10,'corner safety pause')
                node.wait(lambda:any(e['action']=='follow_path' and e['status']==5 for e in node.action_events),3,'FollowPath CANCELED')
                node.wait(lambda:len(node.commands)>=3 and all(v==0 and w==0 for _,v,w in node.commands[-3:]),3,'corner cancel zero')
                node.fault.publish(String(data='clear'))
                until=time.monotonic()+.8
                node.wait(lambda:time.monotonic()>until,2,'safety clear still latched')
                assert node.status.get('execution_state')=='PAUSED_SAFETY'
                node.service('resume')
                node.wait(lambda:node.status.get('execution_state')=='RUNNING' and node.status.get('action')=='follow_path',30,'fresh corner plan')
            node.wait(lambda:node.status.get('corner_count')==1,160,'corner commit')
            accepted={e['id'] for e in node.action_events if e['action']=='follow_path' and e['status']==2}
            assert len(accepted)==(1 if third_corner else 2),accepted
            assert not node.overlap,node.overlap
            node.service('abort')
            node.wait(lambda:node.status.get('state')=='ABORTED',10,'corner test stop')
            if not third_corner:report['checks']['corner_cancel_zero_new_goal']=True
            report['checks']['tilted_near_car_corner_commit_once']=True
            report['checks']['one_active_action']=True
        elif stall_bt:
            node.service('start')
            node.wait(lambda:node.status.get('action')=='spin' and node.status.get('action_status')=='RUNNING',30,'BT spin')
            generation=node.status['generation']
            node.fault.publish(String(data='stall'))
            node.wait(lambda:node.status.get('state')=='RECOVERY',55,'native timeout reaches BT recovery')
            node.wait(lambda:any(e['action']=='spin' and e['status']==6 for e in node.action_events),2,'Spin ABORTED status')
            node.wait(lambda:len(node.commands)>=3 and all(v==0 and w==0 for _,v,w in node.commands[-3:]),3,'timeout zero')
            node.fault.publish(String(data='clear'))
            node.wait(lambda:node.status.get('generation',0)>generation and node.status.get('action')=='spin',20,'timeout recompute')
            node.service('abort')
            node.wait(lambda:node.status.get('state')=='ABORTED',10,'operator abort terminal')
            node.wait(lambda:len(node.commands)>=3 and all(v==0 and w==0 for _,v,w in node.commands[-3:]),3,'operator abort zero')
            report['checks']['native_spin_timeout_BT_recovery_recompute']=True
            report['checks']['abort_terminal_zero']=True
        elif not full:
            spin=Spin.Goal();spin.target_yaw=.10;spin.time_allowance.sec=10
            assert node.action(Spin,'/spin',spin)==4
            report['checks']['spin_success']=True
            drive=DriveOnHeading.Goal();drive.target.x=.03;drive.speed=.02;drive.time_allowance.sec=8
            assert node.action(DriveOnHeading,'/drive_on_heading',drive)==4
            report['checks']['drive_success']=True
            spin.target_yaw=1.;spin.time_allowance.sec=20
            canceled_at=time.monotonic()
            assert node.action(Spin,'/spin',spin,cancel=True)==5
            node.wait(lambda:any(t>canceled_at and v==0 and w==0 for t,v,w in node.behavior_commands),2,'behavior cancel zero')
            report['checks']['spin_cancel']=True
            node.fault.publish(String(data='stall'))
            drive.target.x=.2;drive.time_allowance.sec=1
            assert node.action(DriveOnHeading,'/drive_on_heading',drive)==6
            report['checks']['drive_stall_timeout']=True
            spin.target_yaw=.3;spin.time_allowance.sec=1
            assert node.action(Spin,'/spin',spin)==6
            report['checks']['spin_stall_timeout']=True
            node.fault.publish(String(data='clear'))
            drive.target.x=.3;drive.time_allowance.sec=20
            assert node.action(DriveOnHeading,'/drive_on_heading',drive,cancel=True)==5
            report['checks']['drive_cancel']=True
            nonzero_w=[abs(w) for _,_,w in node.behavior_commands if abs(w)>1e-6]
            report['spin_command_min_rad_s']=min(nonzero_w) if nonzero_w else None
            assert all(abs(v)<=.0251 and abs(w)<=.1501 for _,v,w in node.behavior_commands)
            report['checks']['primitive_speed_bounds']=True
        else:
            node.service('start')
            node.wait(lambda:node.status.get('state')=='ADJUST' and node.status.get('action')=='spin',30,'first adjust spin')
            generation=node.status['generation']
            node.fault.publish(String(data='deny'))
            node.wait(lambda:node.status.get('execution_state')=='PAUSED_SAFETY',10,'authorization safety pause')
            node.wait(lambda:len(node.commands)>=3 and all(v==0 and w==0 for _,v,w in node.commands[-3:]),3,'zero after cancellation')
            node.fault.publish(String(data='clear'))
            until=time.monotonic()+.8
            node.wait(lambda:time.monotonic()>until,2,'authorization clear')
            node.service('resume')
            node.wait(lambda:node.status.get('generation',0)>generation and node.status.get('action')=='spin',20,'recompute full adjust')
            report['checks']['cancel_zero_recompute']=True
            node.wait(lambda:node.status.get('action')=='drive_on_heading',30,'adjust drive')
            node.fault.publish(String(data='emergency'))
            node.wait(lambda:node.status.get('execution_state')=='PAUSED_SAFETY',10,'emergency safety pause')
            node.fault.publish(String(data='clear'))
            end=time.monotonic()+2
            node.wait(lambda:time.monotonic()>end,3,'manual hold')
            assert node.status['execution_state']=='PAUSED_SAFETY'
            assert all(v==0 and w==0 for _,v,w in node.commands[-20:])
            node.service('resume')
            report['checks']['emergency_manual_resume']=True
            def stable_follow():
                return (node.status.get('action')=='follow_vehicle_side' and
                        node.status.get('action_status')=='RUNNING' and
                        SIDE_POLICY['allowed_min']<=node.status.get('lateral_m',0)<=SIDE_POLICY['allowed_max'] and
                        abs(node.status.get('heading_error_deg',999))<5)
            node.wait(stable_follow,90,'follow after verified adjust')
            report['checks']['adjust_spin_drive_spin_verified']=True
            for fault in ('collision','odom_delayed'):
                node.fault.publish(String(data=fault))
                node.wait(lambda:node.status.get('execution_state')==('PAUSED_SAFETY' if fault=='collision' else 'PAUSED_DATA'),10,fault+' pause')
                node.wait(lambda:len(node.commands)>=3 and all(v==0 and w==0 for _,v,w in node.commands[-3:]),3,fault+' zero')
                node.fault.publish(String(data='clear'))
                if fault=='collision':
                    until=time.monotonic()+.8
                    node.wait(lambda:time.monotonic()>until,2,'collision clear still latched')
                    assert node.status.get('execution_state')=='PAUSED_SAFETY'
                    node.service('resume')
                node.wait(stable_follow,30,fault+' restart')
                report['checks'][fault+'_cancel_zero_restart']=True
            node.wait(lambda:node.status.get('state') in ('COMPLETED','ABORTED') or any(e['action']=='follow_path' and e['status']==6 for e in node.action_events),1100,'four-corner completion or native FollowPath failure')
            assert node.status['state']=='COMPLETED',node.status
            assert node.status['corner_count']==4
            node.wait(lambda:node.envelope is not None,5,'vehicle envelope')
            report['vehicle_envelope']=node.envelope
            assert not node.overlap,node.overlap
            report['checks']['four_corners_completion']=True
            report['checks']['one_active_action']=True
            assert node.command_limit_violations==0
            report['checks']['final_command_speed_bounds']=True
        report['complete']=True
        report['max_active_actions']=node.max_owners
        report['transitions']=node.seen
        report['action_events']=node.action_events
        report['performance']=node.performance()
        report['robust_adjust']={'iteration_generation_pairs':sorted(node.adjust_iterations),'max_settle_time_s':node.max_settle,'heading':node.heading_stats,'max_overshoot_count_per_transaction':node.max_crossings}
        node.destroy_node();rclpy.shutdown()
    except Exception as error:
        report['error']=repr(error)
        raise
    finally:
        if node is not None:
            report['last_pose']=node.last_pose
            report['command_bounds']={'peak_v':node.command_peak_v,'peak_w':node.command_peak_w,'violations':node.command_limit_violations}
            if node.evaluations:report['dwb_evaluations']=node.evaluations
            report['transitions']=node.seen
            report['action_events']=node.action_events
            report['performance']=node.performance()
            report['robust_adjust']={'iteration_generation_pairs':sorted(node.adjust_iterations),'max_settle_time_s':node.max_settle,'heading':node.heading_stats,'max_overshoot_count_per_transaction':node.max_crossings}
        for process in reversed(processes):
            if process.poll() is None:os.killpg(process.pid,signal.SIGINT)
        for process in reversed(processes):
            try:process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=5)
        for log in handles:log.close()
        cpu_finished=resource.getrusage(resource.RUSAGE_CHILDREN)
        cpu_seconds=cpu_finished.ru_utime+cpu_finished.ru_stime-cpu_started.ru_utime-cpu_started.ru_stime
        report['average_child_cpu_percent_one_core_100']=100*cpu_seconds/(time.monotonic()-wall_started)
        (directory/(report_name+'.json')).write_text(json.dumps(report,indent=2))


if __name__=='__main__':main()
