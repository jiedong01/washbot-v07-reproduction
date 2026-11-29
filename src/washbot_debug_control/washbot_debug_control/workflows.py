"""Product dispatch to the existing finite runners. No legacy mode dispatcher."""
import os
import sys
from .model import CommandPlan,PlanStep,ControlError,FailureCode
from .session.runner import SessionRunner

ACTIONS={'auto':('start','stop','save'),'manual':('start',),'dual_bay':('start','simulate'),
         'camera':('capture','measure','confirm','apply'),
         'rtab':('start','drive','save','stop'),'logs':('recent','errors','task')}


def plan_workflow(registry,feature,inputs):
    if feature not in registry.modes:raise ValueError('Unknown workflow')
    action=inputs.get('action',ACTIONS[feature][0])
    allowed={'action','session','start_camera','capture_keys','arguments','confirmation','component'}
    if set(inputs)-allowed:raise ValueError('Unrecognized workflow inputs: '+str(set(inputs)-allowed))
    if action not in ACTIONS[feature]:raise ValueError('Unsupported workflow action')
    blocked=((feature=='camera' and action=='apply') or
             (feature=='dual_bay' and action=='start') or
             (feature=='auto' and action=='start'))
    relation={'feature':feature,'action':action,'inputs':inputs,'legacy_shell_required':False,
        'implementation':'NOT_IMPLEMENTED' if blocked else 'IMPLEMENTED_REQUIRES_RUNTIME_VALIDATION',
        'automatic_diagnostics':False,'motion_authorization':'NEVER_AUTOMATIC',
        'ownership':'session resources only; external processes never terminated'}
    if feature=='dual_bay':
        relation.update(protocol='P6 absolute heading only; P5 rejected',water_allowed=False,
            prerequisites=['fresh P6 identity/epoch','LEVEL+DOWN measured full extrinsics','common-plane validation','operator START and existing safety rearm'],
            phases=['HOME measured 2pi turn','online conservative coverage + LEVEL/DOWN','two bays + estimated templates','HOME +/-15deg watch','fresh >=.90 stationary same-car 30s','six unique exterior docks, continuous stopped 10s each','HOME watch; unlock only confirmed departure'],
            simulation='same workflow; isolated loopback MCU, real RTAB/Nav2, labelled synthetic observations')
    return CommandPlan(feature,feature,registry.resolve(feature)['runner'],'native_v2',
        feature in ('auto','manual','rtab','dual_bay'),(PlanStep(action,details=relation),),
        runtime_supported=not blocked,static_contract=relation)


def manual_drive(store,registry,*,mapping_health=None,mapping_prepare=None,mapping_open_ready=None,mapping_spin=None):
    from .manual import control_lock
    from .manual_p6_diagnostics import P6Log, P6ReadinessError
    from .manual_p6_driver import ensure_p6_driver
    from .manual_p6_web_entry import open_p6_manual_config,open_p6_web_control,close_web_control
    from .manual_web_workflow import ManualWebSessionFailure,terminal_input
    from .model import CheckResult,CheckStatus
    from .safety.client import SafetyClient
    if not sys.stdin.isatty():raise ValueError('手动控制需要交互终端')
    plan=CommandPlan('manual','manual','manual_control','native_v2',True,(),runtime_supported=True)
    owned={}
    with control_lock('manual'), terminal_input() as terminal:
        config=open_p6_manual_config(registry.root)
        print('手控配置：'+str(config.path)+'（修改后下次启动生效）')
        def startup(supervisor):
            try:
                evidence=ensure_p6_driver(supervisor,registry.root,config)
            except Exception as error:
                log.failure('base_driver', 'startup', error)
                raise
            try:
                control,resources=open_p6_web_control(registry.root,config,terminal,supervisor)
            except Exception as error:
                log.failure('p6_ros_bridge', 'startup', error)
                raise
            owned.update(control=control,evidence=evidence,resources=resources)
            if mapping_health is not None:
                if mapping_prepare is not None:
                    mapping_prepare()
                else:
                    mapping_health()
                control.mapping_health=mapping_health
                control.mapping_open_ready=mapping_open_ready
                control.mapping_spin=mapping_spin
            try:
                control.initialize()
            except Exception as error:
                if isinstance(error, P6ReadinessError) and error.reason != 'terminal_closed':
                    owned['unavailable_reason'] = str(error)
                log.observe_owner(supervisor, 'waiting_for_readiness')
                control.bridge.view()
                feedback=control.bridge.feedback_evidence(control.machine.diagnosis()['expected_identity'],
                                                          initial=not control.bridge.handle)
                log.failure('p6_web_control', 'waiting_for_readiness', error, detail={'feedback': feedback})
                raise
        def safety(operation,args):
            control=owned.get('control')
            if control is None:
                return CheckResult('manual_'+operation,CheckStatus.WARN,'网页控制尚未创建')
            if operation=='stop':
                try:
                    stopped=control.stop(config.applied.stop_timeout_s)
                except Exception as error:
                    log.failure('p6_web_control', 'stopping', error)
                    raise
                if control.last_result is None and not stopped:
                    control.record_cleanup_stop(log)
                return CheckResult('manual_stop',CheckStatus.PASS if stopped else CheckStatus.WARN,
                    'MCU_REPORTED_STOP' if stopped else 'STOP 已尝试，停稳未确认')
            ready=control.ready()
            return CheckResult('manual_handshake',CheckStatus.PASS if ready else CheckStatus.FAIL,
                'P6 当前会话与健康、运动状态可用' if ready else 'P6 当前会话安全状态不可用',
                owned['evidence'])
        def workload(supervisor):
            try:
                result=owned['control'].run(
                    event_sink=log, diagnostics=log,
                    observe_owner=lambda stage: log.observe_owner(supervisor, stage))
            except P6ReadinessError as error:
                log.observe_owner(supervisor, 'waiting_for_readiness')
                log.failure('p6_web_control', 'waiting_for_readiness', error)
                raise
            except ManualWebSessionFailure as error:
                result=error.result
                stopped=result['outcome']=='stopped'
                session.readiness_results.append(CheckResult('manual_stop',
                    CheckStatus.PASS if stopped else CheckStatus.FAIL,
                    'MCU_REPORTED_STOP' if stopped else 'MCU stop unconfirmed',result).to_dict())
                reason = str(result.get('mapping_failure') or result['reason'])
                component = result.get('failure_component')
                if component:
                    reason += '（' + component + ' / ' + result['failure_stage'] + ' / ' + result['error_type'] + '）'
                raise ControlError(FailureCode.SAFETY_NOT_READY,
                    '网页手控异常结束：'+reason) from error
            stopped=result['outcome']=='stopped'
            normal=result['reason'] in ('operator_requested_exit','terminal_requested_exit')
            exit_reason = {'operator_requested_exit': '网页停止按钮',
                           'terminal_requested_exit': '终端 Q'}.get(result['reason'], result['reason'])
            print('网页手控退出原因：' + str(exit_reason) +
                  ('；停车及 P6 释放已确认' if stopped else '；停车或 P6 释放未确认'))
            session.readiness_results.append(CheckResult('manual_stop',
                CheckStatus.PASS if stopped else CheckStatus.FAIL,
                'MCU_REPORTED_STOP' if stopped else 'MCU stop unconfirmed',result).to_dict())
            if not stopped or not normal:
                raise ControlError(FailureCode.SAFETY_NOT_READY,
                    '网页手控异常结束：'+str(result['reason'] or result['outcome']))
        settings=('input_timeout_ms','feedback_timeout_s','renewal_interval_ms','disconnect_timeout_ms','stop_timeout_s','web_port',
                  'owner_state_dir')
        effective={'motion_capable_worker':True,
                   'input_timeout_ms':config.applied.input_timeout_ms,
                   'authorization':'P6 session, ordered intent and correlated STOPPED',
                   'manual_config_path':str(config.path),
                   'manual_settings':{key:getattr(config.applied,key) for key in settings}}
        session=store.create(plan,registry.resolve('manual'),registry.root,effective)
        log=P6Log(store.directory/session.session_id/'logs/manual-p6.log',session.session_id)
        try:
            outcome = SessionRunner(store,SafetyClient(safety)).execute(
                plan,registry.resolve('manual'),registry.root,effective,[],[],
                start_dependencies=startup,workload=workload,confirm=lambda:'START',session=session)
            if mapping_health is None and owned.get('unavailable_reason'):
                from .manual_web_workflow import run_unavailable_web_session
                resources = owned.pop('resources', None)
                if resources is not None:
                    close_web_control(resources)
                print('[失败] ' + owned['unavailable_reason'])
                run_unavailable_web_session(config, terminal, owned['unavailable_reason'])
            return outcome
        finally:
            try:
                if 'resources' in owned:
                    close_web_control(owned['resources'])
            except Exception as error:
                log.failure('ros_executor', 'stopping', error)
                raise
            finally:
                log.close()


def execute(store,registry,feature,inputs=None,*,choose=input):
    inputs=inputs or {};plan=plan_workflow(registry,feature,inputs);action=plan.static_contract['action']
    if not plan.runtime_supported and feature in ('auto','rtab'):
        raise ControlError(FailureCode.SAFETY_NOT_READY,
                           '该功能尚未适配 P6 RC1，不能启动')
    if feature=='dual_bay':
        if action != 'simulate':
            raise ControlError(FailureCode.SAFETY_NOT_READY,
                               '功能 6 尚未适配 P6 RC1，实体运动入口已禁用')
        from .dual_bay import run_dual_bay
        return run_dual_bay(store,registry,simulation=True,choose=choose)
    if feature=='logs':
        from .logs import read_recent
        return read_recent(registry.root,store,'task' if action=='task' else inputs.get('component','all'),action=='errors')
    if action=='stop':
        from .session.control import request_stop
        if not inputs.get('session'):raise ValueError('当前没有选中的 V2 任务')
        return request_stop(store,inputs['session'])
    if feature=='manual':return manual_drive(store,registry)
    if feature=='rtab' and action=='drive':
        raise ValueError('请先开始建图，再在建图界面选择手动驾驶')
    if feature=='camera':
        if action=='capture':
            from .photo import plan_photo,execute_photo
            return execute_photo(store,registry,plan_photo(registry,
                {'start_camera':inputs.get('start_camera',False),'capture_keys':inputs.get('capture_keys','')}))
        from .camera import measure,confirm_candidate
        if action=='measure':return measure(store,registry,inputs.get('arguments',[]))
        if action=='confirm':return confirm_candidate(store,inputs.get('session',''),inputs.get('confirmation',''))
        raise ControlError(FailureCode.SAFETY_NOT_READY,'标定候选未确定完整安装外参；正式应用尚未实现，原标定保持不变')
    if feature=='rtab':
        from .rtab import run_mapping,export_database
        if action=='start':return run_mapping(store,registry,choose=choose)
        if action=='save':return export_database(store,registry,inputs.get('session',''))
    if feature=='auto' and action=='save':
        from .artifacts.export import ArtifactExportRunner
        from .readiness.ros import RosAdapter
        from .model import CheckStatus
        export_plan=CommandPlan('auto','auto','artifact_export','native_v2',False,(),runtime_supported=True)
        session=store.create(export_plan,registry.resolve('auto'),registry.root,{'source':'actual SLAM; acquisition UNKNOWN'})
        def workload(supervisor):
            allowed={('/slam_toolbox/serialize_map','slam_toolbox/srv/SerializePoseGraph')}
            with RosAdapter(timeout=30,service_allowlist=allowed) as ros:
                ros.spin(.5)
                result=ArtifactExportRunner(ros)({}, {'session':session,'supervisor':supervisor,
                    'directory':store.directory/session.session_id})
                session.readiness_results.append(result.to_dict())
                if result.status!=CheckStatus.PASS:raise ControlError(FailureCode.ARTIFACT_INVALID,result.reason)
        return SessionRunner(store).execute(export_plan,registry.resolve('auto'),registry.root,{},[],[],
            workload=workload,expected_exits=('map_saver',),session=session)
    if feature=='auto':
        from .auto import run_auto
        return run_auto(store,registry,choose=choose)
    raise ValueError('Unimplemented action')
