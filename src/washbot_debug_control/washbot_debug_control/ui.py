"""Plain terminal UI. Rendering never touches ROS or performs diagnostics."""
from .workflows import execute

MENU='''=========================================
            WASHBOT V2
=========================================

1. 自动绕车
2. 手动控制
3. 相机标定
4. RTAB 手动建图
5. 查看日志
6. 双工位自主作业

0. 退出

========================================='''
CHOICES={'1':'auto','2':'manual','3':'camera','4':'rtab','5':'logs','6':'dual_bay'}
ITEMS={
 'auto': [('启动','start'),('停止','stop'),('保存结果','save')],
 'camera':[('采集照片','capture'),('测量安装姿态（生成候选）','measure'),('确认标定候选','confirm')],
 'rtab':[('开始建图','start'),('手动驾驶','drive'),('保存地图','save'),('停止建图','stop')],
 'logs':[('查看最近日志','recent'),('选择组件','component'),('查看错误','errors'),('查看当前任务日志','task')]}


def show_result(result,write=print):
    if hasattr(result,'to_dict'):result=result.to_dict()
    if isinstance(result,list):
        if not result:write('没有可显示的日志')
        for row in result:
            write(row['path']);write('\n'.join(row['lines']))
        return
    if isinstance(result,dict):
        session=result.get('session',result)
        if isinstance(session,dict) and session.get('failure_reason'):
            write('[失败] '+str(session['failure_reason'].get('reason')))
        elif result.get('user_confirmation'):
            write('[完成] 已确认测量候选；完整外参尚未确定，未应用标定')
        elif result.get('status','').startswith('CANCEL_REQUESTED'):
            write('[失败] 已请求停止，但尚未确认清理完成')
        elif result.get('status')=='CLEANUP_FAILED':
            write('[失败] 任务清理未完成，请查看错误日志')
        else:write('[完成] 操作完成，结果已保存到任务记录')
        return
    write(str(result))


def recent_session(store,feature,action):
    # Resolve a task from existing artifacts; operators never type internal IDs.
    candidates=[]
    for row in store.listing():
        folder=store.directory/row['session_id']
        if action=='confirm':
            match=(folder/'calibration-candidate.json').is_file()
        else:
            match=row.get('requested_mode')==feature
            if feature=='rtab' and action=='save':
                match=match and (folder/'rtab_test.db').is_file()
        if match:candidates.append(row)
    if not candidates:raise ValueError('没有可用的任务记录，请先启动此功能')
    return max(candidates,key=lambda row:row['start_time'])['session_id']


def menu(registry,store,*,read=input,write=print,interactive=True):
    from .model import ControlError
    while True:
        write(MENU)
        if not interactive:return 0
        try:choice=read('请选择 > ').strip()
        except (EOFError,KeyboardInterrupt):return 0
        if choice=='0':return 0
        feature=CHOICES.get(choice)
        if not feature:write('[失败] 请输入 0 至 6');continue
        if feature in ('manual','dual_bay'):
            try:show_result(execute(store,registry,feature),write)
            except (ControlError,OSError,ValueError,KeyboardInterrupt) as error:write('[失败] '+str(error))
            continue
        while True:
            write(registry.modes[feature]['label'])
            for index,(label,_) in enumerate(ITEMS[feature],1):write(str(index)+'. '+label)
            write('0. 返回')
            try:
                selection=read('> ').strip()
                if selection=='0':break
                if not selection.isdigit() or not 1<=int(selection)<=len(ITEMS[feature]):raise ValueError('无效选项')
                action=ITEMS[feature][int(selection)-1][1];inputs={'action':action}
                if action=='component':
                    write('组件: base / mapping / camera / ros / task')
                    inputs={'action':'recent','component':read('组件 > ').strip()}
                if action in ('stop','save','confirm') and not (feature=='auto' and action=='save'):
                    inputs['session']=recent_session(store,feature,action)
                if feature=='camera' and action=='capture':inputs['start_camera']=True
                if action=='confirm':inputs['confirmation']=read('确认测量候选请输入 CONFIRM（不应用标定） > ').strip()
                show_result(execute(store,registry,feature,inputs,choose=read),write)
            except (ControlError,OSError,ValueError,KeyboardInterrupt,EOFError) as error:write('[失败] '+str(error))
