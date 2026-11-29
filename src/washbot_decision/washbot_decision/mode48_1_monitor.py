"""Mode48.1 monitor and explicit abort confirmation invoked by debug.sh."""
import math
import unicodedata


def clip_status_line(text, columns):
    """Prevent terminal wrapping, including Chinese wide characters."""
    text = text.replace('\n', ' ').replace('\r', ' ')
    def width(char):
        return 0 if unicodedata.combining(char) else 2 if unicodedata.east_asian_width(char) in ('W', 'F') else 1
    available = max(1, columns-1)
    if sum(width(char) for char in text) <= available:
        return text
    result, used = [], 0
    for char in text:
        if used+width(char) > available-1:
            break
        result.append(char)
        used += width(char)
    return ''.join(result)+'…'


def render_status(data, fresh=True):
    if not fresh:
        return '状态：--  侧距：--  朝向：--  EDGE：--  corner：--  (等待状态，q=中止)'
    state = data.get('phase', data.get('state', '--'))
    if data.get('profile') == 'mode48_1_nav2':
        d = ('%.3fm' % data['lateral_m']) if data.get('lateral_valid') else '--'
        heading = ('%+.1f°' % data['heading_error_deg']) if data.get('heading_valid') else '--'
        if data.get('detail') == 'SPIN' and data.get('action') == 'spin' and data.get('last_action') == 'Nav2DriveOnHeading':
            data = dict(data, detail='SPINBACK')
        execution = data.get('execution_state', 'RUNNING')
        if execution.startswith('PAUSED_'):
            shown_execution = 'PAUSED_DATA_LONG' if execution=='PAUSED_DATA' and data.get('pause_duration',0)>=8 else execution
            state += ' | '+shown_execution
            waiting = ','.join(data.get('blocking_reasons', [])) or 'healthy window'
            return ('%s | waiting=%s | %.1fs | odom=%s scan=%s | last=%s/%s (q=中止 r=人工恢复)' % (
                state, waiting, data.get('pause_duration', 0.), data.get('resume_odom_count', 0),
                data.get('resume_scan_count', 0), data.get('last_action', 'NONE'), data.get('last_result', 'IDLE')))
        state += ' | '+execution
        line = '%s | %s | d=%s | heading=%s | corner=%s/4 | action=%s' % (
            state, data.get('detail', ''), d, heading, data.get('corner_count', 0), data.get('action', 'NONE'))
        if data.get('phase', data.get('state')) == 'ADJUST':
            progress, target = data.get('feedback', 0.), data.get('target', 0.)
            if data.get('detail') in ('SPIN', 'SPINBACK'):
                line += ' | progress=%.1f/%.1f°' % (math.degrees(abs(progress)), math.degrees(abs(target)))
            else:
                line += ' | progress=%.3f/%.3fm' % (progress, target)
        line += ' | '+data.get('action_status', 'IDLE')
        if 'last_action' in data:
            line += ' | iter=%s last=%s/%s' % (data.get('adjust_iteration', 0), data['last_action'], data.get('last_result', 'IDLE'))
        if state == 'RECOVERY' and data.get('recovery_reason'):
            line += ' | cause='+data['recovery_reason']
        if data.get('reason'):
            line += ' | '+data['reason']
        return line+' (q=中止 r=人工恢复)'
    adjust = {'ADJUST_STOP', 'FIT_BEFORE', 'TURN', 'MOVE', 'TURN_BACK', 'ADJUST_STOP_AFTER', 'FIT_VERIFY'}
    shown = 'DISTANCE_ADJUST/'+state if state in adjust else state
    def number(key, fmt):
        value = data.get(key)
        return format(value, fmt) if isinstance(value, (int, float)) and math.isfinite(value) else '--'
    lateral = number('lateral_m', '.3f') if data.get('lateral_valid', False) else '--'
    lateral += 'm' if lateral != '--' else ''
    bearing = number('heading_error_deg', '+.1f') if data.get('heading_valid', False) else '--'
    bearing += '°' if bearing != '--' else ''
    if state in ('WAIT_NFC', 'WAIT_RECOVERY'):
        lateral, bearing = '--', '--'
    if state in adjust:
        bearing = ('ODOM FALLBACK' if data.get('adjust_heading_source') == 'ODOM FALLBACK'
                   else 'FROZEN '+number('adjust_face_heading_deg', '+.1f')+'°' if data.get('adjust_plan_valid')
                   else '等待规划')
    elif state == 'CORNER_ARC':
        bearing = '--'
    elif data.get('heading_frozen') and bearing != '--':
        bearing = '冻结('+bearing+')'
    edge = state if data.get('edge_valid', False) and state in ('EDGE_CANDIDATE', 'EDGE_CONFIRMED', 'APPROACH_EDGE', 'EDGE_STOP') else '--'
    if state == 'FOLLOW' and 'effective_edge_enabled' in data:
        edge = 'ON' if data['effective_edge_enabled'] else 'OFF'
    elif state == 'FOLLOW' and 'edge_enabled' in data:
        edge = 'ON' if data['edge_enabled'] else 'OFF'
    if state in adjust:
        edge = 'OFF ('+state+')'
        lateral += '(obs)'
    line = f"状态：{shown}  侧距：{lateral}  朝向：{bearing}  EDGE：{edge}  corner：{data.get('corner_count', 0)}/4"
    if state in ('TURN', 'MOVE', 'TURN_BACK'):
        line += ('  yaw='+number('turn_current_yaw_deg', '+.1f')+'→'+number('turn_target_yaw_deg', '+.1f')
                 +' err='+number('turn_error_deg', '+.1f')+'°  wz cmd/out/app/act='
                 +'/'.join(number(k, '+.3f') for k in ('turn_cmd_w','turn_output_w','turn_applied_w','turn_actual_w'))
                 +'  alpha='+number('adjust_alpha_deg', '+.1f')+'° move='+number('adjust_move_distance_m', '.3f')+'m'
                 +' gen='+str(data.get('adjust_plan_generation', '--'))
                 +' stall='+number('turn_stall_s', '.1f')+'s')
    if state == 'CORNER_ARC':
        line += '  yaw：'+number('arc_yaw_deg', '.1f')+'/90°'
    if data.get('reason'):
        line += ('  故障：Protocol5 rearm timeout' if data['reason'] == 'rearm_failed_timeout'
                 else '  原因：'+str(data['reason']))
    elif data.get('waiting_reason'):
        labels = {'nfc': 'NFC', 'vehicle_surface': '车辆表面(vehicle_surface)',
                  'protocol5_rearm': 'Protocol5 rearm', 'heading_pending': 'heading pending'}
        waiting = [labels.get(r, r) for r in data['waiting_reason'] if r != 'heading_pending']
        if waiting:
            line += '  等待：'+','.join(waiting)
    if data.get('development_mode'):
        line += '  DEV'
    if data.get('closing'):
        line += '  closing'
    if data.get('heading_pending_stopped'):
        line += '  等待：heading_pending（行程/时间上限，零速）'
    heading_pending = state == 'FOLLOW' and data.get('lateral_valid') and not data.get('heading_valid')
    if heading_pending:
        line += '  提示：heading pending'
    if data.get('warning') and not (heading_pending and data['warning'] == 'heading_invalid'):
        line += '  WARN: '+str(data['warning'])
    if state == 'WAIT_RECOVERY':
        if 'link' in data.get('recovery_required', {}):
            line += '  link时间戳倒退 -%sms  恢复：%s/%s link frames' % (
                number('link_backward_ms', '.3f'), data.get('link_recovery_count', 0),
                data.get('link_recovery_required', 5))
        required = data.get('recovery_required', {'odom': 3, 'scan': 2, 'safety': 3, 'collision': 3})
        line += ('  恢复：odom %s/%s scan %s/%s safety %s/%s collision clear %s/%s' % (
            data.get('recovery_odom_count', 0), required['odom'],
            data.get('recovery_scan_count', 0), required['scan'],
            data.get('recovery_safety_clear_count', 0), required['safety'],
            data.get('recovery_collision_clear_count', 0), required['collision']))
        if data.get('resume_policy') == 'MANUAL_RESUME':
            line += '  急停恢复需人工确认（r=resume；底层rearm必须先就绪）'
    return line+'  (q=中止)'


class AbortConfirmation:
    """Require service success AND a new ABORTED status AND subsequent zero commands."""
    def __init__(self, request_stamp):
        self.request_stamp = request_stamp
        self.service_success = False
        self.state_time = None
        self.last_zero = None
        self.zero_count = 0

    def status(self, data, now):
        if (data.get('profile') not in ('mode48_1_geometry', 'mode48_1_nav2')
                or data.get('status_stamp_ns', 0) < self.request_stamp):
            return
        if data.get('state') == 'ABORTED':
            self.state_time = now
        else:
            self.state_time = None
            self.zero_count = 0

    def command(self, values, now):
        if self.state_time is not None and all(math.isfinite(v) and v == 0 for v in values):
            self.zero_count += 1
            self.last_zero = now
        else:
            self.zero_count = 0

    def confirmed(self, now):
        return bool(self.service_success and self.state_time is not None and now-self.state_time <= 1.
                    and self.zero_count >= 3 and self.last_zero is not None and now-self.last_zero <= .25)


def confirm_abort(cmd_topic='/cmd_vel_real_test', timeout=4.):
    import json
    import time
    import rclpy
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from geometry_msgs.msg import Twist
    rclpy.init(args=[])
    node=rclpy.create_node('mode48_1_abort_confirmation')
    tracker=AbortConfirmation(node.get_clock().now().nanoseconds)
    def status(m):
        try:
            data=json.loads(m.data)
            age=(node.get_clock().now().nanoseconds-data.get('status_stamp_ns',0))/1e9
            if -.02<=age<=1.:tracker.status(data,time.monotonic())
        except (ValueError,TypeError):pass
    def command(m):
        tracker.command((m.linear.x,m.linear.y,m.linear.z,m.angular.x,m.angular.y,m.angular.z),time.monotonic())
    subscriptions=[node.create_subscription(String,'/workbay_mapping/geometry',status,10),
                   node.create_subscription(Twist,cmd_topic,command,10)]
    client=node.create_client(Trigger,'/workbay_mapping/abort')
    try:
        if not client.wait_for_service(timeout_sec=1.):
            print('[失败] abort service 不可用；未确认停车。',flush=True);return 1
        tracker.request_stamp=node.get_clock().now().nanoseconds
        future=client.call_async(Trigger.Request());start=time.monotonic()
        while time.monotonic()-start<timeout:
            rclpy.spin_once(node,timeout_sec=.05)
            if future.done():
                try:response=future.result()
                except Exception as error:
                    print('[失败] abort service 异常：'+str(error),flush=True);return 1
                if not response.success:
                    print('[失败] abort success=False：'+response.message+'；未确认停车。',flush=True);return 1
                tracker.service_success=True
            if tracker.confirmed(time.monotonic()):
                print('[已确认] abort success=True，状态 ABORTED，连续3条 cmd_vel=0。',flush=True);return 0
        print('[失败] abort 确认超时：未同时收到 success=True、新鲜 ABORTED 和连续零速；未确认停车。',flush=True)
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


def main():
    import json
    import select
    import shutil
    import sys
    import termios
    import time
    import tty
    import rclpy
    from std_msgs.msg import String, Float32
    if '--abort-confirm' in sys.argv:
        return confirm_abort()
    rclpy.init()
    node = rclpy.create_node('mode48_1_terminal_monitor')
    latest, received, measures = {}, [None], {}
    def status(message):
        try:
            data = json.loads(message.data)
            age = (node.get_clock().now().nanoseconds-data['status_stamp_ns'])/1e9
            if data.get('profile') in ('mode48_1_geometry', 'mode48_1_nav2') and -.02 <= age <= 1.:
                latest.clear(); latest.update(data); received[0] = time.monotonic()
        except (KeyError, ValueError, TypeError):
            pass
    def measure(key, message):
        measures[key] = (float(message.data), time.monotonic())
    subscriptions = [node.create_subscription(String, '/workbay_mapping/geometry', status, 10),
                     node.create_subscription(Float32, '/workbay_mapping/lateral_m', lambda m: measure('lateral_m', m), 10),
                     node.create_subscription(Float32, '/workbay_mapping/heading_error_deg', lambda m: measure('heading_error_deg', m), 10)]
    from std_srvs.srv import Trigger
    resume_client = node.create_client(Trigger, '/workbay_mapping/resume')
    resume_future = None
    resume_notice = ''
    terminal, previous = None, None
    last_draw = -math.inf
    try:
        try:
            terminal = open('/dev/tty', 'r')
            previous = termios.tcgetattr(terminal.fileno())
            tty.setcbreak(terminal.fileno())
        except OSError:
            terminal = None
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
            if terminal and select.select([terminal], [], [], 0)[0]:
                key = terminal.read(1).lower()
                if key == 'q':
                    return 20
                if key == 'r' and resume_future is None:
                    if resume_client.service_is_ready():
                        resume_future = resume_client.call_async(Trigger.Request())
                    else:
                        resume_notice = 'resume service unavailable'
            if resume_future is not None and resume_future.done():
                try:
                    result = resume_future.result()
                    resume_notice = 'resume='+str(result.success)+' '+result.message
                except Exception as error:
                    resume_notice = 'resume failed: '+str(error)
                resume_future = None
            now = time.monotonic()
            fresh = received[0] is not None and now-received[0] <= 1.
            if now-last_draw >= .25:
                display = dict(latest)
                for key, (value, stamp) in measures.items():
                    display[key] = value if now-stamp <= .5 else None
                line = render_status(display, fresh)+(' | '+resume_notice if resume_notice else '')
                print('\r\033[2K'+clip_status_line(line, shutil.get_terminal_size((160, 24)).columns), end='', flush=True)
                last_draw = now
            if fresh and latest.get('state') in ('ABORTED', 'COMPLETED'):
                print('\r\033[2K'+clip_status_line(render_status(latest), shutil.get_terminal_size((160, 24)).columns), end='', flush=True)
                return 0 if latest['state'] == 'COMPLETED' else 1
        return 20
    except KeyboardInterrupt:
        return 20
    finally:
        if terminal:
            if previous is not None:
                termios.tcsetattr(terminal.fileno(), termios.TCSADRAIN, previous)
            terminal.close()
        print()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
