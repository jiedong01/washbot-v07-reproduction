"""Independent passive subscriber. Run with python3 -m washbot_decision.mode48_1_timing_monitor."""
import argparse
import json
import os
from pathlib import Path
import queue
import threading
import time


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan, Imu
    from std_msgs.msg import String
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=180.)
    parser.add_argument('--output', default='/tmp/mode48_1_external_timing_%d.jsonl' % time.time_ns())
    args = parser.parse_args()
    if args.duration <= 0:
        parser.error('--duration must be positive')
    rclpy.init(args=[])
    node = Node('mode48_1_external_timing_monitor')
    pending = queue.Queue(maxsize=10000)
    errors = []; dropped = [0]; state = ['UNKNOWN']
    rows = {topic: [] for topic in ('/odom', '/scan', '/wheel/odom_ekf', '/imu/data_ekf')}; prev = {}
    output = Path(args.output)
    def writer():
        try:
            with output.open('x', encoding='utf-8') as f:
                while True:
                    row = pending.get()
                    if row is None: break
                    f.write(json.dumps(row, ensure_ascii=False)+'\n')
                    if row.get('anomaly'): f.flush()
        except Exception as error: errors.append(str(error))
    worker = threading.Thread(target=writer, daemon=True); worker.start()
    def put(row):
        try: pending.put_nowait(row)
        except queue.Full: dropped[0] += 1
    def receive(topic, msg):
        steady = time.monotonic(); ros = node.get_clock().now().nanoseconds
        stamp = msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
        last = prev.get(topic); prev[topic] = (steady, stamp, ros)
        age = (ros-stamp)/1e6
        row = dict(topic=topic, receive_time=ros, receive_ros_time=ros, receive_steady_time=steady, header_stamp=stamp,
                   header_age_ms=age, inter_arrival_ms=(steady-last[0])*1000 if last else None,
                   stamp_delta_ms=(stamp-last[1])/1e6 if last else None,
                   ros_vs_steady_delta_ms=((ros-last[2])/1e6-(steady-last[0])*1000) if last else None,
                   observed_controller_state=state[0],
                   anomaly=bool(age > (300 if topic == '/scan' else 200) or age < -20 or (last and stamp < last[1])))
        # Summary bounded independently of persistent JSONL.
        if len(rows[topic]) < 200000: rows[topic].append((steady, age))
        put(row)
    def status(msg):
        try: state[0] = json.loads(msg.data).get('geometry_state', 'UNKNOWN')
        except (ValueError, TypeError): pass
    subscriptions = [node.create_subscription(Odometry, '/odom', lambda m: receive('/odom', m), qos_profile_sensor_data),
                     node.create_subscription(LaserScan, '/scan', lambda m: receive('/scan', m), qos_profile_sensor_data),
                     node.create_subscription(Odometry, '/wheel/odom_ekf', lambda m: receive('/wheel/odom_ekf', m), qos_profile_sensor_data),
                     node.create_subscription(Imu, '/imu/data_ekf', lambda m: receive('/imu/data_ekf', m), qos_profile_sensor_data),
                     node.create_subscription(String, '/workbay_mapping/geometry', status, qos_profile_sensor_data)]
    start = time.monotonic(); metadata_at = start+2
    progress_at = start+5
    print('Passive monitor: '+str(output), flush=True)
    try:
        while rclpy.ok() and time.monotonic()-start < args.duration:
            rclpy.spin_once(node, timeout_sec=.1)
            if time.monotonic() >= progress_at:
                print('Received counts: '+json.dumps({t:len(v) for t,v in rows.items()}), flush=True)
                progress_at = time.monotonic()+5
            if metadata_at and time.monotonic() >= metadata_at:
                put(dict(metadata=True, use_sim_time=node.get_parameter('use_sim_time').value,
                    pid=os.getpid(), publishers={t: [dict(name=i.node_name, namespace=i.node_namespace)
                    for i in node.get_publishers_info_by_topic(t)] for t in rows}))
                metadata_at = None
            if errors: raise RuntimeError(errors[0])
    except KeyboardInterrupt:
        pass
    finally:
        summary = dict(duration_s=time.monotonic()-start, dropped_records=dropped[0], writer_errors=errors)
        for topic, data in rows.items():
            ages = sorted(v[1] for v in data)
            summary[topic] = dict(count=len(data), hz=(len(data)-1)/(data[-1][0]-data[0][0]) if len(data)>1 else None,
                median_ms=ages[len(ages)//2] if ages else None,
                p95_ms=ages[min(len(ages)-1, int(.95*len(ages)))] if ages else None,
                max_ms=max(ages) if ages else None, min_ms=min(ages) if ages else None)
        put(dict(summary=summary))
        if worker.is_alive(): pending.put(None, timeout=5); worker.join(timeout=10)
        summary['writer_errors'] = errors
        output.with_suffix('.summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
        print(json.dumps(summary, ensure_ascii=False), flush=True)
        node.destroy_node(); rclpy.shutdown()
    return 1 if errors or dropped[0] else 0


if __name__ == '__main__':
    raise SystemExit(main())
