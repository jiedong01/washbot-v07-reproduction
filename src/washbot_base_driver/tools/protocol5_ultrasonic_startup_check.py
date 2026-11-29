#!/usr/bin/env python3
"""Mode 47 read-only, bounded ultrasonic gate. Never publishes or replaces samples."""
import argparse
import json
import time

MASK_FIELDS = ('valid_mask', 'active_mask', 'warning_mask', 'stop_mask', 'hard_stop_mask', 'fault_mask')

def validate_sample(sample, required_mask=7):
    for field in MASK_FIELDS:
        value = sample[field]
        if not isinstance(value, int) or not 0 <= value <= 15:
            return f'{field} uses reserved bits or is not a four-channel mask: {value}'
    if sample['valid_mask'] & required_mask != required_mask:
        return f"valid_mask=0x{sample['valid_mask']:02X}; startup health requires 0x{required_mask:02X} (US0..US2), not a directional motion mask"
    for field in (*MASK_FIELDS[1:], 'safety_state'):
        if sample[field] != 0:
            return f"zero-motion gate requires {field}=0; got {sample[field]}"
    distances = sample['distance_mm']
    if len(distances) != 4:
        return 'distance_mm must contain four channels'
    for i, distance in enumerate(distances):
        if not isinstance(distance, int) or not 0 <= distance <= 65535:
            return f'US{i} distance is not uint16'
        if bool(sample['valid_mask'] & (1 << i)) == (distance == 65535):
            return f'US{i} valid bit and distance disagree in this same frame'
    return None

class Window:
    def __init__(self, required_mask=7, stale_ms=200):
        self.required_mask = required_mask
        self.stale_ns = int(stale_ms * 1_000_000)
        self.first = self.last = None
        self.count = 0
        self.failure = None
        self.last_mcu_stamp = None
        self.mcu_changed_at = None

    def receive(self, sample, monotonic_ns):
        # Failure is latched for this invocation; a later valid frame cannot erase it.
        if self.failure is not None:
            return self.failure
        self.failure = validate_sample(sample, self.required_mask)
        # MCU-projected ROS header is not Host receipt time.
        if self.last is not None and monotonic_ns - self.last > self.stale_ns:
            self.failure = self.failure or 'ultrasonic arrival gap exceeded stale threshold'
        if self.last_mcu_stamp != sample['stamp_ms']:
            self.last_mcu_stamp = sample['stamp_ms']
            self.mcu_changed_at = monotonic_ns
        elif monotonic_ns - self.mcu_changed_at > self.stale_ns:
            self.failure = self.failure or 'MCU stamp stopped advancing'
        if self.first is None:
            self.first = monotonic_ns
        self.last = monotonic_ns
        self.count += 1
        return self.failure

    def check_stale(self, now_ns):
        if self.last is not None and now_ns - self.last > self.stale_ns:
            self.failure = self.failure or 'ultrasonic stream stopped beyond stale threshold'
        return self.failure

    def rate(self):
        return (self.count - 1) * 1e9 / (self.last - self.first) if self.count > 1 and self.last > self.first else 0.0

def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from washbot_msgs.msg import UltrasonicState
    from rosidl_runtime_py.convert import message_to_ordereddict
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--topic', default='/base/ultrasonic_state')
    parser.add_argument('--required-valid-mask', type=int, default=7)
    parser.add_argument('--minimum-rate', type=float, default=18)
    parser.add_argument('--stale-ms', type=int, default=200)
    parser.add_argument('--duration', type=float, default=8)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    if args.required_valid_mask != 7 or args.stale_ms != 200 or args.duration <= 0 or args.minimum_rate <= 0:
        parser.error('mode47 retains required startup mask=7 and stale=200ms; duration/rate must be positive')
    rclpy.init()
    node = Node('mode47_ultrasonic_startup_check')
    window = Window(args.required_valid_mask, args.stale_ms)
    start = time.monotonic_ns()
    with open(args.output, 'w', buffering=1) as evidence:
        def record(value):
            evidence.write(json.dumps(value, ensure_ascii=False) + '\n')
        record(dict(event='start', host_epoch_ns=time.time_ns(), host_monotonic_ns=start, duration_s=args.duration, required_valid_mask=args.required_valid_mask, minimum_rate=args.minimum_rate))
        def callback(message):
            now_mono, now_epoch = time.monotonic_ns(), time.time_ns()
            sample = message_to_ordereddict(message)
            stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
            age_ns = node.get_clock().now().nanoseconds - stamp
            error = window.receive(sample, now_mono)
            record(dict(event='sample', host_epoch_ns=now_epoch, host_monotonic_ns=now_mono, age_ns=age_ns, sample=sample, error=error))
            if error:
                print(f"[拒绝] {error}; seq={message.frame_seq} mcu_stamp_ms={message.stamp_ms} host_epoch_ns={now_epoch}", flush=True)
                print(json.dumps(sample, ensure_ascii=False), flush=True)
        sub = node.create_subscription(UltrasonicState, args.topic, callback, QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE))
        while not window.failure:
            rclpy.spin_once(node, timeout_sec=0.02)
            now = time.monotonic_ns()
            if window.first is None and now - start > 10_000_000_000:
                window.failure = 'no first ultrasonic sample within 10 seconds'
            elif window.first is not None:
                window.check_stale(now)
                if now - window.first >= args.duration * 1e9:
                    break
        rate = window.rate()
        if not window.failure and rate < args.minimum_rate:
            window.failure = f'rate={rate:.3f}Hz below {args.minimum_rate:g}Hz'
        result = dict(event='result', host_epoch_ns=time.time_ns(), result='FAIL' if window.failure else 'PASS', reason=window.failure, samples=window.count, rate_hz=rate)
        record(result)
        print('[四路超声同帧检查] ' + json.dumps(result, ensure_ascii=False), flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 1 if window.failure else 0

if __name__ == '__main__':
    raise SystemExit(main())
