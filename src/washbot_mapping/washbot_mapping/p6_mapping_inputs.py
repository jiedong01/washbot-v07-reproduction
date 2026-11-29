"""Mapping-only P6 covariance adapter; never sends commands or changes raw data."""
from collections import Counter
import json
import copy
import math
import time

import rclpy
from rclpy.node import Node
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


class MappingInputs(Node):
    def __init__(self):
        super().__init__('p6_mapping_inputs')
        self.variance = [float(self.declare_parameter(name, value).value) for name,value in (
            ('wheel_vx_variance', .01), ('wheel_wz_variance', .04), ('gyro_z_variance', .0025))]
        self.max_age = float(self.declare_parameter('max_age_s', .3).value)
        if any(not math.isfinite(x) or x <= 0 for x in self.variance+[self.max_age]):
            raise ValueError('P6 mapping variance/age must be finite and positive')
        self.counters = {key: Counter() for key in ('odom_metadata','imu_metadata')}
        self.last_input = {}; self.last_output = {}; self.last_drop = {}
        self.stats_pub = self.create_publisher(DiagnosticArray, '/mapping/p6/input_diagnostics', 10)
        self.create_timer(1.0, self.publish_statistics)
        self.metadata = {}
        self.identity = {}
        self.last_stamp = {}
        self.invalid = False
        self.odom_pub = self.create_publisher(Odometry, '/mapping/p6/wheel_odom', 10)
        self.imu_pub = self.create_publisher(Imu, '/mapping/p6/imu', 10)
        self.create_subscription(DiagnosticArray, '/base/p6/v1/diagnostics', self.on_metadata, 100)
        self.create_subscription(Odometry, '/wheel/odom', self.on_odom, 10)
        self.create_subscription(Imu, '/imu/data', self.on_imu, 10)

    def on_metadata(self, array):
        for item in array.status:
            if item.name not in ('washbot_p6/odom_metadata', 'washbot_p6/imu_metadata'):continue
            values={p.key:p.value for p in item.values}
            key=item.name.rsplit('/',1)[-1]
            epoch='continuity_epoch' if key=='odom_metadata' else 'reference_epoch'
            identity=(values.get('boot_id'), values.get(epoch))
            if not all(identity) or identity[0]=='0' or identity[1]=='0':continue
            if key in self.identity and identity!=self.identity[key]:self.invalid=True
            self.identity[key]=identity
            self.counters[key]['metadata_received']+=1
            self.metadata[key]=(values,time.monotonic())

    def valid(self, message, key):
        if self.invalid:
            return self.drop(key, 'identity_changed')
        # Wheel odometry uses independent P6 metadata checks.
        if key == 'odom_metadata':
            row = self.metadata.get(key)
            if row is None:
                return self.drop(key, 'metadata_missing')
            values, received = row
            now = time.monotonic()
            try:
                age = now - int(values['host_rx_monotonic_ns']) / 1e9
            except (ValueError, KeyError):
                return self.drop(key, 'metadata_timestamp_invalid')
            if not 0 <= age <= self.max_age:
                return self.drop(key, 'metadata_source_age')
            if now - received > self.max_age:
                return self.drop(key, 'metadata_receive_age')
            if values.get('continuity_latched_invalid') != 'false' or int(values.get('valid_flags', '0')) & 3 != 3:
                return self.drop(key, 'odom_metadata_invalid')
        stamp=message.header.stamp.sec*10**9+message.header.stamp.nanosec
        age=(self.get_clock().now().nanoseconds-stamp)/1e9
        if not 0<=age<=self.max_age:return self.drop(key,'message_header_age')
        if stamp<=self.last_stamp.get(key,0):return self.drop(key,'header_not_increasing')
        self.last_stamp[key]=stamp
        return True

    def on_odom(self, message):
        self.counters['odom_metadata']['received']+=1
        self.last_input['odom_metadata']=time.monotonic()
        if not self.valid(message,'odom_metadata'):return
        if message.header.frame_id!='odom' or message.child_frame_id!='base_link':return self.drop('odom_metadata','frame_mismatch')
        if not all(math.isfinite(x) for x in (message.twist.twist.linear.x,message.twist.twist.angular.z)):return self.drop('odom_metadata','nonfinite_twist')
        out=copy.deepcopy(message)
        out.twist.covariance[0]=self.variance[0]
        out.twist.covariance[35]=self.variance[1]
        self.odom_pub.publish(out)
        self.counters['odom_metadata']['published']+=1
        self.last_output['odom_metadata']=time.monotonic()

    def on_imu(self, message):
        self.counters['imu_metadata']['received']+=1
        self.last_input['imu_metadata']=time.monotonic()
        # Relay every raw sample. Only supply the configured variance when unknown.
        out = message
        if (message.header.frame_id == 'base_link'
                and not any(message.angular_velocity_covariance)
                and math.isfinite(message.angular_velocity.z)):
            out = copy.deepcopy(message)
            out.angular_velocity_covariance = [1e6, 0., 0., 0., 1e6, 0., 0., 0., self.variance[2]]
        self.imu_pub.publish(out)
        self.counters['imu_metadata']['published']+=1
        self.last_output['imu_metadata']=time.monotonic()

    def drop(self,key,reason):
        self.counters[key]['dropped']+=1
        self.counters[key]['drop_'+reason]+=1
        self.last_drop[key]=reason
        return False

    def publish_statistics(self):
        now=time.monotonic();batch=DiagnosticArray();batch.header.stamp=self.get_clock().now().to_msg()
        for key,counts in self.counters.items():
            values=dict(counts)
            for name in ('received','published','dropped','metadata_received'):values.setdefault(name,0)
            values.update(last_drop_reason=self.last_drop.get(key,''),
                input_age_s=None if key not in self.last_input else now-self.last_input[key],
                output_age_s=None if key not in self.last_output else now-self.last_output[key],
                metadata_age_s=None if key not in self.metadata else now-self.metadata[key][1],
                identity_latched_invalid=self.invalid)
            row=DiagnosticStatus();row.name='washbot_mapping/p6_'+key
            row.message='Cumulative counters since adapter startup; publish calls are not delivery acknowledgments'
            row.values=[KeyValue(key=k,value=json.dumps(v,ensure_ascii=False)) for k,v in values.items()]
            batch.status.append(row)
        self.stats_pub.publish(batch)


def main(args=None):
    rclpy.init(args=args)
    node=MappingInputs()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
