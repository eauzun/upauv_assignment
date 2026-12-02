#!/usr/bin/env python3
"""Read-only motion diagnosis. Ground truth is recorded only for evaluation."""
import argparse
import json
import math
import time
import os
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import String, Bool
from vision_msgs.msg import Detection2DArray


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class Recorder(Node):
    def __init__(self):
        super().__init__('motion_evaluator')
        self.records = []
        self.started = time.monotonic()
        self.subs = []
        self.last = {}
        self.completed_at = None
        self.final_map = None
        self.last_sim_stamp = None
        self.last_progress = self.started
        self.progress_warned = False
        for topic in ('/odometry/filtered', '/odometry/raw', '/ground_truth/odom'):
            self.add(Odometry, topic, lambda m: {
                'stamp': m.header.stamp.sec+m.header.stamp.nanosec*1e-9,
                'x': m.pose.pose.position.x, 'y': m.pose.pose.position.y,
                'yaw': yaw(m.pose.pose.orientation), 'vx': m.twist.twist.linear.x,
                'vy': m.twist.twist.linear.y, 'wz': m.twist.twist.angular.z}, 0.1)
        self.add(Twist, '/cmd_vel', lambda m: {'vx': m.linear.x, 'vy': m.linear.y, 'wz': m.angular.z}, .05)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.add(String, '/explorer/status', lambda m: {'state': m.data}, 0, retained)
        self.add(Bool, '/mission/complete', lambda m: {'complete': m.data}, 0, retained)
        self.add(Detection2DArray, '/vision/detections', lambda m: {
            'count': len(m.detections), 'boxes': [
                {'x': d.bbox.center.position.x, 'y': d.bbox.center.position.y,
                 'width': d.bbox.size_x, 'height': d.bbox.size_y}
                for d in m.detections]}, .1)
        self.add(LaserScan, '/navigation/scan', lambda m: {
            'stamp': m.header.stamp.sec+m.header.stamp.nanosec*1e-9,
            'angle_min': m.angle_min, 'angle_increment': m.angle_increment,
            'range_min': m.range_min, 'range_max': m.range_max,
            'ranges': list(m.ranges)}, .5)
        from nav_msgs.msg import OccupancyGrid
        self.subs.append(self.create_subscription(OccupancyGrid, '/map', self.on_map, retained))
        for side in ('front', 'left', 'right', 'bottom'):
            self.add(Range, '/acoustic/'+side+'_range', lambda m: {'range': m.range}, .2)

    def on_map(self, m):
        self.final_map = {'resolution': m.info.resolution, 'width': m.info.width,
                          'height': m.info.height,
                          'origin': [m.info.origin.position.x, m.info.origin.position.y],
                          'data': list(m.data)}

    def add(self, kind, topic, convert, interval, qos=qos_profile_sensor_data):
        def callback(msg):
            now = time.monotonic()-self.started
            if now-self.last.get(topic, -1e9) < interval:
                return
            self.last[topic] = now
            converted = convert(msg)
            if topic == '/odometry/filtered' and converted['stamp'] != self.last_sim_stamp:
                self.last_sim_stamp = converted['stamp']
                self.last_progress = time.monotonic()
                self.progress_warned = False
            self.records.append({'elapsed': now, 'topic': topic, **converted})
            if topic == '/mission/complete' and msg.data and self.completed_at is None:
                self.completed_at = time.monotonic()
        self.subs.append(self.create_subscription(kind, topic, callback, qos))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=720.)
    parser.add_argument('--out', default='/tmp/up_week3_motion.json')
    parser.add_argument('--after-complete', type=float, default=10.)
    parser.add_argument('--stall-timeout', type=float, default=30.)
    parser.add_argument('--pid-file', default='/tmp/up_week3_motion_recorder.pid')
    args = parser.parse_args()
    if args.seconds <= 0 or args.after_complete < 0:
        parser.error('durations must be positive')
    Path(args.pid_file).write_text(str(os.getpid()))
    rclpy.init()
    node = Recorder()
    print('READY - Recording motion for', args.seconds, 'seconds. Keep simulation running.', flush=True)
    try:
        while time.monotonic()-node.started < args.seconds:
            rclpy.spin_once(node, timeout_sec=.1)
            if node.last_sim_stamp is not None:
                stalled = time.monotonic()-node.last_progress
                if stalled > 5 and not node.progress_warned:
                    print('WARNING: simulation time is frozen. Check Gazebo Play/Pause. stamp=', node.last_sim_stamp, flush=True)
                    node.progress_warned = True
                if stalled > args.stall_timeout:
                    print('STOPPED: no simulation-time progress for', args.stall_timeout, 'wall seconds. Saving partial recording.', flush=True)
                    break
            if node.completed_at is not None and time.monotonic()-node.completed_at >= args.after_complete:
                break
    except KeyboardInterrupt:
        pass
    finally:
        with open(args.out, 'w') as f:
            json.dump(node.records, f)
        if node.final_map is not None:
            with open(str(Path(args.out).with_suffix('.map.json')), 'w') as f:
                json.dump(node.final_map, f)
        counts = {}
        for row in node.records:
            counts[row['topic']] = counts.get(row['topic'], 0)+1
        print('Saved:', args.out, 'messages:', counts, flush=True)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
