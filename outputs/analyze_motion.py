#!/usr/bin/env python3
"""Read-only motion diagnosis. Ground truth is recorded only for evaluation."""
import argparse
import json
import math
import time
import os
from pathlib import Path
import collections
import bisect
import datetime
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import LaserScan, Range
    from std_msgs.msg import String, Bool
    from vision_msgs.msg import Detection2DArray
except ModuleNotFoundError:
    rclpy = None
    Node = object
    qos_profile_sensor_data = None


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class Recorder(Node):
    def __init__(self):
        super().__init__('motion_evaluator')
        self.records = []
        self.stream = None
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
            record = {'elapsed': now, 'topic': topic, **converted}
            self.records.append(record)
            if self.stream is not None:
                self.stream.write(json.dumps(record)+'\n')
            if topic == '/mission/complete' and msg.data and self.completed_at is None:
                self.completed_at = time.monotonic()
        self.subs.append(self.create_subscription(kind, topic, callback, qos))


def summarize(records):
    groups = collections.defaultdict(list)
    for row in records:
        groups[row['topic']].append(row)
    report = {'duration_wall_seconds': max((r['elapsed'] for r in records), default=0),
              'counts': {k: len(v) for k, v in groups.items()}}
    status = []
    for row in groups['/explorer/status']:
        state = row['state'].split(' |')[0]
        if not status or state != status[-1]['state']:
            status.append({'elapsed': row['elapsed'], 'state': state})
    report['status_transitions'] = status
    report['mission_completed'] = any(r['complete'] for r in groups['/mission/complete'])
    report['target_detection_samples'] = sum(r['count'] > 0 for r in groups['/vision/detections'])
    report['odometry'] = {}
    for topic in ('/ground_truth/odom', '/odometry/filtered', '/odometry/raw'):
        values = groups[topic]
        if not values:
            continue
        advancing = [values[0]]
        for row in values[1:]:
            if row['stamp'] != advancing[-1]['stamp']:
                advancing.append(row)
        resets = sum(b['stamp'] < a['stamp'] for a, b in zip(advancing, advancing[1:]))
        report['odometry'][topic] = {
            'simulation_stamp_span': values[-1]['stamp']-values[0]['stamp'],
            'time_resets': resets,
            'path_length_m': sum(math.hypot(b['x']-a['x'], b['y']-a['y'])
                                 for a, b in zip(advancing, advancing[1:]) if b['stamp']>a['stamp']),
            'last': values[-1]}
        gaps = [{'start_wall': a['elapsed'], 'end_wall': b['elapsed'],
                 'gap_seconds': b['elapsed']-a['elapsed']}
                for a, b in zip(advancing, advancing[1:]) if b['elapsed']-a['elapsed']>2]
        if advancing and report['duration_wall_seconds']-advancing[-1]['elapsed']>2:
            gaps.append({'start_wall': advancing[-1]['elapsed'],
                         'end_wall': report['duration_wall_seconds'],
                         'gap_seconds': report['duration_wall_seconds']-advancing[-1]['elapsed']})
        report['odometry'][topic]['no_timestamp_progress_intervals'] = gaps
    commands = groups['/cmd_vel']
    report['command_sign_reversals'] = {}
    for key, threshold in (('vx', .01), ('vy', .01), ('wz', .03)):
        previous = 0
        flips = []
        for row in commands:
            value = row[key]
            if abs(value) <= threshold:
                continue
            sign = 1 if value > 0 else -1
            if previous and sign != previous:
                flips.append(row['elapsed'])
            previous = sign
        report['command_sign_reversals'][key] = {'count': len(flips), 'times_wall': flips}
    # Evaluation only. Align at first synchronized pose; never feed truth to control.
    truth = groups['/ground_truth/odom']
    report['estimator_errors'] = {}
    for topic in ('/odometry/filtered', '/odometry/raw'):
        estimates = groups[topic]
        if not truth or not estimates:
            continue
        if any(b['stamp'] < a['stamp'] for values in (truth, estimates)
               for a, b in zip(values, values[1:])):
            report['estimator_errors'][topic] = {'skipped': 'simulation clock reset during recording'}
            continue
        stamps = [r['stamp'] for r in truth]
        pairs = []
        seen = set()
        for row in estimates:
            if row['stamp'] in seen:
                continue
            seen.add(row['stamp'])
            i = bisect.bisect_left(stamps, row['stamp'])
            candidates = [truth[j] for j in (i-1, i) if 0 <= j < len(truth)]
            nearest = min(candidates, key=lambda r: abs(r['stamp']-row['stamp']))
            if abs(nearest['stamp']-row['stamp']) <= .06:
                pairs.append((row, nearest))
        if not pairs:
            continue
        e0, t0 = pairs[0]
        rotation = t0['yaw']-e0['yaw']
        c, sn = math.cos(rotation), math.sin(rotation)
        errors = []
        for e, t in pairs:
            dx, dy = e['x']-e0['x'], e['y']-e0['y']
            ex, ey = t0['x']+c*dx-t['x'], t0['y']+sn*dx+c*dy-t['y']
            angle = e['yaw']+rotation-t['yaw']
            errors.append({'elapsed': e['elapsed'], 'position_m': math.hypot(ex, ey),
                           'yaw_deg': math.degrees(math.atan2(math.sin(angle), math.cos(angle)))})
        report['estimator_errors'][topic] = {
            'alignment': 'rigid alignment at first synchronized pair; relative diagnostic, not absolute benchmark',
            'samples': len(errors),
            'position_rmse_m': math.sqrt(sum(r['position_m']**2 for r in errors)/len(errors)),
            'last': errors[-1]}
    return report


def main():
    parser = argparse.ArgumentParser(description='Read-only motion recorder/analyzer. Never starts or stops simulation.')
    parser.add_argument('--seconds', type=float, default=720.)
    parser.add_argument('--out-dir', default='/tmp/up_week3_motion_analysis')
    parser.add_argument('--analyze-file', help='Analyze an existing JSON recording without ROS')
    args = parser.parse_args()
    if args.analyze_file:
        print(json.dumps(summarize(json.loads(Path(args.analyze_file).read_text())), indent=2))
        return
    if args.seconds <= 0:
        parser.error('--seconds must be positive')
    if rclpy is None:
        parser.error('ROS Python packages unavailable. Run inside the container after sourcing ROS.')
    folder = Path(args.out_dir)/datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    folder.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Recorder()
    node.stream = (folder/'motion.jsonl').open('w', buffering=1)
    Path('/tmp/up_week3_motion_latest.txt').write_text(str(folder))
    print('READY: read-only recording for', args.seconds, 'WALL seconds. Start simulation yourself.', flush=True)
    print('Output:', folder, flush=True)
    last_print = 0
    try:
        while time.monotonic()-node.started < args.seconds:
            rclpy.spin_once(node, timeout_sec=.1)
            elapsed = time.monotonic()-node.started
            if elapsed-last_print >= 30:
                last_print = elapsed
                age = time.monotonic()-node.last_progress
                state = 'waiting for odometry' if node.last_sim_stamp is None else f'sim_stamp={node.last_sim_stamp:.3f}, last advance {age:.1f}s ago'
                print(f'{elapsed:.0f}/{args.seconds:.0f}s | {len(node.records)} samples | {state}', flush=True)
                node.stream.flush()
            # Completion, sensor loss and pause do not end this 12-minute recording.
    except KeyboardInterrupt:
        print('Saving partial recording.', flush=True)
    finally:
        node.stream.close()
        (folder/'motion.json').write_text(json.dumps(node.records))
        if node.final_map is not None:
            (folder/'map.json').write_text(json.dumps(node.final_map))
        report = summarize(node.records)
        (folder/'report.json').write_text(json.dumps(report, indent=2))
        print('DONE:', folder, flush=True)
        print('Mission complete:', report['mission_completed'], '| State changes:', len(report['status_transitions']), flush=True)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
