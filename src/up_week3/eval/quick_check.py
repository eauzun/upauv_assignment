#!/usr/bin/env python3
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class QuickCheck(Node):
    def __init__(self):
        super().__init__('quick_check')
        self.origin = None
        self.truth = None
        self.raw = None
        self.flt = None
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 10)
        self.create_subscription(Odometry, '/odometry/raw',
                                 lambda m: setattr(self, 'raw', m), 10)
        self.create_subscription(Odometry, '/odometry/filtered',
                                 lambda m: setattr(self, 'flt', m), 10)
        self.create_timer(1.0, self.report)

    def on_truth(self, m):
        self.truth = m
        if self.origin is None:
            p = m.pose.pose
            self.origin = (p.position.x, p.position.y, yaw_of(p.orientation))

    def rel(self, m):
        x0, y0, a0 = self.origin
        dx = m.pose.pose.position.x - x0
        dy = m.pose.pose.position.y - y0
        c, s = math.cos(-a0), math.sin(-a0)
        return (c * dx - s * dy, s * dx + c * dy,
                wrap(yaw_of(m.pose.pose.orientation) - a0))

    def report(self):
        if self.origin is None or self.truth is None:
            return
        tx, ty, ta = self.rel(self.truth)
        line = 'truth (%.2f, %.2f, %.1f deg)' % (tx, ty, math.degrees(ta))
        for name, m in (('raw', self.raw), ('flt', self.flt)):
            if m is None:
                continue
            ex = m.pose.pose.position.x - tx
            ey = m.pose.pose.position.y - ty
            ea = wrap(yaw_of(m.pose.pose.orientation) - ta)
            line += ' | %s err %.3f m, %.1f deg' % (name, math.hypot(ex, ey), math.degrees(ea))
        print(line, flush=True)


def main():
    rclpy.init()
    rclpy.spin(QuickCheck())


if __name__ == '__main__':
    main()
