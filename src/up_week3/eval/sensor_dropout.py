#!/usr/bin/env python3
"""Explicit test: disable DVL for 5 SIM seconds, then restore it automatically."""
import time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParameters


def main():
    rclpy.init();node=Node('dvl_dropout_test')
    node.declare_parameter('use_sim_time',True) if not node.has_parameter('use_sim_time') else None
    if not node.get_parameter('use_sim_time').value:node.set_parameters([Parameter('use_sim_time',value=True)])
    node.declare_parameter('at',60.);node.declare_parameter('duration',5.)
    at=node.get_parameter('at').value;duration=node.get_parameter('duration').value
    if at<0 or duration<=0:raise ValueError('at >=0, duration >0 required')
    client=node.create_client(SetParameters,'/dvl_sim/set_parameters')
    def set_enabled(enabled):
        if not client.wait_for_service(timeout_sec=5.):raise RuntimeError('dvl_sim parameter service unavailable')
        request=SetParameters.Request()
        request.parameters=[Parameter('enabled',value=enabled).to_parameter_msg()]
        future=client.call_async(request)
        rclpy.spin_until_future_complete(node,future,timeout_sec=5.)
        if not future.done() or future.result() is None or not all(r.successful for r in future.result().results):
            raise RuntimeError('DVL parameter change failed')
    disabled=False
    try:
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.05)
            now=node.get_clock().now().nanoseconds/1e9
            if now>=at:break
        disabled=True;set_enabled(False)
        start=node.get_clock().now().nanoseconds/1e9
        node.get_logger().info('DVL disabled at sim_time='+str(start))
        while rclpy.ok() and node.get_clock().now().nanoseconds/1e9-start<duration:rclpy.spin_once(node,timeout_sec=.02)
    except KeyboardInterrupt:pass
    finally:
        if disabled:
            set_enabled(True)
            node.get_logger().info('DVL restored at sim_time='+str(node.get_clock().now().nanoseconds/1e9))
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
