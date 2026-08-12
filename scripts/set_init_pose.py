#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
import time
import sys

POSE = (-2.0, -0.5)


def main():
    if len(sys.argv) > 2:
        POSE = (float(sys.argv[1]), float(sys.argv[2]))
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=True'])
    node = Node('init_pose_pub')
    pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.pose.pose.position.x = POSE[0]
    msg.pose.pose.position.y = POSE[1]
    msg.pose.pose.orientation.w = 1.0
    msg.pose.covariance[0] = 0.25
    msg.pose.covariance[7] = 0.25
    msg.pose.covariance[35] = 0.06
    end = time.time() + 5
    n = 0
    while time.time() < end:
        msg.header.stamp = node.get_clock().now().to_msg()
        pub.publish(msg)
        n += 1
        rclpy.spin_once(node, timeout_sec=0.1)
        time.sleep(0.5)
    node.get_logger().info(f'published {n} initial poses at {POSE[0]} {POSE[1]}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
