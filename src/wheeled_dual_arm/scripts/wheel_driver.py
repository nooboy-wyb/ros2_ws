#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

JOINT_NAMES = [
    'left_wheel_joint',
    'right_wheel_joint',
    'front_caster_joint',
    'rear_caster_joint',
    'left_shoulder_pan_joint',
    'left_shoulder_pitch_joint',
    'left_elbow_pitch_joint',
    'left_wrist_pitch_joint',
    'right_shoulder_pan_joint',
    'right_shoulder_pitch_joint',
    'right_elbow_pitch_joint',
    'right_wrist_pitch_joint',
]


class WheelDriver(Node):
    def __init__(self):
        super().__init__('wheel_driver')
        self.pub = self.create_publisher(JointState, '/joint_states', 10)
        self.rate = 50.0
        self.timer = self.create_timer(1.0 / self.rate, self.tick)
        self.t = 0.0

    def tick(self):
        self.t += 1.0 / self.rate
        wheel = 2.0 * self.t
        arm_lift = 0.6 * math.sin(0.8 * self.t)
        elbow = 0.8 * math.sin(1.2 * self.t)
        wrist = 0.5 * math.sin(1.6 * self.t)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.position = [
            wheel, wheel,      # 左右驱动轮持续旋转
            0.0, 0.0,          # 万向轮
            0.0, arm_lift,     # 左臂
            elbow, wrist,
            0.0, arm_lift,     # 右臂
            elbow, wrist,
        ]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = WheelDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
