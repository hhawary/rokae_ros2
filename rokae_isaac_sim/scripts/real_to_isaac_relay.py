#!/usr/bin/env python3
"""Mirror a real arm in Isaac Sim: /real_joint_states -> /isaac_joint_commands.

/real_joint_states comes from rokae_hardware robot_status_monitor (read-only SDK queries). Isaac's
articulation controller then drives the simulated CR12 to the same joint angles. Only positions are
sent (no velocities), and nothing is ever sent to the real arm.

Run on a machine that sees both topics (same ROS_DOMAIN_ID, same Fast DDS peers as the Isaac server).
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class Relay(Node):
    def __init__(self):
        super().__init__("real_to_isaac_relay")
        self.declare_parameter("in_topic", "/real_joint_states")
        self.declare_parameter("out_topic", "/isaac_joint_commands")
        self.pub = self.create_publisher(JointState, self.get_parameter("out_topic").value, 10)
        self.create_subscription(JointState, self.get_parameter("in_topic").value, self.cb, 10)
        self.n = 0

    def cb(self, msg):
        out = JointState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.name = list(msg.name)
        out.position = list(msg.position)
        self.pub.publish(out)
        self.n += 1
        if self.n % 50 == 1:
            self.get_logger().info("relaying %s" % ["%.3f" % p for p in out.position])


def main():
    rclpy.init()
    rclpy.spin(Relay())


if __name__ == "__main__":
    main()
