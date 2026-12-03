#!/usr/bin/env python3
# Copy of /joint_states with a prefix on the joint names and on the frame id,
# for the other robot of the cell (docs/domain_bridge.md). Published on
# `joint_states` in the namespace of the node.
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


def main():
    rclpy.init()
    node = Node("joint_state_prefix")
    prefix = node.declare_parameter("prefix", "robot2/").value
    publisher = node.create_publisher(JointState, "joint_states", 10)

    def on_joints(msg):
        msg.name = [prefix + name for name in msg.name]
        if msg.header.frame_id != "":
            msg.header.frame_id = prefix + msg.header.frame_id
        publisher.publish(msg)

    node.create_subscription(JointState, "/joint_states", on_joints, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
