#!/usr/bin/env python3
"""Robots of the cell for the 3D view of the GUI. scan_gui.py starts it inside the
container; it only listens. One JSON line per message on stdout:
  {"robot": "robot1", "urdf": "<robot ...>"}
  {"robot": "robot1", "base": [x, y, z, qx, qy, qz, qw]}       in world, when not in the URDF
  {"robot": "robot1", "joints": {"joint1": 0.1, ...}}          rad
"""
import json
import math
import sys
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

RATE_HZ = 10.0
# Robot -> topics of its model and of its joint states.
ROBOTS = {
    "robot2": ("/robot_description", "/joint_states"),
    "robot1": ("/robot1/robot_description", "/robot1/joint_states"),
}


def send(robot, key, value):
    print(json.dumps({"robot": robot, key: value}), flush=True)


class RobotFeed(Node):
    def __init__(self):
        super().__init__("gui_robot_feed")
        self.joints = {}   # robot -> joints received since the last timer
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for robot, (model_topic, joints_topic) in ROBOTS.items():
            self.create_subscription(
                String, model_topic, lambda msg, robot=robot: send(robot, "urdf", msg.data), latched)
            self.create_subscription(
                JointState, joints_topic, lambda msg, robot=robot: self.on_joints(robot, msg),
                qos_profile_sensor_data)
        # Several nodes publish on /tf_static, one latched message each.
        latched_tf = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(TFMessage, "/tf_static", self.on_static_tf, latched_tf)
        self.create_timer(1.0 / RATE_HZ, self.on_timer)

    def on_joints(self, robot, msg):
        joints = dict(zip(msg.name, msg.position))
        # The driver may publish NaN before the first data of the robot.
        if joints and all(math.isfinite(value) for value in joints.values()):
            self.joints[robot] = joints

    def on_static_tf(self, msg):
        for tf in msg.transforms:
            robot = tf.child_frame_id.split("/")[0]
            if tf.header.frame_id == "world" and robot in ROBOTS:
                t, q = tf.transform.translation, tf.transform.rotation
                send(robot, "base", [t.x, t.y, t.z, q.x, q.y, q.z, q.w])

    def on_timer(self):
        for robot, joints in self.joints.items():
            send(robot, "joints", joints)
        self.joints = {}


def stop_with_gui():
    sys.stdin.read()   # returns when the GUI closes the pipe or dies
    rclpy.try_shutdown()


def main():
    rclpy.init()
    node = RobotFeed()
    threading.Thread(target=stop_with_gui, daemon=True).start()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, BrokenPipeError):
        pass


if __name__ == "__main__":
    main()
