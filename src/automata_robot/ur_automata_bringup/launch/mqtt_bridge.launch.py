import os
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _home_joints(pose_name):
    srdf = os.path.join(get_package_share_directory("ur_automata_moveit_config"),
                        "config", "ur_automata.srdf")
    names, values = [], []
    for group_state in ET.parse(srdf).getroot().iter("group_state"):
        if group_state.get("name") == pose_name:
            for joint in group_state.iter("joint"):
                names.append(joint.get("name"))
                values.append(float(joint.get("value")))
    if not names:
        raise RuntimeError("pose '" + pose_name + "' not found in " + srdf)
    return names, values


# The MQTT side of the cell: the single ROS <-> MQTT bridge (config/mqtt_bridge.yaml)
# and the interface with the orchestrator (events in, robot state out).
def generate_launch_description():
    share = get_package_share_directory("ur_automata_bringup")
    with open(os.path.join(share, "config", "automata_config.yaml"), "r") as f:
        cfg = yaml.safe_load(f)
    o = cfg["orchestrator"]
    home_names, home_values = _home_joints(cfg["planning"]["home_pose_name"])

    mqtt_bridge = Node(
        package="mqtt_client",
        executable="mqtt_client",
        name="mqtt_client",
        output="screen",
        parameters=[os.path.join(share, "config", "mqtt_bridge.yaml")],
    )

    orchestrator_interface = Node(
        package="ur_automata_bringup",
        executable="orchestrator_interface",
        output="screen",
        emulate_tty=True,
        parameters=[{
            "name":              o["name"],
            "status_period_s":   float(o["status_period_s"]),
            "event_topic":       o["event_topic"],
            "status_topic":      o["status_topic"],
            "home_joint_names":  home_names,
            "home_joint_values": home_values,
            "scan_enabled":      ParameterValue(LaunchConfiguration("use_scan"), value_type=bool),
            "scan_start_topic":  cfg["scan3d"]["start_topic"],
            "scan_done_topic":   cfg["scan3d"]["done_topic"],
            "hsi_enabled":       ParameterValue(LaunchConfiguration("use_hsi"), value_type=bool),
            "hsi_start_topic":   cfg["hsi"]["start_topic"],
            "hsi_done_topic":    cfg["hsi"]["done_topic"],
        }],
    )

    return LaunchDescription([
        # Tasks running in this bring-up: the robot is ready when all of them wait for an object.
        DeclareLaunchArgument("use_scan", default_value="true"),
        DeclareLaunchArgument("use_hsi", default_value="true"),
        mqtt_bridge,
        orchestrator_interface,
    ])
