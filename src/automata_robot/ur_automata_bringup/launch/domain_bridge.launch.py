# TF of this robot for the other robot of the cell, which runs in another ROS domain.
# A second robot_state_publisher publishes the same robot with prefixed frame names
# on /robot2/tf, joint_state_prefix the joint states with prefixed joint names;
# domain_bridge copies them to the other domain (config/domain_bridge.yaml).
import os

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

# Namespace of the topics and prefix of the frame names (robot2/base_link, ...).
# The topic names in config/domain_bridge.yaml contain it: change both together.
ROBOT_NAME = "robot2"

# Hz, maximum rate of the moving frames sent to the other domain.
PUBLISH_RATE_HZ = 50.0


def generate_launch_description():
    share = get_package_share_directory("ur_automata_bringup")
    with open(os.path.join(share, "config", "automata_config.yaml"), "r") as f:
        cfg = yaml.safe_load(f)

    # Same robot model as the driver and MoveIt (ur_automata_moveit.launch.py).
    mappings = {"ur_type": cfg["robot"]["type"]}
    calibration = str(cfg["robot"].get("calibration_file", "") or "")
    if calibration != "":
        mappings["kinematics_params"] = os.path.join(share, "config", calibration)
    moveit_config = (
        MoveItConfigsBuilder("ur_automata", package_name="ur_automata_moveit_config")
        .robot_description(mappings=mappings)
        .to_moveit_configs()
    )

    prefixed_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace=ROBOT_NAME,
        output="screen",
        parameters=[
            moveit_config.robot_description,
            {"frame_prefix": ROBOT_NAME + "/", "publish_frequency": PUBLISH_RATE_HZ},
        ],
        remappings=[
            ("/tf", "tf"),
            ("/tf_static", "tf_static"),
            ("joint_states", "/joint_states"),
        ],
    )

    # /joint_states with prefixed joint names, on /robot2/joint_states.
    prefixed_joint_states = Node(
        package="ur_automata_bringup",
        executable="joint_state_prefix",
        namespace=ROBOT_NAME,
        output="screen",
        parameters=[{"prefix": ROBOT_NAME + "/"}],
    )

    # A plain executable, not a ROS node: it joins both domains by itself.
    bridge = ExecuteProcess(
        cmd=[
            os.path.join(get_package_prefix("domain_bridge"), "lib", "domain_bridge", "domain_bridge"),
            os.path.join(share, "config", "domain_bridge.yaml"),
        ],
        output="screen",
    )

    return LaunchDescription([prefixed_state_publisher, prefixed_joint_states, bridge])
