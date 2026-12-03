# TF for the other robot (domain bridge)

[← back to the README](../README.md)

The cell has two robots, each driven by its own PC in its own ROS domain:

| Robot | PC | `ROS_DOMAIN_ID` |
|---|---|---|
| robot1 | the other PC | 22 |
| robot2 (this workspace) | this PC | 44 |

robot2 has the priority of motion: it runs its scan without looking at robot1.
robot1 has to keep clear of it, so it needs to know where robot2 is. This
workspace sends the pose of robot2 to domain 22, **one way only**: nothing of
robot1 comes back, and nothing here changes for the driver, MoveIt, the plans
or the GUI.

## What is sent

| Topic in domain 22 | Type | Contents |
|---|---|---|
| `/tf` | `tf2_msgs/TFMessage` | moving frames of robot2, about 40 Hz (at most `PUBLISH_RATE_HZ`, 50) |
| `/tf_static` | `tf2_msgs/TFMessage` | fixed frames of robot2 |
| `/robot2/robot_description` | `std_msgs/String` | URDF of robot2 (calibrated, with the end effector) |
| `/robot2/joint_states` | `sensor_msgs/JointState` | joint positions of robot2 |

Every frame of robot2 has the prefix `robot2/` (`robot2/world`,
`robot2/base_link`, `robot2/tool0`, `robot2/ee_automata_tcp`, ...), so they
never mix with the frames of robot1, which have the same names without prefix.
The joint names in `/robot2/joint_states` and the link names in the URDF have
no prefix.

## How it works

`ur_automata_bringup domain_bridge.launch.py`, included by the one-command
launcher, starts:

- a second `robot_state_publisher` in the namespace `robot2` with
  `frame_prefix: robot2/`: it reads `/joint_states` and publishes the prefixed
  frames on `/robot2/tf` and `/robot2/tf_static`, in domain 44;
- [`domain_bridge`](https://github.com/ros2/domain_bridge), which copies the
  topics of `config/domain_bridge.yaml` from domain 44 to domain 22.

The domain numbers are in `config/domain_bridge.yaml`; the name `robot2` is in
that file and in `ROBOT_NAME` of the launch file (change both together). After
a change: `colcon build --packages-select ur_automata_bringup`.

Switch it off with `use_domain_bridge:=false`, e.g. when testing in URSim next
to the real cell: otherwise robot1 sees the simulated robot2.

## On the robot1 PC

1. Publish the measured pose of the robot2 base in the robot1 world, once:

   ```bash
   ros2 run tf2_ros static_transform_publisher --x <x> --y <y> --z <z> \
       --yaw <yaw> --pitch 0 --roll 0 --frame-id world --child-frame-id robot2/world
   ```

2. To see robot2 in RViz: a **RobotModel** display with *Description Topic*
   `/robot2/robot_description` and *TF Prefix* `robot2`. The meshes need the
   packages `ur_description` and `ur_automata_description` installed there;
   without them the frames are still visible in the **TF** display.

3. To avoid robot2, its links have to become collision objects in the MoveIt
   planning scene of robot1: seeing the frames is not enough.

## Check

On this PC, with the bring-up running, in a second terminal of the container:

```bash
ros2 topic hz /robot2/tf                                   # about 40 Hz, domain 44
ROS_DOMAIN_ID=22 ros2 topic hz /tf                         # the same, through the bridge
ROS_DOMAIN_ID=22 ros2 run tf2_ros tf2_echo robot2/world robot2/tool0
```

The last command prints the flange position of robot2 as robot1 will see it.

## Limits

- robot2 is blind: if robot1 stands still inside the scan volume, robot2 hits it.
- robot1 knows where robot2 is now, not where it is going.
- This is not a safety function: the safety limits of the two UR controllers
  stay the real protection.
- The two PCs must reach each other on the network (DDS discovery uses multicast).
