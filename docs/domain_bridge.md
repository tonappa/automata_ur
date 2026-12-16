# TF for the other robot (domain bridge)

[← back to the README](../README.md)

The cell has two robots, each driven by its own PC in its own ROS domain:

| Robot | PC | `ROS_DOMAIN_ID` |
|---|---|---|
| robot1 | the other PC | 22 |
| robot2 (this workspace) | this PC | 44 |

robot2 has the priority of motion: robot1 has to keep clear of it, so it needs
to know where robot2 is. This workspace sends the pose of robot2 to domain 22.
The only thing that comes back is the joint states of robot1, to draw it in our
RViz ([below](#robot1-in-our-rviz)) and to wait when it is in the way
([below](#robot1-as-an-obstacle)).

## What is sent

| Topic in domain 22 | Type | Contents |
|---|---|---|
| `/tf` | `tf2_msgs/TFMessage` | moving frames of robot2, about 40 Hz (at most `PUBLISH_RATE_HZ`, 50) |
| `/tf_static` | `tf2_msgs/TFMessage` | fixed frames of robot2 |
| `/robot2/robot_description` | `std_msgs/String` | URDF of robot2 (calibrated, with the end effector) |
| `/robot2/joint_states` | `sensor_msgs/JointState` | joint positions of robot2, 125 Hz |

Every frame of robot2 has the prefix `robot2/` (`robot2/world`,
`robot2/base_link`, `robot2/tool0`, `robot2/ee_automata_tcp`, ...), and so has
every joint name in `/robot2/joint_states` (`robot2/shoulder_pan_joint`, ...):
they never mix with those of robot1, which have the same names without prefix.
The link and joint names inside the URDF have no prefix.

## How it works

`ur_automata_bringup domain_bridge.launch.py`, included by the one-command
launcher, starts:

- a second `robot_state_publisher` in the namespace `robot2` with
  `frame_prefix: robot2/`: it reads `/joint_states` and publishes the prefixed
  frames on `/robot2/tf` and `/robot2/tf_static`, in domain 44;
- `joint_state_prefix`, which copies `/joint_states` to `/robot2/joint_states`
  with the prefix on the joint names;
- [`domain_bridge`](https://github.com/ros2/domain_bridge), which copies the
  topics of `config/domain_bridge.yaml` from domain 44 to domain 22.

The domain numbers are in `config/domain_bridge.yaml`; the name `robot2` is in
that file and in `ROBOT_NAME` of the launch file (change both together). After
a change: `colcon build --packages-select ur_automata_bringup`.

Switch it off with `use_domain_bridge:=false`, e.g. when testing in URSim next
to the real cell: otherwise robot1 sees the simulated robot2.

## robot1 in our RViz

robot1 is a Dobot CR5. Its PC publishes `/robot1/joint_states` in domain 22 and
the bridge copies it to domain 44. `domain_bridge.launch.py` also starts, in the
namespace `robot1`:

- a `robot_state_publisher` with the CR5 model of `cr5_automata_moveit_config`
  and `frame_prefix: robot1/`: it uses `joint1` ... `joint6` and ignores the
  other joints found on the same topic;
- a static transform `world` -> `robot1/dummy_link`, the base of the CR5:
  `OTHER_ROBOT_BASE_XYZ` in the launch file. It is the inverse of the
  `base_link` -> `robot2/world` joint of the robot1 model: if one is measured
  again, change both.

RViz draws it with the **Robot1 (CR5)** display. With robot1 off there are no
joint states: the display reports missing transforms and its arm is drawn white,
piled up at the origin.

The launch files of `cr5_automata_moveit_config` are not installed on purpose:
they would start a second `move_group` in our domain.

## robot1 as an obstacle

Only with `mode:=execute`. With `mode:=plan` robot1 is ignored, so a plan does
not depend on where robot1 was when it was made.

`robot1_scene_node` (`ur_automata_scene`) puts robot1 in the MoveIt scene: one
object per link (`robot1/Link1`, ...) with the `<collision>` meshes of its URDF,
the same files RViz draws, moved with its TF frames (checked every 0.5 s). The
objects are transparent, or RViz would show robot1 twice: they are listed in the
*Scene Objects* tab of the MotionPlanning panel.

**Scan.** Before every motion, the first one and the return home included,
`scan_tsp_node` takes the current pose of robot1 and checks the whole path of the
motion. If robot1 is closer than `robot1.min_distance` (0.06 m, in
`automata_config.yaml`) to any point of it, the robot waits, with no time limit,
and goes on when the way is free:

```
robot1 sul prossimo movimento (robot1/automata_ee_link a 5.1 cm da wrist_2_link): attendo che vada via...
via libera (14.4 s)
```

The distance is the one at the first point that is too close, not the smallest of
the motion. The check takes about 50 ms per motion. `min_distance: 0` switches off
everything in this section.

**HSI and home from the GUI.** MoveIt plans these motions on the spot, around
robot1 where it is at that moment. They do not wait: without a free path the
motion fails. `min_distance` does not apply to them, only contact does.

**robot1 not publishing.** Never seen: the scan runs without the check and says
so (`robot1 NON visibile`). Stopped later: its last pose is used, with a warning.

robot1 must not be parked in the way during a scan: robot2 would wait forever. The
`home` and `home_gripper` poses of its SRDF are (7 and 8 of the 94 motions of
`scan_tsp_real_bn_r20_v2.yaml`), but they are used only in simulation.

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

3. To avoid robot2, MoveIt of robot1 has to know it: seeing the frames is not
   enough. Two ways:

   - robot2 as collision objects in the planning scene, placed from the TF
     frames;
   - robot2 inside the robot model of the MoveIt configuration, generated with
     the prefix `robot2/` (links `robot2/base_link`, joints
     `robot2/shoulder_pan_joint`, ...), its joints outside the planning group
     and the collisions between the two robots enabled in the SRDF. MoveIt
     takes the pose of its model from the joint values, not from TF: forward
     `/robot2/joint_states` to the `/joint_states` topic of `move_group`.
     Without it robot2 is shown with all joints at zero, lying flat.

## Check

On this PC, with the bring-up running, in a second terminal of the container:

```bash
ros2 topic hz /robot2/tf                                   # about 40 Hz, domain 44
ROS_DOMAIN_ID=22 ros2 topic hz /tf                         # the same, through the bridge
ROS_DOMAIN_ID=22 ros2 run tf2_ros tf2_echo robot2/world robot2/tool0
ROS_DOMAIN_ID=22 ros2 topic echo /robot2/joint_states --once   # names robot2/..._joint
```

The third command prints the flange position of robot2 as robot1 will see it.

robot1, as drawn in our RViz:

```bash
ros2 topic echo /robot1/joint_states --once
ros2 run tf2_ros tf2_echo world robot1/Link6
```

## Limits

- robot2 looks at robot1 only before a motion: if robot1 comes in while the motion
  is running, robot2 does not stop.
- If robot1 stops on the next motion of robot2 and waits for robot2 to leave, both
  stay still: robot1 has to go back.
- Only what is in the URDF of robot1 is checked: its gripper is not there.
- robot1 knows where robot2 is now, not where it is going.
- This is not a safety function: the safety limits of the two UR controllers
  stay the real protection.
- The two PCs must reach each other on the network (DDS discovery uses multicast).
