# Configuration and launch files

[← back to the README](../README.md)

## The config file

[`src/automata_robot/ur_automata_bringup/config/automata_config.yaml`](../src/automata_robot/ur_automata_bringup/config/automata_config.yaml)
is the only file to edit for a normal setup. Every launch file reads it.

```yaml
robot:
  ip: 192.168.5.97                       # UR controller (URSim: 192.168.56.101)
  type: ur5                              # ur3, ur3e, ur5, ur5e, ur10, ur10e, ur16e
  calibration_file: ur5_calibration.yaml # "" = nominal kinematics (URSim)
  base_xyz: [0.0, 0.0, 0.0]              # base pose in world (m)
  base_rpy: [0.0, 0.0, 0.0]              # (rad)

planning:
  group: ur_manipulator
  global_frame: world
  end_effector_link: ee_automata_tcp     # camera lens center
  trajectory_scaling_factor: 0.4         # speed used when planning
  home_pose_name: home                   # SRDF poses: start and recovery
  lower_home_pose_name: lower_scan_ready
  use_moveit: true                       # defaults of the launch arguments
  use_scene: true
  use_rviz: true

scan:                                    # sphere, waypoints, IK, planners, scene: see scan.md
  center: [0.133, 0.375, 0.455]
  radius: 0.25
  waypoints_file: /home/ros/ur/src/automata_robot/ur_automata_bringup/config/scan_waypoints_blue_noise.yaml   # required
  ...

robot1:                                  # the other robot of the cell: see domain_bridge.md
  min_distance: 0.06                     # m, a scan motion waits if robot1 is closer; 0 = ignored

orchestrator:                            # events in, robot state out: see mqtt.md
  name: robot_second                     # "name" of the status messages, also in the MQTT topic names
  status_period_s: 2.0
  ...

scan3d:                                  # ROS topics of the photo handshake: see mqtt.md
  start_topic: /scan3d/start
  ...
  wait_for_next: true                    # false = do not wait for the camera
  light_topic: /scan3d/light             # scan lights (std_msgs/Bool); "" = no lights

hsi:                                     # hyperspectral measurement: see ur_automata_hsi/README.md
  link: ee_automata_hsi                  # frame moved above scan.center
  pose_link: ee_automata_hsi_optical     # frame of the pose sent on /hsi/acquire
  distance: 0.30                         # m above scan.center
  start_topic: /hsi/start
  ...
  wait_for_hsi: true                     # false = no HSI subsystem, wait wait_s at the pose
```

Notes:

- `home_pose_name` / `lower_home_pose_name` must exist as `group_state` in
  `ur_automata_moveit_config/config/ur_automata.srdf` (`home`, `up`,
  `calibration`, `lower_scan_ready`, `north`, `home_wall`). They are joint values, so they depend on the
  base pose: `home_wall` for a wall-mounted robot.
- `home_wall` holds the arm up along the wall with the forearm over the
  platform: with the base at the origin it would end up under the table.
- `north` puts the camera TCP on the north pole of the scan sphere
  (`scan.radius` above `scan.center`, looking down). It is not used by the
  scan: it is a goal state for RViz (*Planning* → *Goal State* → `north`).
  Its joint values come from the plan in use: update them when `scan.center`
  or `scan.radius` change.
- A non-zero `base_xyz` / `base_rpy` also adds a mounting wall behind the base
  in the scene. Example of a wall mount: `base_xyz: [0.133, -0.25, 0.455]`,
  `base_rpy: [-1.5708, 0, 0]`.
- The positions and settings that were tried, with their results, are in
  [scan.md](scan.md#settings-history).
- The broker address and the MQTT topic names are not in this file: they are
  in `mqtt_bridge.yaml`, in the same folder ([mqtt.md](mqtt.md#broker)).

## Digital I/O and scan lights

`ur_io_ros2_manager` (started with the robot) maps robot digital pins to
`std_msgs/Bool` topics, as listed in
[`src/utils/ur_io_ros2_manager/config/config.yaml`](../src/utils/ur_io_ros2_manager/config/config.yaml):
inputs are published when the pin changes, outputs are set by publishing on
their topic.

```yaml
digital_io:
  - topic_name: /scan3d/light   # scan lights
    io_index: 0                 # standard digital output DO0
    io_type: output
```

`scan_tsp_node` publishes `true` on `scan3d.light_topic` when a start message
arrives (before the robot moves) and `false` when the robot is back in `home`,
right before the scan ends, also when it ends with an error. When the node starts
it switches the lights off, in case a previous scan was stopped with Ctrl+C.
Switch them by hand with
`ros2 topic pub --once /scan3d/light std_msgs/msg/Bool "{data: true}"`.
The topic name must be the same in both files. After a change in `config.yaml`
rebuild `ur_io_ros2_manager` and restart the bring-up.

## The camera TCP and the HSI frame

The end effector is `ee_automata_V3.stl` on `tool0`. The TCP `ee_automata_tcp`
is the **lens center**: `xyz = (0, 0.052, 0.1745)` from `tool0`, optical axis
along its **Y** axis. On it, `ee_optical_frame` (being tested) is the optical
frame of the camera, optical axis along **Z**: its pose goes in the photo
requests (see [mqtt.md](mqtt.md)). The hyperspectral sensor frame `ee_automata_hsi` is at
`xyz = (0, 0.072, 0.091)` from `tool0` (83.5 mm closer to the flange and 20 mm
further forward than the camera), looking along Y too; on it, `ee_automata_hsi_optical`
(rotated −90° about X, viewing axis along **Z**) is the pose sent in the HSI requests. A new end effector means changing both the mesh and this
offset in `ur_automata_description/urdf/ur_automata.urdf.xacro`, then planning
again.

## What to rebuild after a change

Launch files read the **installed** copies, not `src/`.

| you changed | then |
|---|---|
| `automata_config.yaml`, `mqtt_bridge.yaml`, calibration file | `colcon build --packages-select ur_automata_bringup`, restart the launch |
| digital I/O mapping (`ur_io_ros2_manager/config/config.yaml`) | `ur_io_ros2_manager`, restart the bring-up |
| URDF / xacro, end-effector mesh | `ur_automata_description` |
| SRDF, MoveIt configs | `ur_automata_moveit_config` |
| scene code or meshes | `ur_automata_scene` |
| scan code | `ur_automata_scan`, then `ur_automata_scan_tsp` |
| `docker/Dockerfile` | `./run.sh build` on the host, then a new container |

Always `source install/setup.bash` after a build. After deleting files from a
package, also remove `build/<package>` and `install/<package>`: colcon does not
delete old installed files.

The UR driver is not built here: it comes from the `ros-jazzy-ur` packages of
the image. `./run.sh build` can update every ROS package of the image: after
it, build the whole workspace from scratch (`rm -rf build install`, then the
full build), or nodes compiled against the old libraries may not start.

Full build:

```bash
colcon build --cmake-args -DCMAKE_CXX_FLAGS="-w" -DBUILD_TESTING=OFF --executor sequential
```

`-DBUILD_TESTING=OFF` skips the unit tests. Those of the scan packages:

```bash
colcon build --packages-select ur_automata_scan ur_automata_scan_tsp --cmake-args -DCMAKE_CXX_FLAGS="-w" -DBUILD_TESTING=ON
colcon test --packages-select ur_automata_scan ur_automata_scan_tsp && colcon test-result --verbose
```

## Launch files

| launch file | starts |
|---|---|
| `ur_automata_bringup ur_automata_bringup.launch.py` | **everything**: robot, MoveIt, scene, RViz, MQTT bridge, domain bridge, scan and HSI |
| `ur_automata_bringup ur_automata_control.launch.py` | robot only: UR driver, controllers, digital I/O (`ur_io_ros2_manager`) |
| `ur_automata_bringup ur_automata_moveit.launch.py` | MoveIt (`move_group`), RViz, collision scene |
| `ur_automata_scene scene.launch.py` | only the node that loads the collision scene (included by the MoveIt launch) |
| `ur_automata_scan_tsp scan_tsp.launch.py` | scan node, when the rest already runs |
| `ur_automata_hsi hsi.launch.py` | HSI node, when the rest already runs |
| `ur_automata_bringup mqtt_bridge.launch.py` | the ROS ↔ MQTT bridge and `orchestrator_interface` (included by the one-command launcher; by hand when the nodes above run on their own, with `use_scan:=false` or `use_hsi:=false` if one of them is not running) |
| `ur_automata_bringup domain_bridge.launch.py` | TF of this robot (frames `robot2/...`) to the ROS domain of the other robot, and robot1 drawn in our RViz: [domain_bridge.md](domain_bridge.md) |
| `ur_automata_scene robot1_scene_node` | robot1 in the MoveIt scene, started by the launcher with `mode:=execute`: [domain_bridge.md](domain_bridge.md#robot1-as-an-obstacle) |
| `ur_automata_moveit_config setup_assistant.launch.py` | MoveIt Setup Assistant, to edit the MoveIt configuration |

### `ur_automata_bringup.launch.py`

| argument | default | |
|---|---|---|
| `use_scan` | `true` | start the scan node when the scene is ready |
| `use_hsi` | `true` | start the HSI node when the scene is ready (`use_scan:=false use_hsi:=false` = robot and MoveIt only) |
| `mode` | `execute` | `execute` = load the plan and wait for objects · `plan` = compute a plan, the robot does not move |
| `plan_file` | `/home/ros/ur/recordings/scan_tsp_real_bn_261214.yaml` | plan to execute, as a full path in the container; **required** with `mode:=plan` (so an existing plan is never overwritten). The default is `DEFAULT_PLAN_FILE` in the launch file |
| `order` | `alternate` | `plan` only: `alternate`, `tsp`, `gtsp`, `sectors` |
| `speed` | `0.4` | scan (`execute`) and HSI: fraction of the planned speed (max 1.0); velocities × speed, accelerations × speed² |
| `use_domain_bridge` | `true` | send the TF of this robot to the other ROS domain, draw robot1 in RViz and wait for it during the scan ([domain_bridge.md](domain_bridge.md)); `false` when testing in URSim next to the real cell |
| `use_moveit`, `use_rviz`, `use_scene` | from the config | scan and HSI need MoveIt and the scene |

The scan and HSI nodes start only when the scene node has finished loading the
collision objects in MoveIt: the scan checks its plan against the scene right
away, the HSI uses it for its collision checks. The MQTT bridge and the
orchestrator interface start with them whenever one of the two is on.

### `ur_automata_control.launch.py`

| argument | default | |
|---|---|---|
| `ur_type`, `robot_ip` | from the config | |
| `kinematics_params_file` | `robot.calibration_file` | also an argument of the MoveIt launch: override both or neither |
| `headless_mode` | `false` | `true` = no External Control program on the pendant |
| `initial_joint_controller` | `scaled_joint_trajectory_controller` | MoveIt expects this one |

`ur_type` and the calibration must be the same for driver and MoveIt, otherwise
the plans are computed on a different robot than the real one.

The controllers are the ones of the driver
(`ur_robot_driver/config/ur_controllers.yaml`): the workspace has no copy of
that file.

### `scan_tsp.launch.py`

`mode`, `order`, `plan_file`, `speed` as above (here `mode` defaults to
`plan`, `speed` to 1.0 and `plan_file` has no default: the node exits with
`plan_file is empty`), plus `tsp_time_limit`,
`refine_iterations`, `blocked_penalty_s`, `tsp_check_neighbours`,
`start_tolerance_rad`: see the
[package README](../src/automata_robot/ur_automata_scan_tsp/README.md).

## Docker

`run.sh` wraps `docker compose`. The names are fixed, whatever the folder the repo was cloned into:

| | value |
|---|---|
| image | `ur_ws:jazzy` |
| container | `ur_container` |
| workspace in the container | `/home/ros/ur` (the repo, mounted) |
| network | `host` (ROS discovery, robot link, MQTT) |
| `ROS_DOMAIN_ID` | `44` |

```bash
./run.sh build     # build the image (cached)
./run.sh rebuild   # rebuild from scratch
./run.sh run       # shell in a new container
./run.sh down      # stop and remove it
```

The container installs nothing at startup: system dependencies go in
`docker/Dockerfile`, then `./run.sh build`.
