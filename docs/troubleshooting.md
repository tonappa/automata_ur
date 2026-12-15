# Troubleshooting

[← back to the README](../README.md)

## Build

| Symptom | Cause / fix |
|---|---|
| `Could not find ... ros2_control_test_assets` while building `ur_controllers` | tests are built by default: add `-DBUILD_TESTING=OFF` to `colcon build` |
| `OR-Tools not found in /opt/ortools: ur_automata_scan_tsp is not built` | the image is older than the OR-Tools step of the Dockerfile: `./run.sh build`, then a new container |
| I edit `automata_config.yaml` and nothing changes | the launch files read the installed copy: `colcon build --packages-select ur_automata_bringup` + `source install/setup.bash` |
| Deleted files still show up | colcon does not remove installed files: delete `build/<pkg>` and `install/<pkg>` and build again |
| `ros2 control` is not a known command | the CLI is not in the image: `ros2 service call /controller_manager/list_controllers controller_manager_msgs/srv/ListControllers {}` |

## Robot and driver

| Symptom | Cause / fix |
|---|---|
| The driver starts but the robot does not move | **Play** on External Control is missing: press it again after every bring-up restart (or `headless_mode:=true`) |
| `Action client not connected to action server: scaled_joint_trajectory_controller/...` | the controller is not active: check Play, then the controller list (see [real_robot.md](real_robot.md)). The controllers are the ones of the driver (`ur_robot_driver/config/ur_controllers.yaml`) |
| `Controller already loaded, skipping load_controller` then `Failed to configure controller` | the bring-up was started while the previous one was still shutting down: wait a few seconds and start it again |
| External Control does not connect | *Host IP* on the pendant is not the address of this PC (`hostname -I`) |
| `Undefined parameters [ur_type]` from xacro | the URDF must pass `ur_type` to the driver's `ur_ros2_control` macro (driver ≥ upstream e9ac441) |
| `Can't accept new action goals. Controller is not running` | the program on the controller is not running: Play |
| `State tolerances failed ... Position Error: 0.20` then `Aborted due to state tolerance violation` (driver log) | a motion was sent before Play: the robot did not move and the error grew to the 0.2 rad limit. Press Play first (the GUI shows a popup) |
| The robot vibrates during some scan motions | open: see [Motion vibrations](#motion-vibrations) |
| Plausible trajectories but wrong positions | `ur_type` or the calibration differ between driver and MoveIt, or the calibration file is missing on the real robot |
| `ur_calibration` loops on `Stream is invalid` | the driver is older than the `ur_calibration` fix (3.10.0): build the Docker image again with `./run.sh build` |

## URSim

| Symptom | Cause / fix |
|---|---|
| URSim does not start, `URControl` errors | kernel ≥ 6.15: use `./start_ursim_seccomp.sh`, not the official script |
| PolyScope does not show the URCap | the `.jar` must be in `~/.ursim/e-series/urcaps` |
| External Control does not connect | Host IP must be `192.168.56.1` (the `ursim_net` gateway), not `127.0.0.1` |

## Scan

| Symptom | Cause / fix |
|---|---|
| `Piano NON riutilizzabile` and the scan node exits | the cell changed since the plan was made (it lists what): fix it or plan again with `mode:=plan` |
| `waypoint: 140 nel piano, 100 ora` (or `… waypoint in posizione diversa`) | the plan was made with other waypoints: `scan.waypoints_file` must point to the points it was planned with, then rebuild `ur_automata_bringup` ([scan.md](scan.md#waypoints-blue-noise)) |
| `scan_waypoints_file is empty` and the scan node exits | `scan.waypoints_file` is required: set it to the points file |
| `waypoints file ...` and the scan node exits | `scan.waypoints_file` does not exist or is not a `points:` list: path as seen in the container (`/home/ros/ur/...`), run `relaxed_blue_noise.py` again |
| The scan stays on a waypoint | no `measure_complete` from the camera: is the camera app running, `ready` and on the same broker as the bridge (`--broker`)? Was it started before the scan? Watch with `mosquitto_sub -t 'vimbax/#' -v` |
| `Nessuno ascolta su /scan3d/light` and the lights stay off | `ur_io_ros2_manager` is not running, or the topic names in `scan3d.light_topic` and in its `config.yaml` differ |
| An event does nothing | the robot is not `ready` or a task is running: the log of `orchestrator_interface` says `Evento ... ignorato` with the reason (not in `home`, Play not pressed, a node not waiting yet, invalid `object_id`) |
| No state on `automata/subsystem/robot_second/status` | the robot is not ready: see `Stato: non pronto (...)` in the log. After an interrupted scan bring the robot back to `home` (GUI: **Home** or **Reset**) |
| A scan starts by itself when the robot becomes ready | the orchestrator sent the event with the retain flag: clear it with `mosquitto_pub -t 'automata/subsystem/robot_second/event' -r -n` |
| `speed:=` seems ignored, or the plan is not found | a space is missing before `speed:=`: glued to `plan_file` it becomes part of the path |
| `mode:=plan needs plan_file:=...` | intended: give a new file name so the working plan is not overwritten |
| `No kinematics solver instantiated for group ur_manipulator` | a hand-written node did not load `kinematics.yaml` under `robot_description_kinematics` |
| Many waypoints fail IK | `radius` too large or `center` too far from the base |
| Some waypoints are `vista coperta da '...'  <-- SCARTATO` | a scene object hides the center from that waypoint: expected (see [scan.md](scan.md#line-of-sight-and-arm-occlusion)). Equator points at 0° graze the disk: raise `EQUATOR_ELEVATION_DEG` in the script |
| Plan fails with `INVALID_MOTION_PLAN` / `Computed path is not valid` | the path grazes a thin obstacle: lower `longest_valid_segment_fraction` in `ompl_planning.yaml` |
| `Cannot find planning configuration ... kConfigDefault` | the OMPL algorithm is missing from `planner_configs` in `ompl_planning.yaml` |
| Only a generic FAILURE is reported | the real cause is in the move_group log: `ls -t ~/.ros/log/move_group_*.log \| head -1` in the container |

## HSI measurement

| Symptom | Cause / fix |
|---|---|
| `Il robot non e' in 'home' ... misura rifiutata` and `hsi object_1 ERROR` | only with a start sent by hand on `/hsi/start`: the HSI starts only from `home` (within 0.02 rad). Events of the orchestrator are accepted only when the robot is `ready` |
| `Nessuna configurazione senza collisioni a 0.30 m sopra il centro` | no collision-free arm pose above the object: check the scene, `hsi.distance`, and the ceiling `scan.walls.top_z` (a planning limit, not a real obstacle) |
| The robot stays above the object | no `measure_complete` on `automata/subsystem/imaging_hsi/status`: the HSI subsystem is not answering. In the tests answer by hand (see [mqtt.md](mqtt.md#test-by-hand)) or set `hsi.wait_for_hsi: false` |
| `Start HSI ... ignorato: misura in corso` | a measurement is already running: wait for the `ready` state |
| The HSI node does not start | it starts with the scan, after the scene: needs `use_moveit`, `use_scene` and `use_hsi` true |

## Operator GUI

| Symptom | Cause / fix |
|---|---|
| `Scrivi il nome della sequenza` | the field is empty: the grey text is only an example |
| `Nome della sequenza non valido` | spaces or other characters: only letters, digits, `_ . -` |
| The robot is slower than the slider | the speed is read only at **Avvia**: Stop, set the slider, Avvia again. Check also the speed slider on the pendant (100 %) |
| The Play popup never appears | the GUI server is older than the change (restart it), or the bring-up is in Plan mode |
| The 3D view stays empty | Plan mode, or no internet (three.js comes from a CDN) |
| `Container ur_container non avviato` | `./run.sh run` first |
| `Stato robot: nessun messaggio` while the robot is ready, or **Start scan** does nothing | the page uses the broker on this PC, the bridge the broker of the cell: see [gui.md](gui.md) |
| **HSI measure_complete** does nothing | the button still publishes on `hsi/status`: answer with `mosquitto_pub` on `automata/subsystem/imaging_hsi/status` |
| What did the launch print? | `log/scan_gui_launch.log` (overwritten at every Avvia) |

## Motion vibrations

Some motions of the scan vibrate on the real robot. Still open; what is known
(2026-10-22):

- **Not OMPL**: the plan in use (`scan_tsp_real_bn_261214.yaml`) has only
  Pilz PTP motions (`metrics.ompl_segments: 0`), like the earlier
  `scan_tsp_real_bn_1.yaml` where the vibrations were first seen.
- **Not the payload**: payload and center of gravity set on the pendant, no
  change.
- **No timing problem**: no `Overrun` or `fresh data` warnings in the
  `ros2_control_node` logs.
- **Pilz profile**: PTP has trapezoidal velocity profiles with no jerk limit;
  76 of the 92 motions of the plan in use are short and switch from +a to −a
  in one 0.1 s sample (108 of 129 in the earlier plan).
  No jerk limit is active today: `max_jerk` is only in the driver's
  `ur_moveit_config` (not loaded by this workspace), and Pilz ignores it
  anyway; only a Ruckig smoothing step would use it.
- **Driver servoj**: `servoj_gain` 2000 and `servoj_lookahead_time` 0.03 s
  are fixed in the driver's `ur.ros2_control.xacro`. The driver docs say a
  high gain can cause vibrations and a longer lookahead (up to 0.2 s) gives
  smoother motion.

Next steps, in this order:

1. Same plan at half the usual `speed:=` (a quarter of the acceleration). Much
   less vibration → the profile: add Ruckig smoothing with a `max_jerk` in
   `ur_automata_moveit_config/config/joint_limits.yaml` and plan again. Same
   vibration → step 2.
2. Higher `servoj_lookahead_time` (0.1 s) and lower `servoj_gain`, through a
   copy of the driver's `ur_ros2_control` macro in `ur_automata_description`
   (the driver is read-only).
3. If it still vibrates: a slow motion from the pendant alone, to separate
   ROS from the robot or the tool mounting.

## Display

| Symptom | Cause / fix |
|---|---|
| RViz does not open | `xhost +local:docker` (done by `./run.sh run`) and `DISPLAY` set on the host |
| No waypoint markers in RViz | RViz must use `automata.rviz` (the bring-up does) with the **Scan waypoints** display on `/scan_waypoints_markers` |
