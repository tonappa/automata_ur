# Simulation with URSim

[← back to the README](../README.md)

URSim is the official Universal Robots simulator: a complete PolyScope
controller in its own Docker container. There is no physics of the environment,
but programs, External Control and safety behave as on the real robot. It is the
safest way to try the whole cell.

## 1. Start URSim (host, not in the ROS container)

```bash
cd ~/automata_ur      # the repo folder
./start_ursim_seccomp.sh
```

The script:

- downloads the *External Control* URCap (`.jar`) into `~/.ursim/e-series/urcaps`;
- creates the Docker network `ursim_net` (`192.168.56.0/24`, gateway `192.168.56.1`);
- starts `universalrobots/ursim_e-series:5.25.1` with the fixed IP **192.168.56.101**;
- keeps programs and settings in `~/.ursim/e-series`;
- uses `--security-opt seccomp=unconfined`: needed on Linux kernels ≥ 6.15,
  where the official `start_ursim.sh` fails (`URControl` gets ENOSYS on `socket()`).

PolyScope: **http://localhost:6080** in a browser (or VNC on `localhost:5900`).
Ctrl+C in this terminal stops and removes the simulator.

## 2. Prepare PolyScope (once)

1. *Power on* → *Start* → *OK* (the arm must show `RUNNING`).
2. *Installation* → *URCaps* → **External Control**: *Host IP* `192.168.56.1`
   (the gateway of `ursim_net`), *Custom port* `50002`.
3. *Program* → add the **External Control** node and save the program.

## 3. Point the cell to URSim

In `automata_config.yaml`:

```yaml
robot:
  ip: 192.168.56.101
  calibration_file: ""
```

To send the events by hand on this PC, also set `broker.host: localhost` in
`mqtt_bridge.yaml` (same folder, see [mqtt.md](mqtt.md#broker)).

```bash
colcon build --packages-select ur_automata_bringup && source install/setup.bash
```

In the commands below `use_domain_bridge:=false` keeps the simulated robot out
of the ROS domain of the other robot of the cell
([domain_bridge.md](domain_bridge.md)). It can be left out when that PC is not
on the network.

## 4. Plan the scan for URSim (once)

The real-robot plan does not fit URSim: the kinematics differ (nominal vs
calibrated) and the execute mode would refuse it. Compute a plan for the
simulator (about 10 minutes with the 100 waypoints, nothing moves, Play not
needed). The plan starts from the current pose, so first bring the arm to
`home`: start the bring-up with `use_scan:=false use_hsi:=false`, press Play,
then RViz → *Planning* → goal state `home` → *Plan & Execute*. Then:

```bash
ros2 launch ur_automata_bringup ur_automata_bringup.launch.py use_domain_bridge:=false mode:=plan plan_file:=/home/ros/ur/recordings/scan_tsp_ursim.yaml
```

## 5. Run

```bash
ros2 launch ur_automata_bringup ur_automata_bringup.launch.py use_domain_bridge:=false plan_file:=/home/ros/ur/recordings/scan_tsp_ursim.yaml
```

Press **Play** in PolyScope, wait for `Stato: ready`, then start a scan with
the `scan_3d` event of the README.

The HSI measurement works in URSim as well and needs no plan: when the robot
is `ready` again send the `scan_hsi` event and answer by hand on
`automata/subsystem/imaging_hsi/status` (see [mqtt.md](mqtt.md#test-by-hand)).

Quick check without scanning: `use_scan:=false`, then in RViz drag the
interactive marker, *Plan*, *Execute*: the arm moves in PolyScope too.

Back to the real robot: restore `robot.ip`, `robot.calibration_file` and
`broker.host`, then rebuild `ur_automata_bringup`.
