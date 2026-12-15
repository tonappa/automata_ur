# Operator GUI (AUTOMATA SCAN)

[← back to the README](../README.md)

A web page to start the bring-up, follow the scan and simulate the
orchestrator, without typing commands. It runs on the host and drives the
container with `docker exec`; nothing in `src/` depends on it.

```bash
python3 ~/ur/gui/scan_gui.py
```

Then open <http://localhost:8080> (only reachable from this PC). Ctrl+C on the
server also stops the bring-up and the camera app started from the GUI; a
bring-up started by hand in a terminal is not touched.

Host requirements: `python3-yaml`, `mosquitto-clients`, the container
`ur_container` running, internet for the 3D view (three.js from a CDN).

> **Broker.** The orchestrator part of the page (events, robot state) talks to
> a broker on this PC (`localhost:1883`). It works when `broker.host` in
> `mqtt_bridge.yaml` is `localhost` ([mqtt.md](mqtt.md#broker)). With the
> broker of the cell (`192.168.5.21`, the current value) leave **Simulated
> orchestrator** off: the real orchestrator starts the tasks, and the page
> shows `nessun messaggio (non pronto)` even when the robot is ready. The
> bring-up, Play popup, pause, Home, Reset, progress and 3D view do not use
> MQTT and work in both cases.

## Layout

| Column | Contents |
|---|---|
| left | **Bring-up** (sequence, Execute/Plan, speed, buttons, scan light) and **Simulated orchestrator** |
| center | **Scan**: percentage, progress bar, 3D view of the waypoints |
| right | **Log** for the operator (full launch output in `log/scan_gui_launch.log`) |

Below 1250 px of width the log moves under the other cards, below 900 px
everything is in one column.

## Typical run

1. Write the sequence name (a file in `recordings/`, e.g. `scan_tsp_real_bn_261214`;
   `.yaml` is added, a full path is reduced to the file name). The grey text in
   the empty field is only an example.
2. Choose **Execute**, set the speed, press **Avvia**.
3. When the popup **Premi Play sul teach pendant** appears, press Play on the
   External Control program; the popup closes by itself.
4. Wait for `In attesa dell'oggetto` in the log.
5. With the real orchestrator: start the camera app in a terminal (see
   [mqtt.md](mqtt.md#camera-app)); the orchestrator sends the events.
6. With the broker on this PC: switch the **Simulated orchestrator** on (it
   starts the test broker), start the camera app, wait for
   `Stato robot: ready`, write the artifact name, press **Start scan**.
7. When the state is `ready` again: **Start HSI**, then answer for the HSI
   subsystem when the robot is above the object (see **HSI measure_complete**
   below).

## Controls

| Control | What it does |
|---|---|
| Sequence | plan file in `recordings/`: letters, digits, `_ . -` (no spaces) |
| Execute / Plan | `mode:=execute` (the file must exist) or `mode:=plan` (asks before overwriting a file) |
| Speed 5–100 % | `speed:=0.05 … 1.0`, fraction of the planned speed, also for the HSI. **Read only at Avvia**: moving the slider during a run changes nothing until the next start |
| Avvia | `ros2 launch ur_automata_bringup ur_automata_bringup.launch.py mode:=… plan_file:=… speed:=…` in the container |
| Pausa / Riprendi | `/scan_tsp_node/pause` and `/scan_tsp_node/start`: the robot stops after the current motion and resumes from there |
| Stop | SIGINT to the launch in the container (like Ctrl+C) |
| Home | MoveGroup action to the SRDF `home` pose (Pilz PTP, OMPL as fallback) at the slider speed; only when no scan or HSI is running |
| Reset | stop, start again in Execute with the sequence of the field, wait for the scan node, Play popup, then Home. Use it when a run was interrupted with the robot away from home |
| Scan light | `ros2 topic pub --once /scan3d/light std_msgs/msg/Bool` |
| Simulated orchestrator | starts `~/venvs/vimbax/bin/python mqtt_client.py --test-with-broker` in `~/mqtt_client_tutorial`: a test broker on port 1883 and a generic client. It does **not** answer the photo requests: the camera app (`vimbax_mqtt_app.py`) is started by hand |
| Start scan / Start HSI | `mosquitto_pub -q 1` on `automata/subsystem/robot_second/event`: `{"event":"scan_3d"}` / `{"event":"scan_hsi"}` with `source`, `timestamp` (UTC) and the artifact name as `object_id` |
| HSI measure_complete | publishes `{"state": "measure_complete", "object": "<name>"}` on `hsi/status`. **The bridge now reads `automata/subsystem/imaging_hsi/status`, so this button does not reach the robot**: until the GUI is updated, answer with the `mosquitto_pub` command of [mqtt.md](mqtt.md#test-by-hand) |

Under the orchestrator buttons the page shows the last state received on
`automata/subsystem/robot_second/status` (`ready`, `scanning_3d`,
`scanning_hsi`), or `nessun messaggio (non pronto)` when none arrived in the
last 5 s. An event sent while the robot is not `ready` is ignored: the reason
is in the log (`Evento ... ignorato`).

## Play popup

While a bring-up runs in Execute, the server listens to
`/io_and_status_controller/robot_program_running`. When the driver reports
`false` (Play not pressed yet, program stopped on the pendant, protective
stop) the popup is shown in the middle of the page; it disappears when the
value becomes `true`. It appears a few seconds after Avvia, once the driver is
up. Not shown in Plan mode.

## 3D view

One pyramid per waypoint of the plan, in the visit order: apex at the camera
lens, base towards the object (optical axis +Y of `ee_automata_tcp`, the full
waypoint orientation is applied). A pyramid turns green when its photo is
taken (the photo pose is matched to the nearest waypoint). The white disk is
the platform, centered on `scan.center`. Drag to rotate, scroll to zoom.

The rectangle of the base is 4:3 with the long side along X of the TCP, a
guess: the real image orientation of the camera is not checked.
