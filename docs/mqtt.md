# MQTT interface: camera, HSI and orchestrator

[← back to the README](../README.md)

The robot talks to the outside world over **MQTT**. Inside ROS everything is on
`std_msgs/String` topics; one [`mqtt_client`](https://github.com/ika-rwth-aachen/mqtt_client)
bridge copies them to and from the MQTT broker. The bridge and the
`orchestrator_interface` node are started by `ur_automata_bringup mqtt_bridge.launch.py`,
included by the one-command launcher.

- **Orchestrator**: one event topic (it starts a task) and one status topic
  (what the robot is doing), both under `automata/subsystem/robot_second/`.
- **Devices**: the robot talks directly to the camera (`vimbax/commands`,
  `vimbax/status`) and to the HSI subsystem (`hsi/commands`,
  `automata/subsystem/imaging_hsi/status`).

```mermaid
flowchart LR
    subgraph ROS["ROS 2 (container)"]
        ORCI["orchestrator_interface"]
        SCAN["scan_tsp_node"]
        HSI["hsi_node"]
    end
    BRIDGE["mqtt_client bridge"]
    BRK(("MQTT broker"))
    CAM["Camera app"]
    HSIAPP["HSI subsystem"]
    ORC["Orchestrator"]

    ORCI -- "/scan3d/start · done" --- SCAN
    ORCI -- "/hsi/start · done" --- HSI
    ORCI <-- "/orchestrator/event · status" --> BRIDGE
    SCAN <-- "/scan3d/acquire · status" --> BRIDGE
    HSI <-- "/hsi/acquire · status" --> BRIDGE
    BRIDGE <--> BRK
    ORC <-- "automata/subsystem/robot_second/event · status" --> BRK
    BRK <-- "vimbax/commands · status" --> CAM
    BRK <-- "hsi/commands · automata/subsystem/imaging_hsi/status" --> HSIAPP
```

## Orchestrator: events and robot state

| MQTT topic | ROS topic | Direction | Message |
|---|---|---|---|
| `automata/subsystem/robot_second/event` | `/orchestrator/event` | orchestrator → robot | `{"event":"scan_3d","source":"orchestrator","timestamp":"2026-12-02T13:40:35.382231+00:00","object_id":"object_001"}` |
| `automata/subsystem/robot_second/status` | `/orchestrator/status` | robot → orchestrator | `{"state":"ready","name":"robot_second"}`, every 2 s |

**Events.** `event` is `scan_3d` (3D scan) or `scan_hsi` (HSI measurement);
`object_id` is the name of the object, used in the requests to the camera and
to the HSI subsystem and in the names of the photos. Only these two fields are read.
`object_id` may contain letters, digits, `_`, `.` and `-`, starting with a
letter or a digit.

**States.**

| `state` | Meaning |
|---|---|
| `ready` | the robot waits for an event: it is in `home`, External Control is running and the scan and HSI nodes are waiting for an object |
| `scanning_3d` | from a `scan_3d` event until the robot is back in `home` |
| `scanning_hsi` | from a `scan_hsi` event until the robot is back in `home` |

The state is sent every `orchestrator.status_period_s` (2 s) and at once when
it changes. The end of a task is the return to `ready`: there is no separate
done message.

**No message means not ready.** While the robot is not measuring and cannot
start (bring-up starting, Play not pressed, robot away from `home`, e.g. after
an interrupted scan) nothing is published. The log of `orchestrator_interface`
says why (`Stato: non pronto (...)`).

**Ignored events** (with a line in the log): an event while a task is running,
an event while the robot is not `ready`, an unknown `event`, an invalid
`object_id`, a payload that is not JSON.

```mermaid
sequenceDiagram
    autonumber
    participant O as Orchestrator
    participant R as Robot
    participant C as Camera app
    R->>O: status  {"state":"ready"}  (every 2 s)
    O->>R: event  {"event":"scan_3d","object_id":"object_001"}
    R->>O: status  {"state":"scanning_3d"}  (every 2 s)
    loop every waypoint of the plan
        R->>C: vimbax/commands  acquire object_001, camera pose, waypoint n
        C-->>R: vimbax/status  measure_complete (object_001, waypoint n)
    end
    Note over R: back to home, lights off
    R->>C: vimbax/commands  start_process: object_001
    R->>O: status  {"state":"ready"}
```

The name `robot_second` is `orchestrator.name` in `automata_config.yaml` and is
part of the two MQTT topic names in `mqtt_bridge.yaml`: change both together.

## 3D scan: camera topics and messages

| MQTT topic | ROS topic | Direction | Message |
|---|---|---|---|
| `vimbax/commands` | `/scan3d/acquire` | robot → camera | on every waypoint: `acquire: object_1; camera pose: [x, y, z, qx, qy, qz, qw]; waypoint_5` |
| `vimbax/commands` | `/scan3d/acquire` | robot → camera | at the end of a complete scan: `start_process: object_1` |
| `vimbax/status` | `/scan3d/status` | camera → robot | JSON `{"state": "...", "object": "object_1", "waypoint": 5, "timestamp": ...}` |

- **Camera pose**: position (m) and orientation (quaternion x, y, z, w) of
  `ee_optical_frame` (camera optical frame, optical axis **Z**) in the `world`
  frame, read from the robot when it stops on the waypoint.
- **Exposure**: not sent for now (`exposure_us` is commented out in
  `scan_tsp_node.cpp`): the camera app uses its own setting.
- **Waypoint number**: 1 at the north pole … N at the south pole, from the top
  down, counterclockwise from +X at the same height, counting only the
  waypoints of the plan. The robot visits them in the planned order, so the numbers arrive out
  of order.
- **start_process**: sent once, after the last photo and the return to `home`,
  right before the robot is `ready` again: the camera app processes the photos
  of that object in the background. Not sent when the scan is interrupted. The
  robot does not wait for an answer.
- **Camera states**: `initializing`, `ready`, `measuring`, `measure_complete`,
  `error`. The robot moves on when it receives `measure_complete` with **its**
  object and waypoint; older messages are ignored.

## HSI measurement: topics and messages

| MQTT topic | ROS topic | Direction | Message |
|---|---|---|---|
| `hsi/commands` | `/hsi/acquire` | robot → HSI | `acquire: object_1; hsi pose: [x, y, z, qx, qy, qz, qw]` |
| `automata/subsystem/imaging_hsi/status` | `/hsi/status` | HSI → robot | JSON with at least `"state"`, e.g. `{"state": "measure_complete", "object": "object_1"}` |

- **HSI pose**: frame `ee_automata_hsi_optical` (`hsi.pose_link`) in `world`
  (m, quaternion x, y, z, w), viewing axis = Z. It is 30 cm above the plate center, looking down.
- The measurement starts **only with the robot in `home`**: the robot is
  `ready` only there, and an event received elsewhere is ignored.

- **End of the wait**: the robot goes back home at the first message with
  `"state": "measure_complete"` received after its request. The `object` field
  is not compared for now (the check is commented out in `hsi_node.cpp`);
  messages received before the request do not count.
- The run with the real HSI subsystem on this topic is still to be done.

**For the HSI developers** — subscribe to `hsi/commands`; on an `acquire`
message move from `ready` to `measuring`, measure, publish a JSON status with
`"state": "measure_complete"` on `automata/subsystem/imaging_hsi/status`, then
go back to `ready`. Commands received outside `ready` can be ignored.

## Rules for the orchestrator

- Send events **without the retain flag**. A retained event would be delivered
  again every time the bridge reconnects and would start a task nobody asked for.
- One task at a time: send an event only while the robot is `ready`. An event
  received in any other moment is ignored.
- A task has ended when the state goes back to `ready`. If no state arrives for
  more than a few seconds the robot is not available.

## Broker

The broker address is `broker.host` in
[`mqtt_bridge.yaml`](../src/automata_robot/ur_automata_bringup/config/mqtt_bridge.yaml)
(port 1883, no password). After a change rebuild `ur_automata_bringup`.

| `broker.host` | When |
|---|---|
| `192.168.5.21` (current value) | the broker of the cell, shared by the orchestrator, the camera, the HSI subsystem and the other robot |
| `localhost` | tests on this PC alone, with [Eclipse Mosquitto](https://mosquitto.org/) as a service or the test broker of the [GUI](gui.md) |

Mosquitto on this PC:

```bash
sudo apt install mosquitto mosquitto-clients
systemctl status mosquitto
```

> On the broker of the cell do not publish test messages by hand: every
> subsystem reads them.

## Camera app

The camera side is the VimbaX app of
[mqtt_client_tutorial](https://github.com/GDqbrobotics/mqtt_client_tutorial):

```bash
cd ~/mqtt_client_tutorial
~/venvs/vimbax/bin/python applications/VimbaX/vimbax_mqtt_app.py --device sim --measure-duration 0.5        # simulated, broker on this PC
~/venvs/vimbax/bin/python applications/VimbaX/vimbax_mqtt_app.py --device real --broker 192.168.5.21        # Allied Vision camera, broker of the cell
```

Without `--broker` the app connects to `localhost`: it must use the same broker
as the bridge. Start it before the scan: a request sent while the app is off is
lost and the robot stays on that waypoint.

Photos are saved as `measures/<object>/<object>_wp_<n>.jpg` with a `.json` of
metadata (camera pose, waypoint). A new scan of the same object overwrites them.

## Test by hand

With the broker on this PC (`broker.host: localhost`):

```bash
# watch everything
mosquitto_sub -t 'automata/#' -t 'vimbax/#' -t 'hsi/#' -v

# start a scan as the orchestrator (robot ready)
mosquitto_pub -t 'automata/subsystem/robot_second/event' -q 1 -m '{"event":"scan_3d","source":"orchestrator","object_id":"object_1"}'

# answer as the camera (when the camera app is not running), waypoint 5
mosquitto_pub -t 'vimbax/status' -m '{"state": "measure_complete", "object": "object_1", "waypoint": 5}'

# HSI: start (robot ready), then answer as the HSI subsystem when the robot is above the object
mosquitto_pub -t 'automata/subsystem/robot_second/event' -q 1 -m '{"event":"scan_hsi","source":"orchestrator","object_id":"object_1"}'
mosquitto_pub -t 'automata/subsystem/imaging_hsi/status' -m '{"state": "measure_complete", "object": "object_1"}'
```

To run the HSI without any answer set `hsi.wait_for_hsi: false`: the robot
stays `hsi.wait_s` seconds above the object and goes back.

To run the robot without any camera set `scan3d.wait_for_next: false` in
`automata_config.yaml`: it still sends the requests but does not wait.

## Changing topic names

ROS topic names are in the `orchestrator:`, `scan3d:` and `hsi:` sections of
`automata_config.yaml`, MQTT topic names in `mqtt_bridge.yaml`. Change both sides together and rebuild
`ur_automata_bringup`.
