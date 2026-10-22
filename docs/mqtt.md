# MQTT interface: camera, HSI and orchestrator

[← back to the README](../README.md)

The robot talks to the outside world over **MQTT**. Inside ROS everything is on
`std_msgs/String` topics under `/scan3d/` (3D scan) and `/hsi/` (hyperspectral
measurement); one [`mqtt_client`](https://github.com/ika-rwth-aachen/mqtt_client)
bridge copies them to and from the MQTT broker. The bridge is started by
`ur_automata_bringup mqtt_bridge.launch.py`, included by the one-command
launcher. Every task follows the same pattern: `automata/<task>/start` and
`automata/<task>/done` with the orchestrator, `<device>/commands` and
`<device>/status` with the device app.

```mermaid
flowchart LR
    subgraph ROS["ROS 2 (container)"]
        SCAN["scan_tsp_node"]
    end
    BRIDGE["mqtt_client bridge"]
    BRK(("Mosquitto<br/>localhost:1883"))
    CAM["Camera app"]
    ORC["Orchestrator"]

    SCAN -- "/scan3d/acquire" --> BRIDGE
    BRIDGE -- "/scan3d/status" --> SCAN
    BRIDGE -- "/scan3d/start" --> SCAN
    SCAN -- "/scan3d/done" --> BRIDGE
    BRIDGE <--> BRK
    BRK -- "vimbax/commands" --> CAM
    CAM -- "vimbax/status" --> BRK
    ORC -- "automata/scan3d/start" --> BRK
    BRK -- "automata/scan3d/done" --> ORC
```

## 3D scan: topics and messages

| MQTT topic | ROS topic | Direction | Message |
|---|---|---|---|
| `automata/scan3d/start` | `/scan3d/start` | orchestrator → robot | object name, e.g. `object_1` |
| `vimbax/commands` | `/scan3d/acquire` | robot → camera | `acquire: object_1; camera pose: [x, y, z, qx, qy, qz, qw]; waypoint_5` |
| `vimbax/status` | `/scan3d/status` | camera → robot | JSON `{"state": "...", "object": "object_1", "waypoint": 5, "timestamp": ...}` |
| `automata/scan3d/done` | `/scan3d/done` | robot → orchestrator | `scan3D object_1`, or `scan3D object_1 ERROR` if the scan stopped |

- **Camera pose**: position (m) and orientation (quaternion x, y, z, w) of
  `ee_optical_frame` (camera optical frame, optical axis **Z**) in the `world`
  frame, read from the robot when it stops on the waypoint.
- **Exposure**: not sent for now (`exposure_us` is commented out in
  `scan_tsp_node.cpp`): the camera app uses its own setting.
- **Waypoint number**: 1 at the north pole … N at the south pole, from the top
  down (ring by ring with the rings layout), counterclockwise from +X at the
  same height, counting only the waypoints of the plan. The robot visits them in the planned order, so the numbers arrive out
  of order.
- **Camera states**: `initializing`, `ready`, `measuring`, `measure_complete`,
  `error`. The robot moves on when it receives `measure_complete` with **its**
  object and waypoint; older messages are ignored.
- **done** is sent after the robot is back in `home`, so the object can be
  handled as soon as it arrives.

## HSI measurement: topics and messages

| MQTT topic | ROS topic | Direction | Message |
|---|---|---|---|
| `automata/hsi/start` | `/hsi/start` | orchestrator → robot | object name, e.g. `object_1` |
| `hsi/commands` | `/hsi/acquire` | robot → HSI app | `acquire: object_1; hsi pose: [x, y, z, qx, qy, qz, qw]` |
| `hsi/status` | `/hsi/status` | HSI app → robot | JSON `{"state": "...", "object": "object_1", "timestamp": ...}` |
| `automata/hsi/done` | `/hsi/done` | robot → orchestrator | `hsi object_1`, or `hsi object_1 ERROR` |

- **HSI pose**: frame `ee_automata_hsi_optical` (`hsi.pose_link`) in `world`
  (m, quaternion x, y, z, w), viewing axis = Z. It is 30 cm above the plate center, looking down.
- The measurement starts **only with the robot in `home`** (that is, after the
  `done` of the 3D scan); otherwise the answer is `hsi object_1 ERROR` at once.
- **done** is sent after the robot is back in `home`.

**For the HSI app developers** — the same contract as the VimbaX camera app:
subscribe to `hsi/commands`; on an `acquire` message move from `ready` to
`measuring`, measure, publish `measure_complete` with the same `object` on
`hsi/status`, then go back to `ready`. Commands received outside `ready` can be
ignored. A JSON status with at least `state` and `object` is enough.

## Rules for the orchestrator

- Send `start` **without the retain flag**. A retained start would be delivered
  again every time the bridge reconnects and would start a scan nobody asked for.
- One task at a time: send a new `start` (scan or HSI) only after the `done` of
  the previous one. A start of the same task during a run is ignored; an HSI
  start away from `home` is refused.
- Object names must not be only a number or `true`/`false`: the bridge would
  turn them into Int32/Bool and the robot would not receive them.

## Broker

[Eclipse Mosquitto](https://mosquitto.org/) on the host, installed as a
service (listens on `localhost:1883`, no password):

```bash
sudo apt install mosquitto mosquitto-clients
systemctl status mosquitto
```

The broker address is `broker.host` in
[`mqtt_bridge.yaml`](../src/automata_robot/ur_automata_bringup/config/mqtt_bridge.yaml).
If the camera or the orchestrator run on another PC, add a network listener to
Mosquitto (`/etc/mosquitto/conf.d/`) and point them to this PC.

## Camera app

The camera side is the VimbaX app of
[mqtt_client_tutorial](https://github.com/GDqbrobotics/mqtt_client_tutorial):

```bash
cd ~/mqtt_client_tutorial
~/venvs/vimbax/bin/python applications/VimbaX/vimbax_mqtt_app.py --device sim --measure-duration 0.5   # simulated
~/venvs/vimbax/bin/python applications/VimbaX/vimbax_mqtt_app.py --device real                        # Allied Vision camera
```

Photos are saved as `measures/<object>/<object>_wp_<n>.jpg` with a `.json` of
metadata (camera pose, waypoint). A new scan of the same object overwrites them.

## Test by hand

```bash
# watch everything
mosquitto_sub -t 'automata/scan3d/#' -t 'vimbax/#' -v

# start a scan as the orchestrator
mosquitto_pub -t 'automata/scan3d/start' -q 1 -m 'object_1'

# answer as the camera (when the camera app is not running), waypoint 5
mosquitto_pub -t 'vimbax/status' -m '{"state": "measure_complete", "object": "object_1", "waypoint": 5}'

# HSI: start, then answer as the HSI app when the robot is above the object
mosquitto_pub -t 'automata/hsi/start' -q 1 -m 'object_1'
mosquitto_pub -t 'hsi/status' -m '{"state": "measure_complete", "object": "object_1"}'
```

To run the HSI without any answer set `hsi.wait_for_hsi: false`: the robot
stays `hsi.wait_s` seconds above the object and goes back.

To run the robot without any camera set `scan3d.wait_for_next: false` in
`automata_config.yaml`: it still sends the requests but does not wait.

## Changing topic names

ROS topic names are in the `scan3d:` and `hsi:` sections of
`automata_config.yaml`, MQTT topic names in `mqtt_bridge.yaml`. Change both sides together and rebuild
`ur_automata_bringup`.
