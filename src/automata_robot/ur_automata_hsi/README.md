# ur_automata_hsi — hyperspectral measurement

After the 3D scan, the orchestrator asks for a hyperspectral (HSI) measurement
of the same object. `hsi_node` moves the HSI sensor above the object, asks the
HSI subsystem for the measurement, waits for it and goes back home. The orchestrator
starts it with a `scan_hsi` event and sees the robot state `scanning_hsi`, then
`ready` (see [docs/mqtt.md](../../../docs/mqtt.md)).

```mermaid
sequenceDiagram
    autonumber
    participant O as Orchestrator
    participant R as Robot (hsi_node)
    participant H as HSI subsystem
    O->>R: event  {"event":"scan_hsi","object_id":"object_1"}
    Note over R: accepted only when ready (in home)
    R->>O: status  {"state":"scanning_hsi"}  (every 2 s)
    Note over R: HSI 30 cm above the plate center, looking down
    R->>H: hsi/commands  acquire object_1, hsi pose
    H-->>R: automata/subsystem/imaging_hsi/status  measure_complete
    Note over R: back to home
    R->>O: status  {"state":"ready"}
```

## Geometry

The HSI is on the same end effector as the camera and looks the same way (Y
axis of the frame). URDF frame `ee_automata_hsi`, on `tool0`:

| frame | x | y (forward) | z (from the flange) |
|---|---|---|---|
| camera `ee_automata_tcp` | 0 | 52 mm | 174.5 mm |
| HSI `ee_automata_hsi` | 0 | 72 mm (+20) | 91 mm (−83.5) |

On it, `ee_automata_hsi_optical` (same origin, rotated −90° about X, viewing
axis = Z) is the frame of the pose sent on `/hsi/acquire` (`hsi.pose_link`).

Measurement pose: the HSI frame `hsi.distance` (0.30 m) above `scan.center`,
the Y axis pointing down at it. The rotation about the vertical axis is free:
the node tries one every 10°, solves the IK starting from `home` (TRAC-IK,
Distance mode), drops the solutions in collision with the scene and keeps the
one with the **smallest joint motion from home**, so the arm only stretches out.
The log prints the chosen rotation and the motion of each joint.

## Rules

- A measurement starts **only from `home`** (within 0.02 rad): otherwise it is
  refused with `hsi <object> ERROR` on `/hsi/done`, so it can never start in
  the middle of a 3D scan. `/hsi/start` and `/hsi/done` are ROS topics used by
  `orchestrator_interface`; they are not bridged to MQTT.
- A start received during a measurement is ignored.
- Motions: Pilz PTP, OMPL if the straight joint line collides. Speed: the
  `speed` argument of the launcher (default 0.4), the same as the scan:
  velocity scaling `trajectory_scaling_factor × speed`, acceleration scaling
  `trajectory_scaling_factor × speed²`, as when the scan slows down its plan.
- The scan lights stay off.
- If a motion fails the robot tries to go back home and reports `ERROR`.
- The wait ends at the first `measure_complete` received on `/hsi/status`
  after the request. The `object` of the message is not compared for now (the
  check is commented out in `hsi_node.cpp`).
- No timeout yet: the robot waits at the pose until `measure_complete` arrives.

## Usage

Started by the one-command launcher (`use_hsi:=true`, the default):

```bash
ros2 launch ur_automata_bringup ur_automata_bringup.launch.py
```

Then, from the host:

```bash
mosquitto_pub -t 'automata/subsystem/robot_second/event' -q 1 -m '{"event":"scan_hsi","source":"orchestrator","object_id":"object_1"}'
# without the HSI subsystem (broker on this PC): answer by hand when the robot is at the pose
mosquitto_pub -t 'automata/subsystem/imaging_hsi/status' -m '{"state": "measure_complete", "object": "object_1"}'
```

Without any answer: `hsi.wait_for_hsi: false` in `automata_config.yaml` (the
robot stays `hsi.wait_s` seconds at the pose and goes back).

On its own, with bring-up, MoveIt and the MQTT bridge already running:

```bash
ros2 launch ur_automata_hsi hsi.launch.py
```

Settings in the `hsi:` section of `automata_config.yaml`; MQTT topics in
`mqtt_bridge.yaml`; message format for the HSI subsystem in
[docs/mqtt.md](../../../docs/mqtt.md).
