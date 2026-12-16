# The spherical scan

[← back to the README](../README.md)

- [How a scan is built](#how-a-scan-is-built)
- [Plan and execute](#plan-and-execute)
- [Waypoints (blue noise)](#waypoints-blue-noise)
- [Scan parameters](#scan-parameters-scan)
- [Line of sight and arm occlusion](#line-of-sight-and-arm-occlusion)
- [Sector order](#sector-order)
- [Collision scene](#collision-scene)
- [Measured results](#measured-results)
- [Implementation notes](#implementation-notes)
- [Settings history](#settings-history)

## How a scan is built

```mermaid
flowchart LR
    A["Waypoints<br/>on the sphere"] --> B["Line-of-sight<br/>filter"]
    B --> C["IK candidates<br/>(TRAC-IK)"]
    C --> D["Visit order<br/>(TSP, OR-Tools)"]
    D --> E["One IK solution<br/>per waypoint (DP)"]
    E --> F["Motions planned<br/>with MoveIt"]
    F --> G[("Plan file<br/>recordings/*.yaml")]
    G --> H["Execute:<br/>check + move + photos"]
```

1. **Waypoints**: points on a sphere centered on the object (`scan.center`,
   `scan.radius`), read from a blue-noise file (see
   [Waypoints](#waypoints-blue-noise)); the camera always points at the center.
2. **Line of sight**: waypoints whose view of the center is blocked by a scene
   object (e.g. the platform stem) are dropped.
3. **IK candidates**: for each waypoint, the arm configurations that reach it
   without collisions and without the arm hiding the platform from the camera.
4. **Visit order**: OR-Tools solves a travelling-salesman problem on the
   waypoints (or the sector order, see `order`).
5. **DP**: a dynamic program picks one configuration per waypoint so that the
   motion takes as little time as possible.
6. **Motion planning**: every segment is planned with MoveIt (Pilz PTP, then
   OMPL when the straight joint line collides); durations are measured and
   steps 4–6 are refined a few times.
7. The best plan is **saved**; the execute mode loads it, checks it and plays it.

## Plan and execute

Both modes are run by `scan_tsp_node`, from the one-command launcher (bring-up
and MoveIt included) or alone with `ur_automata_scan_tsp scan_tsp.launch.py`
when the bring-up already runs in another terminal.

**Plan** — the robot does not move, Play is not needed. The plan starts from the
current pose of the arm, normally `home`. It takes about 10 minutes with the
100 waypoints in use.

```bash
ros2 launch ur_automata_bringup ur_automata_bringup.launch.py mode:=plan \
  plan_file:=/home/ros/ur/recordings/<new name>.yaml          # order:=alternate (default) | tsp | gtsp | sectors
```

Always plan to a **new file** and compare: results change from run to run. In
the summary look at `Candidati: … su N waypoint raggiungibili (… vista coperta,
… irraggiungibili)`, `Tempo della traiettoria` (motion time of the scan) and
`tratti OMPL` (fewer is better). Then Ctrl+C.

| `order` | visit order |
|---|---|
| `alternate` (default) | starts from the sector order, then TSP and DP in turn |
| `tsp` | TSP on the waypoints, then DP |
| `gtsp` | generalized TSP on all IK candidates (order and configuration together) |
| `sectors` | the sector order alone, then DP |

Plan again only when the cell changes: platform, walls, keep-outs, sphere, end
effector, TCP, base pose, calibration, `trajectory_scaling_factor`, the
waypoints or the scan settings.

**Execute** — loads the plan and checks, before moving:

- group, end effector, frame and joint names are the same;
- the scan settings are the same as in the config, and every waypoint is where
  the plan says (1 mm / 1°);
- speed scaling and joint limits are unchanged;
- no scene object is missing, new or moved (1 mm);
- the current robot model puts the camera where the plan says (2 mm / 1°);
- no point of any trajectory collides with the current scene.

If any check fails it lists **all** the reasons (`Piano NON riutilizzabile`)
and exits: plan again. Otherwise it waits for objects on `/scan3d/start`. If
the robot is not in the start pose of the plan, it goes there first (Pilz PTP,
then OMPL). `speed:=` (≤ 1.0) slows the saved motions down without changing
their path: the times are divided by `speed`, so velocities scale with `speed`
and accelerations with `speed²` (at 0.5 a quarter of the planned ones). It is
read once at startup. RViz shows a camera frustum on every waypoint: gray = to
do, green = done.

If a motion is not executed the scan stops and the robot stays where it is: it
does not go back home by itself.

To make another plan the default of the launcher, change `DEFAULT_PLAN_FILE` in
`ur_automata_bringup/launch/ur_automata_bringup.launch.py` and rebuild
`ur_automata_bringup`.

More on the method, the timing of each phase and all the runs:
[`ur_automata_scan_tsp/README.md`](../src/automata_robot/ur_automata_scan_tsp/README.md).

## Waypoints (blue noise)

The waypoints are unit directions from the center, written by a script and read
by the node at every start (`scan.waypoints_file`, required).

Two different files are involved: the **points**
(`ur_automata_bringup/config/scan_waypoints_blue_noise.yaml`, where to look,
written by the script) and the **plan** (`recordings/<name>.yaml`, how to move,
written by `mode:=plan`).

The plan stores its waypoints. Execute compares them with the ones of the
current config and refuses the plan when they differ (e.g.
`waypoint: 140 nel piano, 100 ora`): **execute a plan with the same
`waypoints_file` it was planned with**.

### The layout

100 points: the 2 poles, 18 points on a ring just above the equator, 80 points
spread evenly by repulsion.

1. The poles and the equator ring are fixed.
2. The 80 free points start at random, alternating between the two
   hemispheres.
3. For `ITERATIONS` steps every free point moves away from all the others
   (force `1/d²`, step 0.05 shrinking by 2 % per step) and is put back on the
   unit sphere.
4. A point never crosses the equator: `|z|` stays above 0.1.

The result is uniform without the regular pattern of rings. The seed is fixed
(42): the same settings give the same points.

### New points

1. Keep a copy of the current points: when they change, the plan in use is no
   longer executable with the new file.

   ```bash
   cd ~/ur/src/automata_robot/ur_automata_bringup/config
   cp scan_waypoints_blue_noise.yaml scan_waypoints_blue_noise_backup_<date>.yaml
   ```

2. **Points** (host, it needs `python3-matplotlib` and `python3-yaml`):

   ```bash
   python3 ~/ur/src/automata_robot/ur_automata_scan/scripts/relaxed_blue_noise.py
   ```

   It writes the points file and shows a 3D plot. Settings at the top of the
   script: `TOTAL_POINTS` (100), `EQUATOR_POINTS` (18),
   `EQUATOR_ELEVATION_DEG` (1°), `ITERATIONS` (100). Center and radius of the
   plot come from `automata_config.yaml`.

3. **Config** (`automata_config.yaml`): `waypoints_file` must point to the
   file, as a path in the container.

   ```yaml
   waypoints_file: /home/ros/ur/src/automata_robot/ur_automata_bringup/config/scan_waypoints_blue_noise.yaml
   ```

   The node reads this file from the source folder: after running the script
   again no rebuild is needed, only a new plan.

4. **Plan** (container, robot in `home`, it does not move):

   ```bash
   ros2 launch ur_automata_bringup ur_automata_bringup.launch.py mode:=plan plan_file:=/home/ros/ur/recordings/<new name>.yaml
   ```

5. **Execute**, with the same config, then **Play** on the pendant:

   ```bash
   ros2 launch ur_automata_bringup ur_automata_bringup.launch.py plan_file:=/home/ros/ur/recordings/<new name>.yaml speed:=0.2
   ```

   (with a space before `speed:=`: glued to the file name it becomes part of
   the path and the plan is not found.)

### The plans in the repo

**`scan_tsp_real_bn_261214.yaml`** (2026-12-14, order `alternate`) is the plan
in use and the default of the launcher: 91 of 100 waypoints (4 dropped for
line of sight, 5 with no IK), 94.6 s of motion at speed 1.0, 10 min of
planning. All 92 motions are Pilz PTP, no OMPL segment
(`metrics.ompl_segments: 0`).

`scan_tsp_real_bn_1.yaml` (2026-10-21) has 128 of 140 waypoints and 124.5 s of
motion. Its points are kept in `scan_waypoints_blue_noise_backup261214.yaml`.
It is kept as a reference: it was planned with the scene of October, so
execute refuses it with the current keep-outs even with its own points.

### How the node uses the file

Every direction becomes `center + radius × direction` in
`planning.global_frame` (`world`, the robot base), so the file stays valid when
`center` or `radius` change (plan again). The camera Y axis points at the
center and its X axis is horizontal; the rotation about the optical axis is
searched later (`lock_pitch`). Directions with `z >= 0` go to the upper
hemisphere, the others to the lower one, and `hemisphere` selects which are
used.

**The equator.** `center` is the top face of the disk: from a point exactly on
the equator the line of sight to the center grazes that face and the waypoint
is dropped (`vista coperta da 'platform'`). The script raises the equator ring
by `EQUATOR_ELEVATION_DEG`. Measured with 15 equator points: at 0° 14 of 15
were dropped, at 1° two (azimuth 120° and 144°, stem side), from 2.4° none. A
dropped point cannot be left to the motion planner instead: a waypoint without
a collision-free IK cannot be reached by any motion.

## Scan parameters (`scan:`)

All in `automata_config.yaml`; rebuild `ur_automata_bringup` after a change.

**Geometry**

| parameter | effect |
|---|---|
| `center` | sphere center in `planning.global_frame` (m): top face of the platform disk |
| `radius` | sphere radius (0.25 m). The hardest constraint: larger values quickly push waypoints out of reach |
| `hemisphere` | `upper` \| `lower` \| `full` (upper first) |
| `waypoints_file` | file of unit directions written by `relaxed_blue_noise.py` (see [Waypoints](#waypoints-blue-noise)). Required |

**Camera orientation**

| parameter | effect |
|---|---|
| `lock_pitch` | `true`: TCP X axis horizontal. `false`: free rotation about the optical axis, searched for a valid IK |
| `pitch_search_range_deg`, `pitch_search_step_deg` | range and step of that search (±180° every 15°) |
| `pitch_xparallel_bias` | DP cost per rad of rotation (s): `0` = any rotation is fine; higher values prefer X horizontal |
| `occlusion_check`, `occlusion_disk_radius`, `occlusion_margin` | drop IK solutions where an arm link hides part of the platform disk (sight lines to the center and 24 rim points, against the real arm meshes) |

**IK and planning**

| parameter | effect |
|---|---|
| `enum_ik_timeout` | IK timeout of the candidate enumeration |
| `planners` | planner chain per segment, first success wins: `[pilz_ptp, ompl]` |
| `ompl_algorithm` | OMPL planner: `RRTstar` or `RRTConnect`, the two configured in `ompl_planning.yaml` |
| `planning_time`, `planning_attempts` | time and parallel attempts of one OMPL request |
| `retry_planning_times`, `retry_ompl_algorithm` | retries with more time (and RRTConnect) before a recovery pose |
| `fallback_search`, `fallback_radius_mm` | search a nearby point on the sphere when a waypoint has no IK |
| `sectors`, `sector_offset_deg` | see [Sector order](#sector-order) |

| planner | what it does | when it fails |
|---|---|---|
| `pilz_ptp` | straight line in joint space, deterministic, ~10 ms | the line goes through an obstacle |
| `ompl` | sampling-based planner, last resort | RRTstar can miss narrow passages: see the retries |

When the whole chain fails, the segment goes through a recovery pose
(`planning.lower_home_pose_name` for a lower waypoint, then
`planning.home_pose_name`); if that fails too the waypoint is skipped.

Arcs on the sphere (Pilz CIRC) and STOMP were tried and removed: see
[Settings history](#settings-history).

## Line of sight and arm occlusion

Before the IK search, the segment waypoint → center is cast against the scene
objects. If something is in the way (typically the platform stem, seen from
below) the waypoint is dropped (`vista coperta da '<object>'  <-- SCARTATO`).
Ignored: the object itself, the center marker, the keep-out volumes and hits
within 3 cm of the center. It is a single ray on the optical axis, not the
whole field of view.

`occlusion_check` is different: it drops the IK solutions where the **robot
arm** hides part of the platform disk from the camera.

A waypoint left without any valid configuration is reported as
`nessuna configurazione valida  <-- IRRAGGIUNGIBILE` and stays out of the plan.

## Sector order

With `sectors: 4` each hemisphere is split into 4 azimuth slices, visited one
after the other: upper hemisphere first, then the lower one. Inside a slice
the points are sorted by their distance from the pole; even slices go from the
pole to the equator, odd ones come back, so the end of a slice is close to the
start of the next.

This order has two uses:

- it numbers the waypoints: `wp 30` in the log and in the plan is the 31st
  point of this list;
- it is the starting solution of `order:=alternate` and the whole order of
  `order:=sectors`.

| parameter | effect |
|---|---|
| `sectors` | slices per hemisphere; `0` = the order of the waypoints file |
| `sector_offset_deg` | rotation of the slices (`0` = centered on the robot side, `45` = boundaries on the robot axis) |

The idea comes from the earlier ring layout: walking a ring all the way around
forces the arm to change configuration somewhere behind the object, with a
large swing.

## Collision scene

Published by `ur_automata_scene` when MoveIt starts: 14 objects in the `world`
frame.

| object | content |
|---|---|
| `table` | box 1.5 × 1.5 × 0.10 m, top face 1 mm below the robot base |
| `platform` | mesh `scan.platform_mesh` (`platform02.stl`): the rotating platform, two disks on a stem, standing on the table with `center.z` 0.455 |
| `artefact` | `meshes/ceramic_model.obj`, placed at `scan.center` |
| `support_center` | sphere of radius 1 cm marking the center |
| `keepout_*` | safety volumes around the platform, see below |
| `backwall`, `leftwall`, `rightwall`, `ceiling` | `scan.walls` |

Moving the platform only means changing `scan.center`.

Safety volumes (all in meters, `enabled: false` = off). MoveIt collision checks
are yes/no: the margin has to be an object.

- `keepouts`: cylinders around the stem base, the stem, the disk (≥ 1 cm
  thick), a `riser` cylinder with the same center as the disk and a box around
  the support block. `disk` and `riser` are also placed on the second disk of
  the platform (0.40 m behind `center`, +y); the box covers the block up to
  `margin` above its top (7 mm above the disks). `stem_base` also puts a box
  around the square base under the cylinder, with the margin of the cylinder
  (`(diameter − 0.12) / 2`, 1 cm) on the sides and on top. `ring` is a hollow
  cylinder (32 thin boxes) on the scan disk only, with the same center as the
  `riser`: with `height` = riser height + 1 cm it sticks out 0.5 cm above and
  below it. The keep-outs do not hide the view.
- `walls`: back, left, right walls and a ceiling (`top_z` above the highest
  waypoint plus the end effector; `0` = no wall). Limits: `back_y` ≥ −0.42,
  `right_x` ≥ 0.75.

The farthest point of the sphere is at `|center| + radius` from the base: with
this end effector keep it below ~0.91 m.

Every scene change requires a new plan.

## Measured results

**Real UR5, plan in use** (`scan_tsp_real_bn_261214.yaml`, radius 0.25 m,
calibrated robot, planned values):

| | |
|---|---|
| waypoints reached | 91 / 100 (4 line of sight, 5 no IK) |
| motions | 92, all Pilz PTP |
| OMPL segments, recovery poses | 0, 0 |
| motion time at `speed` 1.0 | 94.6 s (237 s at the default 0.4) |
| joint travel | 187.0 rad |
| planning time | 597 s, 4 rounds |

Motion times do not include the wait for the photos.

Earlier real-robot plans: blue noise with 140 points (2026-10-21) 128 / 140,
124.5 s; rings 4 × 15 (2026-10-09) 79 / 82, and the first full scan on the
real robot completed 79 / 79.

**URSim, comparison of the methods** — UR5 model, full sphere of 82 waypoints
on rings (4 × 15), radius 0.30 m. The first method planned the scan sector by
sector **while moving** and replayed the recording (`scan_sequence_node`,
`scan_replay_node`); it was removed from the repo on 2026-12-14 together with
the ring layout and is in the git history.

| method | reached | motion time | joint travel | OMPL segments |
|---|---|---|---|---|
| first sector method (two calibrations) | 77 / 82 | 129.2 s, 115.0 s | 255.5, 223.8 rad | 3, 5 |
| `scan_tsp_node order:=alternate` (two plans) | 77 / 82 | 90.8 s, 96.4 s | 178.4, 186.8 rad | 1, 2 |

Evolution of the first sector method:

| run | reached | time | swings | elbow path | TCP path | OMPL |
|---|---|---|---|---|---|---|
| rings, joint-distance cost, no walls | 78 / 82 | 163 s | – | – | – | 7 |
| sectors 0°, elbow + TCP cost | 78 / 82 | 143 s | 20 | 20.0 m | 30.8 m | 5 |
| + sectors 45°, walls | 78 / 82 | 163 s | 12 | 14.0 m | 27.2 m | 5 |
| + RRT*, faster DP | 78 / 82 | 137 s | 13 | 11.4 m | 19.9 m | 3 |
| + whole platform visible, TCP on the lens | 77 / 82 | 130 s | 12 | 12.3 m | 17.9 m | 3 |

The very first scan node (removed earlier) reached 72 / 82 in 322 s.

A set-back path (camera backs away, moves, comes back) was tried for the
segments that went to OMPL and is never collision-free in this cell.

Open: a repeated measure of the real cycle time with the plan in use, and the
vibrations of some motions
([troubleshooting](troubleshooting.md#motion-vibrations)).

## Implementation notes

Details of the code worth knowing before changing it.

- **IK seeds**: the 8 TRAC-IK seeds (wrist, elbow, shoulder flipped) are an
  approximation of the 8 UR branches; if all branches must be found for sure,
  use the analytic UR IK instead.
- **Second IK attempt** near the reach limit: 20× longer timeout, also seeded
  from the 8 branches of the start pose (needed with the sector order on the
  far side).
- **Lazy DP**: when a segment turns out blocked, all pairs between the two
  layers are checked at once; checking one pair per iteration ran out of
  iterations and left segments to OMPL.
- **TSP costs** toward the nearest neighbours (`tsp_check_neighbours`) include
  the collision check of the straight line: without it the tour jumps between
  hemispheres through the platform.
- **PTP time estimate**: Pilz samples trajectories every 0.1 s; the node
  compares its estimate with the planned durations.
- **`setWorkspace`** only bounds OMPL sampling, it is not a TCP limit.
- **Collision checks of the execute mode** are done once, when the node
  starts: an obstacle that appears later is not seen. Only robot1, the other
  robot of the cell, is checked before every motion
  ([domain_bridge.md](domain_bridge.md#robot1-as-an-obstacle)).
- **GUI**: `gui/scan_gui.py` parses the Italian log lines of the node
  (`In attesa dell'oggetto`, `(foto k/M)`, `camera pose: [...]`): changing
  them breaks the page.

## Settings history

Why the current values of `automata_config.yaml` were chosen. Measured in
URSim with radius 0.30 m, the full sphere of 82 waypoints on rings and the
first sector method, unless noted.

**Scan center**

| `center` | result |
|---|---|
| `[0.133, 0.40, 0.504]` | farthest point 0.955 m from the base: out of reach |
| `[0.133, 0.35, 0.504]` | 0.927 m, 9 mm out of reach |
| `[0.133, 0.35, 0.470]` | 82 / 82, 140 s, 2290 IK candidates |
| `[0.0, 0.374, 0.470]` | centered on the base axis: 82 / 82 but 181 s, the pan joint turns twice as much |
| `[0.133, 0.365, 0.470]` | 82 / 82, 132 s, 1977 candidates: the low ring gains, the others lose |
| **`[0.133, 0.375, 0.455]`** | 82 / 82, 139 s, 2457 candidates: same distance, flatter and lower sphere → **chosen**. Waypoints 46/47 keep 1–2 candidates (end effector vs forearm) wherever the center is |

Same center, later: 82 / 82, 124 s with the first wall (2026-09-08);
`platform01.stl` 79 / 82, 159 s (wp 38, 54, 60 collide with the platform);
\+ line-of-sight check 78 / 82, 171 s; rerun 2026-09-29 78 / 82, 163 s.

**Wall-mounted robot** (tried and dropped, back to the table): base z 0.455 →
63 / 82, 276 s, the 19 lost all in the lower hemisphere (arm through the disk);
base z 0.50 with the wall in the scene → 82 / 82 enumerated but 80 % of the
segments blocked, scan not run.

**Platform meshes**: `platform02.stl` (2026-10-09) is the earlier `platform01.stl`
with the stem 59 mm shorter, so its feet stand on the table with `center.z`
0.455. `platform01.stl` and `disk.stl` (disk only) had the old reference, 5.9 cm
too high: removed from the repo on 2026-12-14. The simulated platform (a disk
on three legs, `platform_sim`) was removed on the same day.

**Margins and walls**: a keep-out slab on the table (`table_margin`) lost wp 46
(under the disk, robot side) already at 0.02 m: it stayed at 0 and the
parameter was removed. The walls are the arm envelope measured with sectors 4,
offset 45, + 0.10 m; `right_x` raised to 0.76 because the end-effector mesh
reaches x 0.71 at `lower_scan_ready`.

**Planners**: `[pilz_circ, pilz_ptp, stomp, ompl]` took 262 s against 143 s
(arcs slower than lines, 25 CIRC failures on wrist acceleration limits, 5
STOMP timeouts): back to line + OMPL. STOMP, Pilz CIRC and Pilz LIN were
removed from the chain. `RRTstar` replaced `RRTConnect` as OMPL algorithm
(2026-09-29): RRTConnect returned the first random path, up to 2.7 m of elbow
travel; RRTstar uses the whole `planning_time` to shorten it. The retries use
`RRTConnect` because RRTstar found no path to wp 13 (under the platform) in
15 + 30 + 60 s. `ompl_planning.yaml` keeps only these two.

**Collision check step**: `longest_valid_segment_fraction` in
`ompl_planning.yaml` is 0.001 (≈ 1.5°). With 0.01 (≈ 15°) the end effector
moved up to ~20 cm between two checks, a 4 mm disk was missed and move_group
rejected the plan (`ValidateSolution`).

**Pilz Cartesian limits**: with acceleration / deceleration at 2.25 / −5.0
(Setup Assistant defaults) the CIRC arcs on the sphere pushed `shoulder_pan`
and `elbow` to 6.6–7.0 rad/s² against the limit of 5 in `joint_limits.yaml`
and the arc was rejected: `pilz_cartesian_limits.yaml` has 1.5 / −1.5 since
then (PTP does not use them).

**Visit order**: with 4 sectors 4 segments went to OMPL instead of 9 with the
ring order. Tried and dropped on 2026-09-29: a home pose per sector (never
chosen by the DP), per-joint weights with an IK-branch penalty instead of the
Cartesian cost (20 forecast swings vs 13). The DP cost is now the motion time
(see the [package README](../src/automata_robot/ur_automata_scan_tsp/README.md)).

**Waypoint layout**: rings at first (4 × 15, staggered, fewer points near the
poles, 82 waypoints); blue noise with 140 points from 2026-10-21; 100 points
since 2026-12-14, when the ring generation was removed from the code.
