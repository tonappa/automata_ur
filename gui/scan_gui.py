#!/usr/bin/env python3
"""Operator GUI of the scan cell. Runs on the host: python3 ~/ur/gui/scan_gui.py
then open http://localhost:8080.

The bring-up runs inside the Docker container (docker exec), MQTT and the
camera app run on the host. Nothing in src/ is changed: the GUI uses the
launch arguments, the pause/start services of scan_tsp_node and its output.
"""
import datetime
import json
import os
import re
import signal
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import yaml

PORT = 8080
CONTAINER = "ur_container"
GUI_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(GUI_DIR)
RECORDINGS_HOST = os.path.join(REPO_DIR, "recordings")
RECORDINGS_CONTAINER = "/home/ros/ur/recordings"
ROS_SETUP = "source /opt/ros/jazzy/setup.bash && source /home/ros/ur/install/setup.bash"
CAMERA_DIR = os.path.expanduser("~/mqtt_client_tutorial")
CAMERA_PYTHON = os.path.expanduser("~/venvs/vimbax/bin/python")
FULL_LOG = os.path.join(REPO_DIR, "log", "scan_gui_launch.log")
TIMES_FILE = os.path.join(GUI_DIR, "scan_times.txt")   # durations of every day of tests
CONFIG_FILE = os.path.join(REPO_DIR, "src/automata_robot/ur_automata_bringup/config/automata_config.yaml")
# The file read by the bring-up: the one in src/ counts only after a build.
BRIDGE_FILE = os.path.join(REPO_DIR, "install/ur_automata_bringup/share/ur_automata_bringup/config/mqtt_bridge.yaml")
SRDF_FILE = os.path.join(REPO_DIR, "src/automata_robot/ur_automata_moveit_config/config/ur_automata.srdf")
LIGHT_TOPIC = "/scan3d/light"
ROBOT_FEED = "/home/ros/ur/gui/robot_feed.py"   # runs in the container
ROBOT_TIMEOUT_S = 2.0   # no joint states for longer: the robot is not drawn
# MQTT topics of the orchestrator and of the HSI subsystem (mqtt_bridge.yaml).
EVENT_TOPIC = "automata/subsystem/robot_second/event"
STATUS_TOPIC = "automata/subsystem/robot_second/status"
HSI_STATUS_TOPIC = "automata/subsystem/imaging_hsi/status"
STATUS_TIMEOUT_S = 5.0   # the robot sends its state every 2 s

ANSI = re.compile(r"\x1b\[[0-9;]*m")
NODE_LINE = re.compile(r"^\[(scan_tsp_node|hsi_node|orchestrator_interface)-\d+\] ?(.*)$")
MOTION_LINE = re.compile(r"^\s*\d+/\d+\s")   # one line per motion: too many for the operator
PHOTO_LINE = re.compile(r"camera pose: \[([^\]]+)\].*\(photo (\d+)/(\d+)\)")
DIED_LINE = re.compile(r"^\[ERROR\] \[(\w+)-\d+\]: process has died \[pid \d+, exit code (-?\d+)")
NODE_ERROR = re.compile(r"^\[(\w+)-\d+\] \[ERROR\] \[[\d.]+\] \[([^\]]+)\]: (.*)$")
BAD_WORDS = re.compile(r"ERROR|Cannot|NOT |not executed|failed|FAILED|INTERRUPTED|missing|ignored|not ready|\[WARN\]")
NAME_OK = re.compile(r"^[A-Za-z0-9_.-]+$")
# Start and end of a measurement in the output of scan_tsp_node and hsi_node.
TIMER_START = re.compile(r"^=== (Photogrammetry|HSI) (?:measurement )?of '(.+)' ===$")
TIMER_END = re.compile(r"^(Photogrammetry|HSI) (?:measurement )?of '.+' (\w+)")
MESH_PATH = re.compile(r"^/mesh/(\w+)/([\w./-]+\.(?:stl|dae))$", re.I)
TIMES_ROW = "%-12s  %-14s  %-12s  %s"   # artefact, photogrammetry, HSI, speed

lock = threading.Lock()
state = {
    "launch": "stopped",      # stopped | running | stopping
    "mode": "",
    "plan": "",
    "paused": False,
    "orchestrator": False,
    "log": [],
    "robot_state": "",        # last state received from the robot, "" = none
    "photo_done": 0,
    "photo_total": 0,
    "waypoints": [],          # poses of the waypoints visited by the plan
    "center": [],             # scan centre (top of the platform disk)
    "platform_mesh": "",      # file in ur_automata_scene/meshes
    "reached": [],            # indices into waypoints
    "scan_ready": False,      # scan_tsp_node waits for an object
    "scan_busy": False,
    "hsi_busy": False,
    "light": None,            # last known state of the scan lights
    "busy": "",               # Reset / Home in progress
    "need_play": False,       # External Control not running: popup in the page
    "program": None,          # External Control running on the robot (None = not known yet)
    "speed": "",              # speed of the bring-up, e.g. "65%"
    "timers": {               # the last duration stays until the next start
        "Photogrammetry": {"artefact": "", "time": "--:--", "running": False, "stopped": False},
        "HSI": {"artefact": "", "time": "--:--", "running": False, "stopped": False},
    },
    "history": "",            # text of TIMES_FILE
    "robot_broker": "",       # broker.host of BRIDGE_FILE, "" = not readable
}
timer_start = {}             # timer name -> time.monotonic() of its start
robots = {}                  # robot name -> model, base and joints, from robot_feed.py
launch_proc = None
camera_proc = None
feed_proc = None
last_status_time = 0.0       # time.time() of the last robot state


def add_log(text, level="info"):
    with lock:
        state["log"].append({"time": time.strftime("%H:%M:%S"), "text": text, "level": level})
        del state["log"][:-300]


def is_running(proc):
    return proc is not None and proc.poll() is None


# --- Durations ------------------------------------------------------------------

def format_time(seconds):
    minutes, seconds = divmod(int(seconds), 60)
    hours, minutes = divmod(minutes, 60)
    if hours > 0:
        return "%d:%02d:%02d" % (hours, minutes, seconds)
    return "%02d:%02d" % (minutes, seconds)


def add_to_history(text, date, name, artefact, result, speed):
    """Returns the text of TIMES_FILE with one more duration. One row per artefact: the HSI
    goes on the row of the photogrammetry of the same artefact, date and speed."""
    lines = text.rstrip().splitlines()
    header = "=== %s ===" % date
    dates = [i for i, line in enumerate(lines) if line.startswith("=== ")]
    if not dates or lines[dates[-1]].strip() != header:
        if lines:
            lines.append("")
        dates.append(len(lines))
        lines += [header, TIMES_ROW % ("Artefact", "Photogrammetry", "HSI", "Speed")]

    if name == "HSI":
        for i in range(len(lines) - 1, dates[-1], -1):
            cells = re.split(r"\s{2,}", lines[i].strip())
            if cells[0] != artefact:
                continue
            if len(cells) == 4 and cells[2] == "-" and cells[3] == speed:
                lines[i] = TIMES_ROW % (artefact, cells[1], result, speed)
                return "\n".join(lines) + "\n"
            break   # the last row of this artefact already has its HSI: new row
        lines.append(TIMES_ROW % (artefact, "-", result, speed))
    else:
        lines.append(TIMES_ROW % (artefact, result, "-", speed))
    return "\n".join(lines) + "\n"


def read_times():
    if not os.path.isfile(TIMES_FILE):
        return ""
    with open(TIMES_FILE, encoding="utf-8") as f:
        return f.read()


def start_timer(name, artefact):
    with lock:
        timer_start[name] = time.monotonic()
        state["timers"][name] = {"artefact": artefact, "time": "00:00", "running": True, "stopped": False}


def end_timer(name, completed):
    """Stops the timer and writes the duration in TIMES_FILE. Nothing to do if it is not running."""
    problem = ""
    with lock:
        timer = state["timers"][name]
        if not timer["running"]:
            return
        result = format_time(time.monotonic() - timer_start[name])
        timer.update(time=result, running=False, stopped=not completed)
        if not completed:
            result += " STOP"
        try:
            # The file is read again: it may have been edited by hand.
            text = add_to_history(read_times(), time.strftime("%Y-%m-%d"), name, timer["artefact"],
                                  result, state["speed"])
            with open(TIMES_FILE + ".tmp", "w", encoding="utf-8") as f:
                f.write(text)
            os.replace(TIMES_FILE + ".tmp", TIMES_FILE)
            state["history"] = text
        except (OSError, ValueError) as e:
            problem = str(e)
    if problem:
        add_log("%s of '%s': %s NOT saved in %s: %s" % (name, timer["artefact"], result, TIMES_FILE, problem), "error")


def stop_timers():
    end_timer("Photogrammetry", False)
    end_timer("HSI", False)


# --- Bring-up -----------------------------------------------------------------

def load_plan_waypoints(path):
    with open(path) as f:
        data = yaml.load(f, Loader=getattr(yaml, "CSafeLoader", yaml.SafeLoader))
    # Camera poses of the motions, as in RViz: plan.waypoints has no rotation about the optical axis.
    poses = [s["camera_pose"] for s in data["segments"] if s["waypoint"] >= 0 and len(s["camera_pose"]) == 7]
    return poses, data["center"]


def mark_photo(pose_text, done, total):
    pose = [float(v) for v in pose_text.split(",")]
    with lock:
        best, best_d = -1, 1e9
        for i, wp in enumerate(state["waypoints"]):
            d = (wp[0] - pose[0]) ** 2 + (wp[1] - pose[1]) ** 2 + (wp[2] - pose[2]) ** 2
            if d < best_d:
                best, best_d = i, d
        if best >= 0 and best not in state["reached"]:
            state["reached"].append(best)
        state["photo_done"] = done
        state["photo_total"] = total


def handle_launch_line(line):
    stopping = state["launch"] == "stopping"

    m = NODE_LINE.match(line)
    if m:
        text = m.group(2).strip()
        if not text or MOTION_LINE.match(m.group(2)):
            return
        if text.startswith("waiting for measure_complete") or text.startswith("photo done"):
            return
        photo = PHOTO_LINE.search(text)
        if photo:
            done, total = int(photo.group(2)), int(photo.group(3))
            mark_photo(photo.group(1), done, total)
            add_log("Photo %d/%d" % (done, total))
            return
        node = m.group(1)
        started = TIMER_START.match(text)
        ended = TIMER_END.match(text)
        if started:
            start_timer(started.group(1), started.group(2))
        if ended:
            end_timer(ended.group(1), ended.group(2) == "completed")
        with lock:
            if node == "scan_tsp_node" and text.startswith("Waiting for the object"):
                state["scan_ready"] = True
            if started and started.group(1) == "Photogrammetry":
                state.update(reached=[], photo_done=0, scan_busy=True, scan_ready=False)
            if ended and ended.group(1) == "Photogrammetry":
                state["scan_busy"] = False
            if started and started.group(1) == "HSI":
                state["hsi_busy"] = True
            if ended and ended.group(1) == "HSI":
                state["hsi_busy"] = False
            if text.startswith("Lights on"):
                state["light"] = True
            if text.startswith("Lights off"):
                state["light"] = False
        add_log(text, "error" if BAD_WORDS.search(text) else "info")
        return

    if line.startswith("[ur_automata_bringup]"):
        add_log(line[len("[ur_automata_bringup]"):].strip())
        return
    if line.startswith("[ERROR] [launch]"):
        add_log(line, "error")
        return
    if stopping:
        return
    m = DIED_LINE.match(line)
    if m:
        if m.group(1) == "scan_tsp_node":
            end_timer("Photogrammetry", False)
        if m.group(1) == "hsi_node":
            end_timer("HSI", False)
        add_log("%s terminated (exit code %s)" % (m.group(1), m.group(2)), "error")
        return
    m = NODE_ERROR.match(line)
    if m and m.group(1) != "rviz2":
        add_log("%s: %s" % (m.group(2), m.group(3)), "error")
        return
    # Lines without a [prefix] come from docker, bash or a Python traceback.
    if line.strip() and not line.startswith("["):
        add_log(line.strip(), "error")


def read_launch_output(proc):
    os.makedirs(os.path.dirname(FULL_LOG), exist_ok=True)
    with open(FULL_LOG, "w") as full:
        for raw in proc.stdout:
            line = ANSI.sub("", raw.rstrip("\n"))
            full.write(line + "\n")
            full.flush()
            handle_launch_line(line)
    proc.wait()
    stop_timers()
    with lock:
        state.update(launch="stopped", paused=False, scan_ready=False, scan_busy=False, hsi_busy=False,
                     light=None, need_play=False, program=None)
    add_log("Bring-up terminated. Full log: " + FULL_LOG)
    if is_running(feed_proc):
        feed_proc.stdin.close()   # robot_feed.py ends with its stdin


def container_running():
    r = subprocess.run(["docker", "inspect", "-f", "{{.State.Running}}", CONTAINER],
                       capture_output=True, text=True)
    return r.stdout.strip() == "true"


def sequence_name(text):
    """File name in recordings/ from what the operator typed: a name or a whole path."""
    name = os.path.basename(str(text).strip())
    if name and not name.endswith(".yaml"):
        name += ".yaml"
    return name


def start_launch(body):
    global launch_proc
    if is_running(launch_proc):
        return {"ok": False, "message": "The bring-up is already running."}

    name = sequence_name(body.get("plan", ""))
    if not name:
        return {"ok": False, "message": "Write the name of the sequence (e.g. scan_tsp_real_bn_1.yaml)."}
    if not NAME_OK.match(name):
        return {"ok": False, "message": "Sequence name not valid: '%s' (allowed: letters, digits, _ . -)." % name}
    mode = body.get("mode")
    if mode not in ("plan", "execute"):
        return {"ok": False, "message": "Mode not valid."}
    speed = min(max(float(body.get("speed", 0.4)), 0.05), 1.0)

    with open(CONFIG_FILE) as f:
        scan = yaml.safe_load(f)["scan"]
    host_path = os.path.join(RECORDINGS_HOST, name)
    waypoints, center = [], scan["center"]
    if mode == "execute":
        if not os.path.isfile(host_path):
            return {"ok": False, "message": "Plan not found: recordings/" + name}
        try:
            waypoints, center = load_plan_waypoints(host_path)
        except (OSError, KeyError, IndexError, TypeError, yaml.YAMLError) as e:
            return {"ok": False, "message": "Cannot read the plan: %s" % e}
    elif os.path.isfile(host_path) and not body.get("overwrite"):
        return {"ok": False, "confirm": True,
                "message": "recordings/%s already exists: overwrite it with the new plan?" % name}

    if not container_running():
        return {"ok": False, "message": "Container %s not running: ./run.sh run" % CONTAINER}

    command = (ROS_SETUP + " && exec ros2 launch ur_automata_bringup ur_automata_bringup.launch.py"
               " mode:=%s plan_file:=%s/%s speed:=%.2f" % (mode, RECORDINGS_CONTAINER, name, speed))
    with lock:
        state.update(launch="running", speed="%d%%" % round(speed * 100), mode=mode, plan=name, paused=False, scan_ready=False,
                     waypoints=waypoints, center=center, platform_mesh=scan["platform_mesh"], reached=[], photo_done=0, photo_total=len(waypoints),
                     need_play=False, program=None)
    launch_proc = subprocess.Popen(
        ["docker", "exec", "-e", "PYTHONUNBUFFERED=1", "-e", "RCUTILS_COLORIZED_OUTPUT=0",
         CONTAINER, "bash", "-c", command],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
    threading.Thread(target=read_launch_output, args=(launch_proc,), daemon=True).start()
    start_robot_feed()
    add_log("Starting the bring-up: %s, %s, speed %.2f" % (mode, name, speed), "ok")
    return {"ok": True}


# --- Robots of the 3D view --------------------------------------------------------

def start_robot_feed():
    global feed_proc
    with lock:
        robots.clear()
    # Low priority: the control loop of the robot runs on this PC.
    feed_proc = subprocess.Popen(
        ["docker", "exec", "-i", CONTAINER, "bash", "-c", ROS_SETUP + " && exec nice -n 10 python3 " + ROBOT_FEED],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
    threading.Thread(target=read_robot_feed, args=(feed_proc,), daemon=True).start()


def read_robot_feed(proc):
    for raw in proc.stdout:
        try:
            handle_feed_message(json.loads(raw))
        except (ValueError, KeyError, TypeError):
            continue
    proc.wait()
    if is_running(launch_proc) and state["launch"] == "running":
        add_log("robot_feed.py ended (exit code %s): robots not shown in the 3D view." % proc.returncode, "error")


def handle_feed_message(msg):
    with lock:
        robot = robots.setdefault(msg["robot"], {"urdf": "", "base": [0, 0, 0, 0, 0, 0, 1], "joints": {}, "time": None})
        if "urdf" in msg:
            robot["urdf"] = msg["urdf"]
        if "base" in msg:
            robot["base"] = msg["base"]
        if "joints" in msg:
            robot["joints"] = msg["joints"]
            robot["time"] = time.monotonic()


def robots_state():
    result = {}
    with lock:
        for name, robot in robots.items():
            if robot["urdf"]:
                live = robot["time"] is not None and time.monotonic() - robot["time"] < ROBOT_TIMEOUT_S
                # urdf_id changes with the model: the page loads it again.
                result[name] = {"urdf_id": str(hash(robot["urdf"])), "base": robot["base"],
                                "joints": robot["joints"], "live": live}
    return result


def read_mesh(package, path):
    """Mesh of a package of the workspace, or of a ROS package of the container. None if missing."""
    if ".." in path:
        return None
    host_path = os.path.join(REPO_DIR, "install", package, "share", package, path)
    if os.path.isfile(host_path):
        with open(host_path, "rb") as f:
            return f.read()
    r = subprocess.run(["docker", "exec", CONTAINER, "cat", "/opt/ros/jazzy/share/%s/%s" % (package, path)],
                       capture_output=True, timeout=20)
    return r.stdout if r.returncode == 0 else None


# --- Commands to the bring-up -----------------------------------------------------

def stop_launch():
    if not is_running(launch_proc):
        return {"ok": False, "message": "The bring-up is not running."}
    with lock:
        state["launch"] = "stopping"
    stop_timers()
    add_log("Stop: stopping the bring-up (Ctrl+C)...")
    # Called directly, not through bash -c, so pkill does not match itself.
    subprocess.run(["docker", "exec", CONTAINER, "pkill", "-INT", "-f", "ros2 launch ur_automata_bringup"],
                   capture_output=True, timeout=10)
    return {"ok": True}


def call_scan_service(service):
    if not is_running(launch_proc) or state["mode"] != "execute":
        return {"ok": False, "message": "No scan bring-up is running."}
    command = ROS_SETUP + " && timeout 10 ros2 service call /scan_tsp_node/%s std_srvs/srv/Trigger" % service
    r = subprocess.run(["docker", "exec", CONTAINER, "bash", "-c", command],
                       capture_output=True, text=True, timeout=30)
    if "success=True" not in r.stdout:
        return {"ok": False, "message": "scan_tsp_node does not answer (still starting?)."}
    with lock:
        state["paused"] = service == "pause"
    if service == "pause":
        add_log("Pause: the robot stops after the current motion.", "ok")
    else:
        add_log("Photogrammetry resumed.", "ok")
    return {"ok": True}


def run_ros(command, timeout):
    """Runs a ROS 2 CLI command inside the container. `timeout` also bounds the inner command."""
    full = ROS_SETUP + " && timeout %d %s" % (timeout, command)
    return subprocess.run(["docker", "exec", CONTAINER, "bash", "-c", full],
                          capture_output=True, text=True, timeout=timeout + 15)


def watch_play():
    """Keeps need_play up to date while an Execute bring-up runs: the popup shows whenever
    the driver reports that External Control is not running on the robot."""
    command = ROS_SETUP + " && timeout 30 ros2 topic echo /io_and_status_controller/robot_program_running std_msgs/msg/Bool"
    while True:
        if not (is_running(launch_proc) and state["launch"] == "running" and state["mode"] == "execute"):
            time.sleep(1.0)
            continue
        # Restarted every 30 s by `timeout`, so it never outlives the bring-up for long.
        proc = subprocess.Popen(["docker", "exec", CONTAINER, "bash", "-c", command],
                                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        for raw in proc.stdout:
            line = raw.strip()
            if line not in ("data: true", "data: false"):
                continue
            running = line == "data: true"
            missing = not running
            with lock:
                changed = running != state["program"] and state["launch"] == "running"
                if changed:
                    state["program"] = running
                    state["need_play"] = missing
            if changed and missing:
                add_log("Press Play (External Control) on the teach pendant.", "error")
            elif changed:
                add_log("External Control running.", "ok")
        proc.wait()
        time.sleep(1.0)


def wait_for_play():
    """Waits until watch_play() sees External Control running. False if the bring-up stops."""
    while is_running(launch_proc) and state["launch"] == "running":
        if state["program"] is True:
            return True
        time.sleep(0.5)
    return False


def home_goal(pipeline, planner, scaling):
    with open(CONFIG_FILE) as f:
        planning = yaml.safe_load(f)["planning"]
    joints = []
    for gs in ET.parse(SRDF_FILE).getroot().iter("group_state"):
        if gs.get("name") == planning["home_pose_name"]:
            for j in gs.iter("joint"):
                joints.append("{joint_name: %s, position: %s, tolerance_above: 0.001, tolerance_below: 0.001, "
                              "weight: 1.0}" % (j.get("name"), j.get("value")))
    if not joints:
        raise ValueError("pose '%s' missing in the SRDF" % planning["home_pose_name"])
    scaling = scaling * planning["trajectory_scaling_factor"]
    return ("{request: {group_name: %s, num_planning_attempts: 3, allowed_planning_time: 5.0, "
            "max_velocity_scaling_factor: %.3f, max_acceleration_scaling_factor: %.3f, "
            "pipeline_id: %s, planner_id: %s, start_state: {is_diff: true}, "
            "goal_constraints: [{joint_constraints: [%s]}]}, "
            "planning_options: {plan_only: false, replan: false}}"
            % (planning["group"], scaling, scaling, pipeline, planner, ", ".join(joints)))


def move_home(speed):
    add_log("Moving to home...")
    for pipeline, planner in (("pilz_industrial_motion_planner", "PTP"), ("ompl", "RRTConnectkConfigDefault")):
        goal = home_goal(pipeline, planner, speed)
        r = run_ros("ros2 action send_goal /move_action moveit_msgs/action/MoveGroup '%s'" % goal, 90)
        if re.search(r"error_code:\s*val: 1\b", r.stdout):
            add_log("Robot in home.", "ok")
            return True
    add_log("Motion to home failed (Pilz and OMPL).", "error")
    return False


def robot_free():
    return (is_running(launch_proc) and state["launch"] == "running" and state["mode"] == "execute"
            and not state["scan_busy"] and not state["hsi_busy"] and not state["busy"])


def home_worker(speed):
    try:
        if wait_for_play():
            move_home(speed)
    finally:
        with lock:
            state["busy"] = ""


def reset_worker(body):
    try:
        if is_running(launch_proc):
            stop_launch()
            try:
                launch_proc.wait(timeout=60)
            except subprocess.TimeoutExpired:
                add_log("Reset: the bring-up does not stop, reset cancelled.", "error")
                return
        result = start_launch(dict(body, mode="execute"))
        if not result["ok"]:
            add_log("Reset: " + result["message"], "error")
            return
        add_log("Reset: waiting for the scan node...")
        t0 = time.time()
        while not state["scan_ready"]:
            if not is_running(launch_proc) or time.time() - t0 > 180:
                add_log("Reset: the scan node did not start, see the log.", "error")
                return
            time.sleep(0.5)
        if wait_for_play() and move_home(float(body.get("speed", 0.4))):
            add_log("Reset completed: robot in home, waiting for the object.", "ok")
    finally:
        with lock:
            state["busy"] = ""


def start_job(name, target, arg):
    with lock:
        if state["busy"]:
            return {"ok": False, "message": state["busy"] + " already in progress."}
        state["busy"] = name
    threading.Thread(target=target, args=(arg,), daemon=True).start()
    return {"ok": True}


def home(body):
    if not robot_free():
        return {"ok": False, "message": "Home: needs the bring-up in Execute, with no photogrammetry or HSI in progress."}
    return start_job("Home", home_worker, min(max(float(body.get("speed", 0.4)), 0.05), 1.0))


def reset(body):
    if state["scan_busy"] or state["hsi_busy"]:
        add_log("Reset: interrupting the measurement in progress.", "error")
    return start_job("Reset", reset_worker, body)


def set_light(on):
    if not is_running(launch_proc) or state["launch"] != "running":
        return {"ok": False, "message": "Light: needs the bring-up running (ur_io_ros2_manager)."}
    value = "true" if on else "false"
    r = run_ros("ros2 topic pub --once -w 1 %s std_msgs/msg/Bool '{data: %s}'" % (LIGHT_TOPIC, value), 10)
    if r.returncode != 0:
        return {"ok": False, "message": "Light: nobody listens on " + LIGHT_TOPIC}
    with lock:
        state["light"] = on
    add_log("Light switched " + ("on" if on else "off") + " by hand.", "ok")
    return {"ok": True}


# --- Simulated orchestrator (host side) ------------------------------------------

def read_camera_output(proc):
    keep = re.compile(r"broker started|Broker is ready|Successfully connected|stopped|Could not|error", re.I)
    for raw in proc.stdout:
        line = raw.strip()
        if keep.search(line):
            text = line.split(" - ")[-1]
            add_log("Camera: " + text, "error" if re.search(r"error|Could not", text, re.I) else "info")
    proc.wait()
    with lock:
        state["orchestrator"] = False
    add_log("Camera app (test broker) closed.")


def read_robot_broker():
    try:
        with open(BRIDGE_FILE, encoding="utf-8") as f:
            return str(yaml.safe_load(f)["/**/*"]["ros__parameters"]["broker"]["host"])
    except (OSError, yaml.YAMLError, KeyError, TypeError):
        return ""


def set_orchestrator(on):
    global camera_proc
    if on:
        if is_running(camera_proc):
            return {"ok": True}
        if not os.path.isfile(CAMERA_PYTHON) or not os.path.isdir(CAMERA_DIR):
            return {"ok": False, "message": "Camera app not found: %s, %s" % (CAMERA_PYTHON, CAMERA_DIR)}
        camera_proc = subprocess.Popen(
            [CAMERA_PYTHON, "mqtt_client.py", "--test-with-broker"], cwd=CAMERA_DIR,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1,
            env=dict(os.environ, PYTHONUNBUFFERED="1"))
        threading.Thread(target=read_camera_output, args=(camera_proc,), daemon=True).start()
        with lock:
            state["orchestrator"] = True
        add_log("Simulated orchestrator on: camera app with test broker.", "ok")
    elif is_running(camera_proc):
        camera_proc.send_signal(signal.SIGINT)
        try:
            camera_proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            camera_proc.kill()
    return {"ok": True}


def event_message(event, object_id):
    timestamp = datetime.datetime.now(datetime.timezone.utc).isoformat()
    return json.dumps({"event": event, "source": "orchestrator", "timestamp": timestamp,
                       "object_id": object_id}, separators=(",", ":"))


def publish(body):
    name = str(body.get("name", "")).strip()
    if not name:
        return {"ok": False, "message": "Write the name of the artefact."}
    action = body.get("action")
    if action == "scan_start":
        args = ["-t", EVENT_TOPIC, "-q", "1", "-m", event_message("scan_3d", name)]
    elif action == "hsi_start":
        args = ["-t", EVENT_TOPIC, "-q", "1", "-m", event_message("scan_hsi", name)]
    elif action == "hsi_complete":
        args = ["-t", HSI_STATUS_TOPIC, "-m", json.dumps({"state": "measure_complete", "object": name})]
    else:
        return {"ok": False, "message": "Unknown command."}
    r = subprocess.run(["mosquitto_pub"] + args, capture_output=True, text=True, timeout=5)
    if r.returncode != 0:
        return {"ok": False, "message": "mosquitto_pub: " + (r.stderr.strip() or "error")}
    add_log("MQTT %s -> %s" % (args[1], args[-1]), "ok")
    return {"ok": True}


def listen_status():
    global last_status_time
    # Restarted every 2 s: the broker comes and goes with the camera app.
    while True:
        proc = subprocess.Popen(["mosquitto_sub", "-t", STATUS_TOPIC],
                                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        for raw in proc.stdout:
            try:
                robot_state = str(json.loads(raw)["state"])
            except (ValueError, KeyError, TypeError):
                continue
            with lock:
                state["robot_state"] = robot_state
                last_status_time = time.time()
        proc.wait()
        time.sleep(2)


# --- HTTP ------------------------------------------------------------------------

class Handler(BaseHTTPRequestHandler):
    def send_body(self, body, content_type):
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def send_json(self, data):
        self.send_body(json.dumps(data).encode(), "application/json")

    def do_GET(self):
        if self.path == "/api/state":
            robot_broker = read_robot_broker()
            with lock:
                state["robot_broker"] = robot_broker
                if time.time() - last_status_time > STATUS_TIMEOUT_S:
                    state["robot_state"] = ""
                for name, timer in state["timers"].items():
                    if timer["running"]:
                        timer["time"] = format_time(time.monotonic() - timer_start[name])
                self.send_json(state)
            return
        if self.path in ("/", "/index.html"):
            with open(os.path.join(GUI_DIR, "index.html"), "rb") as f:
                self.send_body(f.read(), "text/html; charset=utf-8")
            return
        if self.path == "/api/robots":
            self.send_json(robots_state())
            return
        if self.path.startswith("/urdf/"):
            with lock:
                robot = robots.get(self.path[len("/urdf/"):])
            if robot:
                self.send_body(robot["urdf"].encode(), "text/xml; charset=utf-8")
                return
        mesh = MESH_PATH.match(self.path)
        if mesh:
            body = read_mesh(mesh.group(1), mesh.group(2))
            if body is not None:
                self.send_body(body, "application/octet-stream")
                return
        self.send_error(404)

    def do_POST(self):
        length = int(self.headers.get("Content-Length", 0))
        try:
            body = json.loads(self.rfile.read(length) or b"{}")
        except ValueError:
            body = {}
        try:
            if self.path == "/api/launch":
                result = start_launch(body)
            elif self.path == "/api/stop":
                result = stop_launch()
            elif self.path == "/api/pause":
                result = call_scan_service("pause")
            elif self.path == "/api/resume":
                result = call_scan_service("start")
            elif self.path == "/api/home":
                result = home(body)
            elif self.path == "/api/reset":
                result = reset(body)
            elif self.path == "/api/light":
                result = set_light(bool(body.get("on")))
            elif self.path == "/api/orchestrator":
                result = set_orchestrator(bool(body.get("on")))
            elif self.path == "/api/mqtt":
                result = publish(body)
            else:
                self.send_error(404)
                return
        except Exception as e:   # show the problem in the page instead of a dead request
            result = {"ok": False, "message": "Error: %s" % e}
        self.send_json(result)

    def log_message(self, format, *args):
        pass


def self_check():
    """python3 scan_gui.py --self-check"""
    assert format_time(59.9) == "00:59" and format_time(1079.1) == "17:59" and format_time(3723) == "1:02:03"
    text = add_to_history("", "2026-12-16", "Photogrammetry", "a1", "05:48", "65%")
    text = add_to_history(text, "2026-12-16", "HSI", "a1", "17:59", "65%")
    text = add_to_history(text, "2026-12-17", "Photogrammetry", "a1", "02:31 STOP", "65%")
    text = add_to_history(text, "2026-12-17", "Photogrammetry", "a1", "05:49", "65%")
    text = add_to_history(text, "2026-12-17", "HSI", "a1", "01:00 STOP", "65%")
    text = add_to_history(text, "2026-12-17", "HSI", "a1", "1:02:03", "65%")
    rows = [re.split(r"\s{2,}", line) for line in text.splitlines()]
    title = ["Artefact", "Photogrammetry", "HSI", "Speed"]
    assert rows == [["=== 2026-12-16 ==="], title, ["a1", "05:48", "17:59", "65%"], [""],
                    ["=== 2026-12-17 ==="], title, ["a1", "02:31 STOP", "-", "65%"],
                    ["a1", "05:49", "01:00 STOP", "65%"], ["a1", "-", "1:02:03", "65%"]]
    # Another speed: the HSI does not go on the row of the photogrammetry.
    text = add_to_history(text, "2026-12-17", "Photogrammetry", "a2", "05:00", "65%")
    text = add_to_history(text, "2026-12-17", "HSI", "a2", "16:00", "40%")
    assert [line.split() for line in text.splitlines()[-2:]] == [["a2", "05:00", "-", "65%"], ["a2", "-", "16:00", "40%"]]
    print("self-check ok")


def main():
    try:
        state["history"] = read_times()
    except (OSError, ValueError) as e:
        add_log("Cannot read %s: %s" % (TIMES_FILE, e), "error")
    threading.Thread(target=listen_status, daemon=True).start()
    threading.Thread(target=watch_play, daemon=True).start()
    server = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    server.daemon_threads = True
    print("GUI on http://localhost:%d (Ctrl+C to close: it also stops the bring-up and the camera app)" % PORT)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    if is_running(launch_proc):
        stop_launch()
        try:
            launch_proc.wait(timeout=30)
        except subprocess.TimeoutExpired:
            print("The bring-up did not stop in 30 s: check the container.")
    set_orchestrator(False)


if __name__ == "__main__":
    if "--self-check" in sys.argv:
        self_check()
    else:
        main()
