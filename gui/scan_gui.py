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
CONFIG_FILE = os.path.join(REPO_DIR, "src/automata_robot/ur_automata_bringup/config/automata_config.yaml")
SRDF_FILE = os.path.join(REPO_DIR, "src/automata_robot/ur_automata_moveit_config/config/ur_automata.srdf")
LIGHT_TOPIC = "/scan3d/light"
# MQTT topics of the orchestrator (mqtt_bridge.yaml).
EVENT_TOPIC = "automata/subsystem/robot_second/event"
STATUS_TOPIC = "automata/subsystem/robot_second/status"
STATUS_TIMEOUT_S = 5.0   # the robot sends its state every 2 s

ANSI = re.compile(r"\x1b\[[0-9;]*m")
NODE_LINE = re.compile(r"^\[(scan_tsp_node|hsi_node|orchestrator_interface)-\d+\] ?(.*)$")
MOTION_LINE = re.compile(r"^\s*\d+/\d+\s")   # one line per motion: too many for the operator
PHOTO_LINE = re.compile(r"camera pose: \[([^\]]+)\].*\(foto (\d+)/(\d+)\)")
DIED_LINE = re.compile(r"^\[ERROR\] \[(\w+)-\d+\]: process has died \[pid \d+, exit code (-?\d+)")
NODE_ERROR = re.compile(r"^\[(\w+)-\d+\] \[ERROR\] \[[\d.]+\] \[([^\]]+)\]: (.*)$")
BAD_WORDS = re.compile(r"ERROR|Impossibile|NON |non eseguit|non riuscit|INTERROTT|assente|ignorat|non pronto|\[WARN\]")
NAME_OK = re.compile(r"^[A-Za-z0-9_.-]+$")

lock = threading.Lock()
state = {
    "launch": "fermo",        # fermo | in esecuzione | in arresto
    "mode": "",
    "plan": "",
    "paused": False,
    "orchestrator": False,
    "log": [],
    "robot_state": "",        # last state received from the robot, "" = none
    "photo_done": 0,
    "photo_total": 0,
    "waypoints": [],          # poses of the waypoints visited by the plan
    "center": [],             # scan center (top of the platform disk)
    "reached": [],            # indices into waypoints
    "scan_ready": False,      # scan_tsp_node waits for an object
    "scan_busy": False,
    "hsi_busy": False,
    "light": None,            # last known state of the scan lights
    "busy": "",               # Reset / Home in progress
    "need_play": False,       # External Control not running: popup in the page
    "program": None,          # External Control running on the robot (None = not known yet)
}
launch_proc = None
camera_proc = None
last_status_time = 0.0       # time.time() of the last robot state


def add_log(text, level="info"):
    with lock:
        state["log"].append({"time": time.strftime("%H:%M:%S"), "text": text, "level": level})
        del state["log"][:-300]


def is_running(proc):
    return proc is not None and proc.poll() is None


# --- Bring-up -----------------------------------------------------------------

def load_plan_waypoints(path):
    with open(path) as f:
        data = yaml.load(f, Loader=getattr(yaml, "CSafeLoader", yaml.SafeLoader))
    plan = data["plan"]
    order = plan.get("visit_order", range(len(plan["waypoints"])))
    return [plan["waypoints"][i] for i in order], data["center"]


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
    stopping = state["launch"] == "in arresto"

    m = NODE_LINE.match(line)
    if m:
        text = m.group(2).strip()
        if not text or MOTION_LINE.match(m.group(2)):
            return
        if text.startswith("attendo measure_complete") or text.startswith("foto fatta"):
            return
        photo = PHOTO_LINE.search(text)
        if photo:
            done, total = int(photo.group(2)), int(photo.group(3))
            mark_photo(photo.group(1), done, total)
            add_log("Foto %d/%d" % (done, total))
            return
        node = m.group(1)
        with lock:
            if node == "scan_tsp_node" and text.startswith("In attesa dell'oggetto"):
                state["scan_ready"] = True
            if text.startswith("=== Scansione"):
                state.update(reached=[], photo_done=0, scan_busy=True, scan_ready=False)
            if text.startswith("Scansione di '"):
                state["scan_busy"] = False
            if text.startswith("=== Misura HSI"):
                state["hsi_busy"] = True
            if text.startswith("Misura HSI di '"):
                state["hsi_busy"] = False
            if text.startswith("Luci accese"):
                state["light"] = True
            if text.startswith("Luci spente"):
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
        add_log("%s terminato (exit code %s)" % (m.group(1), m.group(2)), "error")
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
    with lock:
        state.update(launch="fermo", paused=False, scan_ready=False, scan_busy=False, hsi_busy=False,
                     light=None, need_play=False, program=None)
    add_log("Bring-up terminato. Log completo: " + FULL_LOG)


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
        return {"ok": False, "message": "Il bring-up è già in esecuzione."}

    name = sequence_name(body.get("plan", ""))
    if not name:
        return {"ok": False, "message": "Scrivi il nome della sequenza (es. scan_tsp_real_bn_1.yaml)."}
    if not NAME_OK.match(name):
        return {"ok": False, "message": "Nome della sequenza non valido: '%s' (ammessi lettere, numeri, _ . -)." % name}
    mode = body.get("mode")
    if mode not in ("plan", "execute"):
        return {"ok": False, "message": "Modalità non valida."}
    speed = min(max(float(body.get("speed", 0.4)), 0.05), 1.0)

    host_path = os.path.join(RECORDINGS_HOST, name)
    waypoints, center = [], []
    if mode == "execute":
        if not os.path.isfile(host_path):
            return {"ok": False, "message": "Piano non trovato: recordings/" + name}
        try:
            waypoints, center = load_plan_waypoints(host_path)
        except (OSError, KeyError, IndexError, TypeError, yaml.YAMLError) as e:
            return {"ok": False, "message": "Piano non leggibile: %s" % e}
    elif os.path.isfile(host_path) and not body.get("overwrite"):
        return {"ok": False, "confirm": True,
                "message": "recordings/%s esiste già: sovrascriverlo con il nuovo piano?" % name}

    if not container_running():
        return {"ok": False, "message": "Container %s non avviato: ./run.sh run" % CONTAINER}

    command = (ROS_SETUP + " && exec ros2 launch ur_automata_bringup ur_automata_bringup.launch.py"
               " mode:=%s plan_file:=%s/%s speed:=%.2f" % (mode, RECORDINGS_CONTAINER, name, speed))
    with lock:
        state.update(launch="in esecuzione", mode=mode, plan=name, paused=False, scan_ready=False,
                     waypoints=waypoints, center=center, reached=[], photo_done=0, photo_total=len(waypoints),
                     need_play=False, program=None)
    launch_proc = subprocess.Popen(
        ["docker", "exec", "-e", "PYTHONUNBUFFERED=1", "-e", "RCUTILS_COLORIZED_OUTPUT=0",
         CONTAINER, "bash", "-c", command],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
    threading.Thread(target=read_launch_output, args=(launch_proc,), daemon=True).start()
    add_log("Avvio bring-up: %s, %s, speed %.2f" % (mode, name, speed), "ok")
    return {"ok": True}


def stop_launch():
    if not is_running(launch_proc):
        return {"ok": False, "message": "Il bring-up non è in esecuzione."}
    with lock:
        state["launch"] = "in arresto"
    add_log("Stop: arresto del bring-up (Ctrl+C)...")
    # Called directly, not through bash -c, so pkill does not match itself.
    subprocess.run(["docker", "exec", CONTAINER, "pkill", "-INT", "-f", "ros2 launch ur_automata_bringup"],
                   capture_output=True, timeout=10)
    return {"ok": True}


def call_scan_service(service):
    if not is_running(launch_proc) or state["mode"] != "execute":
        return {"ok": False, "message": "Nessuna scansione in esecuzione."}
    command = ROS_SETUP + " && timeout 10 ros2 service call /scan_tsp_node/%s std_srvs/srv/Trigger" % service
    r = subprocess.run(["docker", "exec", CONTAINER, "bash", "-c", command],
                       capture_output=True, text=True, timeout=30)
    if "success=True" not in r.stdout:
        return {"ok": False, "message": "scan_tsp_node non risponde (ancora in avvio?)."}
    with lock:
        state["paused"] = service == "pause"
    if service == "pause":
        add_log("Pausa: il robot si ferma dopo il movimento in corso.", "ok")
    else:
        add_log("Ripresa della scansione.", "ok")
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
        if not (is_running(launch_proc) and state["launch"] == "in esecuzione" and state["mode"] == "execute"):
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
                changed = running != state["program"] and state["launch"] == "in esecuzione"
                if changed:
                    state["program"] = running
                    state["need_play"] = missing
            if changed and missing:
                add_log("Premere Play (External Control) sul teach pendant.", "error")
            elif changed:
                add_log("External Control in esecuzione.", "ok")
        proc.wait()
        time.sleep(1.0)


def wait_for_play():
    """Waits until watch_play() sees External Control running. False if the bring-up stops."""
    while is_running(launch_proc) and state["launch"] == "in esecuzione":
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
        raise ValueError("posa '%s' assente nello SRDF" % planning["home_pose_name"])
    scaling = scaling * planning["trajectory_scaling_factor"]
    return ("{request: {group_name: %s, num_planning_attempts: 3, allowed_planning_time: 5.0, "
            "max_velocity_scaling_factor: %.3f, max_acceleration_scaling_factor: %.3f, "
            "pipeline_id: %s, planner_id: %s, start_state: {is_diff: true}, "
            "goal_constraints: [{joint_constraints: [%s]}]}, "
            "planning_options: {plan_only: false, replan: false}}"
            % (planning["group"], scaling, scaling, pipeline, planner, ", ".join(joints)))


def move_home(speed):
    add_log("Vado in home...")
    for pipeline, planner in (("pilz_industrial_motion_planner", "PTP"), ("ompl", "RRTConnectkConfigDefault")):
        goal = home_goal(pipeline, planner, speed)
        r = run_ros("ros2 action send_goal /move_action moveit_msgs/action/MoveGroup '%s'" % goal, 90)
        if re.search(r"error_code:\s*val: 1\b", r.stdout):
            add_log("Robot in home.", "ok")
            return True
    add_log("Movimento in home non riuscito (Pilz e OMPL).", "error")
    return False


def robot_free():
    return (is_running(launch_proc) and state["launch"] == "in esecuzione" and state["mode"] == "execute"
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
                add_log("Reset: il bring-up non si ferma, interrotto.", "error")
                return
        result = start_launch(dict(body, mode="execute"))
        if not result["ok"]:
            add_log("Reset: " + result["message"], "error")
            return
        add_log("Reset: attendo che lo scan sia pronto...")
        t0 = time.time()
        while not state["scan_ready"]:
            if not is_running(launch_proc) or time.time() - t0 > 180:
                add_log("Reset: lo scan non è partito, vedere il log.", "error")
                return
            time.sleep(0.5)
        if wait_for_play() and move_home(float(body.get("speed", 0.4))):
            add_log("Reset completato: robot in home, in attesa dell'oggetto.", "ok")
    finally:
        with lock:
            state["busy"] = ""


def start_job(name, target, arg):
    with lock:
        if state["busy"]:
            return {"ok": False, "message": state["busy"] + " già in corso."}
        state["busy"] = name
    threading.Thread(target=target, args=(arg,), daemon=True).start()
    return {"ok": True}


def home(body):
    if not robot_free():
        return {"ok": False, "message": "Home: serve il bring-up in Execute, senza scansione o HSI in corso."}
    return start_job("Home", home_worker, min(max(float(body.get("speed", 0.4)), 0.05), 1.0))


def reset(body):
    if state["scan_busy"] or state["hsi_busy"]:
        add_log("Reset: interrompo la misura in corso.", "error")
    return start_job("Reset", reset_worker, body)


def set_light(on):
    if not is_running(launch_proc) or state["launch"] != "in esecuzione":
        return {"ok": False, "message": "Luce: serve il bring-up acceso (ur_io_ros2_manager)."}
    value = "true" if on else "false"
    r = run_ros("ros2 topic pub --once -w 1 %s std_msgs/msg/Bool '{data: %s}'" % (LIGHT_TOPIC, value), 10)
    if r.returncode != 0:
        return {"ok": False, "message": "Luce: nessuno ascolta su " + LIGHT_TOPIC}
    with lock:
        state["light"] = on
    add_log("Luce " + ("accesa" if on else "spenta") + " a mano.", "ok")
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
    add_log("Camera app (test broker) chiusa.")


def set_orchestrator(on):
    global camera_proc
    if on:
        if is_running(camera_proc):
            return {"ok": True}
        if not os.path.isfile(CAMERA_PYTHON) or not os.path.isdir(CAMERA_DIR):
            return {"ok": False, "message": "Camera app non trovata: %s, %s" % (CAMERA_PYTHON, CAMERA_DIR)}
        camera_proc = subprocess.Popen(
            [CAMERA_PYTHON, "mqtt_client.py", "--test-with-broker"], cwd=CAMERA_DIR,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1,
            env=dict(os.environ, PYTHONUNBUFFERED="1"))
        threading.Thread(target=read_camera_output, args=(camera_proc,), daemon=True).start()
        with lock:
            state["orchestrator"] = True
        add_log("Orchestratore simulato attivo: camera app con test broker.", "ok")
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
        return {"ok": False, "message": "Scrivi il nome dell'artefatto."}
    action = body.get("action")
    if action == "scan_start":
        args = ["-t", EVENT_TOPIC, "-q", "1", "-m", event_message("scan_3d", name)]
    elif action == "hsi_start":
        args = ["-t", EVENT_TOPIC, "-q", "1", "-m", event_message("scan_hsi", name)]
    elif action == "hsi_complete":
        args = ["-t", "hsi/status", "-m", json.dumps({"state": "measure_complete", "object": name})]
    else:
        return {"ok": False, "message": "Comando sconosciuto."}
    r = subprocess.run(["mosquitto_pub"] + args, capture_output=True, text=True, timeout=5)
    if r.returncode != 0:
        return {"ok": False, "message": "mosquitto_pub: " + (r.stderr.strip() or "errore")}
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
    def send_json(self, data):
        body = json.dumps(data).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/api/state":
            with lock:
                if time.time() - last_status_time > STATUS_TIMEOUT_S:
                    state["robot_state"] = ""
                self.send_json(state)
            return
        if self.path in ("/", "/index.html"):
            with open(os.path.join(GUI_DIR, "index.html"), "rb") as f:
                body = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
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
            result = {"ok": False, "message": "Errore: %s" % e}
        self.send_json(result)

    def log_message(self, format, *args):
        pass


def main():
    threading.Thread(target=listen_status, daemon=True).start()
    threading.Thread(target=watch_play, daemon=True).start()
    server = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    server.daemon_threads = True
    print("GUI su http://localhost:%d (Ctrl+C per chiudere: ferma anche bring-up e camera app)" % PORT)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    if is_running(launch_proc):
        stop_launch()
        try:
            launch_proc.wait(timeout=30)
        except subprocess.TimeoutExpired:
            print("Il bring-up non si è fermato in 30 s: controllare il container.")
    set_orchestrator(False)


if __name__ == "__main__":
    main()
