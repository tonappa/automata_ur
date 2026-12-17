#!/usr/bin/env python3
"""Interface between the orchestrator and the cell (docs/mqtt.md).

An event of the orchestrator (JSON) starts the 3D scan or the HSI measurement
through the start topic of scan_tsp_node or hsi_node. The state of the robot
(ready | scanning_3d | scanning_hsi) is published every status_period_s;
nothing is published while the robot is neither ready nor measuring.
"""
import json
import re
import sys
import time

import rclpy
from controller_manager_msgs.msg import ControllerManagerActivity, NamedLifecycleState
from lifecycle_msgs.msg import State
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

READY = "ready"
# Event of the orchestrator -> state published while it runs.
EVENT_STATES = {"scan_3d": "scanning_3d", "scan_hsi": "scanning_hsi"}
# The object id becomes a folder and file name in the camera app.
OBJECT_ID_OK = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]*$")
JOINTS_TIMEOUT_S = 1.0


def parse_event(text):
    """Returns (event, object_id), or (None, reason) when the message is not a valid event."""
    try:
        data = json.loads(text)
    except ValueError:
        return None, "JSON not valid"
    if not isinstance(data, dict):
        return None, "JSON not valid"
    event = data.get("event")
    if event not in EVENT_STATES:
        return None, "unknown event '%s'" % event
    object_id = data.get("object_id")
    if not isinstance(object_id, str) or not OBJECT_ID_OK.match(object_id):
        return None, "object_id not valid '%s' (allowed: letters, digits, _ . -)" % object_id
    return event, object_id


def status_text(state, name):
    return json.dumps({"state": state, "name": name}, separators=(",", ":"))


def in_home(positions, home, tolerance):
    """positions, home: joint name -> rad."""
    for joint, value in home.items():
        if joint not in positions or abs(positions[joint] - value) > tolerance:
            return False
    return True


def is_active(controllers, name):
    """controllers: list of NamedLifecycleState."""
    return any(c.name == name and c.state.id == State.PRIMARY_STATE_ACTIVE for c in controllers)


def log(text):
    print(text, flush=True)


class OrchestratorInterface(Node):
    def __init__(self):
        super().__init__("orchestrator_interface")
        self.name = self.declare_parameter("name", "robot_second").value
        period = self.declare_parameter("status_period_s", 2.0).value
        self.home_tolerance = self.declare_parameter("home_tolerance", 0.02).value   # rad, as hsi_node
        names = self.declare_parameter("home_joint_names", rclpy.Parameter.Type.STRING_ARRAY).value
        values = self.declare_parameter("home_joint_values", rclpy.Parameter.Type.DOUBLE_ARRAY).value
        self.home = dict(zip(names, values))
        event_topic = self.declare_parameter("event_topic", "/orchestrator/event").value
        status_topic = self.declare_parameter("status_topic", "/orchestrator/status").value
        program_topic = self.declare_parameter(
            "program_topic", "/io_and_status_controller/robot_program_running").value
        # The controller used by MoveIt (moveit_controllers.yaml).
        self.controller = self.declare_parameter(
            "motion_controller", "passthrough_trajectory_controller").value
        scan_enabled = self.declare_parameter("scan_enabled", True).value
        scan_start = self.declare_parameter("scan_start_topic", "/scan3d/start").value
        scan_done = self.declare_parameter("scan_done_topic", "/scan3d/done").value
        hsi_enabled = self.declare_parameter("hsi_enabled", True).value
        hsi_start = self.declare_parameter("hsi_start_topic", "/hsi/start").value
        hsi_done = self.declare_parameter("hsi_done_topic", "/hsi/done").value

        self.activity = None          # event in progress: scan_3d | scan_hsi | None
        self.positions = {}           # joint name -> rad
        self.joints_time = 0.0        # time.monotonic() of the last /joint_states
        self.program_running = False  # External Control running on the robot
        self.controller_active = None   # None = not known yet
        self.last_logged = None

        # Only the tasks started by this bring-up: event -> publisher of its start topic.
        self.start_pubs = {}
        if scan_enabled:
            self.start_pubs["scan_3d"] = self.create_publisher(String, scan_start, 10)
            self.create_subscription(String, scan_done, lambda msg: self.on_done("scan_3d", msg), 10)
        if hsi_enabled:
            self.start_pubs["scan_hsi"] = self.create_publisher(String, hsi_start, 10)
            self.create_subscription(String, hsi_done, lambda msg: self.on_done("scan_hsi", msg), 10)

        self.status_pub = self.create_publisher(String, status_topic, 10)
        self.create_subscription(String, event_topic, self.on_event, 10)
        self.create_subscription(JointState, "/joint_states", self.on_joints, qos_profile_sensor_data)
        # The driver publishes this topic latched.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, program_topic, self.on_program, latched)
        self.create_subscription(
            ControllerManagerActivity, "/controller_manager/activity", self.on_controllers, latched)
        self.create_timer(period, self.publish_status)

        log("Orchestrator: events on %s, state of '%s' on %s every %.1f s"
            % (event_topic, self.name, status_topic, period))

    def on_joints(self, msg):
        self.positions = dict(zip(msg.name, msg.position))
        self.joints_time = time.monotonic()

    def on_program(self, msg):
        self.program_running = msg.data

    def on_controllers(self, msg):
        self.controller_active = is_active(msg.controllers, self.controller)

    def not_ready_reason(self):
        """Empty when the robot can start a task right now."""
        for event, pub in self.start_pubs.items():
            if pub.get_subscription_count() == 0:
                return "the node of %s is not waiting" % event
        if not self.program_running:
            return "External Control not running (Play)"
        if self.controller_active is False:
            return "%s not active: stop the program on the robot, restart the bring-up, then Play" % self.controller
        if time.monotonic() - self.joints_time > JOINTS_TIMEOUT_S:
            return "/joint_states missing"
        if not in_home(self.positions, self.home, self.home_tolerance):
            return "robot not in home"
        return ""

    def on_event(self, msg):
        event, detail = parse_event(msg.data)
        if event is None:
            log("Event ignored: %s" % detail)
            return
        if self.activity is not None:
            log("Event %s ignored: %s in progress." % (event, EVENT_STATES[self.activity]))
            return
        if event not in self.start_pubs:
            log("Event %s ignored: not active in this bring-up." % event)
            return
        reason = self.not_ready_reason()
        if reason:
            log("Event %s ignored: robot not ready (%s)." % (event, reason))
            return
        self.activity = event
        log("Event %s: object '%s'" % (event, detail))
        self.start_pubs[event].publish(String(data=detail))
        self.publish_status()

    def on_done(self, event, msg):
        if self.activity != event:
            return
        self.activity = None
        log("End of %s: %s" % (event, msg.data))
        self.publish_status()

    def publish_status(self):
        reason = ""
        if self.activity is not None:
            state = EVENT_STATES[self.activity]
        else:
            reason = self.not_ready_reason()
            state = "" if reason else READY
        if (state, reason) != self.last_logged:
            self.last_logged = (state, reason)
            log("State: %s" % (state or "not ready (%s), no message" % reason))
        if state:
            self.status_pub.publish(String(data=status_text(state, self.name)))


def self_check():
    event = '{"event":"scan_3d","source":"orchestrator","timestamp":"2026-12-02T13:40:35+00:00","object_id":"object_001"}'
    assert parse_event(event) == ("scan_3d", "object_001")
    assert parse_event('{"event":"scan_hsi","object_id":"20261202"}') == ("scan_hsi", "20261202")
    assert parse_event("object_1")[0] is None
    assert parse_event("[1, 2]")[0] is None
    assert parse_event('{"event":"stop","object_id":"a"}')[0] is None
    assert parse_event('{"event":"scan_3d"}')[0] is None
    assert parse_event('{"event":"scan_3d","object_id":7}')[0] is None
    assert parse_event('{"event":"scan_3d","object_id":"../x"}')[0] is None
    assert parse_event('{"event":"scan_3d","object_id":"a; waypoint_1"}')[0] is None
    assert status_text("ready", "robot_second") == '{"state":"ready","name":"robot_second"}'
    home = {"a": 1.0, "b": -2.0}
    assert in_home({"a": 1.01, "b": -2.0, "c": 5.0}, home, 0.02)
    assert not in_home({"a": 1.03, "b": -2.0}, home, 0.02)
    assert not in_home({"a": 1.0}, home, 0.02)
    controllers = [NamedLifecycleState(name="a", state=State(id=State.PRIMARY_STATE_ACTIVE)),
                   NamedLifecycleState(name="b", state=State(id=State.PRIMARY_STATE_INACTIVE))]
    assert is_active(controllers, "a")
    assert not is_active(controllers, "b")
    assert not is_active(controllers, "c")
    print("self-check ok")


def main():
    rclpy.init()
    node = OrchestratorInterface()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    if "--self-check" in sys.argv:
        self_check()
    else:
        main()
