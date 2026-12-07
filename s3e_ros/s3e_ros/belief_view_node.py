"""A live web page showing the sensor's state estimates against the true state.

Open http://localhost:<port> (port from config/sim.yaml, section belief_view).
It shows:
  - the plan: the mission status, the current (running) action, and every
    action with its bounds, effects, and start/end times relative to the plan's
    start event;
  - per variable, live bars: the probability of each value in the latest frame,
    with the true value and the collapsed (argmax) value marked, or "not
    detected" if absent;
  - per variable, error counters since the current plan was loaded: frames,
    misses (not detected), wrong argmax (collapsed value != truth at capture
    time), and the state updates sent to the monitor;
  - a table of the current state of every variable: true value, the sensor's
    collapsed value, and the last value sent to the monitor;
  - replan counters, from Janeway's violations stream: replans caused by sensor
    error, by a real change in the world, and by anything else.

A replan is counted as **sensor error** when it was triggered by a state update
whose observed value did not match the truth at any time in the last
``replan_lookback`` seconds (a noisy flip).  If the observed value did match the
truth (e.g. after a /sim/disturb), the sensor saw a real change.

Subscribes:
  /eaas/plan           (latched) a fresh plan resets the counters and state.
  /s3e/belief          the sensor's distributions, one message per frame.
  /sim/truth           the simulated world's true state.
  /eaas/state_updates  the changed values the sensor sent to the monitor.
  /eaas/events         telemetry: ``execution`` messages give each event's time.
Reads Janeway's existing GET <janeway_url>/violations stream (SSE).

The page polls GET /snapshot (JSON) a few times a second; the HTTP server and
the violations stream reader run in background threads.
"""

import bisect
import json
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from s3e_ros.belief_view_page import PAGE_HTML
from s3e_ros.config import required
from s3e_ros.estimator import same_value
from s3e_ros.plan_model import parse_state_plan, state_to_monitor_value

# Must match the bridge's latched plan publisher (transient-local).
PLAN_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      reliability=ReliabilityPolicy.RELIABLE)

# How many /sim/truth messages to keep for looking up the truth at a given time
# (truth is published at 10 Hz, so this is about a minute).
TRUTH_HISTORY_LENGTH = 600

# Seconds to wait before reconnecting to Janeway's violations stream.
STREAM_RECONNECT_DELAY = 3.0

# How many replans to list on the page.
REPLAN_LIST_LENGTH = 10


def _new_counters() -> dict:
    return {"frames": 0, "misses": 0, "wrong_argmax": 0, "updates_sent": 0}


def _new_replan_counters() -> dict:
    return {"total": 0, "sensor_error": 0, "real_change": 0, "other": 0}


class BeliefViewNode(Node):
    def __init__(self):
        # Parameters are declared from the YAML config (config/sim.yaml, section
        # belief_view), not in code:
        #   port: HTTP port of the page.
        #   janeway_url: base URL of Janeway, for its GET /violations stream.
        #   replan_lookback: seconds of truth history checked when deciding
        #     whether a replan was caused by sensor error.
        super().__init__("belief_view", automatically_declare_parameters_from_overrides=True)
        self._port = int(required(self, "port"))
        self._janeway_url = str(required(self, "janeway_url")).rstrip("/")
        self._replan_lookback = float(required(self, "replan_lookback"))

        # Shared between the ROS callbacks and the two background threads.
        self._lock = threading.Lock()
        self._truth_times: list = []          # publish times, ascending
        self._truth_states: list = []         # true state at each of those times
        self._latest_frame = None             # latest /s3e/belief, plus truth used
        self._counters_by_variable: dict = {}
        self._collapsed_state: dict = {}      # argmax per variable; absent keeps last
        self._last_sent_state: dict = {}      # last value posted to the monitor
        self._replan_counters = _new_replan_counters()
        self._recent_replans: list = []       # newest first
        self._plan_loaded_at = None
        self._stream_status = "connecting"
        self._plan_start_event = None         # the plan's startEvent (t = 0)
        self._actions_by_start_event: dict = {}
        self._event_times: dict = {}          # {event: execution time}, from telemetry
        self._mission_status = "no plan"

        self.create_subscription(String, "/eaas/plan", self._on_plan, PLAN_QOS)
        self.create_subscription(String, "/s3e/belief", self._on_belief, 10)
        self.create_subscription(String, "/sim/truth", self._on_truth, 10)
        self.create_subscription(String, "/eaas/state_updates", self._on_state_update, 10)
        self.create_subscription(String, "/eaas/events", self._on_event, 10)

        self._http_server = ThreadingHTTPServer(("0.0.0.0", self._port), self._make_handler())
        threading.Thread(target=self._http_server.serve_forever, daemon=True).start()
        threading.Thread(target=self._read_violations_stream, daemon=True).start()
        self.get_logger().info(f"Belief view at http://localhost:{self._port}")

    # ── ROS inputs ────────────────────────────────────────────────────────

    def _on_plan(self, msg: String):
        message = json.loads(msg.data)
        data = message.get("data") or {}
        plan = parse_state_plan(data)
        plan_start_event = (data.get("plan") or {}).get("startEvent")
        if data.get("resume"):
            # Replan or /resume: keep counting and keep the execution times.
            # Started actions the new plan no longer lists stay on the page.
            with self._lock:
                started_actions = {
                    start_event: action
                    for start_event, action in self._actions_by_start_event.items()
                    if start_event in self._event_times
                }
                self._actions_by_start_event = {**started_actions,
                                                **plan.actions_by_start_event}
                self._plan_start_event = plan_start_event or self._plan_start_event
            return
        with self._lock:
            self._plan_start_event = plan_start_event
            self._actions_by_start_event = dict(plan.actions_by_start_event)
            self._event_times = {}
            self._mission_status = "running"
            self._counters_by_variable = {}
            self._latest_frame = None
            # The sensor seeds both from the plan's initial values too.
            self._collapsed_state = dict(plan.initial_state)
            self._last_sent_state = {
                variable: state_to_monitor_value(value)
                for variable, value in plan.initial_state.items()
            }
            self._replan_counters = _new_replan_counters()
            self._recent_replans = []
            self._plan_loaded_at = message.get("timestamp")

    def _on_truth(self, msg: String):
        truth = json.loads(msg.data)
        with self._lock:
            self._truth_times.append(float(truth["time"]))
            self._truth_states.append(truth.get("state") or {})
            if len(self._truth_times) > TRUTH_HISTORY_LENGTH:
                del self._truth_times[0]
                del self._truth_states[0]

    def _truth_at(self, at_time: float):
        """The latest true state published at or before ``at_time`` (caller
        holds the lock)."""
        index = bisect.bisect_right(self._truth_times, at_time) - 1
        return self._truth_states[index] if index >= 0 else None

    def _on_belief(self, msg: String):
        belief = json.loads(msg.data)
        capture_time = float(belief["capture_time"])
        # {variable: [[value, probability], ...] | None}
        probability_distribution = belief.get("probability_distribution") or {}
        with self._lock:
            true_state = self._truth_at(capture_time)
            for variable, pairs in probability_distribution.items():
                counters = self._counters_by_variable.setdefault(variable, _new_counters())
                counters["frames"] += 1
                if pairs is None:
                    counters["misses"] += 1   # absent: collapsed value is kept
                    continue
                argmax_value = max(pairs, key=lambda pair: pair[1])[0]
                self._collapsed_state[variable] = argmax_value
                if true_state is not None and variable in true_state \
                        and not same_value(argmax_value, true_state[variable]):
                    counters["wrong_argmax"] += 1
            self._latest_frame = {
                "capture_time": capture_time,
                "probability_distribution": probability_distribution,
                "true_state": true_state,
            }

    def _on_state_update(self, msg: String):
        update = json.loads(msg.data)
        with self._lock:
            for variable, value in update.items():
                self._counters_by_variable.setdefault(
                    variable, _new_counters())["updates_sent"] += 1
                self._last_sent_state[variable] = value

    def _on_event(self, msg: String):
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if payload.get("type") != "execution":
            return
        data = payload.get("data") or {}
        event, execution_time = data.get("event"), data.get("time")
        if event and execution_time is not None:
            with self._lock:
                self._event_times[event] = float(execution_time)

    # ── Janeway violations stream (background thread) ─────────────────────

    def _read_violations_stream(self):
        url = f"{self._janeway_url}/violations"
        while rclpy.ok():
            try:
                with urllib.request.urlopen(url, timeout=60) as response:
                    self._stream_status = "connected"
                    for raw_line in response:
                        line = raw_line.decode("utf-8", "replace").strip()
                        if line.startswith("data:"):
                            self._on_janeway_event(json.loads(line[len("data:"):]))
            except Exception as exc:  # Janeway down or restarted: retry
                self._stream_status = f"disconnected ({exc.__class__.__name__}), retrying"
            time.sleep(STREAM_RECONNECT_DELAY)

    def _on_janeway_event(self, event: dict):
        status = event.get("status")
        # Mission status, for the plan section.
        mission_status = {
            "completed": "completed",
            "fail": "failed",
            "replan-failed": "failed (replan gave up)",
            "replanned": "running",
            "replanning": "replanning",
        }.get(status)
        if mission_status is not None:
            with self._lock:
                self._mission_status = mission_status
        # Each replan cycle starts with one "replanning" event carrying its trigger.
        if status != "replanning":
            return
        trigger = event.get("trigger") or {}
        source = trigger.get("source")
        details = trigger.get("details") or []
        received_at = time.time()
        with self._lock:
            if source == "state-update" and details:
                cause, rows = self._classify_state_update_replan(details, received_at)
            else:
                cause, rows = "other", []
            self._replan_counters["total"] += 1
            self._replan_counters[cause] += 1
            self._recent_replans.insert(0, {
                "attempt": event.get("attempt"),
                "time": received_at,
                "source": source,
                "cause": cause,
                "violations": rows,
            })
            del self._recent_replans[REPLAN_LIST_LENGTH:]

    def _classify_state_update_replan(self, details: list, received_at: float):
        """Sensor error if some violated variable's observed value didn't match
        the truth at any time in the lookback window (caller holds the lock).

        The monitor uppercases variable names and receives "none of the values"
        as false, so truth values are compared in the monitor's form."""
        start = bisect.bisect_left(self._truth_times, received_at - self._replan_lookback)
        window = self._truth_states[max(0, start - 1):]   # include the state at window start
        rows, sensor_error = [], False
        for detail in details:
            monitor_variable = str(detail.get("variable", ""))
            observed = detail.get("observed")
            matched_truth = False
            current_truth = None
            for state in window:
                for variable, value in state.items():
                    if variable.upper() != monitor_variable.upper():
                        continue
                    monitor_value = state_to_monitor_value(value)
                    current_truth = value
                    if same_value(monitor_value, observed):
                        matched_truth = True
            if not matched_truth:
                sensor_error = True
            rows.append({
                "variable": monitor_variable,
                "expected": detail.get("expected"),
                "observed": observed,
                "truth": current_truth,
                "observed_was_true": matched_truth,
            })
        return ("sensor_error" if sensor_error else "real_change"), rows

    # ── HTTP ──────────────────────────────────────────────────────────────

    def _plan_snapshot(self) -> dict:
        """Actions with their execution times, ordered by start time (pending
        actions last, in plan order).  Caller holds the lock."""
        actions = []
        for action in self._actions_by_start_event.values():
            actions.append({
                "name": action.name,
                "lower_bound": action.lower_bound,
                "upper_bound": action.upper_bound,
                "uncontrollable": action.uncontrollable,
                "start_effects": action.start_effects,
                "end_effects": action.end_effects,
                "start_time": self._event_times.get(action.start_event),
                "end_time": self._event_times.get(action.end_event),
            })
        actions.sort(key=lambda a: (a["start_time"] is None, a["start_time"] or 0.0))
        return {
            "mission_status": self._mission_status,
            "plan_start_time": self._event_times.get(self._plan_start_event),
            "actions": actions,
        }

    def _snapshot(self) -> dict:
        with self._lock:
            latest_truth = self._truth_states[-1] if self._truth_states else {}
            variables = sorted(set(latest_truth) | set(self._collapsed_state)
                               | set(self._last_sent_state))
            current_state = [
                {
                    "variable": variable,
                    "true": latest_truth.get(variable),
                    "has_truth": variable in latest_truth,
                    "collapsed": self._collapsed_state.get(variable),
                    "last_sent": self._last_sent_state.get(variable),
                }
                for variable in variables
            ]
            return {
                "plan": self._plan_snapshot(),
                "plan_loaded_at": self._plan_loaded_at,
                "frame": self._latest_frame,
                "counters": self._counters_by_variable,
                "current_state": current_state,
                "replan_counters": dict(self._replan_counters),
                "recent_replans": list(self._recent_replans),
                "stream_status": self._stream_status,
            }

    def _make_handler(self):
        node = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path == "/":
                    self._send(200, "text/html; charset=utf-8", PAGE_HTML.encode())
                elif self.path == "/snapshot":
                    self._send(200, "application/json", json.dumps(node._snapshot()).encode())
                else:
                    self._send(404, "text/plain", b"not found")

            def _send(self, status, content_type, body):
                self.send_response(status)
                self.send_header("Content-Type", content_type)
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *args):
                pass  # don't log every poll

        return Handler

    def destroy_node(self):
        self._http_server.shutdown()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = BeliefViewNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
