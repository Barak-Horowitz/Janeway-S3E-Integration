"""The sensor node: estimates the world state every frame and reports it to Janeway.

The same node is used with the real S3E (M5, ``estimator: s3e``); only the
estimator changes.  Every parameter comes from the YAML config
(``config/sim.yaml``, section ``s3e_node``); there are no defaults in code.

Subscribes:
  /eaas/plan     (latched) state_plan: sets the estimator's features and loads
                 the plan's actions for end detection.
  /eaas/events   telemetry: ``execution`` messages track started and ended actions.
  /sim/truth     the simulated world's true state (SimEstimator's observation).
Publishes, every frame:
  /s3e/belief              full probability distributions, for logging and later
                           phases: ``{"capture_time", "probability_distribution":
                           {variable: [[value, probability], ...] | null}}``
                           (pairs keep value types; null = not detected).
  /eaas/state_updates      only the variables whose collapsed value changed since
                           the last post (the bridge POSTs them to the monitor).
  /eaas/execution_reports  ``{event, execution_time, is_controllable: false}`` once
                           for each started, uncontrollable action whose end
                           effects all hold (the bridge POSTs it to the dispatcher).
It also appends one JSONL record per frame to ``<log_dir>/s3e_<timestamp>.jsonl``.

All times are wall-clock epoch seconds (``time.time()``), the dispatcher's clock.
"""

import json
import os
import threading
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from s3e_ros.config import optional_map, required
from s3e_ros.estimator import SimEstimator, same_value
from s3e_ros.plan_model import (
    filter_observation,
    keep_in_progress_actions,
    parse_state_plan,
    state_to_monitor_value,
)

# Must match the bridge's latched plan publisher (transient-local).
PLAN_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      reliability=ReliabilityPolicy.RELIABLE)


class S3ENode(Node):
    def __init__(self):
        # Parameters are declared from the YAML config, not in code.
        super().__init__("s3e_node", automatically_declare_parameters_from_overrides=True)

        self._period = float(required(self, "period"))
        estimator_name = required(self, "estimator")
        if estimator_name == "sim":
            seed = int(required(self, "seed"))
            self._estimator = SimEstimator(
                self._latest_true_state,
                mu=float(required(self, "mu")),
                sigma=float(required(self, "sigma")),
                p_miss=float(required(self, "p_miss")),
                inference_time=float(required(self, "inference_time")),
                seed=None if seed < 0 else seed,
                mu_overrides=optional_map(self, "mu_overrides"),
                sigma_overrides=optional_map(self, "sigma_overrides"),
                p_miss_overrides=optional_map(self, "p_miss_overrides"),
            )
        elif estimator_name == "s3e":
            raise NotImplementedError("S3EEstimator is not yet implemented, use simulator.")
        else:
            raise ValueError(f"Unknown estimator {estimator_name!r}")

        # Shared between the ROS callbacks (main thread) and the frame loop thread.
        self._lock = threading.Lock()
        self._plan = None
        self._true_state = None              # latest /sim/truth state
        self._collapsed_state: dict = {}     # argmax per variable; undetected keeps old value
        self._last_posted_state: dict = {}   # what the monitor was last told
        self._started_start_events: set = set()
        self._ended_end_events: set = set()  # executed, reported, or assumed (see step 4)
        self._start_times: dict = {}         # {start event: execution time}

        self._belief_publisher = self.create_publisher(String, "/s3e/belief", 10)
        self._state_update_publisher = self.create_publisher(
            String, "/eaas/state_updates", 10)
        self._execution_report_publisher = self.create_publisher(
            String, "/eaas/execution_reports", 10)
        self.create_subscription(String, "/eaas/plan", self._on_plan, PLAN_QOS)
        self.create_subscription(String, "/eaas/events", self._on_event, 10)
        self.create_subscription(String, "/sim/truth", self._on_truth, 10)

        log_dir = os.path.expanduser(required(self, "log_dir"))
        os.makedirs(log_dir, exist_ok=True)
        self._log_path = os.path.join(
            log_dir, f"s3e_{datetime.now().strftime('%Y%m%d_%H%M%S')}.jsonl")
        self._log_file = open(self._log_path, "a")

        self._frame_thread = threading.Thread(target=self._frame_loop, daemon=True)
        self._frame_thread.start()
        self.get_logger().info(
            f"S3E node started (estimator={estimator_name}, period={self._period}, "
            f"log={self._log_path})"
        )

    # ── Inputs ────────────────────────────────────────────────────────────

    def _latest_true_state(self):
        with self._lock:
            return None if self._true_state is None else dict(self._true_state)

    def _on_truth(self, msg: String):
        state = json.loads(msg.data).get("state")
        with self._lock:
            self._true_state = state

    def _on_plan(self, msg: String):
        data = json.loads(msg.data).get("data") or {}
        new_plan = parse_state_plan(data)
        with self._lock:
            if new_plan.resume and self._plan is not None:
                # Replan or /resume: a new plan doesn't make what was observed less
                # valid, so the last-posted values are kept.  Started actions and
                # ended events are rebuilt from executedEvents: an action is in
                # progress if its start is listed and its end isn't.  The list is
                # empty after /resume, where the dispatcher's state is reset.
                old_plan = self._plan
                executed = set(new_plan.executed_events)
                self._started_start_events = {
                    event for event in executed
                    if event in new_plan.actions_by_start_event
                    or event in old_plan.actions_by_start_event
                }
                self._ended_end_events = {
                    event for event in executed
                    if event in new_plan.actions_by_end_event
                    or event in old_plan.actions_by_end_event
                }
                in_progress = [
                    start_event for start_event in self._started_start_events
                    if _end_event_of(start_event, new_plan, old_plan)
                    not in self._ended_end_events
                ]
                keep_in_progress_actions(new_plan, old_plan, in_progress)
                # Variables new in this plan start from the plan's initial value.
                for variable, value in new_plan.initial_state.items():
                    self._collapsed_state.setdefault(variable, value)
                    self._last_posted_state.setdefault(variable, value)
                # Keep known start times; executedEvents carries them too.
                for start_event in self._started_start_events:
                    if start_event in new_plan.executed_event_times:
                        self._start_times[start_event] = \
                            new_plan.executed_event_times[start_event]
                kind = f"resumed ({len(in_progress)} actions in progress)"
            else:
                # Fresh plan: reseed from the plan's initial values.
                self._collapsed_state = dict(new_plan.initial_state)
                self._last_posted_state = dict(new_plan.initial_state)
                self._started_start_events = set()
                self._ended_end_events = set()
                self._start_times = {}
                kind = "fresh"
            self._plan = new_plan
            self._estimator.set_features(new_plan.features)
        self.get_logger().info(
            f"Plan {kind}: {len(new_plan.features)} features, "
            f"{len(new_plan.actions_by_start_event)} actions"
        )

    def _on_event(self, msg: String):
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if payload.get("type") != "execution":
            return
        data = payload.get("data") or {}
        event = data.get("event")
        with self._lock:
            if self._plan is None:
                return
            if event in self._plan.actions_by_start_event:
                self._started_start_events.add(event)
                if data.get("time") is not None:
                    self._start_times[event] = float(data["time"])
            elif event in self._plan.actions_by_end_event:
                self._ended_end_events.add(event)

    # ── Frame loop (worker thread) ────────────────────────────────────────

    def _frame_loop(self):
        while rclpy.ok():
            frame_start = time.time()
            try:
                self._run_frame()
            except Exception as exc:  # keep sensing even if one frame fails
                self.get_logger().error(f"Frame failed: {exc!r}")
            # Fixed rate, but never start before the previous frame finished.
            time.sleep(max(0.0, frame_start + self._period - time.time()))

    def _run_frame(self):
        # 1. Estimate (blocks for inference_time).
        estimate = self._estimator.estimate()
        if estimate is None:
            return

        with self._lock:
            plan = self._plan
            if plan is None:
                return
            features_by_variable = plan.features_by_variable

            # 2. Collapse each detected variable to its most likely value.  An
            #    undetected (absent) variable keeps its last collapsed value.
            for variable, distribution in estimate.probability_distribution.items():
                if distribution is None or variable not in features_by_variable:
                    continue
                most_likely_value = max(distribution.items(), key=lambda item: item[1])[0]
                detected, value = filter_observation(features_by_variable[variable],
                                                     most_likely_value)
                if detected:
                    self._collapsed_state[variable] = value

            # 3. State update: only the variables whose collapsed value changed
            #    since the last post.
            changed_state = {
                variable: value for variable, value in self._collapsed_state.items()
                if variable not in self._last_posted_state
                or not same_value(self._last_posted_state[variable], value)
            }
            self._last_posted_state.update(changed_state)

            # 4. Action ends: each started, unended, uncontrollable action whose end
            #    effects all hold in the collapsed state.  Reported once.
            #    We follow the dispatcher: once an action is past its upper bound,
            #    the dispatcher assumes it ended and moves on, so the sensor stops
            #    waiting for it too (no report).  The cut-off uses the capture time:
            #    an end seen in a frame captured by start + upper bound is still
            #    reported, even if the answer arrives after it (inference_time).
            reported_end_events = []
            assumed_end_events = []
            for start_event in sorted(self._started_start_events):
                action = plan.actions_by_start_event.get(start_event)
                if (action is None or not action.uncontrollable
                        or action.end_event in self._ended_end_events):
                    continue
                start_time = self._start_times.get(start_event)
                past_upper_bound = (start_time is not None and
                                    estimate.capture_time > start_time + action.upper_bound)
                if past_upper_bound:
                    self._ended_end_events.add(action.end_event)
                    assumed_end_events.append(action.end_event)
                elif action.end_effects and all(
                        same_value(self._collapsed_state.get(variable), value)
                        for variable, value in action.end_effects.items()):
                    self._ended_end_events.add(action.end_event)
                    reported_end_events.append(action.end_event)

            collapsed_snapshot = dict(self._collapsed_state)
            true_state = None if self._true_state is None else dict(self._true_state)

        # Publish outside the lock: belief, then state, then ends.
        belief = _belief_pairs(estimate)
        _publish(self._belief_publisher, {
            "capture_time": estimate.capture_time,
            "probability_distribution": belief,
        })
        if changed_state:
            _publish(self._state_update_publisher, {
                variable: state_to_monitor_value(value)
                for variable, value in changed_state.items()
            })
            self.get_logger().info(f"State update: {changed_state}")
        for end_event in assumed_end_events:
            self.get_logger().warning(
                f"{end_event} not observed by its upper bound; following the dispatcher, "
                f"which assumes it ended (not reported)")
        for end_event in reported_end_events:
            _publish(self._execution_report_publisher, {
                "event": end_event,
                "execution_time": estimate.capture_time,
                "is_controllable": False,
            })
            self.get_logger().info(
                f"Reported {end_event} at capture time {estimate.capture_time:.3f}")

        # 5. JSONL log: probabilities, collapsed values, what was sent, the truth.
        self._log_file.write(json.dumps({
            "capture_time": estimate.capture_time,
            "probability_distribution": belief,
            "collapsed_state": collapsed_snapshot,
            "sent_state_update": changed_state,
            "sent_end_events": reported_end_events,
            "assumed_end_events": assumed_end_events,
            "true_state": true_state,
        }) + "\n")
        self._log_file.flush()

    def destroy_node(self):
        self._log_file.close()
        return super().destroy_node()


def _end_event_of(start_event, *plans):
    for plan in plans:
        action = plan.actions_by_start_event.get(start_event)
        if action is not None:
            return action.end_event
    return None


def _belief_pairs(estimate):
    # JSON object keys must be strings, which would turn False into "false";
    # [value, probability] pairs keep the value types.
    return {
        variable: None if distribution is None
        else [[value, probability] for value, probability in distribution.items()]
        for variable, distribution in estimate.probability_distribution.items()
    }


def _publish(publisher, payload):
    msg = String()
    msg.data = json.dumps(payload)
    publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = S3ENode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
