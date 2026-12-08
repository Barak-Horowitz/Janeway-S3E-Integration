"""The simulated world: the true state that the simulated sensor observes.

Subscribes:
  /eaas/plan    (latched) state_plan: builds the true world from the plan.
  /eaas/events  telemetry: an ``execution`` of a start event starts that action;
                an ``execution`` of a controllable action's end event ends it.
  /sim/disturb  ``{variable: value}``: edits the truth by hand.
Publishes:
  /sim/truth    ``{"time": <epoch s>, "state": {variable: value}}``, on every
                change and at 10 Hz.

When an action starts, its start effects apply at once.  Its end depends on who
decides it:
  - Uncontrollable: the world decides.  The true duration is sampled from
    U[lower_bound, upper_bound] and the end effects apply at start + duration.
  - Controllable: the dispatcher decides.  The end effects apply when the
    dispatcher's ``*_end`` execution arrives on /eaas/events.
All times are wall-clock epoch seconds (``time.time()``), the dispatcher's clock.
"""

import json
import random
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from s3e_ros.config import required
from s3e_ros.plan_model import (
    in_domain,
    keep_in_progress_actions,
    parse_state_plan,
    plan_value_to_state,
)

# Must match the bridge's latched plan publisher (transient-local).
PLAN_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      reliability=ReliabilityPolicy.RELIABLE)

TRUTH_PUBLISH_PERIOD = 0.1     # seconds between periodic /sim/truth messages
END_CHECK_PERIOD = 0.02        # seconds between checks for due action ends


class WorldSimNode(Node):
    def __init__(self):
        # Parameters are declared from the YAML config (config/sim.yaml, section
        # world_sim), not in code:
        #   seed: random seed for sampled durations (-1: nondeterministic).
        #   slow_actions: uncontrollable action names (e.g. pick-up-from-table_2)
        #     whose duration is forced past the upper bound, for testing and demo
        #     purposes.  A controllable action ends when the dispatcher says so.
        #   slow_margin: seconds past the upper bound a slow action takes.
        super().__init__("world_sim", automatically_declare_parameters_from_overrides=True)
        seed = int(required(self, "seed"))
        self._random = random.Random(None if seed < 0 else seed)
        self._slow_actions = {name for name in (required(self, "slow_actions") or []) if name}
        self._slow_margin = float(required(self, "slow_margin"))

        self._plan = None
        self._true_state: dict = {}
        self._started_start_events: set = set()
        # Uncontrollable actions in progress: [(end time, Action)], applied when due.
        self._pending_ends: list = []
        # Controllable actions in progress: {end event: Action}, ended by the
        # dispatcher's *_end execution.
        self._awaiting_end_command: dict = {}

        self._truth_publisher = self.create_publisher(String, "/sim/truth", 10)
        self.create_subscription(String, "/eaas/plan", self._on_plan, PLAN_QOS)
        self.create_subscription(String, "/eaas/events", self._on_event, 10)
        self.create_subscription(String, "/sim/disturb", self._on_disturb, 10)
        self.create_timer(TRUTH_PUBLISH_PERIOD, self._publish_truth)
        self.create_timer(END_CHECK_PERIOD, self._apply_due_ends)
        self.get_logger().info(
            f"World sim started (seed={seed}, slow_actions={sorted(self._slow_actions)}, "
            f"slow_margin={self._slow_margin})"
        )

    # ── Plan ──────────────────────────────────────────────────────────────

    def _on_plan(self, msg: String):
        data = json.loads(msg.data).get("data") or {}
        new_plan = parse_state_plan(data)
        if new_plan.resume and self._plan is not None:
            # Replan or /resume: the world doesn't change because a new plan
            # arrived.  Keep the truth and the actions in progress.
            in_progress = [action.start_event for _, action in self._pending_ends]
            in_progress += [action.start_event for action in self._awaiting_end_command.values()]
            keep_in_progress_actions(new_plan, self._plan, in_progress)
            self._plan = new_plan
            self.get_logger().info(
                f"Plan resumed: truth and {len(in_progress)} in-progress actions kept"
            )
        else:
            self._plan = new_plan
            self._true_state = dict(new_plan.initial_state)
            self._started_start_events = set()
            self._pending_ends = []
            self._awaiting_end_command = {}
            self.get_logger().info(
                f"Fresh plan: {len(new_plan.features)} features, "
                f"{len(new_plan.actions_by_start_event)} actions, truth={self._true_state}"
            )
        self._publish_truth()

    # ── Action starts and controllable ends (from the dispatcher, via telemetry) ──

    def _on_event(self, msg: String):
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if payload.get("type") != "execution" or self._plan is None:
            return
        data = payload.get("data") or {}
        event = data.get("event")
        if event in self._plan.actions_by_start_event:
            self._start_action(self._plan.actions_by_start_event[event], data)
        elif event in self._plan.actions_by_end_event:
            self._end_controllable_action(self._plan.actions_by_end_event[event])

    def _start_action(self, action, data: dict):
        if action.start_event in self._started_start_events:
            return
        self._started_start_events.add(action.start_event)
        self._true_state.update(action.start_effects)

        if action.uncontrollable:
            start_time = float(data.get("time") or time.time())
            if action.name in self._slow_actions:
                duration = action.upper_bound + self._slow_margin
            else:
                duration = self._random.uniform(action.lower_bound, action.upper_bound)
            self._pending_ends.append((start_time + duration, action))
            ends = (f"true duration {duration:.2f}s "
                    f"(bounds [{action.lower_bound}, {action.upper_bound}])")
        else:
            self._awaiting_end_command[action.end_event] = action
            ends = f"controllable, ends on the dispatcher's {action.end_event}"
        self.get_logger().info(
            f"{action.name} started: start effects {action.start_effects}, {ends}"
        )
        self._publish_truth()

    def _end_controllable_action(self, action):
        # An uncontrollable end on /eaas/events was decided by this world and
        # observed by the sensor: its effects are already applied, so ignore it.
        if action.uncontrollable:
            return
        if self._awaiting_end_command.pop(action.end_event, None) is None:
            if action.start_event in self._started_start_events:
                return  # already ended: a repeated end message
            self.get_logger().warning(
                f"{action.end_event} executed but {action.name} was not started here; "
                f"end effects not applied"
            )
            return
        self._true_state.update(action.end_effects)
        self.get_logger().info(
            f"{action.name} ended by the dispatcher: end effects {action.end_effects}"
        )
        self._publish_truth()

    def _apply_due_ends(self):
        now = time.time()
        due = [(end_time, action) for end_time, action in self._pending_ends if end_time <= now]
        if not due:
            return
        self._pending_ends = [entry for entry in self._pending_ends if entry[0] > now]
        for end_time, action in sorted(due, key=lambda entry: entry[0]):
            self._true_state.update(action.end_effects)
            self.get_logger().info(
                f"{action.name} ended (true end {end_time:.3f}): "
                f"end effects {action.end_effects}"
            )
        self._publish_truth()

    # ── Manual disturbance ────────────────────────────────────────────────

    def _on_disturb(self, msg: String):
        try:
            edits = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().error("Ignoring /sim/disturb: not JSON")
            return
        if self._plan is None or not isinstance(edits, dict):
            self.get_logger().error("Ignoring /sim/disturb: no plan yet, or not an object")
            return
        features_by_variable = self._plan.features_by_variable
        for variable, value in edits.items():
            feature = features_by_variable.get(variable)
            if feature is None:
                self.get_logger().warning(f"Disturb: unknown variable {variable!r}; skipped")
                continue
            # Accept the plan spelling too: false on a multi-valued variable.
            value = plan_value_to_state(feature, value)
            if not in_domain(feature, value):
                self.get_logger().warning(
                    f"Disturb: {variable} = {value!r} is outside its domain; skipped")
                continue
            self._true_state[variable] = value
            self.get_logger().info(f"Disturb: {variable} = {value!r}")
        self._publish_truth()

    # ── Output ────────────────────────────────────────────────────────────

    def _publish_truth(self):
        if self._plan is None:
            return
        msg = String()
        msg.data = json.dumps({"time": time.time(), "state": self._true_state})
        self._truth_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = WorldSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
