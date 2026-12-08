"""The simulated robot: carries out the dispatcher's commands and confirms them.

Runs with Janeway's ``AGENT_MODE=forward``, where the local agent no longer
confirms commands itself but forwards each one as a ``command`` telemetry
message.  Exactly one confirmer must run: launch this node with the forwarding
agent, and never with the default agent.

Subscribes:
  /eaas/events             telemetry: acts on ``command`` messages only.
Publishes:
  /eaas/execution_reports  ``{event, execution_time, is_controllable: true}``
                           for each command, ``confirm_delay`` seconds after
                           it arrives.  The bridge POSTs it to the dispatcher.

Every command is a start or a controllable end: the dispatcher never commands
an uncontrollable end.  So this node needs no plan.  The world sim applies the
effects when the dispatcher's ``execution`` for the confirmed event comes back
on /eaas/events, the same as with the default agent; uncontrollable ends stay
with the world sim (it decides them) and the sensor (it reports them).
All times are wall-clock epoch seconds (``time.time()``), the dispatcher's clock.
"""

import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from s3e_ros.config import required


class RobotSimNode(Node):
    def __init__(self):
        super().__init__("robot_sim", automatically_declare_parameters_from_overrides=True)
        self._confirm_delay = float(required(self, "confirm_delay"))
        self._timers: list = []

        self._report_publisher = self.create_publisher(String, "/eaas/execution_reports", 10)
        self.create_subscription(String, "/eaas/events", self._on_event, 10)
        self.get_logger().info(
            f"Robot sim ready: confirming every command after {self._confirm_delay:.2f}s"
        )

    def _on_event(self, msg: String):
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if payload.get("type") != "command":
            return
        event = (payload.get("data") or {}).get("event")
        if not event:
            return

        if self._confirm_delay <= 0:
            self._confirm(event)
            return

        def fire(event=event):
            timer.cancel()
            self._timers.remove(timer)
            self._confirm(event)

        timer = self.create_timer(self._confirm_delay, fire)
        self._timers.append(timer)

    def _confirm(self, event: str):
        report = {"event": event, "execution_time": time.time(), "is_controllable": True}
        msg = String()
        msg.data = json.dumps(report)
        self._report_publisher.publish(msg)
        self.get_logger().info(f"Confirmed {event}")


def main(args=None):
    rclpy.init(args=args)
    node = RobotSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
