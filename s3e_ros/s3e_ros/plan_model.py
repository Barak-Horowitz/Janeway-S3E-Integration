"""Parse a Janeway ``state_plan`` message (README, "Receiving the plan") into
features and per-action events, bounds and effects.

Pure Python, no ROS.  Causal links are never read: the sensor doesn't need them.

Plan values arrive already normalised by Janeway (``_normalize_kirk_value`` in
server.py): Kirk's three spellings of a known false (``[]``, ``false``, ``null``)
are all JSON ``false``.  The sensor's state domain encodes "none of the values
holds" for a multi-valued variable as ``NO_OPTION_SELECTED`` (see
``estimator.state_domain``), so a plan ``false`` on such a variable is read as
``NO_OPTION_SELECTED`` (``plan_value_to_state``).  Any other plan value outside
the state domain is a plan error: it is logged as a WARNING and skipped.
"""

import logging
from dataclasses import dataclass, field
from typing import Any

from s3e_ros.estimator import (
    NO_OPTION_SELECTED,
    Feature,
    is_boolean,
    same_value,
    state_domain,
)

log = logging.getLogger(__name__)

# Kirk duration types whose end is set by the world, not by the dispatcher.
UNCONTROLLABLE_DURATION_TYPES = {"simpleContingentDuration"}


def in_domain(feature: Feature, value: Any) -> bool:
    return any(same_value(value, domain_value) for domain_value in state_domain(feature))


def plan_value_to_state(feature: Feature, plan_value: Any) -> Any:
    """Read a plan value into the state domain: ``false`` on a multi-valued
    variable means none of its values holds, i.e. ``NO_OPTION_SELECTED``."""
    if plan_value is False and not is_boolean(feature):
        return NO_OPTION_SELECTED
    return plan_value


def state_to_monitor_value(value: Any) -> Any:
    """Write a state value for the monitor.  The monitor seeds its world view
    from the plan, where "none of the values" is ``false``, so
    ``NO_OPTION_SELECTED`` is posted as ``false``."""
    return False if same_value(value, NO_OPTION_SELECTED) else value


def filter_observation(feature: Feature, observed_value: Any):
    """``(True, value)`` if an observed value is in the state domain, else
    ``(False, None)``: the value is **absent** (the observation carries no data
    on the feature).  An absent value isn't passed back, and the state keeps its
    previous value."""
    if in_domain(feature, observed_value):
        return True, observed_value
    return False, None


@dataclass
class Action:
    name: str               # e.g. pick-up-from-table_2
    start_event: str        # e.g. pick-up-from-table_2_start
    end_event: str          # e.g. pick-up-from-table_2_end
    lower_bound: float      # duration bounds, seconds
    upper_bound: float
    uncontrollable: bool    # True: the world decides when it ends
    start_effects: dict = field(default_factory=dict)   # {variable: state value}
    end_effects: dict = field(default_factory=dict)


@dataclass
class PlanModel:
    features: list                  # [Feature]
    actions_by_start_event: dict    # {start event: Action}
    actions_by_end_event: dict      # {end event: Action}
    initial_state: dict             # {variable: state value}
    resume: bool                    # True on a replan or /resume
    executed_events: list           # event names already executed (replan only)
    executed_event_times: dict = field(default_factory=dict)   # {event: execution time}

    @property
    def features_by_variable(self) -> dict:
        return {feature.variable: feature for feature in self.features}


def _read_effects(constraints, features_by_variable, action_name, which) -> dict:
    effects = {}
    for constraint in constraints or []:
        expression = constraint.get("expression") or {}
        if expression.get("$type") != "equalApplication":
            continue
        left = expression.get("left")
        variable = left.get("stateVar") if isinstance(left, dict) else left
        feature = features_by_variable.get(variable)
        if feature is None:
            log.warning("Plan error: %s %s effect on unknown variable %r; skipped",
                        action_name, which, variable)
            continue
        value = plan_value_to_state(feature, expression.get("right"))
        if not in_domain(feature, value):
            log.warning("Plan error: %s %s effect %s = %r is outside the state domain "
                        "%r; skipped", action_name, which, variable, value,
                        state_domain(feature))
            continue
        effects[variable] = value
    return effects


def parse_state_plan(data: dict) -> PlanModel:
    """Parse the ``data`` field of a ``state_plan`` message."""
    features = [
        Feature(variable=entry["variable"], values=list(entry.get("values") or []),
                initial=entry.get("initial"))
        for entry in data.get("features") or []
    ]
    features_by_variable = {feature.variable: feature for feature in features}

    initial_state = {}
    for feature in features:
        initial_value = plan_value_to_state(feature, feature.initial)
        if in_domain(feature, initial_value):
            initial_state[feature.variable] = initial_value
        else:
            log.warning("Plan error: initial value %s = %r is outside the state domain "
                        "%r; skipped", feature.variable, initial_value,
                        state_domain(feature))

    actions_by_start_event, actions_by_end_event = {}, {}
    for episode in (data.get("plan") or {}).get("valueEpisodes") or []:
        start_event, end_event = episode.get("startEvent"), episode.get("endEvent")
        if not start_event or not end_event:
            continue
        duration = episode.get("duration") or {}
        if start_event.endswith("_start"):
            name = start_event[: -len("_start")]
        else:
            name = episode.get("$id", start_event)
        lower_bound = float(duration.get("lowerBound", 0.0))
        action = Action(
            name=name,
            start_event=start_event,
            end_event=end_event,
            lower_bound=lower_bound,
            upper_bound=float(duration.get("upperBound", lower_bound)),
            uncontrollable=duration.get("$type") in UNCONTROLLABLE_DURATION_TYPES,
            start_effects=_read_effects(episode.get("startConstraints"),
                                        features_by_variable, name, "start"),
            end_effects=_read_effects(episode.get("endConstraints"),
                                      features_by_variable, name, "end"),
        )
        actions_by_start_event[start_event] = action
        actions_by_end_event[end_event] = action

    return PlanModel(
        features=features,
        actions_by_start_event=actions_by_start_event,
        actions_by_end_event=actions_by_end_event,
        initial_state=initial_state,
        resume=bool(data.get("resume")),
        executed_events=[event.get("event") for event in data.get("executedEvents") or []
                         if isinstance(event, dict)],
        executed_event_times={
            event["event"]: float(event["time"])
            for event in data.get("executedEvents") or []
            if isinstance(event, dict) and event.get("event") and event.get("time") is not None
        },
    )


def keep_in_progress_actions(new_plan: PlanModel, old_plan: PlanModel | None,
                             in_progress_start_events) -> None:
    """After a replan, keep the previous plan's definition of any in-progress
    action that the new plan no longer lists, so its end can still be handled."""
    if old_plan is None:
        return
    for start_event in in_progress_start_events:
        if (start_event not in new_plan.actions_by_start_event
                and start_event in old_plan.actions_by_start_event):
            action = old_plan.actions_by_start_event[start_event]
            new_plan.actions_by_start_event[start_event] = action
            new_plan.actions_by_end_event[action.end_event] = action
