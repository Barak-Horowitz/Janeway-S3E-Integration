"""The state-estimator interface shared by the real S3E and the simulator.

An estimator turns its latest observation into a probability distribution over
each feature's state domain.  ``None`` for a feature means it was **not
detected**: the observation carries no data on it (e.g. the camera is turned
away).  Absent is not a state value, and it never reaches the state layer.
"""

import time
from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Any, Callable

import numpy as np

# The state of a multi-valued variable when none of its values holds, e.g.
# ``robot1.holding = NO_OPTION_SELECTED``: the robot is known to hold nothing.
NO_OPTION_SELECTED = "NO_OPTION_SELECTED"


@dataclass
class Feature:
    variable: str
    values: list
    initial: Any


@dataclass
class Estimate:
    capture_time: float                                          # wall-clock epoch seconds
    probability_distribution: dict[str, dict[Any, float] | None]  # None = not detected


class StateEstimator(ABC):
    @abstractmethod
    def set_features(self, features: list[Feature]) -> None:
        ...

    @abstractmethod
    def estimate(self) -> Estimate | None:
        """Estimate from the latest observation, or None if there is none yet."""


def is_boolean(feature: Feature) -> bool:
    values = list(feature.values)
    return bool(values) and all(isinstance(v, bool) for v in values)


def state_domain(feature: Feature) -> list:
    """The values a variable's state can take.

    A boolean variable is ``[False, True]``.  A multi-valued variable is its
    plan ``values`` plus ``NO_OPTION_SELECTED`` (none of the values holds).
    """
    if is_boolean(feature):
        return [False, True]
    return list(feature.values) + [NO_OPTION_SELECTED]


def same_value(a: Any, b: Any) -> bool:
    """Equality that keeps types apart (bool is an int subclass: 1 != True here)."""
    return type(a) is type(b) and a == b


class SimEstimator(StateEstimator):
    """Fakes the VLM call: noisy logits around the true world state.

    Constructor arguments:
      truth_source      Callable returning the latest true state ``{variable: value}``
                        (the node feeds it from ``/sim/truth``), or None if no truth
                        has arrived yet.  This is the simulated "observation".
      mu                Logit magnitude: the true value gets ``+mu``, every other value
                        in the domain ``-mu``.  Larger means a more confident sensor.
      sigma             Standard deviation of the Gaussian noise added to each logit.
                        Larger means more frames whose argmax is the wrong value.
      p_miss            Per-frame probability that a feature is not detected at all
                        (its entry is None).
      inference_time    Seconds ``estimate()`` blocks after the capture, simulating the
                        time S3E's model takes to answer.
      seed              Seed for the random generator (None: nondeterministic).
      mu_overrides, sigma_overrides, p_miss_overrides
                        Per-variable values ``{variable: value}`` that replace the
                        global ``mu``, ``sigma`` and ``p_miss`` for that variable.
    """

    def __init__(self, truth_source: Callable[[], dict | None], *, mu: float = 4.0,
                 sigma: float = 0.5, p_miss: float = 0.0, inference_time: float = 0.0,
                 seed: int | None = None, mu_overrides: dict | None = None,
                 sigma_overrides: dict | None = None, p_miss_overrides: dict | None = None):
        self._truth_source = truth_source
        self._mu = mu
        self._sigma = sigma
        self._p_miss = p_miss
        self._inference_time = inference_time
        self._mu_overrides = mu_overrides or {}
        self._sigma_overrides = sigma_overrides or {}
        self._p_miss_overrides = p_miss_overrides or {}
        self._random_generator = np.random.default_rng(seed)
        self._features: list[Feature] = []

    def set_features(self, features: list[Feature]) -> None:
        self._features = list(features)

    def estimate(self) -> Estimate | None:
        # 1. Capture: snapshot the observation (here, the true state).  The capture
        #    time is when the frame was taken, not when the answer is ready.
        true_state = self._truth_source()
        capture_time = time.time()
        features = self._features
        if true_state is None or not features:
            return None
        true_state = dict(true_state)

        probability_distribution: dict[str, dict[Any, float] | None] = {}
        for feature in features:
            variable = feature.variable

            # 2. Detection: with probability p_miss the frame has no data on this
            #    feature (absent).  Absent is None, not a state value.
            p_miss = self._p_miss_overrides.get(variable, self._p_miss)
            if self._random_generator.random() < p_miss:
                probability_distribution[variable] = None
                continue

            # 3. Logits: +mu for the true value, -mu for every other value in the
            #    domain, then independent Gaussian noise N(0, sigma^2) on each.
            domain = state_domain(feature)
            true_value = true_state.get(variable)
            mu = self._mu_overrides.get(variable, self._mu)
            sigma = self._sigma_overrides.get(variable, self._sigma)
            logits = np.array(
                [mu if same_value(value, true_value) else -mu for value in domain],
                dtype=float,
            )
            logits += self._random_generator.normal(0.0, sigma, size=len(domain))

            # 4. Softmax (shifted by the max logit for numerical stability).
            exponentials = np.exp(logits - logits.max())
            probabilities = exponentials / exponentials.sum()
            probability_distribution[variable] = {
                value: float(probability) for value, probability in zip(domain, probabilities)
            }

        # 5. Simulated model compute time: S3E would answer this much later.
        if self._inference_time > 0:
            time.sleep(self._inference_time)
        return Estimate(capture_time=capture_time,
                        probability_distribution=probability_distribution)
