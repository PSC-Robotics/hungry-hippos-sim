"""
The simulator's randomness, set in sim_wiring.py: real robots aren't perfect, so the simulated
one isn't either. Everything random comes from one generator, so RANDOM_SEED repeats a run.
"""
from __future__ import annotations

import math
import random

import sim_wiring

_rng = random.Random(sim_wiring.RANDOM_SEED)


def level(name: str) -> float:
    """A setting from sim_wiring.py, or 0 when REALISM is off."""
    if not getattr(sim_wiring, "REALISM", False):
        return 0.0
    return float(getattr(sim_wiring, name, 0.0))


def gauss(sigma: float) -> float:
    return _rng.gauss(0.0, sigma) if sigma > 0 else 0.0


def uniform(spread: float) -> float:
    return _rng.uniform(-spread, spread) if spread > 0 else 0.0


def chance(probability: float) -> bool:
    return probability > 0 and _rng.random() < probability


def seed_for_numpy() -> int:
    return _rng.randrange(2 ** 31)


def wrap(angle: float) -> float:
    """An angle in radians, kept from -pi to pi."""
    return math.atan2(math.sin(angle), math.cos(angle))
