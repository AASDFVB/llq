"""Minimal follower STATUS sample used by the wire seam.

The C board STATUS frame still carries seven joints (J0..J5 plus the J6
gripper), so the wire helpers stay seven-wide even though the arm is six-axis.
"""
from dataclasses import dataclass
import math
from typing import Tuple

N = 7
Vector = Tuple[float, ...]


def finite7(values):
    return len(values) == N and all(math.isfinite(x) for x in values)


@dataclass(frozen=True)
class FollowerSample:
    position: Vector
    received_at: float  # timestamp ONLY a real STATUS reception, never a poll
    state: int = 1
    stop_reason: int = 0
    flags: int = 0
    velocity: Vector = (0.,) * N
    temperature: Vector = (0.,) * N
