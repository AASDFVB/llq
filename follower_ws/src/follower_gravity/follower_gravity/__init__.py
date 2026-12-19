"""Offline gravity compensation; no ROS or hardware dependencies."""

from .model import GravityModel, compute_outputs

__all__ = ["GravityModel", "compute_outputs"]
