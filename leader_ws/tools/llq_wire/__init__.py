"""Standalone follower wire helpers (no ROS, no device discovery).

Migrated from the removed ``dual_arm_teleop`` package so the read-only probe
and the offline protocol cross-check keep working. Only the wire seam is kept:
the mirror policy, node adapter and slider lived in the deleted package.
"""
