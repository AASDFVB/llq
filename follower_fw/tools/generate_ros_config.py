#!/usr/bin/env python3
"""Generate/check the firmware ROS gravity constants without ROS or hardware."""

import argparse
import math
from pathlib import Path
import struct

import yaml


FW = Path(__file__).resolve().parents[1]
CONFIG = FW.parent / "follower_ws/src/follower_gravity/config"
PROFILE = CONFIG / "follower.gravity.yaml"
PLANNING = CONFIG / "planning_limits.yaml"
TARGET = FW / "app/gravity_ros_config.h"
AXES = tuple(f"J{i}" for i in range(6))


def mapping(value, name):
    if not isinstance(value, dict):
        raise ValueError(f"{name}: expected a mapping")
    return value


def sequence(value, size, name):
    if not isinstance(value, list) or len(value) != size:
        raise ValueError(f"{name}: expected {size} entries")
    return value


def float32(value):
    return struct.unpack("<f", struct.pack("<f", value))[0]


def number(value, name, *, minimum=None, maximum=None, positive=False):
    if type(value) not in (int, float):
        raise ValueError(f"{name}: expected a number")
    try:
        value = float(value)
        rounded = float32(value)
    except OverflowError as exc:
        raise ValueError(f"{name}: outside C float range") from exc
    if not math.isfinite(rounded) or (value != 0 and rounded == 0):
        raise ValueError(f"{name}: expected a finite, representable C float")
    if ((positive and value <= 0) or (minimum is not None and value < minimum)
            or (maximum is not None and value > maximum)):
        raise ValueError(f"{name}: outside allowed range")
    return value


def interval(lo, hi, name):
    if not float32(lo) < float32(hi):
        raise ValueError(f"{name}: expected a nonempty, ordered C float interval")
    return lo, hi


def can_ids(cfg, motor, name):
    for key, expected in (("motor_id", motor), ("feedback_id", 16 + motor)):
        if type(cfg[key]) is not int or cfg[key] != expected:
            raise ValueError(f"{name}.{key}: expected {expected} for firmware motor order")


def c_float(value):
    text = f"{value:.9g}" if value else "0"
    if float32(float(text)) != float32(value):
        text = f"{float32(value):.9g}"
    return text + ("f" if "." in text or "e" in text else ".0f")


def generate(profile, planning):
    profile = mapping(profile, PROFILE.name)
    if (profile.get("operation_mode") != "cli" or profile.get("control_mode") != "gravity"
            or profile.get("transport") != "socketcan"):
        raise ValueError("Expected the direct SocketCAN CLI gravity profile")
    joints = sequence(profile["joints"], len(AXES), "joints")
    bounds = mapping(mapping(planning, PLANNING.name)["joints"], "planning joints")
    control = mapping(profile["controller"], "controller")
    gripper = mapping(profile["gripper_hold"], "gripper_hold")
    payload = mapping(profile["payload"], "payload")

    pmax, vmax, tmax = [], [], []
    direction, ratio, offset, effort, qmin, qmax = [], [], [], [], [], []
    for i, name in enumerate(AXES):
        joint = mapping(joints[i], name)
        if joint.get("name") != name or joint.get("modeled") is not True:
            raise ValueError(f"Expected modeled joint {name} at index {i}")
        can_ids(joint, i + 1, name)
        sign = number(joint["direction"], f"{name}.direction")
        if sign not in (-1, 1):
            raise ValueError(f"{name}.direction: expected -1 or +1")
        direction.append(sign)
        ratio.append(number(joint["ratio"], f"{name}.ratio", positive=True))
        offset.append(number(joint["offset"], f"{name}.offset"))
        pmax.append(number(joint["p_max"], f"{name}.p_max", positive=True))
        vmax.append(number(joint["v_max"], f"{name}.v_max", positive=True))
        tmax.append(number(joint["t_max"], f"{name}.t_max", positive=True))
        effort.append(number(joint["effort_limit"], f"{name}.effort_limit", positive=True,
                             maximum=ratio[i] * tmax[i]))
        control_lo, control_hi = interval(number(joint["lower"], f"{name}.lower"),
                                          number(joint["upper"], f"{name}.upper"), name)
        label = f"planning {name}"
        lo, hi = sequence(bounds[name], 2, label)
        plan_lo, plan_hi = interval(number(lo, f"{label} lower"),
                                    number(hi, f"{label} upper"), label)
        lo, hi = interval(max(control_lo, plan_lo), min(control_hi, plan_hi),
                          f"{name} control/planning intersection")
        qmin.append(lo)
        qmax.append(hi)

    gains = {}
    for key, mit_max in (("kp", 500), ("kd", 5)):
        values = sequence(control[key], len(AXES), f"controller.{key}")
        gains[key] = [number(value, f"controller.{key}[{name}]", minimum=0,
                             maximum=mit_max * r * r)
                      for name, value, r in zip(AXES, values, ratio)]

    can_ids(gripper, 7, "gripper_hold")
    if gripper.get("enabled") is not True:
        raise ValueError("gripper_hold.enabled: expected true for the seven-motor gravity profile")
    pmax.append(number(gripper["p_max"], "gripper_hold.p_max", positive=True))
    vmax.append(number(gripper["v_max"], "gripper_hold.v_max", positive=True))
    tmax.append(number(gripper["t_max"], "gripper_hold.t_max", positive=True))
    opened = number(gripper["open_xout"], "gripper_hold.open_xout")
    closed = number(gripper["closed_xout"], "gripper_hold.closed_xout")
    # XOUT is not MIT P_M: distinguish endpoints but do not compare to p_max.
    interval(min(opened, closed), max(opened, closed), "gripper XOUT endpoints")
    travel = number(gripper["finger_travel"], "gripper_hold.finger_travel", positive=True)
    gripper_kp = number(gripper["kp"], "CLI normal gripper_hold.kp", minimum=0, maximum=0)
    gripper_kd = number(gripper["kd"], "gripper_hold.kd", minimum=0, maximum=5)
    gripper_effort = number(gripper["effort_limit"], "gripper_hold.effort_limit",
                            positive=True, maximum=tmax[-1])
    ramp = number(control["ramp_seconds"], "controller.ramp_seconds", positive=True, maximum=30)
    transition = number(payload["transition_seconds"], "payload.transition_seconds",
                        positive=True, maximum=10)

    lines = [
        "/* Generated by tools/generate_ros_config.py from the ROS CLI",
        " * follower.gravity.yaml and planning_limits.yaml; do not edit.",
        " * WARNING: XOUT cannot be used as MIT P_M without a verified bridge.",
        " * These ROS offsets/endpoints are not P_M calibration. This header",
        " * does not commission the firmware or change legacy position mode.",
        " */",
        "#ifndef FOLLOWER_GRAVITY_ROS_CONFIG_H",
        "#define FOLLOWER_GRAVITY_ROS_CONFIG_H",
        "",
    ]
    arrays = (
        ("/* Arm order J0..J5; direction and ratio are dimensionless. */",
         (("direction", direction), ("ratio", ratio))),
        ("/* Joint-angle offset (rad) for the ROS XOUT mapping only. */",
         (("xout_offset", offset),)),
        ("/* Motors 1..7: MIT P_M (rad), V_M (rad/s), and torque (N*m) ranges. */",
         (("pmax", pmax), ("vmax", vmax), ("tmax", tmax))),
        ("/* Arm joint-side gains (N*m/rad, N*m*s/rad) and effort (N*m). */",
         (("kp", gains["kp"]), ("kd", gains["kd"]), ("effort", effort))),
        ("/* Arm joint angles (rad): intersection of control and planning limits. */",
         (("qmin", qmin), ("qmax", qmax))),
    )
    for comment, group in arrays:
        lines.append(comment)
        for key, values in group:
            values_c = ", ".join(map(c_float, values))
            lines.append(f"static const float ros_{key}[{len(values)}] = {{{values_c}}};")
        lines.append("")
    scalars = (
        ("/* Gripper XOUT endpoints (rad); finger travel (m). */",
         (("gripper_open_xout", opened), ("gripper_closed_xout", closed), ("finger_travel", travel))),
        ("/* Normal CLI gripper hold: motor-side gains and effort limit (N*m). */",
         (("gripper_kp", gripper_kp), ("gripper_kd", gripper_kd), ("gripper_effort", gripper_effort))),
        ("/* Startup ramp and payload transition durations (s). */",
         (("ramp_seconds", ramp), ("transition_seconds", transition))),
    )
    for comment, group in scalars:
        lines.append(comment)
        for key, value in group:
            lines.append(f"static const float ros_{key} = {c_float(value)};")
        lines.append("")
    return "\n".join([*lines, "#endif", ""])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="fail if the generated header is stale")
    args = parser.parse_args()
    try:
        updated = generate(yaml.safe_load(PROFILE.read_text(encoding="utf-8")),
                           yaml.safe_load(PLANNING.read_text(encoding="utf-8"))).encode("utf-8")
        current = TARGET.read_bytes() if TARGET.exists() else None
        if current != updated:
            if args.check:
                parser.exit(1, f"{TARGET.name} is missing or stale; rerun {Path(__file__).name}\n")
            TARGET.write_bytes(updated)
    except (KeyError, OSError, ValueError, yaml.YAMLError) as exc:
        parser.exit(1, f"{Path(__file__).name}: {exc}\n")


if __name__ == "__main__":
    main()
