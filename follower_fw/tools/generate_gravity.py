#!/usr/bin/env python3
"""Refresh (or --check) the static constants in app/gravity_model.c, offline."""

import argparse
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

FW = Path(__file__).resolve().parents[1]
ROS_SRC = FW.parent / "follower_ws/src"
TARGET = FW / "app/gravity_model.c"
START = "/* BEGIN GENERATED GRAVITY CONSTANTS */\n"
END = "/* END GENERATED GRAVITY CONSTANTS */\n"
NAMES = tuple(f"J{i}" for i in range(6)) + ("J6L", "J6R")


def number(value):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError("All model constants must be finite")
    return value


def vector(values, length=3):
    result = tuple(map(number, values))
    if len(result) != length:
        raise ValueError(f"Expected {length} vector components")
    return result


def attr_vec(node, attr, default):
    return vector((default if node is None else node.get(attr, default)).split())


def origin_rotation(rpy):
    # URDF fixed-axis RPY: Rz(yaw) Ry(pitch) Rx(roll).
    sr, sp, sy = map(math.sin, rpy)
    cr, cp, cy = map(math.cos, rpy)
    return ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr))


def c_float(value):
    text = f"{value:.9g}" if value else "0"
    return text + ("f" if "." in text or "e" in text else ".0f")


def initializer(values):
    return "{" + ", ".join(initializer(v) if isinstance(v, tuple) else c_float(v)
                           for v in values) + "}"


def generate():
    cfg = yaml.safe_load((ROS_SRC / "follower_gravity/config/follower.gravity.yaml").read_text())
    if cfg["model"] != "follower.urdf":
        raise ValueError("The CLI must use the original follower.urdf")
    root = ET.parse(ROS_SRC / "follower_description/urdf" / cfg["model"]).getroot()
    joint_nodes = root.findall("joint")
    joints = {node.attrib["name"]: node for node in joint_nodes}
    if len(joint_nodes) != len(NAMES) or set(joints) != set(NAMES):
        raise ValueError("Expected exactly the original J0..J5 + J6L/J6R joints")
    links = {node.attrib["name"]: node for node in root.findall("link")}
    children = [joints[name].find("child").attrib["link"] for name in NAMES]
    if len(set(children)) != len(children):
        raise ValueError("Expected unique child links")
    payload = cfg["payload"]
    if payload["frame"] != "j5_Link" or children[5] != payload["frame"]:
        raise ValueError("Expected payload in the J5 child link j5_Link")
    payload_mass = number(payload["mass_kg"])
    if payload_mass < 0:
        raise ValueError("Payload mass must be nonnegative")
    lines = ["/* Generated from the original follower.urdf and follower.gravity.yaml. */",
             "static const Joint joints[COORDS] = {"]
    grip_limits = []
    for i, name in enumerate(NAMES):
        node = joints[name]
        arm = i < 6
        if node.attrib["type"] != ("revolute" if arm else "prismatic"):
            raise ValueError(f"Unexpected joint type for {name}")
        parent_link = node.find("parent").attrib["link"]
        parent = children.index(parent_link) if parent_link in children else -1
        if parent_link not in links or (i == 0 and parent != -1) or (
                i > 0 and not 0 <= parent < min(i, 6)):
            raise ValueError(f"Unsupported or unordered topology for {name}")
        mimic = node.find("mimic")
        if name == "J6R":
            if (mimic is None or mimic.get("joint") != "J6L"
                    or number(mimic.get("multiplier", "1")) != -1
                    or number(mimic.get("offset", "0")) != 0):
                raise ValueError("Expected J6R = -J6L")
        elif mimic is not None:
            raise ValueError(f"Unexpected mimic on {name}")
        if not arm:
            limits = node.find("limit").attrib
            grip_limits.append(vector((limits["lower"], limits["upper"]), 2))
        axis = attr_vec(node.find("axis"), "xyz", "1 0 0")
        norm = math.hypot(*axis)
        if not math.isclose(norm, 1.0, rel_tol=0, abs_tol=1e-8):
            raise ValueError(f"Expected a unit axis for {name}")
        axis = tuple(x / norm for x in axis)
        origin = node.find("origin")
        xyz = attr_vec(origin, "xyz", "0 0 0")
        rot = origin_rotation(attr_vec(origin, "rpy", "0 0 0"))
        inertial = links[children[i]].find("inertial")
        mass = number(inertial.find("mass").attrib["value"]) if inertial is not None else 0.0
        if mass < 0:
            raise ValueError(f"Negative mass for {children[i]}")
        com = attr_vec(None if inertial is None else inertial.find("origin"), "xyz", "0 0 0")
        lines.extend([f"    {{ /* {name}: {children[i]} */", f"        {parent}, {c_float(mass)},",
                      f"        {initializer(xyz)}, {initializer(axis)}, {initializer(com)},",
                      f"        {initializer((rot,))},", "    },"])
    (lo, hi), (right_lo, right_hi) = grip_limits
    if not lo < hi or (lo, hi) != (-right_hi, -right_lo):
        raise ValueError("Expected mirrored J6L/J6R limits")
    lines.append("};")
    for name, values, length in (
        ("gravity", cfg["gravity_vector"], 3),
        ("base_gains", cfg["controller"]["gravity_gains"], 6),
        ("payload_gains", payload["gravity_gains"], 6),
        ("payload_com", payload["com_in_frame_m"], 3),
    ):
        lines.append(f"static const float {name}[{length}] = {initializer(vector(values, length))};")
    for name, value in (("payload_mass", payload_mass), ("left_min", lo), ("left_max", hi)):
        lines.append(f"static const float {name} = {c_float(value)};")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="fail if checked-in constants differ")
    args = parser.parse_args()
    source = TARGET.read_text()
    before, rest = source.split(START)
    _, after = rest.split(END)
    updated = before + START + generate() + END + after
    if args.check:
        if source != updated:
            parser.exit(1, f"{TARGET.name} constants are stale; rerun {Path(__file__).name}\n")
    elif source != updated:
        TARGET.write_text(updated)


if __name__ == "__main__":
    main()
