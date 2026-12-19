"""Gravity torques in URDF joint coordinates (radians, metres, Nm).

The original follower URDF is required, not the visualization-only J6 model.
Pinocchio is deliberately loaded without mimic reduction: both finger coordinates
are explicitly set, so behavior does not depend on the parser's mimic support.
"""

from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin


ARM_JOINTS = tuple(f"J{i}" for i in range(6))
GRIPPER_JOINTS = ("J6L", "J6R")


def _vector(value, length, name):
    try:
        result = np.asarray(value, dtype=float)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"{name} must contain {length} finite numbers") from exc
    if result.shape != (length,) or not np.isfinite(result).all():
        raise ValueError(f"{name} must contain {length} finite numbers")
    return result


def _number(value, name):
    try:
        result = float(value)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"{name} must be a finite number") from exc
    if not np.isfinite(result):
        raise ValueError(f"{name} must be a finite number")
    return result


def _validate_urdf(path):
    try:
        root = ET.parse(path).getroot()
    except (OSError, ET.ParseError) as exc:
        raise ValueError(f"Cannot read URDF: {path}") from exc
    if root.tag != "robot":
        raise ValueError("URDF root must be robot")
    joints = root.findall("joint")
    names = [joint.get("name") for joint in joints]
    if len(names) != len(set(names)) or None in names:
        raise ValueError("URDF joint names must be present and unique")
    moving = {j.get("name"): j for j in joints if j.get("type") != "fixed"}
    if set(moving) != set(ARM_JOINTS + GRIPPER_JOINTS):
        raise ValueError("Expected exactly J0..J5 and original J6L/J6R joints")
    for name, joint in moving.items():
        expected = "revolute" if name in ARM_JOINTS else "prismatic"
        if joint.get("type") != expected:
            raise ValueError(f"{name} must be {expected}")
        axis = joint.find("axis")
        values = _vector((axis.get("xyz", "1 0 0") if axis is not None
                          else "1 0 0").split(), 3, f"{name} axis")
        if not np.isclose(np.linalg.norm(values), 1.0, atol=1e-8, rtol=0):
            raise ValueError(f"{name} axis must be a unit vector")
        limit = joint.find("limit")
        if limit is None:
            raise ValueError(f"{name} is missing limits")
        lower = _number(limit.get("lower"), f"{name} lower limit")
        upper = _number(limit.get("upper"), f"{name} upper limit")
        if lower > upper:
            raise ValueError(f"{name} lower limit exceeds upper limit")
        for attr in ("effort", "velocity"):
            if _number(limit.get(attr), f"{name} {attr}") < 0:
                raise ValueError(f"{name} {attr} must be nonnegative")
        mimic = joint.find("mimic")
        if name == "J6R":
            if (mimic is None or mimic.get("joint") != "J6L"
                    or _number(mimic.get("multiplier", "1"), "mimic multiplier") != -1
                    or _number(mimic.get("offset", "0"), "mimic offset") != 0):
                raise ValueError("J6R must mimic J6L with multiplier -1 and offset 0")
        elif mimic is not None:
            raise ValueError(f"Unexpected mimic on {name}")
    for origin in root.findall(".//inertial/origin") + root.findall("./joint/origin"):
        for attr in ("xyz", "rpy"):
            _vector(origin.get(attr, "0 0 0").split(), 3, f"origin {attr}")
    for link in root.findall("link"):
        inertial = link.find("inertial")
        if inertial is None:  # URDF permits massless reference links.
            continue
        mass_node, tensor = inertial.find("mass"), inertial.find("inertia")
        if mass_node is None or tensor is None:
            raise ValueError(f"Incomplete inertial for {link.get('name')}")
        mass = _number(mass_node.get("value"), "mass")
        if mass < 0:
            raise ValueError("Mass must be nonnegative")
        xx, xy, xz, yy, yz, zz = [
            _number(tensor.get(attr), f"inertia {attr}")
            for attr in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")
        ]
        matrix = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
        eigenvalues = np.linalg.eigvalsh(matrix)
        tolerance = 1e-12 * max(1.0, float(np.max(np.abs(eigenvalues))))
        if (eigenvalues[0] < -tolerance
                or eigenvalues[2] > eigenvalues[0] + eigenvalues[1] + tolerance
                or (mass == 0 and np.any(matrix != 0))):
            raise ValueError("Inertia must be physically valid (PSD and triangle inequality)")
    return moving


class GravityModel:
    """Fixed-base gravity compensation for J0..J5, with fingers held fixed.

    ``gravity`` is world acceleration in m/s²; ``gripper_position`` is J6L in
    metres and J6R is always its negative. ``compute`` accepts six finite
    angles in radians in name order J0..J5 and returns holding torques in Nm.
    Angles are not clamped to URDF limits. Instances own their Pinocchio data
    and must not be used concurrently without external synchronization.
    """

    def __init__(self, urdf_path, gravity=(0, 0, -9.81), gripper_position=0):
        gravity = _vector(gravity, 3, "gravity")
        gripper_position = _number(gripper_position, "gripper_position")
        path = Path(urdf_path)
        joints = _validate_urdf(path)
        for name, position in zip(GRIPPER_JOINTS, (gripper_position, -gripper_position)):
            limit = joints[name].find("limit")
            if not float(limit.get("lower")) <= position <= float(limit.get("upper")):
                raise ValueError(f"gripper_position violates {name} limits")
        try:
            self._model = pin.buildModelFromUrdf(str(path))
        except Exception as exc:
            raise ValueError(f"Cannot build URDF model: {path}") from exc
        self._model.gravity.linear = gravity
        self._model.gravity.angular = np.zeros(3)
        if self._model.nq != 8 or self._model.nv != 8:
            raise ValueError("Expected eight independent scalar coordinates before mimic reduction")
        self._q_indices, self._v_indices = {}, {}
        for name in ARM_JOINTS + GRIPPER_JOINTS:
            joint = self._model.joints[self._model.getJointId(name)]
            if joint.nq != 1 or joint.nv != 1:
                raise ValueError(f"{name} must have scalar q and v coordinates")
            self._q_indices[name], self._v_indices[name] = joint.idx_q, joint.idx_v
        moving_mass = 0.0
        for inertia in self._model.inertias[1:]:
            if (not np.isfinite(inertia.mass) or inertia.mass < 0
                    or not np.isfinite(inertia.lever).all()
                    or not np.isfinite(inertia.inertia).all()):
                raise ValueError("Invalid parsed model inertia")
            moving_mass += inertia.mass
        if moving_mass <= 0 or not np.isfinite(moving_mass):
            raise ValueError("Model must have positive finite moving mass")
        for placement in self._model.jointPlacements:
            if not np.isfinite(placement.homogeneous).all():
                raise ValueError("Invalid parsed joint placement")
        self._q = pin.neutral(self._model)
        self._q[self._q_indices["J6L"]] = gripper_position
        self._q[self._q_indices["J6R"]] = -gripper_position
        self._data = self._model.createData()

    def compute(self, positions6, gripper_position=None):
        """Return the six torques required to counter gravity (not its negative)."""
        positions = _vector(positions6, 6, "positions")
        if gripper_position is not None:
            x = _number(gripper_position, 'gripper_position')
            if not -.058 <= x <= 0:
                raise ValueError('Gripper travel outside model range')
            self._q[self._q_indices['J6L']] = x
            self._q[self._q_indices['J6R']] = -x
        for name, position in zip(ARM_JOINTS, positions):
            self._q[self._q_indices[name]] = position
        with np.errstate(over="ignore", invalid="ignore"):
            torques = pin.computeGeneralizedGravity(self._model, self._data, self._q)
        result = np.array([torques[self._v_indices[name]] for name in ARM_JOINTS])
        if not np.isfinite(result).all():
            raise ValueError("Computed gravity torque is not finite")
        return result.tolist()


def compute_outputs(model, positions, gains, limits, directions, ratios):
    """Apply gains, symmetric joint-side Nm limits, then motor conversion.

    All vectors have length six. Gains are finite (including zero or negative),
    limits are nonnegative finite joint torques, directions are exactly ±1 and
    ratios are positive finite reduction ratios. ``saturated`` is a bool list
    indicating strict clipping, not merely equality with a limit. No I/O occurs.
    """
    positions = _vector(positions, 6, "positions")
    gains = _vector(gains, 6, "gains")
    limits = _vector(limits, 6, "limits")
    directions = _vector(directions, 6, "directions")
    ratios = _vector(ratios, 6, "ratios")
    if np.any(limits < 0):
        raise ValueError("limits must be nonnegative")
    if not np.isin(directions, (-1, 1)).all():
        raise ValueError("directions must be +1 or -1")
    if np.any(ratios <= 0):
        raise ValueError("ratios must be positive")
    raw = _vector(model.compute(positions), 6, "raw_joint")
    with np.errstate(over="ignore", invalid="ignore", divide="ignore"):
        scaled = raw * gains
        joint = np.clip(scaled, -limits, limits)
        motor = directions * joint / ratios
    if not np.isfinite(scaled).all() or not np.isfinite(motor).all():
        raise ValueError("Torque scaling or motor conversion overflowed")
    return {"raw_joint": raw.tolist(), "joint": joint.tolist(),
            "motor": motor.tolist(), "saturated": (scaled != joint).tolist()}
