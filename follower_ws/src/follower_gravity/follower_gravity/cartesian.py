"""Offline, fixed-orientation Cartesian line planning; no ROS or device I/O.

Coordinates are in the URDF world/base frame, metres and radians. This is a
kinematic planner, NOT a collision checker or a timed/executable trajectory.
Instances own mutable Pinocchio data and require external synchronization.
"""

import math

import numpy as np
import pinocchio as pin

from .model import ARM_JOINTS, GRIPPER_JOINTS, _number, _validate_urdf, _vector


class CartesianPlanner:
    """Plan a complete line with J0..J5, leaving both finger coordinates fixed.

    ``axes`` is six dictionaries in J0..J5 order, with ``name``, ``lower`` and
    ``upper`` (radians). Effective limits intersect configuration and URDF.
    The explicit endpoint is j5_Link, the J5 child and both fingers' parent in
    the original follower URDF; moving finger frames are never used.

    ``plan(q6, opening_left, target_xyz)`` returns JSON-compatible ``positions``
    (list of six-angle samples), ``xyz`` (achieved three-coordinate samples),
    ``start_xyz``, ``rotation`` (constant target 3x3 matrix), and ``frame``.
    Index zero preserves the exact supplied joint values. Failure at ANY sample
    raises ValueError, never returning a successful prefix. Numerical IK can
    conservatively reject feasible paths, especially near singularities.
    """

    FRAME = "j5_Link"
    MAX_DISTANCE = 0.1
    SAMPLE_DISTANCE = 0.002
    POSITION_TOLERANCE = 1e-6
    ROTATION_TOLERANCE = 1e-5
    MAX_JOINT_JUMP = 0.10
    MAX_ITERATIONS = 250

    def __init__(self, urdf, axes):
        joints = _validate_urdf(urdf)
        if (joints["J5"].find("child").get("link") != self.FRAME
                or any(joints[name].find("parent").get("link") != self.FRAME
                       for name in GRIPPER_JOINTS)):
            raise ValueError("Expected j5_Link as fixed wrist/gripper-base frame")
        try:
            axes = list(axes)
            if len(axes) != 6 or [a["name"] for a in axes] != list(ARM_JOINTS):
                raise ValueError("axes must be ordered J0..J5")
            lower = [_number(a["lower"], "axis lower") for a in axes]
            upper = [_number(a["upper"], "axis upper") for a in axes]
        except (TypeError, KeyError) as exc:
            raise ValueError("axes must contain six name/lower/upper dictionaries") from exc
        try:
            self._model = pin.buildModelFromUrdf(str(urdf))
        except Exception as exc:
            raise ValueError("Cannot build Cartesian URDF model") from exc
        if self._model.nq != 8 or self._model.nv != 8:
            raise ValueError("Expected original eight-coordinate follower model")
        self._qi, self._vi = [], []
        for name in ARM_JOINTS + GRIPPER_JOINTS:
            joint = self._model.joints[self._model.getJointId(name)]
            if joint.nq != 1 or joint.nv != 1:
                raise ValueError(f"Expected scalar joint {name}")
            self._qi.append(joint.idx_q)
            self._vi.append(joint.idx_v)
        self._lower = np.maximum(lower, self._model.lowerPositionLimit[self._qi[:6]])
        self._upper = np.minimum(upper, self._model.upperPositionLimit[self._qi[:6]])
        if np.any(self._lower > self._upper):
            raise ValueError("Configured joint limits do not intersect URDF limits")
        self._frame = self._model.getFrameId(self.FRAME)
        if self._frame >= self._model.nframes:
            raise ValueError("Missing fixed wrist frame")
        self._data = self._model.createData()

    def _placement(self, q):
        pin.forwardKinematics(self._model, self._data, q)
        pin.updateFramePlacements(self._model, self._data)
        placement = self._data.oMf[self._frame]
        if not np.isfinite(placement.homogeneous).all():
            raise ValueError("Nonfinite Cartesian forward kinematics")
        return placement.translation.copy(), placement.rotation.copy()

    def _error(self, q, target, rotation):
        xyz, actual_rotation = self._placement(q)
        return np.concatenate((target - xyz, pin.log3(rotation @ actual_rotation.T)))

    def _solve(self, previous, target, rotation):
        q = previous.copy()
        # Balance metres against radians; this does not relax either tolerance.
        weights = np.array([1., 1., 1., .2, .2, .2])
        for _ in range(self.MAX_ITERATIONS):
            error = self._error(q, target, rotation)
            if (np.linalg.norm(error[:3]) <= self.POSITION_TOLERANCE
                    and np.linalg.norm(error[3:]) <= self.ROTATION_TOLERANCE):
                return q
            jacobian = pin.computeFrameJacobian(
                self._model, self._data, q, self._frame,
                pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)[:, self._vi[:6]]
            jacobian = weights[:, None] * jacobian
            error = weights * error
            if not np.isfinite(jacobian).all() or not np.isfinite(error).all():
                raise ValueError("Nonfinite Cartesian IK")
            improved = False
            for damping in (1e-6, 1e-4, 1e-2):
                try:
                    step = jacobian.T @ np.linalg.solve(
                        jacobian @ jacobian.T + damping ** 2 * np.eye(6), error)
                except np.linalg.LinAlgError:
                    continue
                step *= min(1., .1 / max(float(np.max(np.abs(step))), 1e-15))
                for scale in (1., .5, .25, .125, .0625):
                    candidate = q.copy()
                    candidate[self._qi[:6]] = np.clip(
                        q[self._qi[:6]] + scale * step, self._lower, self._upper)
                    next_error = weights * self._error(candidate, target, rotation)
                    if np.linalg.norm(next_error) < np.linalg.norm(error) - 1e-14:
                        q = candidate
                        improved = True
                        break
                if improved:
                    break
            if not improved:
                break
        raise ValueError("Cartesian IK failed: unreachable, constrained or singular waypoint")

    def _configuration(self, q6, opening_left):
        positions = _vector(q6, 6, "q6").copy()
        opening = _number(opening_left, "opening_left")
        if np.any(positions < self._lower) or np.any(positions > self._upper):
            raise ValueError("Starting arm position violates joint limits")
        q = pin.neutral(self._model)
        q[self._qi[:6]] = positions
        for index, value in zip(self._qi[6:], (opening, -opening)):
            if not self._model.lowerPositionLimit[index] <= value <= self._model.upperPositionLimit[index]:
                raise ValueError("opening_left violates finger limits")
            q[index] = value
        return q, positions

    def forward(self, q6, opening_left):
        """Return current ``xyz``, 3x3 ``rotation`` and ``frame`` for UI reuse."""
        q, _ = self._configuration(q6, opening_left)
        xyz, rotation = self._placement(q)
        return {"xyz": xyz.tolist(), "rotation": rotation.tolist(), "frame": self.FRAME}

    def plan(self, q6, opening_left, target_xyz):
        """Return all checked samples, or raise ValueError without a partial result."""
        target = _vector(target_xyz, 3, "target_xyz")
        q, positions = self._configuration(q6, opening_left)
        start, rotation = self._placement(q)
        distance = float(np.linalg.norm(target - start))
        if not math.isfinite(distance) or distance > self.MAX_DISTANCE:
            raise ValueError("Cartesian displacement exceeds 0.1 m")
        count = max(1, math.ceil(distance / self.SAMPLE_DISTANCE))
        path, xyz_path = [positions.tolist()], [start.tolist()]
        if distance == 0:
            count = 0
        for i in range(1, count + 1):
            waypoint = start + (target - start) * (i / count)
            candidate = self._solve(q, waypoint, rotation)
            arm = candidate[self._qi[:6]]
            if (not np.isfinite(candidate).all()
                    or np.any(arm < self._lower) or np.any(arm > self._upper)
                    or np.max(np.abs(arm - q[self._qi[:6]])) > self.MAX_JOINT_JUMP
                    or not np.array_equal(candidate[self._qi[6:]], q[self._qi[6:]])):
                raise ValueError(f"Cartesian waypoint {i}: joint limit/jump or gripper change")
            error = self._error(candidate, waypoint, rotation)
            if (np.linalg.norm(error[:3]) > self.POSITION_TOLERANCE
                    or np.linalg.norm(error[3:]) > self.ROTATION_TOLERANCE):
                raise ValueError(f"Cartesian waypoint {i}: pose tolerance exceeded")
            actual, _ = self._placement(candidate)
            path.append(arm.tolist())
            xyz_path.append(actual.tolist())
            q = candidate
        return {"positions": path, "xyz": xyz_path, "start_xyz": start.tolist(),
                "rotation": rotation.tolist(), "frame": self.FRAME}
