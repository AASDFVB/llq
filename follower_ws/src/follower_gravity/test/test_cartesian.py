"""Original-URDF Cartesian IK tests: offline, no ROS graph or hardware."""

from pathlib import Path

import numpy as np
import pinocchio as pin
import pytest

from follower_gravity.cartesian import CartesianPlanner


URDF = Path(__file__).resolve().parents[2] / "follower_description/urdf/follower.urdf"
START = [.2, -.5, .8, .3, -.4, .2]


def axes():
    return [dict(name=f"J{i}", lower=-6., upper=6.) for i in range(6)]


@pytest.fixture
def planner():
    return CartesianPlanner(URDF, axes())


def test_complete_line_independent_fk_and_orientation(planner):
    start = np.array(planner.forward(START, -.025)["xyz"])
    target = start + [0, .022, 0]
    result = planner.plan(START, -.025, target)
    assert result["frame"] == "j5_Link"
    assert result["positions"][0] == START
    assert result["start_xyz"] == start.tolist()
    count = len(result["positions"]) - 1
    assert count >= 11
    model = pin.buildModelFromUrdf(str(URDF))
    data = model.createData()
    rotation = np.array(result["rotation"])
    for i, arm in enumerate(result["positions"]):
        q = pin.neutral(model)
        for name, angle in zip([f"J{j}" for j in range(6)] + ["J6L", "J6R"],
                               arm + [-.025, .025]):
            q[model.joints[model.getJointId(name)].idx_q] = angle
        pin.forwardKinematics(model, data, q)
        pin.updateFramePlacements(model, data)
        pose = data.oMf[model.getFrameId("j5_Link")]
        expected = start + (target - start) * i / count
        assert np.linalg.norm(pose.translation - expected) <= 1e-6
        assert np.linalg.norm(pin.log3(rotation @ pose.rotation.T)) <= 1e-5
        assert result["xyz"][i] == pytest.approx(pose.translation, abs=1e-12)
    assert np.max(np.abs(np.diff(result["positions"], axis=0))) <= .10
    assert np.max(np.linalg.norm(np.diff(result["xyz"], axis=0), axis=1)) <= .005


def test_gripper_is_fixed_and_not_used_as_endpoint(planner):
    pose = planner.forward(START, 0)
    assert pose == planner.forward(START, -.058)
    target = np.array(pose["xyz"]) + [0, .01, 0]
    closed = planner.plan(START, 0, target)
    opened = planner.plan(START, -.058, target)
    assert closed == opened


def test_zero_length_keeps_exact_start(planner):
    pose = planner.forward(START, -.02)
    result = planner.plan(START, -.02, pose["xyz"])
    assert result["positions"] == [START]
    assert result["xyz"] == [pose["xyz"]]


@pytest.mark.parametrize("q,opening,target", [
    ([float("nan")] * 6, 0, [0, 0, 0]),
    ([0] * 5, 0, [0, 0, 0]),
    ([0] * 6, float("inf"), [0, 0, 0]),
    ([0] * 6, -.059, [0, 0, 0]),
    ([0] * 6, .001, [0, 0, 0]),
    ([7] * 6, 0, [0, 0, 0]),
    ([0] * 6, 0, [float("nan"), 0, 0]),
    ([0] * 6, 0, [float("inf"), 0, 0]),
    ([0] * 6, 0, [0, 0]),
])
def test_invalid_inputs_fail(planner, q, opening, target):
    with pytest.raises(ValueError):
        planner.plan(q, opening, target)


def test_displacement_bound(planner):
    start = np.array(planner.forward(START, 0)["xyz"])
    with pytest.raises(ValueError, match="0.1 m"):
        planner.plan(START, 0, start + [.100001, 0, 0])


def test_unreachable_near_singularity_fails(planner):
    q = [0.] * 6
    start = np.array(planner.forward(q, 0)["xyz"])
    with pytest.raises(ValueError, match="IK failed"):
        planner.plan(q, 0, start + [.01, 0, 0])


def test_late_failure_never_returns_partial_path(planner, monkeypatch):
    original = planner._solve
    seen = []

    def fail_after_one(*args):
        seen.append(1)
        if len(seen) == 2:
            raise ValueError("deliberate late failure")
        return original(*args)

    monkeypatch.setattr(planner, "_solve", fail_after_one)
    start = np.array(planner.forward(START, 0)["xyz"])
    with pytest.raises(ValueError, match="late failure"):
        planner.plan(START, 0, start + [0, .02, 0])
    assert len(seen) == 2


def test_bad_solver_pose_and_jump_rejected(planner, monkeypatch):
    start = np.array(planner.forward(START, 0)["xyz"])
    monkeypatch.setattr(planner, "_solve", lambda q, *_: q.copy())
    with pytest.raises(ValueError, match="pose tolerance"):
        planner.plan(START, 0, start + [0, .01, 0])

    def jump(q, *_):
        q = q.copy()
        q[planner._qi[0]] += .2
        return q

    monkeypatch.setattr(planner, "_solve", jump)
    with pytest.raises(ValueError, match="joint limit/jump"):
        planner.plan(START, 0, start + [0, .01, 0])


def test_configured_limits_and_urdf_limits_intersect():
    configured = axes()
    configured[0]["lower"] = .3
    planner = CartesianPlanner(URDF, configured)
    with pytest.raises(ValueError, match="Starting arm"):
        planner.forward(START, 0)
    configured[0]["lower"] = 7
    with pytest.raises(ValueError, match="limits"):
        CartesianPlanner(URDF, configured)


def test_locked_axes_reject_motion():
    configured = axes()
    for axis, value in zip(configured, START):
        axis["lower"] = axis["upper"] = value
    planner = CartesianPlanner(URDF, configured)
    start = np.array(planner.forward(START, 0)["xyz"])
    with pytest.raises(ValueError, match="IK failed"):
        planner.plan(START, 0, start + [0, .01, 0])


@pytest.mark.parametrize("bad_axes", [[], axes()[::-1], [{}] * 6,
                                       [dict(name=f"J{i}", lower=0, upper=float("nan"))
                                        for i in range(6)]])
def test_invalid_axes_fail(bad_axes):
    with pytest.raises(ValueError):
        CartesianPlanner(URDF, bad_axes)
