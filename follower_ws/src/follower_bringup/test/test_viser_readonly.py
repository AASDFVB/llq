"""Offline UI safety tests: no ROS daemon, hardware, real service or Viser server."""

import importlib.util
from pathlib import Path
from types import SimpleNamespace
import sys
import threading
from unittest.mock import Mock

import pytest


SCRIPT = Path(__file__).parents[1] / "scripts" / "viser_jog.py"
spec = importlib.util.spec_from_file_location("viser_jog_readonly_test", SCRIPT)
ui = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ui)


def field(value=None):
    return SimpleNamespace(value=value, disabled=False)


def make_ui(monkeypatch, readonly=True, active=False, js=10., ss=0.):
    monkeypatch.setattr(ui.time, "monotonic", lambda: 10.)
    values = dict.fromkeys(ui.JOINTS, 0.)
    obj = ui.CartesianPathUI.__new__(ui.CartesianPathUI)
    obj.lock = threading.RLock()
    obj.feedback = SimpleNamespace(
        readonly=readonly, snapshot=lambda: (values, js, ss, active, "unknown"),
        path_snapshot=lambda: {}, path_client=None, cancel_client=None,
        call_path=Mock(side_effect=AssertionError("must not send")))
    obj.future = obj.cancel_future = None
    obj.jog_busy = lambda: False
    obj.payload_busy = lambda: False
    obj.clear_jog = Mock()
    obj.xyz = [field(0.) for _ in range(3)]
    obj.plan = {"start": [0.]*6, "opening": 0., "target": (0., 0., 0.)}
    obj.pending_start = None
    obj.generation = 0
    obj.requested = obj.watched = True
    obj.planning = False
    obj.ghosts = []
    obj.line = None
    for name in ("request", "send", "replay", "risk", "info", "result", "make", "fill"):
        setattr(obj, name, field(False))
    return obj


@pytest.mark.parametrize("js,expected", [(10., True), (9.5, True), (9.49, False),
                                               (10.01, False), (0., False)])
def test_readonly_preview_freshness(js, expected):
    assert ui.preview_fresh(10., js, 0., False, readonly=True) is expected
    assert not ui.preview_fresh(10., js, 0., False, readonly=False)


def test_readonly_plan_valid_without_active_or_status(monkeypatch):
    obj = make_ui(monkeypatch)
    assert obj._valid(obj.plan) == (True, "有效")
    ok, reason = obj._valid(obj.plan, require_service=True)
    assert not ok and "只读" in reason
    obj.risk.value = True
    obj._send(None)
    obj.feedback.call_path.assert_not_called()


def test_readonly_stale_and_drift_reject_preview(monkeypatch):
    obj = make_ui(monkeypatch, js=9.)
    assert not obj._valid(obj.plan)[0]
    obj = make_ui(monkeypatch)
    obj.plan["start"][0] = .021
    assert not obj._valid(obj.plan)[0]


def test_writable_still_requires_active_and_fresh_status(monkeypatch):
    obj = make_ui(monkeypatch, readonly=False, active=False, ss=10.)
    assert not obj._valid(obj.plan)[0]
    obj = make_ui(monkeypatch, readonly=False, active=True, ss=9.)
    assert not obj._valid(obj.plan)[0]
    obj = make_ui(monkeypatch, readonly=False, active=True, ss=10.)
    obj.feedback.path_client = SimpleNamespace(service_is_ready=lambda: True)
    assert obj._valid(obj.plan, require_service=True)[0]
    obj.jog_busy = lambda: True
    assert not obj._valid(obj.plan, require_service=True)[0]


def test_readonly_cancel_is_local_even_without_feedback_or_clients(monkeypatch):
    obj = make_ui(monkeypatch, js=0.)
    obj.feedback.snapshot = Mock(side_effect=AssertionError("not needed for local cancel"))
    obj._cancel(None)
    assert obj.plan is None and obj.request.disabled and obj.send.disabled
    assert "未调用任何服务" in obj.result.value
    obj.feedback.snapshot.assert_not_called()


def test_readonly_make_and_fill_pass_freshness_gate(monkeypatch):
    """Capture workers: entering either background operation must not require active."""
    workers = []
    monkeypatch.setattr(ui.threading, "Thread", lambda **kwargs: SimpleNamespace(
        start=lambda: workers.append(kwargs["target"])))
    obj = make_ui(monkeypatch)
    obj._make(None)
    assert obj.planning and len(workers) == 1
    obj = make_ui(monkeypatch)
    obj._fill(None)
    assert obj.planning and len(workers) == 2


def test_readonly_animation_uses_shared_sample_and_never_enables_send(monkeypatch):
    obj = make_ui(monkeypatch)
    names = (*ui.JOINTS, "J6R")
    obj.model = SimpleNamespace(idx_qs=list(range(8)), getJointId=names.index)
    obj.data = SimpleNamespace()
    obj.sent_id = None
    obj.requested = obj.watched = False
    obj.animation_start = 9.
    obj.plan.update(positions=[[0.]*6, [.01]*6], times=[0., 1.],
                    frame="j5_Link", id="offline")
    sampled = Mock(return_value=[.01]*6)
    monkeypatch.setattr(ui, "path_sample", sampled)
    monkeypatch.setitem(sys.modules, "pinocchio", SimpleNamespace(
        neutral=lambda _: [0.]*8, forwardKinematics=Mock()))
    obj.tick(10.)
    sampled.assert_called_once_with(obj.plan["positions"], obj.plan["times"], 1.)
    assert obj.plan is not None and obj.watched and obj.request.disabled
    assert "只读运动学预览" in obj.info.value


def test_readonly_feedback_creates_no_clients(monkeypatch):
    node = SimpleNamespace(create_client=Mock(side_effect=AssertionError("no clients")),
                           create_subscription=Mock())
    monkeypatch.setitem(sys.modules, "rclpy", SimpleNamespace(create_node=lambda _: node))
    for module, names in (("follower_interfaces.srv", ("Jog", "ExecutePath")),
                          ("std_srvs.srv", ("Trigger", "SetBool")),
                          ("sensor_msgs.msg", ("JointState",)),
                          ("std_msgs.msg", ("String",))):
        monkeypatch.setitem(sys.modules, module, SimpleNamespace(
            **{name: type(name, (), {}) for name in names}))
    feedback = ui.FeedbackNode(readonly=True)
    node.create_client.assert_not_called()
    assert feedback.client is feedback.path_client is feedback.cancel_client is feedback.payload_client is None
    assert node.create_subscription.call_args_list[0].args[1] == "/follower_display/joint_states"
    for method, args in ((feedback.call_jog, ("J0", .1)), (feedback.call_path, ({},)),
                         (feedback.call_payload, (True,))):
        with pytest.raises(RuntimeError, match="Read-only"):
            method(*args)


def test_trajectory_exports_delegate_to_shared_contract(monkeypatch):
    shared = SimpleNamespace(path_times=Mock(return_value=[0., 1.]),
                             path_sample=Mock(return_value=[.5]*6))
    monkeypatch.setitem(sys.modules, "follower_gravity.motion_contract", shared)
    positions = [[0.]*6, [1.]*6]
    assert ui.path_times(positions) == [0., 1.]
    assert ui.path_sample(positions, [0., 1.], .5) == [.5]*6
    shared.path_times.assert_called_once_with(positions)
    shared.path_sample.assert_called_once_with(positions, [0., 1.], .5)


def payload_status(**changes):
    status = dict.fromkeys(ui.MOTION_STATE_KEYS, "idle")
    status.update(active=True, feedback_valid=True, fault="", operation_mode="viser",
                  payload_configured=True, payload_attached=False, payload_scale=0.,
                  payload_home_active=False)
    status.update(changes)
    return status


@pytest.mark.parametrize("change", [
    {"operation_mode": "cli"}, {"active": False}, {"feedback_valid": False}, {"fault": "fault"},
    {"payload_configured": False}, {"payload_attached": 1}, {"payload_scale": float("nan")},
    {"payload_scale": True}, {"payload_home_active": True}, {"payload_home_active": None},
] + [{key: state} for key in ui.MOTION_STATE_KEYS for state in ("moving", "settling", None)])
def test_payload_flags_block_both_switch_directions(change):
    for desired in (True, False):
        status = payload_status(payload_attached=not desired)
        status.update(change)
        assert not ui.payload_allowed(10., 10., 10., status, desired)[0]


@pytest.mark.parametrize("js,ss", [(9.49, 10.), (10., 9.49), (10., 10.01), (0., 10.)])
def test_payload_switch_requires_fresh_joints_and_status(js, ss):
    assert not ui.payload_allowed(10., js, ss, payload_status(), True)[0]
    assert not ui.payload_allowed(10., js, ss, payload_status(payload_attached=True), False)[0]


@pytest.mark.parametrize("attached,scale,clear", [(False, 0., True), (False, .1, False),
                                                   (True, 0., False), (None, 0., False)])
def test_gripper_waits_until_payload_detached_and_ramp_out_complete(attached, scale, clear):
    assert ui.gripper_payload_clear(payload_status(payload_attached=attached, payload_scale=scale)) is clear


def test_payload_send_is_manual_direction_specific_and_rechecks_idle(monkeypatch):
    monkeypatch.setattr(ui.time, "monotonic", lambda: 10.)
    status = payload_status(path_state="succeeded")
    fake_future = Mock(done=Mock(return_value=False))
    obj = ui.PayloadUI.__new__(ui.PayloadUI)
    obj.feedback = SimpleNamespace(readonly=False, payload_snapshot=lambda: (10., 10., dict(status)),
                                   payload_client=Mock(service_is_ready=Mock(return_value=True)),
                                   call_payload=Mock(return_value=fake_future))
    obj.lock = threading.RLock()
    obj.motion_busy = Mock(return_value=False)
    obj.future = obj.awaiting_state = None
    obj.status, obj.result = field(), field()
    obj.confirm = {True: field(False), False: field(False)}
    obj.button = {True: field(), False: field()}

    obj.confirm[False].value = True
    obj._send(True)
    obj.feedback.call_payload.assert_not_called()
    assert not obj.confirm[False].value

    obj.confirm[True].value = True
    obj.motion_busy.return_value = True
    obj._send(True)
    assert not obj.confirm[True].value
    obj.feedback.call_payload.assert_not_called()

    obj.motion_busy.return_value = False
    obj.confirm[True].value = True
    obj._update(None)
    assert not obj.button[True].disabled
    obj.feedback.call_payload.assert_not_called()
    obj._send(True)
    obj.feedback.call_payload.assert_called_once_with(True)
    assert not obj.confirm[True].value and obj.busy()
    assert all(button.disabled for button in obj.button.values())

    fake_future.done.return_value = True
    fake_future.result.return_value = SimpleNamespace(success=True, message="ramp-in")
    obj.tick()
    assert obj.busy() and "payload_attached=false" in obj.status.value
    status.update(payload_attached=True, payload_scale=.125)
    obj.tick()
    assert not obj.busy() and "payload_scale=0.125" in obj.status.value
    obj._send(False)
    obj.feedback.call_payload.assert_called_once_with(True)
    obj.confirm[False].value = True
    obj._send(False)
    assert [call.args for call in obj.feedback.call_payload.call_args_list] == [(True,), (False,)]


def test_planning_config_uses_resolved_viser_axes(monkeypatch):
    load_profile = Mock(return_value={"operation_mode": "viser", "joints": object()})
    load_axes = Mock(return_value=object())
    monkeypatch.setitem(sys.modules, "ament_index_python.packages", SimpleNamespace(
        get_package_share_directory=lambda _: "/offline/follower_gravity"))
    monkeypatch.setitem(sys.modules, "follower_gravity.control", SimpleNamespace(load_control_profile=load_profile))
    monkeypatch.setitem(sys.modules, "follower_gravity.motion_contract", SimpleNamespace(load_planning_axes=load_axes))
    path, cfg, axes = ui.planning_config()
    assert path == Path("/offline/follower_gravity/config/follower.viser.yaml")
    assert cfg is load_profile.return_value and axes is load_axes.return_value
    load_profile.assert_called_once_with(path)
    load_axes.assert_called_once_with(cfg["joints"], path.parent / "planning_limits.yaml")
