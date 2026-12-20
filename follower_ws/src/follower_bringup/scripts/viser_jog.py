#!/usr/bin/env python3
"""Local-only Viser preview with explicitly confirmed motion and payload requests.

No hardware access, enable operation, command publisher, or automatic movement.
"""

from __future__ import annotations

import argparse
import json
import math
import threading
import time
import uuid
from pathlib import Path

JOINTS = tuple(f"J{i}" for i in range(6)) + ("J6L",)
STALE_SECONDS = 0.5
MAX_ARM_STEP = math.pi / 3  # 60 degrees; server remains authoritative
MAX_GRIP_STEP = 0.010  # cumulative m
MAX_PATH_POINTS = 100
MOTION_STATE_KEYS = ("home_state", "gripper_home_state", "jog_state", "path_state",
                     "gripper_command_state")
IDLE_MOTION_STATES = ("disabled", "idle", "succeeded", "cancelled", "not_reached")


def path_times(positions):
    """Compatibility export of the shared preview/execution trajectory contract."""
    from follower_gravity.motion_contract import path_times as shared_path_times

    return shared_path_times(positions)


def path_sample(positions, times, elapsed):
    """Compatibility export; preview and execution use exactly one interpolator."""
    from follower_gravity.motion_contract import path_sample as shared_path_sample

    return shared_path_sample(positions, times, elapsed)


def path_start_matches(values, start, opening):
    return (all(name in values and math.isfinite(values[name])
                and abs(values[name]-start[i]) <= 0.02 for i, name in enumerate(JOINTS[:6]))
            and "J6L" in values and math.isfinite(values["J6L"])
            and abs(values["J6L"]-opening) <= 0.001)


def validate_target(joint: str, target: float, measured: dict[str, float],
                    limits: dict[str, tuple[float, float]]) -> tuple[bool, str]:
    """Pure validation of a *single* absolute URDF-coordinate target."""
    if joint not in JOINTS or joint not in limits or joint not in measured:
        return False, "关节或实测反馈缺失"
    current = measured[joint]
    if not math.isfinite(target) or not math.isfinite(current):
        return False, "非有限数值"
    low, high = limits[joint]
    if not low <= target <= high:
        return False, f"越过原始 URDF 限位 [{low:.4f}, {high:.4f}]"
    max_step = MAX_GRIP_STEP if joint == "J6L" else MAX_ARM_STEP
    if abs(target - current) > max_step + 1e-9:
        return False, f"单次目标差不得超过 {max_step:g} {'m' if joint == 'J6L' else 'rad'}"
    if abs(target - current) < 1e-7:
        return False, "目标与实测值相同"
    return True, "目标有效（仅预览，尚未发送）"


def decode_status(raw: str) -> dict:
    try:
        status = json.loads(raw)
    except (TypeError, ValueError):
        return {}
    return status if isinstance(status, dict) else {}


def healthy_viser_status(status: dict) -> bool:
    return (status.get("active") is True
            and status.get("feedback_valid") is True and status.get("fault") == ""
            and status.get("operation_mode") == "viser")


def parse_status(raw: str) -> bool:
    """Fail closed unless explicit active, valid feedback and no fault."""
    return healthy_viser_status(decode_status(raw))


def fresh_and_active(now: float, joints_stamp: float, status_stamp: float,
                     active: bool) -> bool:
    return (active and joints_stamp > 0 and status_stamp > 0
            and 0 <= now - joints_stamp <= STALE_SECONDS
            and 0 <= now - status_stamp <= STALE_SECONDS)


def preview_fresh(now, joints_stamp, status_stamp, active, readonly=False):
    """Read-only preview needs fresh measured joints, never active permission."""
    if readonly:
        return joints_stamp > 0 and 0 <= now - joints_stamp <= STALE_SECONDS
    return fresh_and_active(now, joints_stamp, status_stamp, active)


def payload_scale(status):
    scale = status.get("payload_scale")
    return scale if type(scale) in (int, float) and 0 <= scale <= 1 else None


def gripper_payload_clear(status):
    return status.get("payload_attached") is False and payload_scale(status) == 0


def payload_allowed(now, joints_stamp, status_stamp, status, attached):
    """Check one coherent controller report; an unknown motion state is not idle."""
    if not fresh_and_active(now, joints_stamp, status_stamp, healthy_viser_status(status)):
        return False, "必须有新鲜实测及健康的 active viser 状态"
    if (status.get("payload_home_active") is not False or
            any(status.get(key) not in IDLE_MOTION_STATES for key in MOTION_STATE_KEYS)):
        return False, "运动未结束或状态未知，禁止切换负载补偿"
    if (status.get("payload_configured") is not True or
            type(status.get("payload_attached")) is not bool or payload_scale(status) is None):
        return False, "负载未配置或反馈不完整"
    if status["payload_attached"] is attached:
        return False, "负载补偿已经处于所选状态"
    return True, "可手动确认"


def planning_config():
    """Read installed controller values and overlay only planning position bounds."""
    from ament_index_python.packages import get_package_share_directory
    from follower_gravity.control import load_control_profile
    from follower_gravity.motion_contract import load_planning_axes

    config_path = Path(get_package_share_directory("follower_gravity")) / "config/follower.viser.yaml"
    cfg = load_control_profile(config_path)
    if cfg.get("operation_mode") != "viser":
        raise ValueError("规划配置不是 viser 模式")
    axes = load_planning_axes(cfg["joints"], config_path.parent / "planning_limits.yaml")
    return config_path, cfg, axes


def model_files():
    """Resolve the original description from the installed ROS package."""
    from ament_index_python.packages import get_package_share_directory

    description = Path(get_package_share_directory("follower_description"))
    urdf = description / "urdf" / "follower.urdf"
    if not urdf.is_file():
        raise FileNotFoundError(f"原始从臂 URDF 不存在: {urdf}")
    return urdf, description


def load_visuals(urdf, description):
    """Pinocchio preserves original URDF joint origins, axes, and visual offsets."""
    import pinocchio as pin
    import trimesh

    model = pin.buildModelFromUrdf(str(urdf))
    geometry = pin.buildGeomFromUrdf(
        model, str(urdf), pin.GeometryType.VISUAL, [str(description.parent)]
    )
    limits = {}
    for joint in JOINTS:
        idx = model.getJointId(joint)
        if idx >= model.njoints:
            raise ValueError(f"URDF 缺少 {joint}")
        q_idx = model.idx_qs[idx]
        limits[joint] = (float(model.lowerPositionLimit[q_idx]),
                         float(model.upperPositionLimit[q_idx]))
    meshes = []
    for geom in geometry.geometryObjects:
        if not geom.meshPath or not Path(geom.meshPath).is_file():
            raise FileNotFoundError(f"URDF mesh 缺失: {geom.meshPath}")
        mesh = trimesh.load(geom.meshPath, force="mesh")
        meshes.append((geom, mesh))
    return model, limits, meshes


class FeedbackNode:
    """Feedback subscriptions and explicit service clients; no hardware access."""

    def __init__(self, readonly=False):
        import rclpy
        from follower_interfaces.srv import Jog, ExecutePath
        from std_srvs.srv import SetBool, Trigger
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String

        self.rclpy = rclpy
        self.readonly = readonly
        self.Jog = Jog
        self.ExecutePath = ExecutePath
        self.Trigger = Trigger
        self.SetBool = SetBool
        self.node = rclpy.create_node("follower_viser_jog")
        self.lock = threading.Lock()
        self.measured: dict[str, float] = {}
        self.joints_stamp = 0.0
        self.status_stamp = 0.0
        self.active = False
        self.jog_state = "unknown"
        self.path_status = {}
        self.control_status = {}
        self.client = self.node.create_client(Jog, "/follower_gravity/jog") if not readonly else None
        self.path_client = self.node.create_client(ExecutePath, "/follower_gravity/execute_path") if not readonly else None
        self.cancel_client = self.node.create_client(Trigger, "/follower_gravity/cancel_path") if not readonly else None
        self.payload_client = (self.node.create_client(SetBool, "/follower_gravity/payload_attached")
                               if not readonly else None)

        def joints_callback(msg):
            if (len(msg.name) != len(msg.position)
                    or len(set(msg.name)) != len(msg.name)):
                return
            values = dict(zip(msg.name, msg.position))
            if not all(name in values and math.isfinite(values[name]) for name in JOINTS):
                return
            # Require both original URDF finger coordinates to avoid a fake gripper.
            if "J6R" not in values or not math.isfinite(values["J6R"]):
                return
            if abs(values["J6R"] + values["J6L"]) > 0.002:
                return
            with self.lock:
                self.measured = {name: float(values[name]) for name in JOINTS}
                self.joints_stamp = time.monotonic()

        def status_callback(msg):
            status = decode_status(msg.data)
            with self.lock:
                self.active = not self.readonly and healthy_viser_status(status)
                self.jog_state = str(status.get("jog_state", "unknown"))
                self.path_status = {key: status.get(key) for key in
                                    ("path_state", "path_plan_id", "path_reason", "path_duration")}
                self.control_status = status
                self.status_stamp = time.monotonic()

        self.node.create_subscription(JointState, "/follower_display/joint_states" if readonly else "/follower/joint_states",
                                      joints_callback, 10)
        self.node.create_subscription(String, "/follower_gravity/control_status",
                                      status_callback, 10)

    def snapshot(self):
        with self.lock:
            return (dict(self.measured), self.joints_stamp, self.status_stamp,
                    self.active, self.jog_state)

    def call_jog(self, joint, target):
        if self.readonly:raise RuntimeError('Read-only mapping viewer cannot send motion')
        req = self.Jog.Request()
        req.joint_name = joint
        req.target = target
        return self.client.call_async(req)

    def path_snapshot(self):
        with self.lock:
            return dict(self.path_status)

    def payload_snapshot(self):
        with self.lock:
            return self.joints_stamp, self.status_stamp, dict(self.control_status)

    def call_payload(self, attached):
        if self.readonly:
            raise RuntimeError("Read-only mapping viewer cannot change payload compensation")
        with self.lock:
            allowed, reason = payload_allowed(time.monotonic(), self.joints_stamp,
                                              self.status_stamp, self.control_status, attached)
            if not allowed:
                raise RuntimeError(reason)
            if not self.payload_client.service_is_ready():
                raise RuntimeError("负载服务不可用")
            req = self.SetBool.Request()
            req.data = attached
            return self.payload_client.call_async(req)

    def call_path(self, plan):
        if self.readonly:raise RuntimeError('Read-only mapping viewer cannot send path')
        req = self.ExecutePath.Request()
        req.positions = [float(x) for row in plan["positions"] for x in row]
        req.times = list(plan["times"])
        req.gripper_position = plan["opening"]
        req.plan_id = plan["id"]
        return self.path_client.call_async(req)


class CartesianPathUI:
    """Offline planning worker; render-only tick and separately confirmed sending."""

    def __init__(self, server, feedback, urdf, visuals, jog_busy, clear_jog, configuration=None,
                 action_lock=None, payload_busy=None):
        self.feedback, self.jog_busy, self.clear_jog = feedback, jog_busy, clear_jog
        self.configuration = configuration
        self.lock = action_lock if action_lock is not None else threading.RLock()
        self.payload_busy = payload_busy if payload_busy is not None else lambda: False
        self.plan = None
        self.generation = 0
        self.planning = False
        self.pending_start = None
        self.future = self.cancel_future = None
        self.sent_id = None
        self.requested = False
        self.watched = False
        self.animation_start = 0.
        self.line = None
        self.model = self.data = self.planner = None
        self.urdf = urdf
        self.server = server
        self.ghosts = []
        for geom, mesh in visuals:
            mesh = mesh.copy()
            mesh.visual.vertex_colors = [240, 160, 40, 140]
            self.ghosts.append((geom, server.scene.add_mesh_trimesh(
                f"/cartesian_preview/{geom.name}", mesh, visible=False)))
        with server.gui.add_folder("末端 XYZ 直线路径（独立预览 / 发送）"):
            server.gui.add_markdown(
                "**末端 frame=j5_Link：J5 末端夹爪基座，不是指尖或标定 TCP。** "
                "XYZ 为原始 URDF 基座坐标 (m)，固定规划起始朝向和夹爪开度。"
                " **仅运动学预览，不是动力学仿真，无避障、无完整动力学认证**；"
                "预览与真机共用逐段关节 min-jerk 插值，"
                "存在笛卡尔离散误差。橙色模型和折线仅预览，不是安全证明。")
            self.xyz = [server.gui.add_number(f"目标 {axis} (m)", initial_value=0., step=0.001)
                        for axis in "XYZ"]
            self.fill = server.gui.add_button("填入当前末端 XYZ（j5_Link，不会运动）")
            self.make = server.gui.add_button("① 规划完整路径（不会运动）")
            self.replay = server.gui.add_button("重播完整关节动画", disabled=True)
            self.info = server.gui.add_text("路径预览", initial_value="尚未规划", disabled=True)
            self.request = server.gui.add_button("② 请求发送路径（仍不会运动）", disabled=True)
            self.risk = server.gui.add_checkbox("③ 已看完整动画，确认全路径及夹爪风险", initial_value=False)
            self.send = server.gui.add_button("④ 二次确认执行整条路径 ⚠ 实物会动", disabled=True)
            self.cancel = server.gui.add_button("取消本地预览" if feedback.readonly else "取消正在执行的路径（不使能）")
            self.result = server.gui.add_text("路径执行状态", initial_value="未发送", disabled=True)
        self.target_syncing = False
        self.target_handle = server.scene.add_transform_controls(
            "/cartesian_target", scale=0.12, disable_rotations=True,
            position=(0., 0., 0.))
        self.target_ball = server.scene.add_icosphere(
            "/cartesian_target/ball", radius=0.012, color=(255, 180, 40))
        for field in self.xyz:
            field.on_update(self._xyz_changed)
        self.target_handle.on_update(self._handle_changed)
        self.make.on_click(self._make)
        self.fill.on_click(self._fill)
        self.replay.on_click(self._replay)
        self.request.on_click(self._request)
        self.risk.on_update(self._risk)
        self.send.on_click(self._send)
        self.cancel.on_click(self._cancel)

    def _xyz_changed(self, _event):
        with self.lock:
            if self.target_syncing:
                return
            xyz = tuple(float(field.value) for field in self.xyz)
            self.invalidate("XYZ 改变，路径及确认失效；小球仅为目标预览")
            if all(map(math.isfinite, xyz)):
                self.target_syncing = True
                try:
                    self.target_handle.position = xyz
                finally:
                    self.target_syncing = False

    def _handle_changed(self, _event):
        with self.lock:
            if self.target_syncing:
                return
            xyz = tuple(float(value) for value in self.target_handle.position)
            if not all(map(math.isfinite, xyz)):
                self.invalidate("手柄坐标非有限，禁止规划/发送")
                return
            self.target_syncing = True
            try:
                for field, value in zip(self.xyz, xyz):
                    field.value = value
            finally:
                self.target_syncing = False
            self.invalidate("手柄目标改变，请重新规划；拖动不会控制真机")

    def busy(self):
        with self.lock:
            return (self.future is not None or
                    (not self.feedback.readonly and
                     self.feedback.path_snapshot().get("path_state") in ("moving", "settling")))

    def invalidate(self, reason):
        with self.lock:
            self.generation += 1
            self.plan = None
            self.pending_start = None
            self.requested = self.watched = False
            self.request.disabled = self.send.disabled = self.replay.disabled = True
            self.risk.value = False
            self.info.value = reason
            if self.line is not None:
                self.line.remove()
                self.line = None
            for _, handle in self.ghosts:
                handle.visible = False

    def _valid(self, plan, require_service=False):
        if require_service and self.feedback.readonly:
            return False, "只读模式禁止发送，不创建运动服务客户端"
        values, js, ss, active, _ = self.feedback.snapshot()
        gate = fresh_and_active if require_service else lambda now, js, ss, active: preview_fresh(
            now, js, ss, active, self.feedback.readonly)
        if not gate(time.monotonic(), js, ss, active):
            return False, "完整实测或所需 active viser 状态已过期"
        if not path_start_matches(values, plan["start"], plan["opening"]):
            return False, "实测偏离规划起点 >0.02 rad 或夹爪 >0.001 m"
        if tuple(float(field.value) for field in self.xyz) != plan["target"]:
            return False, "目标已改变"
        if self.jog_busy() or self.busy():
            return False, "本页已有运动服务请求；服务端还将独立复核互斥"
        if require_service and self.payload_busy():
            return False, "负载请求尚未确认，请等待控制器状态"
        if require_service and not self.feedback.path_client.service_is_ready():
            return False, "ExecutePath 服务不可用"
        return True, "有效"

    def _make(self, _event):
        with self.lock:
            if self.planning or self.busy() or self.jog_busy():
                return
            self.invalidate("正在后台规划完整路径…")
            values, js, ss, active, _ = self.feedback.snapshot()
            if not preview_fresh(time.monotonic(), js, ss, active, self.feedback.readonly):
                self.info.value = "必须先有新鲜完整实测；控制模式另需 active viser 状态"
                return
            target = tuple(float(field.value) for field in self.xyz)
            if not all(map(math.isfinite, target)):
                self.info.value = "目标 XYZ 必须有限"
                return
            generation = self.generation
            start = [values[name] for name in JOINTS[:6]]
            opening = values["J6L"]
            self.pending_start = (start, opening)
            self.planning = True
            self.make.disabled = True

        def worker():
            try:
                import numpy as np
                import pinocchio as pin
                from follower_gravity.cartesian import CartesianPlanner
                from follower_gravity.path_motion import PathMotion

                if self.planner is None:
                    _, _, self.axes = self.configuration or planning_config()
                    self.planner = CartesianPlanner(str(self.urdf), self.axes)
                    self.model = pin.buildModelFromUrdf(str(self.urdf))
                    self.data = self.model.createData()
                planned = self.planner.plan(start, opening, target)
                positions = np.asarray(planned["positions"], dtype=float)
                times = path_times(positions)
                xyz = np.asarray(planned["xyz"], dtype=float)
                if xyz.shape != (len(positions), 3) or not np.isfinite(xyz).all():
                    raise ValueError("规划末端折线无效")
                if not np.allclose(positions[0], start, atol=1e-8, rtol=0):
                    raise ValueError("路径首点不等于实测起点")
                if planned["frame"] != "j5_Link":
                    raise ValueError("不支持的末端 frame")
                plan = dict(planned, positions=positions.tolist(), times=times,
                            start=start, opening=opening, target=target, id=str(uuid.uuid4()))
                # Pure admission check only: no ROS, CAN, or motion is involved.
                PathMotion(self.axes).start(plan["positions"], times, start,
                                            [0.]*6, 0., plan["id"])
                with self.lock:
                    if generation != self.generation:
                        return
                    self.plan = plan
                    ok, reason = self._valid(plan)
                    if not ok:
                        self.invalidate(reason)
                        return
                    segments = np.stack((xyz[:-1], xyz[1:]), axis=1)
                    self.line = self.server.scene.add_line_segments(
                        "/cartesian_path", points=segments,
                        colors=np.broadcast_to(np.array([240, 160, 40], dtype=np.uint8), segments.shape),
                        thickness=0.003)
                    self.animation_start = time.monotonic()
                    self.replay.disabled = False
                    for _, handle in self.ghosts:
                        handle.visible = True
            except Exception as exc:
                with self.lock:
                    if generation == self.generation:
                        self.invalidate(f"整条规划失败：{exc}")
            finally:
                with self.lock:
                    self.planning = False
                    self.make.disabled = False
        threading.Thread(target=worker, name="cartesian-planning", daemon=True).start()

    def _fill(self, _event):
        with self.lock:
            if self.planning:
                return
            self.invalidate("正在后台读取当前 j5_Link 坐标…")
            values, js, ss, active, _ = self.feedback.snapshot()
            if not preview_fresh(time.monotonic(), js, ss, active, self.feedback.readonly):
                self.info.value = "需要新鲜完整实测；控制模式另需 active viser 状态才能填入"
                return
            generation = self.generation
            self.planning = True
            self.fill.disabled = self.make.disabled = True

        def worker():
            try:
                import pinocchio as pin

                model = pin.buildModelFromUrdf(str(self.urdf))
                data = model.createData()
                q = pin.neutral(model)
                for name in JOINTS:
                    q[model.idx_qs[model.getJointId(name)]] = values[name]
                q[model.idx_qs[model.getJointId("J6R")]] = -values["J6L"]
                pin.forwardKinematics(model, data, q)
                pin.updateFramePlacements(model, data)
                xyz = data.oMf[model.getFrameId("j5_Link")].translation
                with self.lock:
                    if generation == self.generation:
                        for field, value in zip(self.xyz, xyz):
                            field.value = float(value)
                        self.info.value = "已填入实测 j5_Link XYZ；请修改目标后单独点击规划"
            except Exception as exc:
                with self.lock:
                    if generation == self.generation:
                        self.invalidate(f"读取末端失败：{exc}")
            finally:
                with self.lock:
                    self.planning = False
                    self.fill.disabled = self.make.disabled = False
        threading.Thread(target=worker, name="cartesian-fill", daemon=True).start()

    def _replay(self, _event):
        with self.lock:
            if self.plan is not None:
                self.animation_start = time.monotonic()
                self.watched = self.requested = False
                self.request.disabled = self.send.disabled = True
                self.risk.value = False

    def _request(self, _event):
        with self.lock:
            if self.plan is None or not self.watched:
                return
            ok, reason = self._valid(self.plan, require_service=True)
            if not ok:
                self.invalidate(reason)
                return
            self.requested = True
            self.risk.value = False
            self.send.disabled = True
            self.info.value = "已准备；请勾选风险，再点④二次确认才会调用 ExecutePath"

    def _risk(self, _event):
        with self.lock:
            self.send.disabled = self.feedback.readonly or not (self.requested and self.risk.value and self.plan is not None)

    def _send(self, _event):
        with self.lock:
            if self.plan is None or not self.requested or not self.risk.value:
                return
            ok, reason = self._valid(self.plan, require_service=True)
            if not ok:
                self.invalidate(reason)
                return
            self.clear_jog("路径发送：逐轴预览及确认失效")
            try:
                self.future = self.feedback.call_path(self.plan)
                self.sent_id = self.plan["id"]
                self.result.value = f"已提交 plan_id={self.plan['id']}；等待 accepted，非完成证明"
            except Exception as exc:
                self.result.value = f"调用失败：{exc}"
            self.invalidate("路径已消费；再次执行必须重新规划和确认")

    def _cancel(self, _event):
        with self.lock:
            self.invalidate("已取消本地预览及确认")
            if self.feedback.readonly:
                self.result.value = "只读模式：仅取消本地预览，未调用任何服务"
                return
            values, js, ss, active, _ = self.feedback.snapshot()
            if not fresh_and_active(time.monotonic(), js, ss, active):
                self.result.value = "状态/实测不新鲜：未调用取消服务；请使用既有安全停机手段"
                return
            if self.cancel_future is not None or not self.feedback.cancel_client.service_is_ready():
                self.result.value = "取消服务不可用或请求处理中"
                return
            try:
                self.cancel_future = self.feedback.cancel_client.call_async(self.feedback.Trigger.Request())
                self.result.value = "已请求取消；等待服务回应"
            except Exception as exc:
                self.result.value = f"取消调用失败：{exc}"

    def tick(self, now):
        import pinocchio as pin

        with self.lock:
            if self.planning and self.pending_start is not None:
                values, js, ss, active, _ = self.feedback.snapshot()
                if (not preview_fresh(now, js, ss, active, self.feedback.readonly) or
                        not path_start_matches(values, *self.pending_start)):
                    self.invalidate("规划期间掉线或起点漂移；此次后台结果将丢弃，必须重新规划")
            for attr, accepted_name in (("future", "accepted"), ("cancel_future", "success")):
                future = getattr(self, attr)
                if future is not None and future.done():
                    try:
                        result = future.result()
                        reason = result.reason if attr == "future" else result.message
                        self.result.value = ("已接受：" if getattr(result, accepted_name) else "已拒绝：") + reason + "；服务接受不等于运动完成"
                    except Exception as exc:
                        self.result.value = f"服务失败：{exc}"
                    setattr(self, attr, None)
            status = self.feedback.path_snapshot()
            _, js, ss, active, _ = self.feedback.snapshot()
            if (self.sent_id is not None and status.get("path_plan_id") == self.sent_id
                    and fresh_and_active(now, js, ss, active)):
                self.result.value = (f"plan_id={self.sent_id}；path_state={status.get('path_state')}；"
                                     f"{status.get('path_reason', '')}；时长={status.get('path_duration')}；"
                                     "状态仅匹配本次 plan_id，不以 accepted 作为完成")
            plan = self.plan
            if plan is None:
                return
            ok, reason = self._valid(plan)
            if not ok:
                self.invalidate(reason)
                return
            elapsed = max(0., now-self.animation_start)
            self.watched = self.watched or elapsed >= plan["times"][-1]
            self.request.disabled = self.feedback.readonly or not self.watched
            if not self.requested:
                self.info.value = (f"{plan['frame']} / {len(plan['positions'])} 点 / {plan['times'][-1]:.2f}s；"
                                   f"动画 {min(elapsed, plan['times'][-1]):.2f}s；plan_id={plan['id']}；"
                                   + ("只读运动学预览，永不发送" if self.feedback.readonly else
                                      "完整预览结束，可请求发送" if self.watched else "完整动画中，尚不可发送"))
            q = pin.neutral(self.model)
            for name, value in zip(JOINTS[:6], path_sample(plan["positions"], plan["times"], elapsed)):
                q[self.model.idx_qs[self.model.getJointId(name)]] = value
            for name, value in (("J6L", plan["opening"]), ("J6R", -plan["opening"])):
                q[self.model.idx_qs[self.model.getJointId(name)]] = value
            pin.forwardKinematics(self.model, self.data, q)
            for geom, handle in self.ghosts:
                pose = self.data.oMi[geom.parentJoint] * geom.placement
                quat = pin.Quaternion(pose.rotation)
                quat.normalize()
                handle.position = tuple(float(x) for x in pose.translation)
                handle.wxyz = (float(quat.w), float(quat.x), float(quat.y), float(quat.z))


class PayloadUI:
    """Manual compensation only; the reported state never infers a physical grasp."""

    def __init__(self, server, feedback, action_lock, motion_busy):
        self.feedback = feedback
        self.lock, self.motion_busy = action_lock, motion_busy
        self.future = None
        self.awaiting_state = None
        self.confirm, self.button = {}, {}
        with server.gui.add_folder("手动负载重力补偿（不会驱动夹爪或使能）"):
            server.gui.add_markdown(
                "**负载状态由控制器回报，不代表检测到实际抓取。** 不根据夹爪位置或电流自动切换；"
                "切换会改变补偿力矩。**要打开夹爪，先可靠支撑负载，再确认停用，并等待补偿比例归零。**"
                + (" **只读：不创建负载服务客户端，不发送。**" if feedback.readonly else ""))
            self.status = server.gui.add_text("控制器负载状态", initial_value="等待状态", disabled=True)
            if not feedback.readonly:
                for attached, label, button in (
                    (True, "我已确认夹爪实际牢固抓住已配置的负载", "确认启用负载补偿"),
                    (False, "我已确认负载已释放或由外部可靠支撑", "确认停用负载补偿"),
                ):
                    self.confirm[attached] = server.gui.add_checkbox(label, initial_value=False, disabled=True)
                    self.button[attached] = server.gui.add_button(button, disabled=True)
                    self.confirm[attached].on_update(self._update)
                    self.button[attached].on_click(lambda _event, desired=attached: self._send(desired))
                self.result = server.gui.add_text("负载请求结果", initial_value="未请求", disabled=True)

    def busy(self):
        with self.lock:
            return self.future is not None or self.awaiting_state is not None

    def _availability(self):
        js, ss, status = self.feedback.payload_snapshot()
        now = time.monotonic()
        if self.busy():
            reason = "等待上一个负载请求响应及控制器状态"
        elif self.motion_busy():
            reason = "本页运动服务请求处理中"
        elif not self.feedback.payload_client.service_is_ready():
            reason = "负载服务不可用"
        else:
            return {attached: payload_allowed(now, js, ss, status, attached)
                    for attached in (True, False)}
        return {True: (False, reason), False: (False, reason)}

    def _sync_controls(self):
        available = self._availability()
        for attached, (ok, _reason) in available.items():
            confirmation = self.confirm[attached]
            confirmation.disabled = not ok
            if not ok and confirmation.value:
                confirmation.value = False
            self.button[attached].disabled = not (ok and confirmation.value)
        return available

    def _update(self, _event):
        with self.lock:
            self._sync_controls()

    def _send(self, attached):
        with self.lock:
            if self.feedback.readonly:
                return
            ok, reason = self._sync_controls()[attached]
            if not ok or not self.confirm[attached].value:
                self.result.value = f"未发送：{reason if not ok else '必须单独确认物理负载状态'}"
                return
            for confirmation in self.confirm.values():
                confirmation.value = False
            try:
                self.future = self.feedback.call_payload(attached)
                self.awaiting_state = attached
                self.result.value = "已请求切换；等待服务响应和反馈，不代表已抓取或补偿到位"
            except Exception as exc:
                self.result.value = f"调用失败：{exc}"
            self._sync_controls()

    def tick(self):
        with self.lock:
            _, stamp, status = self.feedback.payload_snapshot()
            now = time.monotonic()
            status_fresh = stamp > 0 and 0 <= now - stamp <= STALE_SECONDS
            if status_fresh:
                def boolean(field):
                    value = status.get(field)
                    return str(value).lower() if type(value) is bool else "未知"

                scale = payload_scale(status)
                text = (f"payload_configured={boolean('payload_configured')}；"
                        f"payload_attached={boolean('payload_attached')}；"
                        f"payload_scale={f'{scale:.3f}' if scale is not None else '未知'}")
            else:
                text = "负载反馈缺失/过期：payload_configured=未知；payload_attached=未知；payload_scale=未知"
            if self.feedback.readonly:
                self.status.value = text
                return
            if self.future is not None and self.future.done():
                try:
                    response = self.future.result()
                    self.result.value = (("已接受：" if response.success else "已拒绝：")
                                         + response.message + "；实际补偿比例见控制器回报")
                    if not response.success:
                        self.awaiting_state = None
                except Exception as exc:
                    self.result.value = f"服务失败：{exc}"
                    self.awaiting_state = None
                self.future = None
            if (self.future is None and self.awaiting_state is not None and status_fresh and
                    status.get("payload_attached") is self.awaiting_state):
                self.awaiting_state = None
            available = self._sync_controls()
            desired = status.get("payload_attached") is not True
            self.status.value = f"{text}；{available[desired][1]}"


def main():
    parser = argparse.ArgumentParser(description="本机 Viser 从臂点动目标预览（明确确认才发服务）")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--readonly", action="store_true", help="Read-only XOUT mapping display, no service clients")
    args = parser.parse_args()
    import pinocchio as pin
    import viser
    import rclpy

    urdf, description = model_files()
    model, limits, visuals = load_visuals(urdf, description)
    import yaml
    from ament_index_python.packages import get_package_share_directory
    configuration = planning_config()
    planning_limits=yaml.safe_load((Path(get_package_share_directory('follower_gravity'))/'config/planning_limits.yaml').read_text())['joints']
    limits={name:tuple(planning_limits[name]) for name in JOINTS}
    rclpy.init(args=None)
    feedback = FeedbackNode(readonly=args.readonly)
    spin_thread = threading.Thread(target=rclpy.spin, args=(feedback.node,), daemon=True)
    spin_thread.start()
    server = viser.ViserServer(host="127.0.0.1", port=args.port)
    server.scene.set_up_direction("+z")
    server.scene.add_grid("/ground", width=1.5, height=1.5, plane="xy")
    handles = [(geom, server.scene.add_mesh_trimesh(f"/preview/{geom.name}", mesh))
               for geom, mesh in visuals]
    ghosts = []
    for geom, mesh in visuals:
        ghost_mesh = mesh.copy()
        ghost_mesh.visual.vertex_colors = [80, 220, 120, 110]
        ghosts.append((geom, server.scene.add_mesh_trimesh(
            f"/target/{geom.name}", ghost_mesh, visible=False)))
    server.gui.add_markdown(
        "**本机预览 / 默认不发送**。每次仅一个关节；目标坐标来自原始 URDF。"
        "不能使能、不能操作 CAN。**夹爪开合可能掉落物件，请先清空工作区。**"
        " **持续位置保持：启动锁存当前位置；逐轴成功后保持新目标，会主动回拉，不再自由可掰。**"
    )
    if args.readonly:
        server.gui.add_markdown('**只读真机映射核对：订阅 /follower_display/joint_states；新鲜反馈可填 XYZ、规划和播放动画；不创建服务客户端、不使能、永不发送。规划限位不裁剪实测姿态。**')
    config_path, cfg, _ = configuration
    controller = cfg["controller"]
    server.gui.add_markdown(
        f"**有效控制参数（从配置解析，非运行中控制器回读）**：`{config_path}`\n\n"
        f"J0…J5 `controller.kp = {controller['kp']}`；"
        f"`controller.kd = {controller['kd']}`；"
        f"`controller.gravity_gains = {controller['gravity_gains']}`。\n\n"
        "规划与执行读取同一 Viser 配置及 planning_limits.yaml；"
        "**动画仅为运动学预览，不是动力学仿真**，不会模拟上述增益、重力力矩或跟踪误差。")
    banner = server.gui.add_text("反馈与控制状态", initial_value="等待真实反馈", disabled=True)
    selector = server.gui.add_dropdown("预览单轴", options=list(JOINTS), initial_value="J0")
    goal = server.gui.add_number("绝对目标（J0–J5 rad；J6L m）", initial_value=0.0, step=0.001)
    target_slider = server.gui.add_slider("实时目标预览（不控制真机）",
        min=limits['J0'][0], max=limits['J0'][1], step=0.001, initial_value=0.0)
    arm_step = server.gui.add_slider("旋转轴每次步长 (°)", min=1., max=60., step=1., initial_value=5.)
    grip_step = server.gui.add_slider("夹爪每次步长 (mm)", min=.1, max=10., step=.1, initial_value=.3)
    jog_buttons = {}
    jog_values = {}
    with server.gui.add_folder("逐轴按键预览（±改目标，确认才运动）"):
        for joint in JOINTS:
            lo, hi = limits[joint]
            unit = "m" if joint == "J6L" else "rad"
            with server.gui.add_folder(f"{joint} [{lo:+.3f}, {hi:+.3f}] {unit}"):
                current = server.gui.add_text("实测位置", initial_value="等待反馈", disabled=True)
                minus = server.gui.add_button("− 预览")
                plus = server.gui.add_button("+ 预览")
            jog_buttons[joint] = (minus,plus)
            jog_values[joint] = current
    measured_text = server.gui.add_text("实测 / 目标差", initial_value="等待反馈", disabled=True)
    preview = server.gui.add_button("① 刷新预览（自动实时更新，不会发送）")
    summary = server.gui.add_text("预览", initial_value="尚无预览", disabled=True)
    send = server.gui.add_button("② 请求发送（仍不会发送）", disabled=True)
    confirm = server.gui.add_checkbox("③ 我确认单轴移动及夹爪/负载风险", initial_value=False)
    final = server.gui.add_button("④ 确认发送单轴 Jog 服务 ⚠ 实物会动", disabled=True)
    progress = server.gui.add_text("进度", initial_value="未发命令", disabled=True)
    action_lock = threading.RLock()
    state_lock = threading.Lock()
    state = {"preview": None, "requested": False, "future": None,
              "sent": None, "response": "未发命令"}
    editing = {"syncing": False}

    def snapshot_valid(joint, target):
        values, js, ss, active, _jog_state = feedback.snapshot()
        if feedback.readonly:
            return False, "只读模式禁止发送，不创建运动服务客户端", values
        if not fresh_and_active(time.monotonic(), js, ss, active):
            return False, "实测反馈或 active 控制状态离线/过期", values
        if not feedback.client.service_is_ready():
            return False, "Jog 服务不可用", values
        if payload_ui is None or payload_ui.busy():
            return False, "本页负载服务请求处理中", values
        if joint == "J6L":
            payload_js, payload_ss, payload_status = feedback.payload_snapshot()
            if (not fresh_and_active(time.monotonic(), payload_js, payload_ss,
                                     healthy_viser_status(payload_status)) or
                    not gripper_payload_clear(payload_status)):
                return False, "夹爪操作前须可靠支撑负载、确认停用并等待补偿比例归零", values
        if path_ui.busy():
            return False, "本页路径服务请求处理中；服务端独立复核运动互斥", values
        ok, reason = validate_target(joint, target, values, limits)
        return ok, reason, values

    def cancel_pending(message="目标改变，需重新预览并再次确认"):
        with state_lock:
            state["preview"] = None
            state["requested"] = False
        send.disabled = True
        final.disabled = True
        if confirm.value:
            confirm.value = False
        if summary.value != message:
            summary.value = message
        for _geom, handle in ghosts:
            handle.visible = False

    def refresh_preview():
        joint, target = str(selector.value), float(goal.value)
        values, js, _ss, _active, _jog_state = feedback.snapshot()
        cancel_pending()
        if not (js > 0 and 0 <= time.monotonic()-js <= STALE_SECONDS
                and joint in values and math.isfinite(target)
                and limits[joint][0] <= target <= limits[joint][1]):
            summary.value = "等待新鲜实测反馈，或目标超出模型范围"
            return
        with state_lock:
            state["preview"] = (joint, target, values[joint])
        for _geom, handle in ghosts:
            handle.visible = True
        ok, reason, _ = snapshot_valid(joint, target)
        summary.value = (f"实时预览 {joint}: {values[joint]:+.5f} → {target:+.5f}；"
                         "不发送电机指令。" + ("可请求发送" if ok else "禁止发送："+reason))
        send.disabled = not ok

    def jog_busy():
        with state_lock:
            return (state["future"] is not None or
                    (not feedback.readonly and feedback.snapshot()[4] in ("moving", "settling")))

    payload_ui = None
    path_ui = CartesianPathUI(server, feedback, urdf, visuals, jog_busy, cancel_pending, configuration,
                              action_lock=action_lock, payload_busy=lambda: payload_ui is None or payload_ui.busy())
    payload_ui = PayloadUI(server, feedback, action_lock,
                           lambda: (jog_busy() or path_ui.busy() or path_ui.cancel_future is not None))

    @selector.on_update
    def _(_event):
        if editing['syncing']: return
        editing["syncing"] = True
        try:
            joint = str(selector.value)
            values, *_ = feedback.snapshot()
            target_slider.min, target_slider.max = limits[joint]
            target_slider.step = 0.0001 if joint == 'J6L' else 0.001
            value = max(limits[joint][0], min(limits[joint][1], values.get(joint, 0.)))
            goal.value = value
            target_slider.value = value
        finally:
            editing["syncing"] = False
        refresh_preview()

    @goal.on_update
    def _(_event):
        if editing["syncing"]: return
        editing["syncing"] = True
        try:
            if math.isfinite(float(goal.value)):
                target_slider.value = max(target_slider.min, min(target_slider.max, float(goal.value)))
        finally:
            editing["syncing"] = False
        refresh_preview()

    @target_slider.on_update
    def _(_event):
        if editing["syncing"]: return
        editing["syncing"] = True
        try:
            goal.value = float(target_slider.value)
        finally:
            editing["syncing"] = False
        refresh_preview()

    def button_preview(joint,sign):
        def changed(_event):
            if editing['syncing']: return
            values,js,_,_,_=feedback.snapshot()
            if not (js>0 and 0<=time.monotonic()-js<=STALE_SECONDS and joint in values):
                cancel_pending('无新鲜实测反馈，不能生成点动目标')
                return
            with state_lock:
                staged=state['preview']
            base=staged[1] if staged is not None and staged[0]==joint else values[joint]
            delta=float(grip_step.value)/1000 if joint=='J6L' else math.radians(float(arm_step.value))
            candidate=max(limits[joint][0],min(limits[joint][1],base+sign*delta))
            editing['syncing'] = True
            try:
                selector.value=joint
                target_slider.min,target_slider.max=limits[joint]
                target_slider.step=0.0001 if joint=='J6L' else 0.001
                goal.value=candidate
                target_slider.value=candidate
            finally:
                editing['syncing']=False
            refresh_preview()
        return changed

    for joint, (minus,plus) in jog_buttons.items():
        minus.on_click(button_preview(joint,-1))
        plus.on_click(button_preview(joint,1))

    @preview.on_click
    def _(_event):
        refresh_preview()

    @send.on_click
    def _(_event):
        with state_lock:
            staged = state["preview"]
        if staged is None or staged[:2] != (str(selector.value), float(goal.value)):
            cancel_pending()
            return
        ok, reason, values = snapshot_valid(*staged[:2])
        if not ok or abs(values[staged[0]] - staged[2]) > 0.02:
            cancel_pending(reason if not ok else "当前位置已变化，请重新预览")
            return
        with state_lock:
            state["requested"] = True
        summary.value = "发送请求已准备；勾选风险确认，再点④才真正调用服务"
        final.disabled = not confirm.value

    @confirm.on_update
    def _(_event):
        with state_lock:
            requested = state["requested"]
        final.disabled = not requested or not confirm.value

    @final.on_click
    def _(_event):
        with action_lock:
            with state_lock:
                staged, requested, busy = state["preview"], state["requested"], state["future"]
            if not requested or not confirm.value or staged is None or busy is not None:
                return
            if staged[:2] != (str(selector.value), float(goal.value)):
                cancel_pending()
                return
            ok, reason, values = snapshot_valid(*staged[:2])
            if not ok or abs(values[staged[0]] - staged[2]) > 0.02:
                cancel_pending(reason if not ok else "反馈发生变化，必须重新预览")
                return
            with state_lock:
                if not state["requested"] or state["future"] is not None:
                    return
                state["requested"] = False
                state["preview"] = None
                state["sent"] = staged[:2]
                state["response"] = "等待服务响应"
                state["future"] = feedback.call_jog(*staged[:2])
            send.disabled = True
            final.disabled = True
            confirm.value = False
            progress.value = "服务已调用，等待 accepted；当前/目标差持续由实测计算"

    q = pin.neutral(model)
    data = model.createData()
    print(f"[viser_jog] 原始 URDF: {urdf}\n[viser_jog] 本机: http://127.0.0.1:{args.port}")
    try:
        while True:
            values, js, ss, active, jog_state = feedback.snapshot()
            now = time.monotonic()
            path_ui.tick(now)
            payload_ui.tick()
            fresh = fresh_and_active(now, js, ss, active)
            banner.value = ("只读映射：实测新鲜，禁止使能/发送" if args.readonly and js>0 and 0<=now-js<=STALE_SECONDS else "active + 实测新鲜" if fresh else
                            "禁止发送：反馈或 active 状态缺失/过期")
            joint = str(selector.value)
            for name, field in jog_values.items():
                field.value = (f"{values[name]:+.5f} {'m' if name == 'J6L' else 'rad'}"
                               if js>0 and 0<=now-js<=STALE_SECONDS and name in values else "等待新鲜反馈")
            if joint in values:
                measured_text.value = (f"{joint} 实测 {values[joint]:+.5f} / "
                                       f"目标 {float(goal.value):+.5f} / "
                                       f"差 {float(goal.value)-values[joint]:+.5f}")
            if not fresh and not (args.readonly and js>0 and 0<=now-js<=STALE_SECONDS):
                cancel_pending("离线/状态非 active：预览失效")
            with state_lock:
                future, sent, response = (state["future"], state["sent"], state["response"])
                staged = state["preview"]
            if future is not None and future.done():
                try:
                    result = future.result()
                    response = ("已接受：" if result.accepted else "已拒绝：") + result.reason
                except Exception as exc:
                    response = f"服务失败：{exc}"
                with state_lock:
                    state["response"] = response
                    state["future"] = None
            elif future is not None and sent is not None and sent[0] in values:
                progress.value = (f"等待服务响应；{sent[0]} 目标差 "
                                  f"{sent[1]-values[sent[0]]:+.5f}（仅实测，非完成证明）")
            elif sent is not None and sent[0] in values:
                progress.value = (f"{response}；jog_state={jog_state}；"
                                  f"{sent[0]} 实测目标差 {sent[1]-values[sent[0]]:+.5f}；"
                                  "服务 accepted 不等于完成")
            if values and js and now - js <= STALE_SECONDS:
                for name in JOINTS:
                    idx = model.getJointId(name)
                    q[model.idx_qs[idx]] = values[name]
                q[model.idx_qs[model.getJointId("J6R")]] = -values["J6L"]
                pin.forwardKinematics(model, data, q)
                for geom, handle in handles:
                    pose = data.oMi[geom.parentJoint] * geom.placement
                    quat = pin.Quaternion(pose.rotation)
                    quat.normalize()
                    handle.position = tuple(float(x) for x in pose.translation)
                    handle.wxyz = (float(quat.w), float(quat.x),
                                   float(quat.y), float(quat.z))
                if staged is not None:
                    q[model.idx_qs[model.getJointId(staged[0])]] = staged[1]
                    if staged[0] == "J6L":
                        q[model.idx_qs[model.getJointId("J6R")]] = -staged[1]
                    pin.forwardKinematics(model, data, q)
                    for geom, handle in ghosts:
                        pose = data.oMi[geom.parentJoint] * geom.placement
                        quat = pin.Quaternion(pose.rotation)
                        quat.normalize()
                        handle.position = tuple(float(x) for x in pose.translation)
                        handle.wxyz = (float(quat.w), float(quat.x),
                                       float(quat.y), float(quat.z))
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        feedback.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=2)


if __name__ == "__main__":
    main()
