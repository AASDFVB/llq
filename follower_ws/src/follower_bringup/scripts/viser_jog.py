#!/usr/bin/env python3
"""Local-only Viser joint preview. Only explicit two-stage confirmation calls Jog.

No hardware access, enable operation, command publisher, or automatic movement.
"""

from __future__ import annotations

import argparse
import math
import threading
import time
from pathlib import Path

JOINTS = tuple(f"J{i}" for i in range(6)) + ("J6L",)
STALE_SECONDS = 0.5
MAX_ARM_STEP = 0.50  # cumulative rad; server remains authoritative
MAX_GRIP_STEP = 0.010  # cumulative m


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


def parse_status(raw: str) -> bool:
    """Fail closed unless explicit active, valid feedback and no fault."""
    import json

    try:
        status = json.loads(raw)
    except (TypeError, ValueError):
        return False
    return (isinstance(status, dict) and status.get("active") is True
            and status.get("feedback_valid") is True and status.get("fault") == ""
            and status.get("operation_mode") == "viser")


def fresh_and_active(now: float, joints_stamp: float, status_stamp: float,
                     active: bool) -> bool:
    return (active and joints_stamp > 0 and status_stamp > 0
            and 0 <= now - joints_stamp <= STALE_SECONDS
            and 0 <= now - status_stamp <= STALE_SECONDS)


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
    """Only two subscriptions and one Jog service client; ROS spins elsewhere."""

    def __init__(self):
        import json
        import rclpy
        from follower_interfaces.srv import Jog
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String

        self.rclpy = rclpy
        self.Jog = Jog
        self.node = rclpy.create_node("follower_viser_jog")
        self.lock = threading.Lock()
        self.measured: dict[str, float] = {}
        self.joints_stamp = 0.0
        self.status_stamp = 0.0
        self.active = False
        self.jog_state = "unknown"
        self.client = self.node.create_client(Jog, "/follower_gravity/jog")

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
            try:
                status = json.loads(msg.data)
                jog_state = status.get("jog_state", "unknown") if isinstance(status, dict) else "unknown"
            except (TypeError, ValueError):
                jog_state = "unknown"
            with self.lock:
                self.active = parse_status(msg.data)
                self.jog_state = str(jog_state)
                self.status_stamp = time.monotonic()

        self.node.create_subscription(JointState, "/follower/joint_states",
                                      joints_callback, 10)
        self.node.create_subscription(String, "/follower_gravity/control_status",
                                      status_callback, 10)

    def snapshot(self):
        with self.lock:
            return (dict(self.measured), self.joints_stamp, self.status_stamp,
                    self.active, self.jog_state)

    def call_jog(self, joint, target):
        req = self.Jog.Request()
        req.joint_name = joint
        req.target = target
        return self.client.call_async(req)


def main():
    parser = argparse.ArgumentParser(description="本机 Viser 从臂点动目标预览（明确确认才发服务）")
    parser.add_argument("--port", type=int, default=8080)
    args = parser.parse_args()
    import pinocchio as pin
    import viser
    import rclpy

    urdf, description = model_files()
    model, limits, visuals = load_visuals(urdf, description)
    rclpy.init(args=None)
    feedback = FeedbackNode()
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
        "不能使能、不能操作 CAN。**空夹爪/未知负载：开合可能掉落物件，请先清空工作区。**"
        " **持续位置保持：启动锁存当前位置；逐轴成功后保持新目标，会主动回拉，不再自由可掰。**"
    )
    banner = server.gui.add_text("反馈与控制状态", initial_value="等待真实反馈", disabled=True)
    selector = server.gui.add_dropdown("预览单轴", options=list(JOINTS), initial_value="J0")
    goal = server.gui.add_number("绝对目标（J0–J5 rad；J6L m）", initial_value=0.0, step=0.001)
    target_slider = server.gui.add_slider("实时目标预览（不控制真机）",
        min=limits['J0'][0], max=limits['J0'][1], step=0.001, initial_value=0.0)
    step = server.gui.add_slider("每次点击增加的角度 (rad)", min=0.005, max=0.50,
                                 step=0.005, initial_value=0.10)
    grip_step = server.gui.add_slider("每次点击增加的夹爪位移 (m)", min=0.0001, max=0.010,
                                      step=0.0001, initial_value=0.0003)
    jog_buttons = {}
    jog_values = {}
    with server.gui.add_folder("逐轴点动预览（±只填目标，不会运动）"):
        for joint in JOINTS:
            lo, hi = limits[joint]
            unit = "m" if joint == "J6L" else "rad"
            with server.gui.add_folder(f"{joint} [{lo:+.3f}, {hi:+.3f}] {unit}"):
                minus = server.gui.add_button("− 预览")
                current = server.gui.add_text("实测位置", initial_value="等待反馈", disabled=True)
                plus = server.gui.add_button("+ 预览")
            jog_buttons[joint] = minus, plus
            jog_values[joint] = current
    measured_text = server.gui.add_text("实测 / 目标差", initial_value="等待反馈", disabled=True)
    preview = server.gui.add_button("① 刷新预览（自动实时更新，不会发送）")
    summary = server.gui.add_text("预览", initial_value="尚无预览", disabled=True)
    send = server.gui.add_button("② 请求发送（仍不会发送）", disabled=True)
    confirm = server.gui.add_checkbox("③ 我确认单轴移动及空夹爪风险", initial_value=False)
    final = server.gui.add_button("④ 确认发送单轴 Jog 服务 ⚠ 实物会动", disabled=True)
    progress = server.gui.add_text("进度", initial_value="未发命令", disabled=True)
    state_lock = threading.Lock()
    state = {"preview": None, "requested": False, "future": None,
              "sent": None, "response": "未发命令"}
    editing = {"syncing": False}

    def snapshot_valid(joint, target):
        values, js, ss, active, _jog_state = feedback.snapshot()
        if not fresh_and_active(time.monotonic(), js, ss, active):
            return False, "实测反馈或 active 控制状态离线/过期", values
        if not feedback.client.service_is_ready():
            return False, "Jog 服务不可用", values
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

    @selector.on_update
    def _(_event):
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

    def jog_preview(joint, sign):
        def clicked(_event):
            values, js, ss, active, _state = feedback.snapshot()
            if not fresh_and_active(time.monotonic(), js, ss, active):
                cancel_pending("控制器未激活或反馈过期，拒绝点动预览")
                return
            if joint not in values:
                cancel_pending("关节无有效实测反馈")
                return
            delta = float(grip_step.value if joint == "J6L" else step.value)
            with state_lock:
                staged = state["preview"]
            base = staged[1] if staged is not None and staged[0] == joint else values[joint]
            # Unlimited accumulation for visualization only, within the URDF range.
            # refresh_preview/snapshot_valid still independently gate real execution.
            candidate = max(limits[joint][0], min(limits[joint][1], base + sign * delta))
            if selector.value != joint:
                selector.value = joint
            goal.value = candidate
            refresh_preview()
        return clicked

    for joint, (minus, plus) in jog_buttons.items():
        minus.on_click(jog_preview(joint, -1))
        plus.on_click(jog_preview(joint, +1))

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
            fresh = fresh_and_active(now, js, ss, active)
            banner.value = ("active + 实测新鲜" if fresh else
                            "禁止发送：反馈或 active 状态缺失/过期")
            joint = str(selector.value)
            for name, field in jog_values.items():
                field.value = (f"{values[name]:+.5f} {'m' if name == 'J6L' else 'rad'}"
                               if fresh and name in values else "等待新鲜反馈")
            if joint in values:
                measured_text.value = (f"{joint} 实测 {values[joint]:+.5f} / "
                                       f"目标 {float(goal.value):+.5f} / "
                                       f"差 {float(goal.value)-values[joint]:+.5f}")
            if not fresh:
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
