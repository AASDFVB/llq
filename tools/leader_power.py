#!/usr/bin/env python3
"""Explicit ROS activation transaction; never auto-run by launch. Not a safety PLC.

Must be invoked after the operator supports the arm and authorizes physical motion.
Any activation failure attempts hardware inactive. Does not enable the follower.
"""
import argparse
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['on', 'off'])
    parser.add_argument('--supported-and-authorized', action='store_true')
    args = parser.parse_args()
    if not args.supported_and_authorized:
        parser.error('explicit --supported-and-authorized required; power transitions can cause a fall')
    import rclpy
    from rclpy.node import Node
    from controller_manager_msgs.srv import SetHardwareComponentState, SwitchController
    from lifecycle_msgs.msg import State
    rclpy.init()
    node = Node('llq_power_transaction')
    def call(name, typ, request):
        client = node.create_client(typ, name)
        try:
            if not client.wait_for_service(timeout_sec=3): raise RuntimeError('missing service ' + name)
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=3)
            if not future.done(): raise RuntimeError('service timeout ' + name)
            response = future.result()
            if response is None or not response.ok: raise RuntimeError('request rejected ' + name)
            return response
        finally: node.destroy_client(client)
    def hardware(state):
        req = SetHardwareComponentState.Request()
        req.name = 'LeaderSystem'; req.target_state = State(id=state)
        return call('/controller_manager/set_hardware_component_state', SetHardwareComponentState, req)
    def switch(on):
        req = SwitchController.Request()
        req.activate_controllers = ['gravity_controller'] if on else []
        req.deactivate_controllers = [] if on else ['gravity_controller']
        req.strictness = SwitchController.Request.STRICT
        req.activate_asap = True
        req.timeout.sec = 1
        return call('/controller_manager/switch_controller', SwitchController, req)
    try:
        if args.action == 'on':
            # Ready services first; avoid discovery delay during bounded activation window.
            ready = node.create_client(SwitchController, '/controller_manager/switch_controller')
            if not ready.wait_for_service(timeout_sec=3): raise RuntimeError('controller service unavailable')
            node.destroy_client(ready)
            hardware(State.PRIMARY_STATE_ACTIVE)
            try: switch(True)
            except Exception:
                hardware(State.PRIMARY_STATE_INACTIVE)
                raise
            print('Leader active: gravity feedforward + motor MIT KP/KD. Follower unchanged. Check fresh status immediately.')
        else:
            try: switch(False)
            finally: hardware(State.PRIMARY_STATE_INACTIVE)
            print('Leader inactive; no holding torque. Keep mechanical support in place.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
