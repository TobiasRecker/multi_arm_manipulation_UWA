#!/usr/bin/env python3
"""Request a full shutdown from the four UR dashboard services."""

import argparse
from contextlib import nullcontext
import json
import sys

import yaml

from ur_bringup import Dashboard, INVENTORY, ROBOT_IDS, load_arms, operation_lock


def _dashboard_shutdown(arm, dashboard_cls):
    try:
        with dashboard_cls(arm).connect() as dash:
            reply = dash.ask('shutdown')
    except Exception as error:
        return 'shutdown_unconfirmed', str(error) or 'Dashboard TCP shutdown failed.'
    if 'shutting down' in reply.lower():
        return 'shutdown_acknowledged', reply
    if 'remote control' in reply.lower():
        return 'shutdown_rejected', reply
    return 'shutdown_rejected', reply


def execute(node, trigger, spin_until_complete, namespace, *, apply, emit,
            arms=None, dashboard=Dashboard):
    clients = {
        arm: node.create_client(trigger, f'{namespace}/{arm}/dashboard_client/shutdown')
        for arm in ROBOT_IDS
    }
    arm_map = arms
    if arm_map is None and INVENTORY.is_file():
        try:
            arm_map = load_arms(INVENTORY)
        except Exception:
            arm_map = None
    success = True
    for arm, client in clients.items():
        if apply:
            emit('progress', arm=arm)
        if not client.wait_for_service(timeout_sec=3.0):
            if apply and arm_map and arm in arm_map:
                code, detail = _dashboard_shutdown(arm_map[arm], dashboard)
            else:
                code, detail = 'shutdown_unavailable', 'ROS shutdown service unavailable.'
        elif not apply:
            code, detail = 'shutdown_service_ready', 'ROS shutdown service is advertised.'
        else:
            try:
                future = client.call_async(trigger.Request())
                spin_until_complete(node, future, timeout_sec=8.0)
                response = future.result() if future.done() else None
                if response is None:
                    code, detail = 'shutdown_unconfirmed', 'No shutdown response was received.'
                elif response.success:
                    code, detail = 'shutdown_acknowledged', 'Controller acknowledged the shutdown request.'
                else:
                    code, detail = 'shutdown_rejected', response.message or 'Controller rejected the shutdown request.'
            except Exception as error:
                code, detail = 'shutdown_unconfirmed', str(error) or 'The shutdown outcome is unknown.'
        success = success and code in {'shutdown_acknowledged', 'shutdown_service_ready'}
        emit('arm', result=dict(arm=arm, code=code, detail=detail))
    return success


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('check', 'shutdown'))
    args = parser.parse_args(argv)

    def emit(event, **payload):
        print(json.dumps(dict(event=event, **payload), ensure_ascii=False), flush=True)

    try:
        import rclpy
        from std_srvs.srv import Trigger

        namespace = yaml.safe_load(INVENTORY.read_text())['ros_namespace'].rstrip('/')
        apply = args.mode == 'shutdown'
        with (operation_lock() if apply else nullcontext()), rclpy.init():
            node = rclpy.create_node('uwa_controller_shutdown')
            try:
                ok = execute(node, Trigger, rclpy.spin_until_future_complete, namespace,
                             apply=apply, emit=emit)
            finally:
                node.destroy_node()
    except Exception as error:
        emit('error', message=str(error))
        return 2
    emit('done', success=ok)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
