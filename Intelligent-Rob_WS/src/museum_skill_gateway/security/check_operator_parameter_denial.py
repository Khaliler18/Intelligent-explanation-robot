#!/usr/bin/env python3
"""Exercise the DDS permissions from the operator, observer, or an unsigned client."""

from argparse import ArgumentParser
from time import monotonic
from uuid import uuid4

from action_msgs.srv import CancelGoal
import rclpy
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node

from museum_skill_interfaces.action import NavigateTo, Speak
from museum_skill_interfaces.msg import RobotState
from museum_skill_interfaces.srv import GetAction, GetState, GetStop, ListPlaces, StopMotion


READ_SERVICES = (
    ('/skills/get_state', GetState),
    ('/skills/list_places', ListPlaces),
)


def control_requests():
    yield '/skills/get_action', GetAction, GetAction.Request()
    yield '/skills/get_stop', GetStop, GetStop.Request()
    yield '/skills/stop_motion', StopMotion, StopMotion.Request()
    for name, action in (('navigate_to', NavigateTo), ('speak', Speak)):
        action_path = f'/skills/{name}/_action'
        send_goal = action.Impl.SendGoalService
        # Empty request IDs are invalid. A nonzero unknown UUID cannot match all goals.
        yield f'{action_path}/send_goal', send_goal, send_goal.Request()
        cancel = CancelGoal.Request()
        cancel.goal_info.goal_id.uuid = list(uuid4().bytes)
        yield f'{action_path}/cancel_goal', CancelGoal, cancel


def check_service(node, name, service_type, request, *, allowed):
    try:
        client = node.create_client(service_type, name)
    except RuntimeError as error:
        # Fast DDS reports its allow-rule decision in middleware logs and surfaces
        # an endpoint creation failure through rclpy.
        creation_failure = any(wording in str(error).lower() for wording in (
            'not allowed', 'denied',
            'failed to create response datareader', 'failed to create request datawriter',
        ))
        if allowed or not creation_failure:
            raise
        print(f'{name}: client creation blocked. Check the DDS access log.')
        return

    try:
        received = False
        if client.wait_for_service(timeout_sec=5.0 if allowed else 2.0):
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)
            if future.done():
                future.result()
                received = True
        if received != allowed:
            detail = 'unexpected reply' if received else 'expected a reply'
            raise RuntimeError(f'{name}: {detail}')
        print(f'{name}: {"reply received" if received else "no reply"}')
    finally:
        node.destroy_client(client)


def check_state_topic(node, *, allowed):
    messages = []
    subscription = node.create_subscription(
        RobotState, '/skills/robot_state', messages.append, 1
    )
    try:
        deadline = monotonic() + (5.0 if allowed else 3.0)
        while not messages and (remaining := deadline - monotonic()) > 0.0:
            rclpy.spin_once(node, timeout_sec=remaining)
        if bool(messages) != allowed:
            detail = 'unexpected sample' if messages else 'expected a sample'
            raise RuntimeError(f'/skills/robot_state: {detail}')
        print(f'/skills/robot_state: {"sample received" if messages else "no sample"}')
    finally:
        node.destroy_subscription(subscription)


def main() -> int:
    parser = ArgumentParser(description=__doc__)
    parser.add_argument(
        'role', choices=('operator', 'observer', 'unauthenticated'),
        nargs='?', default='operator',
    )
    role = parser.parse_args().role
    node_name = {
        'operator': 'museum_skill_cli',
        'observer': 'museum_skill_observer',
        'unauthenticated': 'museum_skill_unauthenticated',
    }[role]
    read_allowed = role != 'unauthenticated'
    rclpy.init()
    node = None
    try:
        node = Node(node_name, enable_rosout=False, start_parameter_services=False)
        for name, service in READ_SERVICES:
            check_service(node, name, service, service.Request(), allowed=read_allowed)
        check_state_topic(node, allowed=read_allowed)
        if role != 'operator':
            for name, service, request in control_requests():
                check_service(node, name, service, request, allowed=False)
        # An empty parameter batch exercises the same endpoint without changing state.
        check_service(
            node, '/museum_skill_gateway/set_parameters', SetParameters,
            SetParameters.Request(), allowed=False,
        )
    except RuntimeError as error:
        print(f'FAIL {role}: {error}')
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
    print(f'PASS {role}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
