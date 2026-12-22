"""ROS-level regression tests for the gateway action and service endpoints."""

from dataclasses import replace
import os
from tempfile import TemporaryDirectory
from threading import Thread
from time import monotonic, sleep
from unittest.mock import patch
from uuid import UUID, uuid4

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.task import Future

from museum_skill_gateway.backend_api import StopRequestResult
from museum_skill_gateway.cli import SkillCliNode
from museum_skill_gateway.gateway_node import GatewayNode
from museum_skill_gateway.mock_backend import (
    MockCancellationPlan,
    MockNavigationPlan,
    MockSpeechPlan,
    MockStopPlan,
)
from museum_skill_interfaces.action import NavigateTo, Speak
from museum_skill_interfaces.msg import ActionStatus, ReasonCode, RobotState, StopRecord
from museum_skill_interfaces.srv import GetAction, GetState, GetStop, StopMotion


def _await(future, timeout_s: float = 4.0):
    deadline = monotonic() + timeout_s
    while not future.done() and monotonic() < deadline:
        sleep(0.005)
    if not future.done():
        pytest.fail(f'ROS future did not complete within {timeout_s:.2f} seconds')
    return future.result()


def _wait_until(predicate, timeout_s: float = 2.0) -> bool:
    deadline = monotonic() + timeout_s
    while monotonic() < deadline:
        if predicate():
            return True
        sleep(0.01)
    return predicate()


@pytest.fixture
def gateway_ros():
    ros_home = TemporaryDirectory(prefix='museum_skill_gateway_ros_test_')
    previous_ros_home = os.environ.get('ROS_HOME')
    os.environ['ROS_HOME'] = ros_home.name
    rclpy.init(args=[])
    overrides = {
        'speech_timeout_s': 0.8,
        'default_navigation_timeout_s': 4.0,
        'stop_confirmation_timeout_s': 0.25,
        'odometry_max_age_s': 1.0,
        'localization_max_age_s': 1.0,
        'stop_observation_window_s': 0.06,
        'state_publish_period_s': 0.1,
        'mock_navigation_duration_s': 0.12,
        'mock_speech_start_delay_s': 0.01,
        'mock_speech_duration_s': 0.08,
    }

    def setting(_node, name, default):
        return overrides.get(name, default)

    with patch.object(GatewayNode, '_setting', setting):
        gateway = GatewayNode()
    client = Node('museum_skill_gateway_integration_test')
    executor = SingleThreadedExecutor()
    executor.add_node(gateway)
    executor.add_node(client)
    executor_thread = Thread(target=executor.spin, daemon=True)
    executor_thread.start()

    harness = {
        'gateway': gateway,
        'client': client,
        'navigate': ActionClient(client, NavigateTo, '/skills/navigate_to'),
        'speak': ActionClient(client, Speak, '/skills/speak'),
        'stop': client.create_client(StopMotion, '/skills/stop_motion'),
        'get_action': client.create_client(GetAction, '/skills/get_action'),
        'get_state': client.create_client(GetState, '/skills/get_state'),
        'get_stop': client.create_client(GetStop, '/skills/get_stop'),
        'executor': executor,
        'executor_thread': executor_thread,
    }
    try:
        assert harness['navigate'].wait_for_server(timeout_sec=5.0)
        assert harness['speak'].wait_for_server(timeout_sec=5.0)
        assert harness['stop'].wait_for_service(timeout_sec=5.0)
        assert harness['get_action'].wait_for_service(timeout_sec=5.0)
        assert harness['get_state'].wait_for_service(timeout_sec=5.0)
        assert harness['get_stop'].wait_for_service(timeout_sec=5.0)
        assert _wait_until(
            lambda: (
                gateway._motion.state == RobotState.STOPPED
                and gateway._localization.state == RobotState.LOCALIZATION_READY
            )
        )
        yield harness
    finally:
        executor.shutdown(timeout_sec=2.0)
        executor_thread.join(timeout=2.0)
        executor.remove_node(client)
        executor.remove_node(gateway)
        gateway.destroy_node()
        client.destroy_node()
        rclpy.shutdown()
        if previous_ros_home is None:
            os.environ.pop('ROS_HOME', None)
        else:
            os.environ['ROS_HOME'] = previous_ros_home
        ros_home.cleanup()


@pytest.fixture
def cli_ros(gateway_ros):
    node = SkillCliNode()
    messages = []
    node.set_output_callback(messages.append)
    executor = gateway_ros['executor']
    executor.add_node(node)
    try:
        yield node, messages
    finally:
        executor.remove_node(node)
        node.destroy_node()


def _send_speech(harness, request_id: str, text: str = 'Welcome'):
    goal = Speak.Goal(request_id=request_id, text=text)
    handle = _await(harness['speak'].send_goal_async(goal))
    assert handle.accepted
    return handle, handle.get_result_async()


def _send_navigation(harness, request_id: str):
    goal = NavigateTo.Goal(
        request_id=request_id,
        place_id='exhibit_3',
        catalog_revision=harness['gateway']._catalog.catalog_revision,
        timeout_s=4.0,
    )
    handle = _await(harness['navigate'].send_goal_async(goal))
    assert handle.accepted
    return handle, handle.get_result_async()


def _get_action(harness, request_id: str):
    response = _await(harness['get_action'].call_async(
        GetAction.Request(request_id=request_id)
    ))
    assert response.found
    return response.action


def _get_stop(harness, request_id: str):
    response = _await(harness['get_stop'].call_async(
        GetStop.Request(request_id=request_id)
    ))
    assert response.found
    return response.record


def test_normal_navigation_then_speech(gateway_ros):
    navigation_id = f'tour-navigation-{uuid4()}'
    navigation_handle, navigation_future = _send_navigation(gateway_ros, navigation_id)
    navigation = _await(navigation_future)
    assert navigation.status == GoalStatus.STATUS_SUCCEEDED
    assert navigation.result.action.status == ActionStatus.SUCCEEDED
    assert navigation.result.action.reason_code == ReasonCode.ARRIVED
    assert navigation.result.action.goal_id == navigation_handle.goal_id
    assert _get_action(gateway_ros, navigation_id) == navigation.result.action

    def ready_to_speak():
        response = _await(gateway_ros['get_state'].call_async(GetState.Request()))
        return response.state.speech_ready and response.state.motion_state == RobotState.STOPPED

    assert _wait_until(ready_to_speak)
    speech_id = f'tour-speech-{uuid4()}'
    speech_handle, speech_future = _send_speech(gateway_ros, speech_id, 'Welcome to the gallery')
    speech = _await(speech_future)
    assert speech.status == GoalStatus.STATUS_SUCCEEDED
    assert speech.result.action.status == ActionStatus.SUCCEEDED
    assert speech.result.action.goal_id == speech_handle.goal_id
    assert speech.result.action.text == 'Welcome to the gallery'
    assert _get_action(gateway_ros, speech_id) == speech.result.action


def test_cli_recovers_navigation_when_goal_response_is_lost(gateway_ros, cli_ros, monkeypatch):
    cli, messages = cli_ros
    backend = gateway_ros['gateway']._backend
    backend.queue_navigation_plan(MockNavigationPlan(
        duration_s=3.0,
        cancellation=MockCancellationPlan(completion_delay_s=0.01),
        motion_stop_delay_s=0.01,
    ))

    dispatches = []
    start_navigation = backend.start_navigation

    def record_dispatch(goal_id, command):
        dispatches.append(goal_id)
        start_navigation(goal_id, command)

    sent_goals = []
    missing_response = Future()
    send_goal_async = cli._navigate_client.send_goal_async

    def send_with_first_response_hidden(goal, **kwargs):
        response = send_goal_async(goal, **kwargs)
        sent_goals.append((goal, response))
        return missing_response if len(sent_goals) == 1 else response

    monkeypatch.setattr(backend, 'start_navigation', record_dispatch)
    monkeypatch.setattr(cli._navigate_client, 'send_goal_async', send_with_first_response_hidden)
    cli.handle_command('places')
    assert _wait_until(lambda: any(msg.startswith('点位目录版本：') for msg in messages))
    cli.handle_command('nav exhibit_3')
    goal, original_response = sent_goals[0]
    assert not goal.replay_only
    original_handle = _await(original_response)
    assert original_handle.accepted
    original_result = original_handle.get_result_async()
    request_id = goal.request_id
    original_uuid = UUID(bytes=bytes(original_handle.goal_id.uuid))

    original_record = _get_action(gateway_ros, request_id)
    assert original_record.status == ActionStatus.RUNNING
    assert original_record.goal_id == original_handle.goal_id
    assert original_record.dispatched_at.sec > 0
    cli.handle_command(f'action {request_id}')
    assert _wait_until(lambda: any(
        msg.startswith('动作记录：')
        and f'request_id={request_id}' in msg
        and f'goal_uuid={original_uuid}' in msg
        and 'status=RUNNING' in msg
        for msg in messages
    ))

    cli.handle_command(f'cancel {request_id}')
    assert _wait_until(lambda: any(
        msg.startswith(f'取消已受理：request_id={request_id}')
        and f'goal_uuid={original_uuid}' in msg
        for msg in messages
    ))
    cancelled = _await(original_result)
    assert cancelled.status == GoalStatus.STATUS_CANCELED
    terminal_record = cancelled.result.action
    assert terminal_record.status == ActionStatus.CANCELLED
    assert terminal_record.goal_id == original_record.goal_id
    assert terminal_record.accepted_at == original_record.accepted_at
    assert terminal_record.dispatched_at == original_record.dispatched_at
    assert terminal_record.finished_at.sec > 0

    cli.handle_command(f'nav retry {request_id}')
    assert _wait_until(lambda: any(
        msg.startswith('动作结果：')
        and f'request_id={request_id}' in msg
        and f'goal_uuid={original_uuid}' in msg
        and 'status=CANCELLED' in msg
        for msg in messages
    ))
    assert len(sent_goals) == 2
    retry_goal, retry_response = sent_goals[1]
    assert retry_goal.replay_only
    assert retry_goal.request_id == request_id
    assert retry_goal.place_id == goal.place_id
    assert retry_goal.catalog_revision == goal.catalog_revision
    assert retry_goal.timeout_s == original_record.timeout_s
    assert _await(retry_response).goal_id != original_handle.goal_id
    assert _get_action(gateway_ros, request_id) == terminal_record
    assert dispatches == [original_uuid]
    assert not missing_response.done()


def test_speech_cancel_accepts_after_confirmed_interruption(gateway_ros):
    gateway = gateway_ros['gateway']
    gateway._backend.queue_speech_plan(MockSpeechPlan(
        playback_start_delay_s=0.01,
        duration_s=3.0,
        cancellation=MockCancellationPlan(
            response_delay_s=0.01,
            accepted=True,
            completion_delay_s=0.04,
        ),
    ))
    request_id = f'speech-cancel-{uuid4()}'
    handle, result_future = _send_speech(gateway_ros, request_id)

    cancel_response = _await(handle.cancel_goal_async())
    assert len(cancel_response.goals_canceling) == 1
    result = _await(result_future)
    assert result.status == GoalStatus.STATUS_CANCELED
    assert result.result.action.status == ActionStatus.CANCELLED
    assert _get_action(gateway_ros, request_id).status == ActionStatus.CANCELLED


def test_rejected_speech_cancel_preserves_natural_completion(gateway_ros):
    gateway_ros['gateway']._backend.queue_speech_plan(MockSpeechPlan(
        playback_start_delay_s=0.01,
        duration_s=0.22,
        cancellation=MockCancellationPlan(
            response_delay_s=0.02,
            accepted=False,
        ),
    ))
    request_id = f'speech-reject-{uuid4()}'
    handle, result_future = _send_speech(gateway_ros, request_id)

    cancel_response = _await(handle.cancel_goal_async())
    assert cancel_response.goals_canceling == []
    result = _await(result_future)
    assert result.status == GoalStatus.STATUS_SUCCEEDED, (
        result.result.action.status,
        result.result.action.reason_code,
        result.result.action.detail,
        result.result.action.catalog_revision,
        gateway_ros['gateway']._actions._readiness,
    )
    assert result.result.action.status == ActionStatus.SUCCEEDED
    assert _get_action(gateway_ros, request_id).status == ActionStatus.SUCCEEDED


def test_missing_speech_result_reaches_terminal_state_and_releases_slot(gateway_ros):
    gateway_ros['gateway']._backend.queue_speech_plan(MockSpeechPlan(
        playback_start_delay_s=0.01,
        duration_s=0.02,
        no_response=True,
    ))
    request_id = f'speech-no-result-{uuid4()}'
    _, result_future = _send_speech(gateway_ros, request_id)

    result = _await(result_future, timeout_s=2.0)
    assert result.result.action.status == ActionStatus.FAILED
    assert result.result.action.reason_code == ReasonCode.BACKEND_FAILED
    assert _get_action(gateway_ros, request_id).status == ActionStatus.FAILED

    next_request_id = f'speech-after-no-result-{uuid4()}'
    _, next_result_future = _send_speech(gateway_ros, next_request_id)
    next_result = _await(next_result_future)
    assert next_result.result.action.status == ActionStatus.SUCCEEDED


@pytest.mark.parametrize(
    'interruption_delay_s, expected_status, expected_reason',
    [
        pytest.param(0.01, ActionStatus.TIMED_OUT, ReasonCode.TIMEOUT, id='idle-confirmed'),
        pytest.param(
            0.6, ActionStatus.FAILED, ReasonCode.STOP_UNCONFIRMED, id='still-playing'
        ),
    ],
)
def test_speech_execution_timeout_gates_admission_until_playback_stops(
        gateway_ros, interruption_delay_s, expected_status, expected_reason):
    gateway = gateway_ros['gateway']
    gateway._backend.queue_speech_plan(MockSpeechPlan(
        playback_start_delay_s=0.01,
        duration_s=2.0,
        cancellation=MockCancellationPlan(completion_delay_s=interruption_delay_s),
    ))
    request_id = f'speech-execution-timeout-{uuid4()}'
    _, result_future = _send_speech(gateway_ros, request_id)
    result = _await(result_future, timeout_s=3.0)
    assert result.status == GoalStatus.STATUS_ABORTED
    assert result.result.action.status == expected_status
    assert result.result.action.reason_code == expected_reason
    assert _get_action(gateway_ros, request_id) == result.result.action

    if expected_reason == ReasonCode.STOP_UNCONFIRMED:
        assert gateway._backend.active_speech_goal_id is not None
        _, blocked_future = _send_navigation(gateway_ros, f'blocked-navigation-{uuid4()}')
        blocked = _await(blocked_future)
        assert blocked.result.action.status == ActionStatus.REJECTED
        assert blocked.result.action.reason_code == ReasonCode.BUSY
        assert _wait_until(lambda: gateway._execution is None)
    assert gateway._backend.active_speech_goal_id is None

    _, next_future = _send_speech(gateway_ros, f'speech-after-execution-timeout-{uuid4()}')
    assert _await(next_future).result.action.status == ActionStatus.SUCCEEDED


def test_playing_speech_remains_busy_after_cancel_confirmation_timeout(gateway_ros):
    gateway = gateway_ros['gateway']
    gateway._backend.queue_speech_plan(MockSpeechPlan(
        playback_start_delay_s=0.01,
        duration_s=1.2,
        cancellation=MockCancellationPlan(
            response_delay_s=0.01,
            accepted=True,
            completion_delay_s=0.42,
        ),
    ))
    request_id = f'speech-cancel-timeout-{uuid4()}'
    handle, result_future = _send_speech(gateway_ros, request_id)

    cancel_response = _await(handle.cancel_goal_async())
    assert cancel_response.goals_canceling == []
    failed_record = _get_action(gateway_ros, request_id)
    assert failed_record.status == ActionStatus.FAILED
    assert failed_record.reason_code == ReasonCode.STOP_UNCONFIRMED
    assert gateway._actions.current_action.goal_id == gateway._execution.goal_id

    overlap_id = f'speech-overlap-{uuid4()}'
    overlap_handle, overlap_future = _send_speech(gateway_ros, overlap_id)
    overlap_result = _await(overlap_future)
    assert overlap_handle.accepted
    assert overlap_result.result.action.status == ActionStatus.REJECTED
    assert overlap_result.result.action.reason_code == ReasonCode.BUSY

    result = _await(result_future, timeout_s=2.0)
    assert result.result.action.status == ActionStatus.FAILED
    assert _get_action(gateway_ros, request_id).status == ActionStatus.FAILED
    assert _wait_until(lambda: gateway._execution is None, timeout_s=2.0)


def test_natural_navigation_result_wins_over_late_cancel_response(gateway_ros):
    gateway_ros['gateway']._backend.queue_navigation_plan(MockNavigationPlan(
        duration_s=0.12,
        motion_stop_delay_s=0.01,
        cancellation=MockCancellationPlan(
            response_delay_s=0.6,
            accepted=False,
        ),
    ))
    request_id = f'navigation-late-cancel-{uuid4()}'
    handle, result_future = _send_navigation(gateway_ros, request_id)

    cancel_response = _await(handle.cancel_goal_async())
    assert cancel_response.goals_canceling == []
    result = _await(result_future)
    assert result.status == GoalStatus.STATUS_SUCCEEDED, (
        result.result.action.status,
        result.result.action.reason_code,
        result.result.action.detail,
        result.result.action.catalog_revision,
        gateway_ros['gateway']._actions._readiness,
    )
    assert result.result.action.status == ActionStatus.SUCCEEDED
    assert _get_action(gateway_ros, request_id).status == ActionStatus.SUCCEEDED


def test_stop_during_pending_rejected_cancel_keeps_unconfirmed_gate(gateway_ros):
    gateway = gateway_ros['gateway']
    gateway._backend.queue_navigation_plan(MockNavigationPlan(
        duration_s=0.12,
        result_delay_s=0.55,
        confirm_stop=False,
        cancellation=MockCancellationPlan(
            response_delay_s=0.6,
            accepted=False,
        ),
    ))
    request_id = f'navigation-cancel-pending-rejected-{uuid4()}'
    handle, result_future = _send_navigation(gateway_ros, request_id)
    cancel_future = handle.cancel_goal_async()
    assert _wait_until(lambda: gateway._execution.cancel_response is not None)

    stop_id = f'stop-during-cancel-{uuid4()}'
    stop_response = _await(gateway_ros['stop'].call_async(
        StopMotion.Request(request_id=stop_id)
    ))
    assert stop_response.accepted
    assert stop_response.related_action_request_id == request_id
    assert not cancel_future.done()
    assert _get_stop(gateway_ros, stop_id).status == StopRecord.STOPPING

    assert _wait_until(
        lambda: _get_stop(gateway_ros, stop_id).status == StopRecord.UNCONFIRMED,
        timeout_s=1.0,
    )
    assert _get_stop(gateway_ros, stop_id).reason_code == ReasonCode.STOP_UNCONFIRMED
    cancel_response = _await(cancel_future)
    assert cancel_response.goals_canceling == []

    result = _await(result_future, timeout_s=2.0)
    assert result.status == GoalStatus.STATUS_ABORTED
    assert result.result.action.status == ActionStatus.FAILED
    assert result.result.action.reason_code == ReasonCode.STOP_UNCONFIRMED
    assert _get_action(gateway_ros, request_id) == result.result.action
    assert _get_stop(gateway_ros, stop_id).status == StopRecord.UNCONFIRMED

    _, blocked_future = _send_navigation(gateway_ros, f'blocked-by-stop-{uuid4()}')
    blocked = _await(blocked_future)
    assert blocked.result.action.status == ActionStatus.REJECTED
    assert blocked.result.action.reason_code == ReasonCode.STOP_UNCONFIRMED
    assert gateway._backend.active_navigation_goal_id is None


def test_stop_during_accepted_cancel_waits_for_confirmed_motion(gateway_ros):
    gateway = gateway_ros['gateway']
    gateway._backend.queue_navigation_plan(MockNavigationPlan(
        duration_s=3.0,
        motion_stop_delay_s=0.02,
        cancellation=MockCancellationPlan(
            response_delay_s=0.1,
            accepted=True,
            completion_delay_s=0.55,
        ),
    ))
    request_id = f'navigation-cancel-pending-accepted-{uuid4()}'
    handle, result_future = _send_navigation(gateway_ros, request_id)
    cancel_future = handle.cancel_goal_async()
    assert _wait_until(lambda: gateway._execution.cancel_response is not None)

    stop_id = f'stop-during-accepted-cancel-{uuid4()}'
    stop_response = _await(gateway_ros['stop'].call_async(
        StopMotion.Request(request_id=stop_id)
    ))
    assert stop_response.accepted
    assert stop_response.related_action_request_id == request_id
    assert not cancel_future.done()

    cancel_response = _await(cancel_future)
    assert len(cancel_response.goals_canceling) == 1
    assert _wait_until(
        lambda: _get_stop(gateway_ros, stop_id).status == StopRecord.UNCONFIRMED,
        timeout_s=1.0,
    )
    assert _get_stop(gateway_ros, stop_id).reason_code == ReasonCode.STOP_UNCONFIRMED

    result = _await(result_future, timeout_s=2.0)
    assert result.status == GoalStatus.STATUS_ABORTED
    assert result.result.action.status == ActionStatus.FAILED
    assert result.result.action.reason_code == ReasonCode.STOP_UNCONFIRMED
    assert _get_action(gateway_ros, request_id) == result.result.action

    _, blocked_future = _send_navigation(gateway_ros, f'blocked-by-stop-{uuid4()}')
    blocked = _await(blocked_future)
    assert blocked.result.action.status == ActionStatus.REJECTED
    assert blocked.result.action.reason_code == ReasonCode.STOP_UNCONFIRMED

    assert _wait_until(
        lambda: _get_stop(gateway_ros, stop_id).status == StopRecord.RECOVERED,
        timeout_s=2.0,
    )
    assert _wait_until(lambda: gateway._navigation_stop is None)
    _, next_result_future = _send_navigation(gateway_ros, f'navigation-after-stop-{uuid4()}')
    next_result = _await(next_result_future)
    assert next_result.result.action.status == ActionStatus.SUCCEEDED


def test_rejected_stop_request_does_not_cancel_navigation(gateway_ros, monkeypatch):
    gateway = gateway_ros['gateway']
    gateway._backend.queue_navigation_plan(MockNavigationPlan(
        duration_s=0.32,
        motion_stop_delay_s=0.02,
    ))
    request_id = f'navigation-stop-rejected-{uuid4()}'
    _, result_future = _send_navigation(gateway_ros, request_id)
    monkeypatch.setattr(
        gateway._backend,
        'request_stop',
        lambda _request_id, _attempt_id=0: StopRequestResult(
            False, detail='simulated stop rejection'
        ),
    )

    stop_id = f'stop-rejected-{uuid4()}'
    response = _await(gateway_ros['stop'].call_async(
        StopMotion.Request(request_id=stop_id)
    ))
    assert not response.accepted
    active_record = _get_action(gateway_ros, request_id)
    assert active_record.status == ActionStatus.RUNNING, (
        active_record.status,
        active_record.reason_code,
        active_record.detail,
        active_record.catalog_revision,
        gateway._actions._readiness,
    )
    assert gateway._backend.active_navigation_goal_id is not None

    result = _await(result_future)
    assert result.result.action.status == ActionStatus.SUCCEEDED
    assert _get_action(gateway_ros, request_id).status == ActionStatus.SUCCEEDED


def test_stop_does_not_duplicate_backend_navigation_cancel(gateway_ros, monkeypatch):
    gateway = gateway_ros['gateway']
    gateway._backend.queue_navigation_plan(MockNavigationPlan(
        duration_s=3.0,
        cancellation=MockCancellationPlan(completion_delay_s=0.02),
        motion_stop_delay_s=0.02,
    ))
    request_id = f'navigation-stop-{uuid4()}'
    _, result_future = _send_navigation(gateway_ros, request_id)
    original_request_cancel = gateway._backend.request_cancel
    cancel_attempts = []

    def record_cancel_attempt(goal_id, cancel_attempt_id=0):
        cancel_attempts.append(cancel_attempt_id)
        return original_request_cancel(goal_id, cancel_attempt_id)

    monkeypatch.setattr(gateway._backend, 'request_cancel', record_cancel_attempt)
    stop_id = f'navigation-stop-command-{uuid4()}'
    response = _await(gateway_ros['stop'].call_async(
        StopMotion.Request(request_id=stop_id)
    ))

    assert response.accepted
    assert cancel_attempts == [1]
    assert _get_action(gateway_ros, request_id).status == ActionStatus.STOPPING
    result = _await(result_future)
    assert result.result.action.status == ActionStatus.CANCELLED


def test_idle_stop_status_times_out_recovers_and_replays_same_id(gateway_ros):
    gateway = gateway_ros['gateway']
    stop_id = f'idle-stop-{uuid4()}'
    readiness = gateway._backend.readiness
    gateway._backend.update_readiness(replace(readiness, motion_feedback_available=False))
    assert _wait_until(lambda: gateway._motion.state == RobotState.MOTION_UNKNOWN)

    response = _await(gateway_ros['stop'].call_async(
        StopMotion.Request(request_id=stop_id)
    ))
    assert response.accepted
    assert not response.related_action_request_id
    assert _get_stop(gateway_ros, stop_id).status == StopRecord.STOPPING

    assert _wait_until(
        lambda: _get_stop(gateway_ros, stop_id).status == StopRecord.UNCONFIRMED,
        timeout_s=1.0,
    )
    assert _get_stop(gateway_ros, stop_id).reason_code == ReasonCode.STOP_UNCONFIRMED

    gateway._backend.update_readiness(readiness)
    assert _wait_until(
        lambda: _get_stop(gateway_ros, stop_id).status == StopRecord.RECOVERED,
        timeout_s=1.0,
    )

    replay = _await(gateway_ros['stop'].call_async(
        StopMotion.Request(request_id=stop_id)
    ))
    assert replay.accepted == response.accepted
    assert replay.related_action_request_id == response.related_action_request_id
    assert replay.detail == response.detail
    assert _get_stop(gateway_ros, stop_id).status == StopRecord.RECOVERED


def test_new_stop_retry_does_not_rewrite_previous_request_status(gateway_ros):
    gateway = gateway_ros['gateway']
    gateway._backend._motion_state = RobotState.MOVING
    first_id = f'idle-stop-first-{uuid4()}'
    second_id = f'idle-stop-second-{uuid4()}'
    gateway._backend.queue_stop_plan(MockStopPlan(delay_s=0.02, confirm=False))
    first = _await(gateway_ros['stop'].call_async(
        StopMotion.Request(request_id=first_id)
    ))
    assert first.accepted
    assert _wait_until(
        lambda: _get_stop(gateway_ros, first_id).status == StopRecord.UNCONFIRMED,
        timeout_s=1.0,
    )

    gateway._backend.queue_stop_plan(MockStopPlan(delay_s=0.02, confirm=True))
    second = _await(gateway_ros['stop'].call_async(
        StopMotion.Request(request_id=second_id)
    ))
    assert second.accepted
    assert _get_stop(gateway_ros, first_id).status == StopRecord.UNCONFIRMED
    assert _get_stop(gateway_ros, second_id).status == StopRecord.STOPPING

    assert _wait_until(
        lambda: _get_stop(gateway_ros, second_id).status == StopRecord.STOPPED,
        timeout_s=1.0,
    )
    assert _get_stop(gateway_ros, first_id).status == StopRecord.RECOVERED


def test_navigation_retries_stop_after_backend_reconnect(gateway_ros):
    gateway = gateway_ros['gateway']
    gateway._backend.queue_navigation_plan(MockNavigationPlan(duration_s=3.0))
    request_id = f'navigation-before-reconnect-{uuid4()}'
    _, result_future = _send_navigation(gateway_ros, request_id)
    readiness = gateway._backend.readiness
    gateway._backend.update_readiness(replace(readiness, navigation_available=False))

    result = _await(result_future)
    assert result.result.action.status == ActionStatus.FAILED
    assert result.result.action.reason_code == ReasonCode.STOP_UNCONFIRMED
    assert gateway._backend.active_navigation_goal_id is not None
    gateway._backend.update_readiness(readiness)

    def navigation_ready():
        response = _await(gateway_ros['get_state'].call_async(GetState.Request()))
        return response.state.navigation_ready

    assert _wait_until(navigation_ready, timeout_s=1.5)
    _, next_result = _send_navigation(gateway_ros, f'navigation-after-reconnect-{uuid4()}')
    assert _await(next_result).result.action.status == ActionStatus.SUCCEEDED
    assert _get_action(gateway_ros, request_id) == result.result.action
