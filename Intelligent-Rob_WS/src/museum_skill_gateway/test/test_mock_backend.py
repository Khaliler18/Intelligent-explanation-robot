from uuid import uuid4

from museum_skill_gateway.action_manager import NavigationCommand, SpeechCommand
from museum_skill_gateway.catalog import Place
from museum_skill_gateway.mock_backend import (
    BackendEventKind,
    MockBackend,
    MockBackendReadiness,
    MockCancellationPlan,
    MockNavigationPlan,
    MockSpeechPlan,
    MockStopPlan,
)
from museum_skill_interfaces.msg import ActionStatus, RobotState


def test_navigation_cancel_can_be_retried_after_backend_recovers():
    now = 0.0
    backend = MockBackend(
        monotonic_now=lambda: now,
        default_navigation_plan=MockNavigationPlan(
            duration_s=10.0,
            cancellation=MockCancellationPlan(completion_delay_s=1.0),
            motion_stop_delay_s=1.0,
        ),
    )
    place = Place('exhibit_3', 'Bronze Gallery', 1.0, 2.0, 0.0, 'map')
    goal_id = uuid4()
    backend.start_navigation(goal_id, NavigationCommand(place, timeout_s=20.0))
    backend.poll()

    backend.update_readiness(MockBackendReadiness(navigation_available=False))
    assert not backend.request_cancel(goal_id)
    now = 1.0
    assert backend.poll() == ()
    assert backend.active_navigation_goal_id == goal_id
    assert backend.motion_state == RobotState.MOVING

    backend.update_readiness(MockBackendReadiness())
    assert backend.request_cancel(goal_id)
    assert not backend.request_cancel(goal_id)
    response, motion = backend.poll()
    assert response.kind == BackendEventKind.CANCEL_RESPONSE
    assert response.accepted
    assert motion.kind == BackendEventKind.MOTION_STOPPING

    now = 2.0
    exited, result = backend.poll()
    assert exited.kind == BackendEventKind.NAVIGATION_GOAL_TERMINATED
    assert result.status == ActionStatus.CANCELLED
    assert backend.active_navigation_goal_id is None
    assert backend.motion_state == RobotState.STOPPING

    now = 3.0
    stopped, = backend.poll()
    assert stopped.kind == BackendEventKind.MOTION_STOPPED
    assert backend.motion_state == RobotState.STOPPED


def test_new_stop_can_confirm_motion_after_navigation_stop_was_unconfirmed():
    now = 0.0
    backend = MockBackend(
        monotonic_now=lambda: now,
        default_navigation_plan=MockNavigationPlan(
            duration_s=10.0,
            cancellation=MockCancellationPlan(completion_delay_s=1.0),
            confirm_stop=False,
        ),
    )
    backend.queue_stop_plan(MockStopPlan(delay_s=1.0, confirm=False))
    backend.queue_stop_plan(MockStopPlan(delay_s=1.0))
    place = Place('exhibit_3', 'Bronze Gallery', 1.0, 2.0, 0.0, 'map')
    goal_id = uuid4()
    backend.start_navigation(goal_id, NavigationCommand(place, timeout_s=20.0))
    backend.poll()

    first_stop = backend.request_stop('first-stop')
    assert first_stop.accepted and first_stop.related_goal_id == goal_id
    backend.poll()
    now = 1.0
    exited, result = backend.poll()
    assert exited.kind == BackendEventKind.NAVIGATION_GOAL_TERMINATED
    assert result.status == ActionStatus.CANCELLED
    assert backend.active_navigation_goal_id is None
    assert backend.motion_state == RobotState.STOPPING

    now = 2.0
    assert backend.poll() == ()
    unconfirmed_stop = backend.request_stop('second-stop')
    assert unconfirmed_stop.accepted and unconfirmed_stop.related_goal_id is None
    stopping, = backend.poll()
    assert stopping.kind == BackendEventKind.MOTION_STOPPING
    now = 3.0
    assert backend.poll() == ()
    assert backend.motion_state == RobotState.STOPPING

    assert backend.request_stop('third-stop').accepted
    assert backend.request_stop('coalesced-stop').accepted
    stopping, = backend.poll()
    assert stopping.kind == BackendEventKind.MOTION_STOPPING
    now = 4.0
    stopped, = backend.poll()
    assert stopped.kind == BackendEventKind.MOTION_STOPPED
    assert backend.motion_state == RobotState.STOPPED


def test_late_navigation_result_arrives_after_exit_and_stop():
    now = 0.0
    backend = MockBackend(
        monotonic_now=lambda: now,
        default_navigation_plan=MockNavigationPlan(
            duration_s=8.0,
            cancellation=MockCancellationPlan(response_delay_s=1.0, completion_delay_s=1.0),
            motion_stop_delay_s=1.0,
            late_result_status=ActionStatus.SUCCEEDED,
            late_result_delay_s=4.0,
        ),
    )
    place = Place('exhibit_3', 'Bronze Gallery', 1.0, 2.0, 0.0, 'map')
    command = NavigationCommand(place, timeout_s=20.0)
    old_goal_id = uuid4()
    backend.start_navigation(old_goal_id, command)
    backend.poll()
    assert backend.request_cancel(old_goal_id)

    now = 1.0
    response, motion = backend.poll()
    assert response.kind == BackendEventKind.CANCEL_RESPONSE
    assert response.accepted
    assert motion.kind == BackendEventKind.MOTION_STOPPING

    now = 2.0
    exited, = backend.poll()
    assert exited.kind == BackendEventKind.NAVIGATION_GOAL_TERMINATED
    assert backend.active_navigation_goal_id is None
    assert backend.motion_state == RobotState.STOPPING

    now = 3.0
    stopped, = backend.poll()
    assert stopped.kind == BackendEventKind.MOTION_STOPPED
    assert backend.motion_state == RobotState.STOPPED
    next_goal_id = uuid4()
    backend.start_navigation(next_goal_id, command)
    backend.poll()

    now = 6.0
    delayed, = backend.poll()
    assert delayed.kind == BackendEventKind.NAVIGATION_RESULT
    assert delayed.goal_id == old_goal_id
    assert delayed.status == ActionStatus.SUCCEEDED
    assert backend.active_navigation_goal_id == next_goal_id
    assert backend.motion_state == RobotState.MOVING


def test_speech_cancel_with_missing_result_waits_until_playback_ends():
    now = 0.0
    backend = MockBackend(
        monotonic_now=lambda: now,
        default_speech_plan=MockSpeechPlan(
            playback_start_delay_s=1.0,
            duration_s=5.0,
            cancellation=MockCancellationPlan(completion_delay_s=3.0, no_result=True),
        ),
    )
    goal_id = uuid4()
    backend.start_speech(goal_id, SpeechCommand('Gallery tour', timeout_s=5.0))
    backend.poll()
    assert backend.request_cancel(goal_id)
    response, = backend.poll()
    assert response.kind == BackendEventKind.CANCEL_RESPONSE
    assert response.accepted

    now = 2.0
    assert backend.active_speech_goal_id == goal_id

    now = 3.0
    ended, = backend.poll()
    assert ended.kind == BackendEventKind.SPEECH_PLAYBACK_ENDED
    assert ended.playback_interrupted
    assert backend.active_speech_goal_id is None


def test_cancel_rejection_does_not_end_speech_playback():
    now = 0.0
    backend = MockBackend(
        monotonic_now=lambda: now,
        default_speech_plan=MockSpeechPlan(
            playback_start_delay_s=0.0,
            duration_s=2.0,
            cancellation=MockCancellationPlan(accepted=False),
        ),
    )
    goal_id = uuid4()
    backend.start_speech(goal_id, SpeechCommand('Gallery tour', timeout_s=5.0))
    backend.poll()
    assert backend.request_cancel(goal_id)

    now = 1.0
    response, = backend.poll()
    assert response.kind == BackendEventKind.CANCEL_RESPONSE
    assert not response.accepted
    assert backend.active_speech_goal_id == goal_id

    now = 2.0
    events = backend.poll()
    assert [event.kind for event in events] == [
        BackendEventKind.SPEECH_PLAYBACK_ENDED,
        BackendEventKind.SPEECH_RESULT,
    ]
    assert events[1].status == ActionStatus.SUCCEEDED
    assert backend.active_speech_goal_id is None


def test_natural_speech_result_wins_when_cancel_completion_is_late():
    now = 0.0
    backend = MockBackend(
        monotonic_now=lambda: now,
        default_speech_plan=MockSpeechPlan(
            playback_start_delay_s=0.0,
            duration_s=1.0,
            cancellation=MockCancellationPlan(completion_delay_s=2.0, no_result=True),
        ),
    )
    goal_id = uuid4()
    backend.start_speech(goal_id, SpeechCommand('Gallery tour', timeout_s=5.0))
    backend.poll()
    assert backend.request_cancel(goal_id)

    now = 1.0
    events = backend.poll()
    ended = next(event for event in events
                 if event.kind == BackendEventKind.SPEECH_PLAYBACK_ENDED)
    result = next(event for event in events if event.kind == BackendEventKind.SPEECH_RESULT)
    cancel = next(event for event in events if event.kind == BackendEventKind.CANCEL_RESPONSE)
    assert cancel.accepted
    assert ended.kind == BackendEventKind.SPEECH_PLAYBACK_ENDED
    assert not ended.playback_interrupted
    assert result.kind == BackendEventKind.SPEECH_RESULT
    assert result.status == ActionStatus.SUCCEEDED
    assert backend.active_speech_goal_id is None

    now = 2.0
    assert backend.poll() == ()


def test_late_cancel_acknowledgement_cannot_complete_a_newer_attempt():
    now = 0.0
    backend = MockBackend(
        monotonic_now=lambda: now,
        default_navigation_plan=MockNavigationPlan(
            duration_s=10.0,
            cancellation=MockCancellationPlan(response_delay_s=2.0),
        ),
    )
    place = Place('exhibit_3', 'Bronze Gallery', 1.0, 2.0, 0.0, 'map')
    goal_id = uuid4()
    backend.start_navigation(goal_id, NavigationCommand(place, timeout_s=20.0))
    backend.poll()

    assert backend.request_cancel(goal_id, cancel_attempt_id=1)
    now = 1.0
    assert backend.request_cancel(goal_id, cancel_attempt_id=2)

    now = 2.0
    assert not any(
        event.kind == BackendEventKind.CANCEL_RESPONSE for event in backend.poll()
    )
    now = 3.0
    response, = tuple(
        event for event in backend.poll()
        if event.kind == BackendEventKind.CANCEL_RESPONSE
    )
    assert response.cancel_attempt_id == 2
    assert response.accepted
