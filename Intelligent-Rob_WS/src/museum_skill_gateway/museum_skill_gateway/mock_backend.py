from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field
from heapq import heappop, heappush
from math import isfinite
from threading import RLock
from time import monotonic
from uuid import UUID

from museum_skill_interfaces.msg import ActionStatus, ReasonCode, RobotState

from .action_manager import NavigationCommand, SpeechCommand
from .backend_api import BackendEvent, BackendEventKind, MotionObservation, StopRequestResult


@dataclass(frozen=True, slots=True)
class MockBackendReadiness:
    navigation_available: bool = True
    speech_available: bool = True
    localization_ready: bool = True
    map_id: str = 'museum_mock'
    map_version: str = '1'
    localization_feedback_available: bool = True
    motion_feedback_available: bool = True

    def __post_init__(self) -> None:
        for field_name in (
            'navigation_available', 'speech_available', 'localization_ready',
            'localization_feedback_available', 'motion_feedback_available',
        ):
            _validate_bool(getattr(self, field_name), field_name)
        for field_name in ('map_id', 'map_version'):
            value = getattr(self, field_name)
            if not isinstance(value, str) or not value.strip() or '\x00' in value:
                raise ValueError(f'{field_name} must be nonempty text without NUL characters')


@dataclass(frozen=True, slots=True)
class MockCancellationPlan:
    response_delay_s: float = 0.0
    accepted: bool = True
    no_response: bool = False
    completion_delay_s: float = 0.1
    result_delay_s: float = 0.0
    no_result: bool = False

    def __post_init__(self) -> None:
        _validate_duration(self.response_delay_s, 'response_delay_s')
        _validate_duration(self.completion_delay_s, 'completion_delay_s')
        _validate_duration(self.result_delay_s, 'result_delay_s')
        _validate_bool(self.accepted, 'accepted')
        _validate_bool(self.no_response, 'no_response')
        _validate_bool(self.no_result, 'no_result')


@dataclass(frozen=True, slots=True)
class MockNavigationPlan:
    duration_s: float = 2.0
    result_status: int = ActionStatus.SUCCEEDED
    result_delay_s: float = 0.0
    no_response: bool = False
    detail: str = ''
    cancellation: MockCancellationPlan = field(default_factory=MockCancellationPlan)
    motion_stop_delay_s: float = 0.2
    confirm_stop: bool = True
    late_result_status: int | None = None
    late_result_delay_s: float = 1.0

    def __post_init__(self) -> None:
        _validate_duration(self.duration_s, 'duration_s')
        _validate_duration(self.result_delay_s, 'result_delay_s')
        _validate_duration(self.motion_stop_delay_s, 'motion_stop_delay_s')
        _validate_duration(self.late_result_delay_s, 'late_result_delay_s')
        _validate_result_status(self.result_status)
        _validate_bool(self.no_response, 'no_response')
        _validate_bool(self.confirm_stop, 'confirm_stop')
        _validate_detail(self.detail)
        if not isinstance(self.cancellation, MockCancellationPlan):
            raise ValueError('cancellation must be a MockCancellationPlan')
        if self.late_result_status is not None:
            _validate_result_status(self.late_result_status)


@dataclass(frozen=True, slots=True)
class MockSpeechPlan:
    playback_start_delay_s: float = 0.1
    duration_s: float = 2.0
    result_status: int = ActionStatus.SUCCEEDED
    result_delay_s: float = 0.0
    no_response: bool = False
    detail: str = ''
    cancellation: MockCancellationPlan = field(default_factory=MockCancellationPlan)

    def __post_init__(self) -> None:
        _validate_duration(self.playback_start_delay_s, 'playback_start_delay_s')
        _validate_duration(self.duration_s, 'duration_s')
        _validate_duration(self.result_delay_s, 'result_delay_s')
        _validate_result_status(self.result_status)
        _validate_bool(self.no_response, 'no_response')
        _validate_detail(self.detail)
        if not isinstance(self.cancellation, MockCancellationPlan):
            raise ValueError('cancellation must be a MockCancellationPlan')


@dataclass(frozen=True, slots=True)
class MockStopPlan:
    delay_s: float = 0.2
    confirm: bool = True

    def __post_init__(self) -> None:
        _validate_duration(self.delay_s, 'delay_s')
        _validate_bool(self.confirm, 'confirm')


@dataclass(slots=True)
class _Operation:
    goal_id: UUID
    skill: str
    plan: MockNavigationPlan | MockSpeechPlan
    goal_terminated: bool = False
    playback_ended: bool = False
    result_sent: bool = False
    result_expected: bool = True
    playback_interrupted: bool = False
    cancellation_requested: bool = False
    cancellation_response_sent: bool = False
    cancellation_accepted: bool = False
    cancel_attempt_id: int = 0
    motion_stop_expected: bool = False
    motion_stopped: bool = False


@dataclass(order=True, frozen=True, slots=True)
class _ScheduledEvent:
    due_s: float
    sequence: int
    kind: BackendEventKind = field(compare=False)
    goal_id: UUID | None = field(compare=False, default=None)
    stage: str = field(compare=False, default='')
    status: int = field(compare=False, default=ActionStatus.UNKNOWN)
    reason_code: str = field(compare=False, default='')
    accepted: bool = field(compare=False, default=False)
    detail: str = field(compare=False, default='')
    playback_interrupted: bool = field(compare=False, default=False)
    cancel_attempt_id: int = field(compare=False, default=0)


class MockBackend:
    """Nonblocking simulated navigation, speech, cancellation and stop feedback."""

    def __init__(
        self,
        readiness: MockBackendReadiness | None = None,
        *,
        default_navigation_plan: MockNavigationPlan | None = None,
        default_speech_plan: MockSpeechPlan | None = None,
        default_stop_plan: MockStopPlan | None = None,
        monotonic_now: Callable[[], float] = monotonic,
    ) -> None:
        self._readiness = readiness or MockBackendReadiness()
        if not isinstance(self._readiness, MockBackendReadiness):
            raise ValueError('readiness must be a MockBackendReadiness')
        self._monotonic_now = monotonic_now
        self._lock = RLock()
        self._motion_state = RobotState.STOPPED
        self._operations: dict[UUID, _Operation] = {}
        self._scheduled: list[_ScheduledEvent] = []
        self._sequence = 0
        self._navigation_plans: deque[MockNavigationPlan] = deque()
        self._speech_plans: deque[MockSpeechPlan] = deque()
        self._stop_plans: deque[MockStopPlan] = deque()
        self._default_navigation_plan = default_navigation_plan or MockNavigationPlan()
        self._default_speech_plan = default_speech_plan or MockSpeechPlan()
        self._default_stop_plan = default_stop_plan or MockStopPlan()
        if not isinstance(self._default_navigation_plan, MockNavigationPlan):
            raise ValueError('default_navigation_plan must be a MockNavigationPlan')
        if not isinstance(self._default_speech_plan, MockSpeechPlan):
            raise ValueError('default_speech_plan must be a MockSpeechPlan')
        if not isinstance(self._default_stop_plan, MockStopPlan):
            raise ValueError('default_stop_plan must be a MockStopPlan')
        self._stop_in_progress = False
        self._stop_related_goal_id: UUID | None = None

    @property
    def readiness(self) -> MockBackendReadiness:
        with self._lock:
            return self._readiness

    @property
    def motion_state(self) -> int:
        with self._lock:
            return self._motion_state

    @property
    def motion_observation(self) -> MotionObservation:
        with self._lock:
            moving_speed = 0.05 if self._motion_state == RobotState.STOPPING else 0.1
            stopped = self._motion_state == RobotState.STOPPED
            return MotionObservation(
                linear_speed_mps=0.0 if stopped else moving_speed,
                angular_speed_radps=0.0,
                received_at_monotonic=self._now(),
            )

    @property
    def active_navigation_goal_id(self) -> UUID | None:
        with self._lock:
            return self._active_goal('navigate_to')

    @property
    def active_speech_goal_id(self) -> UUID | None:
        with self._lock:
            return self._active_goal('speak')

    def update_readiness(self, readiness: MockBackendReadiness) -> None:
        if not isinstance(readiness, MockBackendReadiness):
            raise ValueError('readiness must be a MockBackendReadiness')
        with self._lock:
            self._readiness = readiness

    def queue_navigation_plan(self, plan: MockNavigationPlan) -> None:
        if not isinstance(plan, MockNavigationPlan):
            raise ValueError('plan must be a MockNavigationPlan')
        with self._lock:
            self._navigation_plans.append(plan)

    def queue_speech_plan(self, plan: MockSpeechPlan) -> None:
        if not isinstance(plan, MockSpeechPlan):
            raise ValueError('plan must be a MockSpeechPlan')
        with self._lock:
            self._speech_plans.append(plan)

    def queue_stop_plan(self, plan: MockStopPlan) -> None:
        if not isinstance(plan, MockStopPlan):
            raise ValueError('plan must be a MockStopPlan')
        with self._lock:
            self._stop_plans.append(plan)

    def start_navigation(self, goal_id: UUID, command: NavigationCommand) -> None:
        if not isinstance(goal_id, UUID):
            raise ValueError('goal_id must be a UUID')
        if not isinstance(command, NavigationCommand):
            raise ValueError('command must be a NavigationCommand')

        with self._lock:
            if not self._readiness.navigation_available:
                raise RuntimeError('Navigation backend is unavailable')
            if self._active_goal('speak') is not None:
                raise RuntimeError('Speech playback is already active')
            navigation_active = self._active_goal('navigate_to') is not None
            motion_stopped = self._motion_state == RobotState.STOPPED
            if navigation_active or not motion_stopped:
                raise RuntimeError(
                    'Navigation requires the previous goal to exit and motion to stop'
                )
            self._ensure_new_goal(goal_id)

            plan = (self._navigation_plans.popleft() if self._navigation_plans
                    else self._default_navigation_plan)
            operation = _Operation(
                goal_id=goal_id,
                skill='navigate_to',
                plan=plan,
                result_expected=not plan.no_response,
                motion_stop_expected=plan.confirm_stop,
            )
            self._operations[goal_id] = operation
            now = self._now()
            self._motion_state = RobotState.MOVING
            self._schedule(now, BackendEventKind.NAVIGATION_FEEDBACK, goal_id, stage='NAVIGATING')
            self._schedule(now, BackendEventKind.MOTION_MOVING, goal_id)
            self._schedule(
                now + plan.duration_s,
                BackendEventKind.NAVIGATION_GOAL_TERMINATED,
                goal_id,
                detail='Navigation goal exited',
            )

    def start_speech(self, goal_id: UUID, command: SpeechCommand) -> None:
        if not isinstance(goal_id, UUID):
            raise ValueError('goal_id must be a UUID')
        if not isinstance(command, SpeechCommand):
            raise ValueError('command must be a SpeechCommand')

        with self._lock:
            if not self._readiness.speech_available:
                raise RuntimeError('Speech backend is unavailable')
            if self._active_goal('navigate_to') is not None:
                raise RuntimeError('Speech playback cannot overlap an active navigation goal')
            if self._active_goal('speak') is not None:
                raise RuntimeError('A speech operation is already active')
            if self._motion_state != RobotState.STOPPED:
                raise RuntimeError('Speech playback requires confirmed stopped motion')
            self._ensure_new_goal(goal_id)

            plan = (
                self._speech_plans.popleft()
                if self._speech_plans
                else self._default_speech_plan
            )
            operation = _Operation(
                goal_id=goal_id,
                skill='speak',
                plan=plan,
                result_expected=not plan.no_response,
            )
            self._operations[goal_id] = operation
            now = self._now()
            self._schedule(now, BackendEventKind.SPEECH_FEEDBACK, goal_id, stage='WAITING')
            playback_end_at = now + plan.playback_start_delay_s + plan.duration_s
            self._schedule(
                now + plan.playback_start_delay_s,
                BackendEventKind.SPEECH_FEEDBACK,
                goal_id,
                stage='PLAYING',
            )
            self._schedule(
                playback_end_at,
                BackendEventKind.SPEECH_PLAYBACK_ENDED,
                goal_id,
                detail='Mock speech playback ended',
            )
            if not plan.no_response:
                result_at = playback_end_at + plan.result_delay_s
                self._schedule_result(
                    result_at,
                    operation,
                    plan.result_status,
                    _reason_for_speech_result(plan.result_status),
                    plan.detail,
                )

    def request_cancel(self, goal_id: UUID, cancel_attempt_id: int = 0) -> bool:
        if not isinstance(goal_id, UUID):
            raise ValueError('goal_id must be a UUID')
        if type(cancel_attempt_id) is not int or cancel_attempt_id < 0:
            raise ValueError('cancel_attempt_id must be a nonnegative integer')

        with self._lock:
            operation = self._operations.get(goal_id)
            if (operation is None or operation.result_sent or operation.goal_terminated
                    or operation.playback_ended):
                return False
            if operation.skill == 'navigate_to' and not self._readiness.navigation_available:
                return False

            cancellation = operation.plan.cancellation
            if operation.cancellation_requested:
                if cancel_attempt_id == operation.cancel_attempt_id:
                    return False
                if not operation.cancellation_response_sent and cancellation.no_response:
                    operation.cancel_attempt_id = cancel_attempt_id
                    return True
                if operation.cancellation_accepted:
                    return False
            operation.cancellation_requested = True
            operation.cancellation_response_sent = False
            operation.cancel_attempt_id = cancel_attempt_id
            if not cancellation.no_response:
                self._schedule(
                    self._now() + cancellation.response_delay_s,
                    BackendEventKind.CANCEL_RESPONSE,
                    goal_id,
                    accepted=cancellation.accepted,
                    cancel_attempt_id=cancel_attempt_id,
                )
            return True

    def request_stop(
        self, request_id: str, cancel_attempt_id: int = 0
    ) -> StopRequestResult:
        if not isinstance(request_id, str) or not request_id.strip() or '\x00' in request_id:
            raise ValueError('request_id must be nonempty text without NUL characters')
        if type(cancel_attempt_id) is not int or cancel_attempt_id < 0:
            raise ValueError('cancel_attempt_id must be a nonnegative integer')

        with self._lock:
            navigation_goal_id = self._active_goal('navigate_to')
            if navigation_goal_id is not None:
                operation = self._operations[navigation_goal_id]
                if not operation.cancellation_requested:
                    self.request_cancel(navigation_goal_id, cancel_attempt_id)
                self._stop_in_progress = True
                self._stop_related_goal_id = navigation_goal_id
                return StopRequestResult(
                    True,
                    related_goal_id=navigation_goal_id,
                    cancel_attempt_id=operation.cancel_attempt_id,
                )

            if self._stop_in_progress:
                return StopRequestResult(True, related_goal_id=self._stop_related_goal_id)
            if self._motion_state == RobotState.STOPPED:
                return StopRequestResult(True)

            self._motion_state = RobotState.STOPPING
            now = self._now()
            self._schedule(now, BackendEventKind.MOTION_STOPPING)
            plan = self._stop_plans.popleft() if self._stop_plans else self._default_stop_plan
            if plan.confirm:
                self._stop_in_progress = True
                self._stop_related_goal_id = None
                self._schedule(
                    now + plan.delay_s,
                    BackendEventKind.MOTION_STOPPED,
                    detail='Mock stop confirmed',
                )
            return StopRequestResult(True)

    def poll(self) -> tuple[BackendEvent, ...]:
        with self._lock:
            now = self._now()
            events: list[BackendEvent] = []
            while self._scheduled and self._scheduled[0].due_s <= now:
                scheduled = heappop(self._scheduled)
                event = self._process(scheduled)
                if event is not None:
                    events.append(event)
            return tuple(events)

    def _process(self, scheduled: _ScheduledEvent) -> BackendEvent | None:
        goal_id = scheduled.goal_id
        operation = self._operations.get(goal_id) if goal_id is not None else None
        if goal_id is not None and operation is None:
            return None

        if scheduled.kind == BackendEventKind.NAVIGATION_GOAL_TERMINATED:
            assert operation is not None
            if operation.goal_terminated:
                return None
            self._navigation_exited(operation, scheduled.due_s)
            return BackendEvent(
                kind=scheduled.kind,
                goal_id=goal_id,
                detail=scheduled.detail,
            )

        if scheduled.kind == BackendEventKind.CANCEL_RESPONSE:
            assert operation is not None
            if scheduled.cancel_attempt_id != operation.cancel_attempt_id:
                return None
            if operation.cancellation_response_sent:
                return None
            operation.cancellation_response_sent = True
            operation.cancellation_accepted = (
                scheduled.accepted
                and not operation.goal_terminated
                and not operation.playback_ended
                and not operation.result_sent
            )
            if not operation.cancellation_accepted:
                operation.cancellation_requested = False
            if operation.cancellation_accepted:
                cancellation = operation.plan.cancellation
                completed_at = scheduled.due_s + cancellation.completion_delay_s
                if operation.skill == 'navigate_to':
                    self._motion_state = RobotState.STOPPING
                    self._schedule(
                        scheduled.due_s,
                        BackendEventKind.MOTION_STOPPING,
                        goal_id,
                    )
                    self._schedule(
                        completed_at,
                        BackendEventKind.NAVIGATION_GOAL_TERMINATED,
                        goal_id,
                        detail='Mock navigation cancellation completed',
                    )
                else:
                    result_at = completed_at
                    self._schedule(
                        completed_at,
                        BackendEventKind.SPEECH_PLAYBACK_ENDED,
                        goal_id,
                        detail='Mock speech playback interrupted',
                        playback_interrupted=True,
                    )
                    if not cancellation.no_result:
                        self._schedule_result(
                            result_at + cancellation.result_delay_s,
                            operation,
                            ActionStatus.CANCELLED,
                            '',
                            'Mock speech playback cancelled',
                        )

            self._cleanup(operation)
            return BackendEvent(
                kind=scheduled.kind,
                goal_id=goal_id,
                accepted=operation.cancellation_accepted,
                detail='Cancellation accepted' if operation.cancellation_accepted
                else 'Cancellation was not accepted',
                cancel_attempt_id=scheduled.cancel_attempt_id,
            )

        if scheduled.kind == BackendEventKind.MOTION_STOPPED:
            if operation is not None:
                if operation.motion_stopped:
                    return None
                operation.motion_stopped = True
            self._motion_state = RobotState.STOPPED
            self._stop_in_progress = False
            self._stop_related_goal_id = None
            event = BackendEvent(
                kind=scheduled.kind,
                goal_id=goal_id,
                detail=scheduled.detail,
            )
            if operation is not None:
                self._cleanup(operation)
            return event

        if scheduled.kind == BackendEventKind.SPEECH_PLAYBACK_ENDED:
            assert operation is not None
            if operation.playback_ended:
                return None
            operation.playback_ended = True
            operation.playback_interrupted = scheduled.playback_interrupted
            if scheduled.playback_interrupted:
                operation.result_expected = not operation.plan.cancellation.no_result
            self._cleanup(operation)
            return BackendEvent(
                kind=scheduled.kind,
                goal_id=goal_id,
                detail=scheduled.detail,
                playback_interrupted=scheduled.playback_interrupted,
            )

        if scheduled.kind == BackendEventKind.MOTION_MOVING:
            return BackendEvent(kind=scheduled.kind, goal_id=goal_id)

        if scheduled.kind == BackendEventKind.MOTION_STOPPING:
            return BackendEvent(kind=scheduled.kind, goal_id=goal_id)

        if scheduled.kind in (BackendEventKind.NAVIGATION_RESULT, BackendEventKind.SPEECH_RESULT):
            assert operation is not None
            superseded_speech_result = (
                scheduled.kind == BackendEventKind.SPEECH_RESULT
                and operation.playback_interrupted != (scheduled.status == ActionStatus.CANCELLED)
            )
            if operation.result_sent or superseded_speech_result:
                return None
            operation.result_sent = True
            self._cleanup(operation)
            if not operation.result_expected:
                return None
            return BackendEvent(
                kind=scheduled.kind,
                goal_id=goal_id,
                status=scheduled.status,
                reason_code=scheduled.reason_code,
                detail=scheduled.detail,
            )

        if scheduled.kind in (
            BackendEventKind.NAVIGATION_FEEDBACK,
            BackendEventKind.SPEECH_FEEDBACK,
        ):
            assert operation is not None
            if operation.cancellation_accepted:
                return None
            return BackendEvent(kind=scheduled.kind, goal_id=goal_id, stage=scheduled.stage)

        return None

    def _navigation_exited(self, operation: _Operation, exited_at: float) -> None:
        # HIGH RISK [MW-09]: Goal exit, stopped motion, and result delivery are independent.
        # A delayed result may outlive this navigation and must retain its original UUID.
        plan = operation.plan
        assert isinstance(plan, MockNavigationPlan)
        operation.goal_terminated = True
        self._motion_state = RobotState.STOPPING
        if plan.confirm_stop:
            self._stop_in_progress = True
            self._stop_related_goal_id = operation.goal_id
            self._schedule(
                exited_at + plan.motion_stop_delay_s,
                BackendEventKind.MOTION_STOPPED,
                operation.goal_id,
                detail='Mock navigation motion stopped',
            )
        elif self._stop_related_goal_id == operation.goal_id:
            self._stop_in_progress = False
            self._stop_related_goal_id = None

        status = plan.result_status
        delay = plan.result_delay_s
        detail = plan.detail
        reason = _reason_for_result(status)
        if operation.cancellation_accepted:
            if plan.late_result_status is not None:
                operation.result_expected = True
                status = plan.late_result_status
                delay = plan.late_result_delay_s
                reason = _reason_for_result(status)
                detail = 'Delayed mock navigation result'
            else:
                operation.result_expected = not plan.cancellation.no_result
                status = ActionStatus.CANCELLED
                delay = plan.cancellation.result_delay_s
                reason = ''
                detail = 'Mock navigation cancelled'
        if operation.result_expected:
            self._schedule_result(exited_at + delay, operation, status, reason, detail)
        self._cleanup(operation)

    def _schedule_result(
        self,
        due_s: float,
        operation: _Operation,
        status: int,
        reason_code: str,
        detail: str,
    ) -> None:
        kind = (BackendEventKind.NAVIGATION_RESULT if operation.skill == 'navigate_to'
                else BackendEventKind.SPEECH_RESULT)
        self._schedule(
            due_s,
            kind,
            operation.goal_id,
            status=status,
            reason_code=reason_code,
            detail=detail,
        )

    def _schedule(
        self,
        due_s: float,
        kind: BackendEventKind,
        goal_id: UUID | None = None,
        *,
        stage: str = '',
        status: int = ActionStatus.UNKNOWN,
        reason_code: str = '',
        accepted: bool = False,
        detail: str = '',
        playback_interrupted: bool = False,
        cancel_attempt_id: int = 0,
    ) -> None:
        _validate_duration(due_s, 'scheduled time')
        self._sequence += 1
        heappush(self._scheduled, _ScheduledEvent(
            due_s=due_s,
            sequence=self._sequence,
            kind=kind,
            goal_id=goal_id,
            stage=stage,
            status=status,
            reason_code=reason_code,
            accepted=accepted,
            detail=detail,
            playback_interrupted=playback_interrupted,
            cancel_attempt_id=cancel_attempt_id,
        ))

    def _active_goal(self, skill: str) -> UUID | None:
        for operation in self._operations.values():
            if operation.skill != skill or operation.result_sent:
                continue
            if skill == 'navigate_to' and operation.goal_terminated:
                continue
            if skill == 'speak' and operation.playback_ended:
                continue
            return operation.goal_id
        return None

    def _ensure_new_goal(self, goal_id: UUID) -> None:
        if goal_id in self._operations:
            raise RuntimeError('This goal UUID has already been used by the mock backend')

    def _cleanup(self, operation: _Operation) -> None:
        cancellation_done = not operation.cancellation_requested or (
            operation.cancellation_response_sent or operation.plan.cancellation.no_response
        )
        motion_done = not operation.motion_stop_expected or operation.motion_stopped
        goal_done = (
            operation.goal_terminated
            if operation.skill == 'navigate_to'
            else operation.playback_ended
        )
        if (goal_done and cancellation_done and motion_done
                and (operation.result_sent or not operation.result_expected)):
            self._operations.pop(operation.goal_id, None)

    def _now(self) -> float:
        return _validate_duration(self._monotonic_now(), 'monotonic clock')


def _reason_for_result(status: int) -> str:
    return ReasonCode.ARRIVED if status == ActionStatus.SUCCEEDED else ReasonCode.BACKEND_FAILED


def _reason_for_speech_result(status: int) -> str:
    return '' if status == ActionStatus.SUCCEEDED else ReasonCode.BACKEND_FAILED


def _validate_result_status(status: int) -> None:
    if type(status) is not int or status not in (ActionStatus.SUCCEEDED, ActionStatus.FAILED):
        raise ValueError('result_status must be SUCCEEDED or FAILED')


def _validate_duration(value: object, field_name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f'{field_name} must be a finite nonnegative number')
    try:
        duration = float(value)
    except OverflowError as error:
        raise ValueError(f'{field_name} must be a finite nonnegative number') from error
    if not isfinite(duration) or duration < 0.0:
        raise ValueError(f'{field_name} must be a finite nonnegative number')
    return duration


def _validate_bool(value: object, field_name: str) -> None:
    if type(value) is not bool:
        raise ValueError(f'{field_name} must be a boolean')


def _validate_detail(detail: object) -> None:
    if not isinstance(detail, str) or '\x00' in detail:
        raise ValueError('detail must be text without NUL characters')
