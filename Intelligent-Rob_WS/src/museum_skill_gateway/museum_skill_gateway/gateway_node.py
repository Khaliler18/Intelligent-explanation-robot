from dataclasses import asdict, dataclass, field, replace
from pathlib import Path
from time import monotonic
from uuid import UUID

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from rcl_interfaces.msg import SetParametersResult
from unique_identifier_msgs.msg import UUID as UUIDMessage

from museum_skill_interfaces.action import NavigateTo, Speak
from museum_skill_interfaces.msg import (
    ActionRecord, ActionStatus, Place, ReasonCode, RobotState, StopRecord,
)
from museum_skill_interfaces.srv import GetAction, GetState, GetStop, ListPlaces, StopMotion

from ._validation import finite_number
from .action_manager import ActionManager, ActionSnapshot, BackendReadiness, NavigationCommand
from .backend_api import BackendEvent, BackendEventKind, MotionObservation, SkillBackend
from .catalog import load_catalog
from .config import GatewayConfig
from .mock_backend import (
    MockBackend,
    MockBackendReadiness,
    MockCancellationPlan,
    MockNavigationPlan,
    MockSpeechPlan,
    MockStopPlan,
)

_MOCK_READINESS_PARAMETERS = {
    'mock_navigation_ready': 'navigation_available',
    'mock_localization_ready': 'localization_ready',
    'mock_localization_feedback_available': 'localization_feedback_available',
    'mock_motion_feedback_available': 'motion_feedback_available',
}


@dataclass(frozen=True, slots=True)
class _Observation:
    state: int
    observed_at_s: float | None = None
    stamp: Time = field(default_factory=Time)

    def is_fresh(self, now: float, max_age_s: float) -> bool:
        return self.observed_at_s is not None and now - self.observed_at_s <= max_age_s


@dataclass(frozen=True, slots=True)
class _StopTransition:
    status: int
    reason_code: str
    detail: str
    deadline_s: float
    origin: str


@dataclass(slots=True)
class _NavigationStop:
    goal_id: UUID | None
    request_id: str
    started_at_s: float
    deadline_s: float
    cancel_attempt_id: int = 0
    cancel_sent: bool = False
    cancel_response_received: bool = False
    retry_cancel: bool = True
    stop_request_ids: set[str] = field(default_factory=set)
    unconfirmed_stop_request_ids: set[str] = field(default_factory=set)
    goal_exited_at_s: float | None = None
    last_cancel_attempt_s: float | None = None


@dataclass(slots=True)
class _Execution:
    handle: ServerGoalHandle
    goal_id: UUID
    navigation: bool
    result: Future
    deadline_s: float
    stopping: _StopTransition | None = None
    cancel_response: Future | None = None
    backend_result: BackendEvent | None = None
    cancel_accepted: bool | None = None
    cancel_attempt_id: int = 0
    playback_ended: bool = False
    playback_interrupted: bool = False
    result_deadline_s: float | None = None
    record_finished: bool = False


class GatewayNode(Node):
    """Serve museum skills using asynchronous Action results on a single executor thread."""

    def __init__(self) -> None:
        super().__init__('museum_skill_gateway')
        package_share = Path(get_package_share_directory('museum_skill_gateway'))
        default_catalog = package_share / 'config' / 'mock_places.yaml'
        defaults = GatewayConfig(catalog_path=str(default_catalog))
        self._config = GatewayConfig(**{
            name: self._setting(name, value) for name, value in asdict(defaults).items()
        })
        self._controller_id = self._setting('controller_id', 'operator')
        if not _valid_request_id(self._controller_id):
            raise ValueError('controller_id must be nonempty text without NUL characters')
        if self._setting('backend', 'mock') != 'mock':
            raise ValueError('The available backend is "mock"')

        self._catalog = load_catalog(self._config.catalog_path)
        if not self._catalog.available:
            self.get_logger().error(f'Place catalog is unavailable: {self._catalog.detail}')

        self._state_period_s = finite_number(
            self._setting('state_publish_period_s', 0.5), 'state_publish_period_s'
        )
        if self._state_period_s <= 0.0:
            raise ValueError('state_publish_period_s must be greater than zero')

        self._backend: SkillBackend = self._create_mock_backend()
        self.add_on_set_parameters_callback(self._update_mock_readiness)
        self._actions = ActionManager(
            self._config, self._catalog, stamp_now_ns=lambda: self.get_clock().now().nanoseconds
        )
        self._execution: _Execution | None = None
        self._navigation_stop: _NavigationStop | None = None
        self._last_navigation: tuple[UUID, str] | None = None
        self._last_navigation_exit: tuple[UUID, float] | None = None
        self._localization = _Observation(RobotState.LOCALIZATION_UNKNOWN)
        self._motion = _Observation(RobotState.MOTION_UNKNOWN)
        self._motion_low_speed_since_s: float | None = None
        self._goal_results: dict[UUID, ActionSnapshot | Future] = {}
        self._stop_receipts: dict[str, StopMotion.Response] = {}
        self._stop_records: dict[str, tuple[float, StopRecord]] = {}
        self._state_signature: tuple[object, ...] | None = None
        self._next_publish_s = 0.0
        self._action_callback_group = ReentrantCallbackGroup()

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE
        )
        self._state_publisher = self.create_publisher(RobotState, '/skills/robot_state', qos)
        self._navigate_server = self._create_action_server(NavigateTo, '/skills/navigate_to')
        self._speak_server = self._create_action_server(Speak, '/skills/speak')
        self.create_service(ListPlaces, '/skills/list_places', self._list_places)
        self.create_service(GetState, '/skills/get_state', self._get_state)
        self.create_service(GetAction, '/skills/get_action', self._get_action)
        self.create_service(GetStop, '/skills/get_stop', self._get_stop)
        self.create_service(StopMotion, '/skills/stop_motion', self._stop_motion)
        self.create_timer(0.05, self._update, clock=Clock(clock_type=ClockType.STEADY_TIME))
        now = monotonic()
        self._sample_backend(now)
        self._publish_state(now)

    def _setting(self, name: str, default: object):
        return self.declare_parameter(
            name, default, ParameterDescriptor(read_only=True)
        ).value

    def _create_mock_backend(self) -> MockBackend:
        setting = self._setting
        readiness = self.declare_parameters(
            '', [(name, True) for name in _MOCK_READINESS_PARAMETERS]
        )
        cancellation = MockCancellationPlan(
            response_delay_s=setting('mock_cancel_response_delay_s', 0.0),
            accepted=setting('mock_cancel_accepted', True),
            no_response=setting('mock_cancel_no_response', False),
            completion_delay_s=setting('mock_cancel_completion_delay_s', 0.1),
            result_delay_s=setting('mock_cancel_result_delay_s', 0.0),
            no_result=setting('mock_cancel_no_result', False),
        )
        late_result = setting('mock_late_navigation_result', '')
        return MockBackend(
            readiness=MockBackendReadiness(
                **{_MOCK_READINESS_PARAMETERS[p.name]: p.value for p in readiness},
                speech_available=setting('mock_speech_ready', True),
                map_id=setting('mock_map_id', self._catalog.map_id or 'museum_mock'),
                map_version=setting('mock_map_version', self._catalog.map_version or '1'),
            ),
            default_navigation_plan=MockNavigationPlan(
                duration_s=setting('mock_navigation_duration_s', 2.0),
                result_status=_mock_result_status(
                    setting('mock_navigation_result', 'succeeded'), 'mock_navigation_result'
                ),
                result_delay_s=setting('mock_navigation_result_delay_s', 0.0),
                no_response=setting('mock_navigation_no_response', False),
                cancellation=cancellation,
                motion_stop_delay_s=setting('mock_motion_stop_delay_s', 0.2),
                confirm_stop=setting('mock_confirm_stop', True),
                late_result_status=(
                    _mock_result_status(late_result, 'mock_late_navigation_result')
                    if late_result else None
                ),
                late_result_delay_s=setting('mock_late_navigation_result_delay_s', 1.0),
            ),
            default_speech_plan=MockSpeechPlan(
                playback_start_delay_s=setting('mock_speech_start_delay_s', 0.1),
                duration_s=setting('mock_speech_duration_s', 2.0),
                result_status=_mock_result_status(
                    setting('mock_speech_result', 'succeeded'), 'mock_speech_result'
                ),
                result_delay_s=setting('mock_speech_result_delay_s', 0.0),
                no_response=setting('mock_speech_no_response', False),
                cancellation=cancellation,
            ),
            default_stop_plan=MockStopPlan(
                delay_s=setting('mock_idle_stop_delay_s', 0.2),
                confirm=setting('mock_idle_stop_confirm', True),
            ),
        )

    def _update_mock_readiness(self, parameters) -> SetParametersResult:
        changes = {}
        for parameter in parameters:
            attribute = _MOCK_READINESS_PARAMETERS.get(parameter.name)
            if attribute is None:
                continue
            if type(parameter.value) is not bool:
                return SetParametersResult(
                    successful=False,
                    reason=f'{parameter.name} must be a boolean',
                )
            changes[attribute] = parameter.value
        if changes:
            self._backend.update_readiness(replace(self._backend.readiness, **changes))
        return SetParametersResult(successful=True)

    def _create_action_server(self, action_type, name: str) -> ActionServer:
        return ActionServer(
            self,
            action_type,
            name,
            self._execute_goal,
            goal_callback=self._accept_goal,
            handle_accepted_callback=self._handle_accepted_goal,
            cancel_callback=self._cancel_goal,
            callback_group=self._action_callback_group,
        )

    def _accept_goal(self, goal: NavigateTo.Goal | Speak.Goal) -> GoalResponse:
        return GoalResponse.ACCEPT if _valid_request_id(goal.request_id) else GoalResponse.REJECT

    def _handle_accepted_goal(self, handle: ServerGoalHandle) -> None:
        # HIGH RISK [MW-03]: Only a newly admitted command may start the backend.
        # Gateway execution state relies on serialized callbacks as well as the manager's lock.
        goal_id = _goal_uuid(handle)
        self._update_readiness(monotonic())
        if isinstance(handle.request, NavigateTo.Goal):
            admission = self._actions.submit_navigation(
                self._controller_id, goal_id, handle.request
            )
        else:
            admission = self._actions.submit_speech(self._controller_id, goal_id, handle.request)

        result: ActionSnapshot | Future = admission.record
        command = admission.command
        if command is not None:
            self._actions.mark_dispatched(goal_id)
            navigation = isinstance(command, NavigationCommand)
            started_at = monotonic()
            try:
                if navigation:
                    self._backend.start_navigation(goal_id, command)
                else:
                    self._backend.start_speech(goal_id, command)
            except (RuntimeError, ValueError) as error:
                result = self._actions.finish(
                    goal_id, ActionStatus.FAILED, ReasonCode.BACKEND_FAILED, str(error)
                )
                assert result is not None
            else:
                if navigation:
                    self._last_navigation = (goal_id, handle.request.request_id)
                    self._sample_backend(monotonic())
                result = Future(executor=self.executor)
                self._execution = _Execution(
                    handle, goal_id, navigation, result, started_at + command.timeout_s
                )

        self._goal_results[goal_id] = result
        handle.execute()
        self._publish_state(monotonic())

    async def _execute_goal(self, handle: ServerGoalHandle) -> NavigateTo.Result | Speak.Result:
        # HIGH RISK [MW-01]: Business status and original UUID come from the action record.
        result = self._goal_results.pop(_goal_uuid(handle))
        record = await result if isinstance(result, Future) else result

        if record.status == ActionStatus.CANCELLED and handle.is_cancel_requested:
            handle.canceled()
        elif record.status in (
            ActionStatus.ACCEPTED, ActionStatus.RUNNING, ActionStatus.STOPPING,
            ActionStatus.SUCCEEDED,
        ):
            # A duplicate request completes with the original action's snapshot.
            handle.succeed()
        else:
            handle.abort()
        result_type = (
            NavigateTo.Result if isinstance(handle.request, NavigateTo.Goal) else Speak.Result
        )
        return result_type(action=_action_message(record))

    async def _cancel_goal(self, handle: ServerGoalHandle) -> CancelResponse:
        execution = self._execution
        if execution is None or execution.goal_id != _goal_uuid(handle):
            return CancelResponse.REJECT
        if execution.stopping is not None or execution.playback_ended:
            return CancelResponse.REJECT
        cancel_attempt_id = execution.cancel_attempt_id + 1
        if not self._backend.request_cancel(execution.goal_id, cancel_attempt_id):
            return CancelResponse.REJECT
        execution.cancel_attempt_id = cancel_attempt_id
        self._begin_stop(
            execution,
            ActionStatus.CANCELLED,
            'Cancelled by the client',
            origin='cancel',
            request_backend_cancel=False,
            cancel_attempt_id=cancel_attempt_id,
        )
        execution.cancel_response = Future(executor=self.executor)
        execution.cancel_accepted = None
        response = await execution.cancel_response
        return CancelResponse.ACCEPT if response else CancelResponse.REJECT

    def _begin_stop(
        self,
        execution: _Execution,
        status: int,
        detail: str,
        reason_code: str = '',
        *,
        origin: str = 'system',
        request_backend_cancel: bool = True,
        cancel_attempt_id: int = 0,
    ) -> None:
        if execution.stopping is not None:
            return
        now = monotonic()
        deadline = now + self._config.stop_confirmation_timeout_s
        execution.stopping = _StopTransition(
            status, reason_code, detail, deadline, origin
        )
        self._actions.mark_stopping(execution.goal_id, reason_code, detail)
        if execution.navigation:
            stop = self._navigation_stop
            if stop is None or stop.goal_id != execution.goal_id:
                stop = _NavigationStop(
                    execution.goal_id,
                    execution.handle.request.request_id,
                    now,
                    deadline,
                    cancel_attempt_id=cancel_attempt_id,
                    cancel_sent=not request_backend_cancel,
                    retry_cancel=origin != 'cancel',
                    goal_exited_at_s=self._navigation_exit_time(execution.goal_id),
                    last_cancel_attempt_s=now if not request_backend_cancel else None,
                )
                self._navigation_stop = stop
            elif cancel_attempt_id > stop.cancel_attempt_id:
                stop.cancel_attempt_id = cancel_attempt_id
                stop.cancel_sent = True
                stop.cancel_response_received = False
                stop.last_cancel_attempt_s = now
            if request_backend_cancel:
                stop.retry_cancel = True
                self._cancel_navigation(stop)
        elif request_backend_cancel:
            cancel_attempt_id = execution.cancel_attempt_id + 1
            if self._backend.request_cancel(execution.goal_id, cancel_attempt_id):
                execution.cancel_attempt_id = cancel_attempt_id
        self._send_feedback(execution, 'STOPPING')
        self._publish_state(now)

    def _cancel_navigation(self, stop: _NavigationStop) -> None:
        now = monotonic()
        execution = self._execution
        matching_execution = (
            execution is not None
            and execution.navigation
            and execution.goal_id == stop.goal_id
        )
        if not stop.retry_cancel:
            return
        retry_due = (
            stop.last_cancel_attempt_s is None
            or now - stop.last_cancel_attempt_s >= self._config.stop_confirmation_timeout_s
        )
        if (
            stop.goal_id is not None
            and (not stop.cancel_sent or not stop.cancel_response_received)
            and retry_due
            and self._backend.readiness.navigation_available
            and self._backend.active_navigation_goal_id == stop.goal_id
        ):
            stop.last_cancel_attempt_s = now
            cancel_attempt_id = stop.cancel_attempt_id + 1
            if matching_execution:
                cancel_attempt_id = max(cancel_attempt_id, execution.cancel_attempt_id + 1)
            stop.cancel_sent = self._backend.request_cancel(stop.goal_id, cancel_attempt_id)
            if stop.cancel_sent:
                stop.cancel_attempt_id = cancel_attempt_id
                stop.cancel_response_received = False
                if matching_execution:
                    execution.cancel_attempt_id = cancel_attempt_id

    def _list_places(
        self, request: ListPlaces.Request, response: ListPlaces.Response
    ) -> ListPlaces.Response:
        response.available = self._catalog.available
        response.catalog_revision = self._catalog.catalog_revision
        response.reason_code = self._catalog.reason_code
        response.detail = self._catalog.detail
        response.places = [
            Place(place_id=place.place_id, name=place.name) for place in self._catalog.places
        ]
        return response

    def _get_state(
        self, request: GetState.Request, response: GetState.Response
    ) -> GetState.Response:
        response.state = self._build_state()
        return response

    def _get_action(
        self, request: GetAction.Request, response: GetAction.Response
    ) -> GetAction.Response:
        record = self._actions.get_action(self._controller_id, request.request_id)
        response.found = record is not None
        if record is None:
            response.reason_code = ReasonCode.NOT_FOUND
        else:
            response.action = _action_message(record)
        return response

    def _get_stop(self, request: GetStop.Request, response: GetStop.Response) -> GetStop.Response:
        self._expire_stop_records(monotonic())
        record = self._stop_records.get(request.request_id)
        response.found = record is not None
        response.reason_code = '' if record is not None else ReasonCode.NOT_FOUND
        if record is not None:
            response.record = record[1]
        return response

    def _stop_motion(
        self, request: StopMotion.Request, response: StopMotion.Response
    ) -> StopMotion.Response:
        # HIGH RISK [MW-04]: A retried stop ID replays its receipt. A new ID can retry recovery.
        request_id = request.request_id
        if not _valid_request_id(request_id):
            response.reason_code = ReasonCode.INVALID_ARGUMENT
            response.detail = 'request_id must be nonempty text without NUL characters'
            return response

        now = monotonic()
        self._expire_stop_records(now)
        existing = self._stop_receipts.get(request_id)
        if existing is not None:
            return existing

        execution = self._execution
        stop_state = self._navigation_stop
        last_attempt_id = stop_state.cancel_attempt_id if stop_state is not None else 0
        if execution is not None and execution.navigation:
            last_attempt_id = max(last_attempt_id, execution.cancel_attempt_id)
        cancel_attempt_id = last_attempt_id + 1
        retry = stop_state is not None and now >= stop_state.deadline_s
        result = self._backend.request_stop(request_id, cancel_attempt_id)
        if not result.accepted:
            response.reason_code = ReasonCode.BACKEND_UNAVAILABLE
            response.detail = result.detail
            self._record_stop(
                request_id,
                StopRecord.FAILED,
                '',
                ReasonCode.BACKEND_UNAVAILABLE,
                result.detail,
            )
            self._stop_receipts[request_id] = response
            return response

        if (execution is not None and execution.navigation
                and result.related_goal_id == execution.goal_id):
            if result.cancel_attempt_id:
                execution.cancel_attempt_id = result.cancel_attempt_id
            if execution.stopping is None:
                self._begin_stop(
                    execution,
                    ActionStatus.CANCELLED,
                    'Stopped by stop_motion',
                    origin='stop',
                    request_backend_cancel=False,
                    cancel_attempt_id=result.cancel_attempt_id,
                )
            elif execution.stopping.origin == 'cancel':
                # HIGH RISK [MW-04]: A stop service is a second stop intent.
                # A later rejection of the client's cancel must not resume this goal.
                execution.stopping = _StopTransition(
                    ActionStatus.CANCELLED,
                    '',
                    'Stopped by stop_motion',
                    now + self._config.stop_confirmation_timeout_s,
                    'stop',
                )
                if self._navigation_stop is not None:
                    self._navigation_stop.started_at_s = now
                    self._navigation_stop.deadline_s = execution.stopping.deadline_s
            stop_state = self._navigation_stop

        if retry:
            self._mark_stop_unconfirmed(
                stop_state,
                ReasonCode.STOP_UNCONFIRMED,
                'Previous stop request timed out before this retry',
            )
            stop_state.started_at_s = now
            stop_state.deadline_s = now + self._config.stop_confirmation_timeout_s
        elif stop_state is None and (
            result.related_goal_id is not None
            or self._backend.motion_state != RobotState.STOPPED
            or not self._motion_is_stopped(now)
        ):
            previous = self._last_navigation
            request = (
                previous[1] if previous is not None
                and result.related_goal_id in (None, previous[0]) else ''
            )
            stop_state = _NavigationStop(
                result.related_goal_id, request, now,
                now + self._config.stop_confirmation_timeout_s,
                cancel_sent=result.related_goal_id is not None,
                cancel_attempt_id=result.cancel_attempt_id,
                last_cancel_attempt_s=(now if result.related_goal_id is not None else None),
                goal_exited_at_s=self._navigation_exit_time(result.related_goal_id),
            )
            self._navigation_stop = stop_state
        if stop_state is not None and result.related_goal_id is not None:
            if stop_state.goal_id != result.related_goal_id:
                stop_state.goal_id = result.related_goal_id
                stop_state.goal_exited_at_s = self._navigation_exit_time(result.related_goal_id)
            if result.cancel_attempt_id > stop_state.cancel_attempt_id:
                stop_state.cancel_attempt_id = result.cancel_attempt_id
                stop_state.cancel_sent = True
                stop_state.cancel_response_received = False
                stop_state.last_cancel_attempt_s = now
        if stop_state is not None:
            stop_state.retry_cancel = True
            stop_state.stop_request_ids.add(request_id)
            self._cancel_navigation(stop_state)

        response.accepted = result.accepted
        response.detail = result.detail
        if stop_state is not None:
            response.related_action_request_id = stop_state.request_id
            self._record_stop(
                request_id,
                StopRecord.STOPPING,
                response.related_action_request_id,
                '',
                result.detail,
            )
        else:
            self._record_stop(
                request_id,
                StopRecord.STOPPED,
                '',
                '',
                'Motion was already confirmed stopped',
            )
        self._stop_receipts[request_id] = response
        self._publish_state(monotonic())
        return response

    def _update(self) -> None:
        # HIGH RISK [MW-05]: Fault and deadline handling runs before same-tick results.
        now = monotonic()
        events = self._backend.poll()
        self._sample_backend(now)

        execution = self._execution
        if execution is not None and execution.stopping is None:
            readiness = self._backend.readiness
            if execution.navigation and not readiness.navigation_available:
                self._begin_stop(
                    execution,
                    ActionStatus.FAILED,
                    'Navigation backend became unavailable',
                    ReasonCode.BACKEND_UNAVAILABLE,
                    origin='fault',
                )
            elif execution.navigation and not self._localization_is_ready(now):
                self._begin_stop(
                    execution,
                    ActionStatus.FAILED,
                    'Localization became unavailable',
                    ReasonCode.LOCALIZATION_NOT_READY,
                    origin='fault',
                )
            elif now >= execution.deadline_s:
                self._begin_stop(
                    execution,
                    ActionStatus.TIMED_OUT,
                    'Execution timed out',
                    ReasonCode.TIMEOUT,
                    origin='timeout',
                )

        for event in events:
            self._handle_backend_event(event)

        execution = self._execution
        if self._navigation_stop is not None:
            self._cancel_navigation(self._navigation_stop)
            self._check_stop_recovery(now)
        if execution is not None and execution.navigation:
            if execution.stopping is not None:
                self._check_navigation_stop(execution, now)
        elif execution is not None:
            self._check_speech(execution, now)
        self._update_readiness(now)
        self._publish_state(now)

    def _handle_backend_event(self, event: BackendEvent) -> None:
        stop = self._navigation_stop
        if event.kind == BackendEventKind.NAVIGATION_GOAL_TERMINATED and event.goal_id is not None:
            now = monotonic()
            if self._last_navigation is not None and self._last_navigation[0] == event.goal_id:
                self._last_navigation_exit = (event.goal_id, now)
            if stop is not None and stop.goal_id == event.goal_id:
                stop.goal_exited_at_s = now

        if (event.kind == BackendEventKind.CANCEL_RESPONSE and stop is not None
                and event.goal_id == stop.goal_id
                and event.cancel_attempt_id == stop.cancel_attempt_id):
            stop.cancel_sent = event.accepted
            stop.cancel_response_received = True

        # HIGH RISK [MW-03]: Match the goal UUID and cancellation attempt before using a reply.
        execution = self._execution
        if execution is None or event.goal_id != execution.goal_id or execution.record_finished:
            return

        if event.kind in (BackendEventKind.NAVIGATION_FEEDBACK, BackendEventKind.SPEECH_FEEDBACK):
            if execution.stopping is None:
                self._send_feedback(execution, event.stage)
        elif event.kind == BackendEventKind.CANCEL_RESPONSE:
            if event.cancel_attempt_id != execution.cancel_attempt_id:
                return
            execution.cancel_accepted = event.accepted
            if execution.navigation or not event.accepted:
                self._resolve_cancel_response(execution, event.accepted)
            if (not event.accepted and execution.stopping is not None
                    and execution.stopping.origin == 'cancel'):
                self._actions.resume_running(execution.goal_id)
                if not execution.navigation:
                    execution.stopping = None
        elif event.kind == BackendEventKind.NAVIGATION_RESULT:
            if execution.stopping is None:
                self._finish(execution, event.status, event.reason_code, event.detail)
            else:
                execution.backend_result = event
        elif event.kind == BackendEventKind.SPEECH_RESULT:
            execution.backend_result = event
        elif event.kind == BackendEventKind.SPEECH_PLAYBACK_ENDED:
            execution.playback_ended = True
            execution.playback_interrupted = event.playback_interrupted
            execution.result_deadline_s = monotonic() + self._config.stop_confirmation_timeout_s
            if not event.playback_interrupted:
                self._resolve_cancel_response(execution, False)
                if execution.stopping is not None and execution.stopping.origin == 'cancel':
                    self._actions.resume_running(execution.goal_id)
                    execution.stopping = None

    def _check_navigation_stop(self, execution: _Execution, now: float) -> None:
        stopping = execution.stopping
        assert stopping is not None
        result = execution.backend_result
        client_cancel_unaccepted = stopping.origin == 'cancel' and not execution.cancel_accepted
        if client_cancel_unaccepted:
            if now >= stopping.deadline_s or self._navigation_stop is None:
                self._resolve_cancel_response(execution, False)
                self._actions.resume_running(execution.goal_id)
                execution.stopping = None
                if result is not None:
                    self._finish(execution, result.status, result.reason_code, result.detail)
            return

        if self._navigation_stop is None:
            self._finish(execution, stopping.status, stopping.reason_code, stopping.detail)
        elif now >= stopping.deadline_s:
            # HIGH RISK [MW-04]: Keep the stop gate after returning an action failure.
            self._finish(
                execution,
                ActionStatus.FAILED,
                ReasonCode.STOP_UNCONFIRMED,
                'Navigation exit and fresh stopped motion were not both confirmed',
            )

    def _check_speech(self, execution: _Execution, now: float) -> None:
        # HIGH RISK [MW-06]: Playback exit, backend result, and ROS cancellation are independent.
        playback_idle = (
            self._backend.readiness.speech_available
            and self._backend.active_speech_goal_id is None
        )
        if execution.record_finished:
            if playback_idle:
                self._release_execution(execution)
            return

        stopping = execution.stopping
        result = execution.backend_result
        if playback_idle and execution.playback_ended:
            if stopping is not None and stopping.origin != 'cancel':
                self._finish(execution, stopping.status, stopping.reason_code, stopping.detail)
                return
            if execution.playback_interrupted and execution.cancel_accepted and stopping:
                self._resolve_cancel_response(execution, True)
                self._finish(execution, stopping.status, stopping.reason_code, stopping.detail)
                return
            if result is not None and result.status != ActionStatus.CANCELLED:
                self._finish(execution, result.status, result.reason_code, result.detail)
                return

        if stopping is not None and now >= stopping.deadline_s:
            if playback_idle and stopping.origin == 'timeout':
                self._finish(execution, stopping.status, stopping.reason_code, stopping.detail)
            else:
                self._finish(
                    execution,
                    ActionStatus.FAILED,
                    ReasonCode.STOP_UNCONFIRMED,
                    'Playback stop was not confirmed before the deadline',
                    hold_slot=not playback_idle,
                )
        elif (execution.result_deadline_s is not None
                and now >= execution.result_deadline_s):
            self._finish(
                execution,
                ActionStatus.FAILED,
                ReasonCode.BACKEND_FAILED,
                'Playback ended without a confirmed result',
                hold_slot=not playback_idle,
            )

    def _finish(
        self,
        execution: _Execution,
        status: int,
        reason: str,
        detail: str,
        *,
        hold_slot: bool = False,
    ) -> None:
        if execution.record_finished:
            if not hold_slot:
                self._release_execution(execution)
            return
        record = self._actions.finish(
            execution.goal_id, status, reason, detail, release_slot=not hold_slot
        )
        assert record is not None
        execution.record_finished = hold_slot
        if execution.cancel_response is not None and not execution.cancel_response.done():
            self._resolve_cancel_response(execution, False)
        if not execution.result.done():
            execution.result.set_result(record)
        if not hold_slot:
            self._execution = None

    def _release_execution(self, execution: _Execution) -> None:
        self._actions.release(execution.goal_id)
        if self._execution is execution:
            self._execution = None

    @staticmethod
    def _resolve_cancel_response(execution: _Execution, accepted: bool) -> None:
        response = execution.cancel_response
        if response is not None and not response.done():
            response.set_result(accepted)
        execution.cancel_response = None

    def _send_feedback(self, execution: _Execution, stage: str) -> None:
        feedback_type = NavigateTo.Feedback if execution.navigation else Speak.Feedback
        execution.handle.publish_feedback(feedback_type(stage=stage))

    def _sample_backend(self, now: float) -> None:
        # HIGH RISK [MW-05]: These reads are simulated samples. A real backend must track
        # fresh measurements at their source without refreshing them on state queries.
        readiness = self._backend.readiness
        stamp = self.get_clock().now().to_msg()
        if readiness.localization_feedback_available:
            localization = (
                RobotState.LOCALIZATION_READY if readiness.localization_ready
                else RobotState.LOCALIZATION_NOT_READY
            )
            self._localization = _Observation(localization, now, stamp)
        elif not self._localization.is_fresh(now, self._config.localization_max_age_s):
            self._localization = replace(self._localization, state=RobotState.LOCALIZATION_UNKNOWN)

        if readiness.motion_feedback_available:
            sample: MotionObservation = self._backend.motion_observation
            sample_time = sample.received_at_monotonic
            if now - sample_time > self._config.odometry_max_age_s:
                self._motion = replace(self._motion, state=RobotState.MOTION_UNKNOWN)
                self._motion_low_speed_since_s = None
            elif sample_time != self._motion.observed_at_s:
                moving = (
                    abs(sample.linear_speed_mps) > self._config.stop_linear_speed_threshold_mps
                    or abs(sample.angular_speed_radps)
                    > self._config.stop_angular_speed_threshold_radps
                )
                if moving:
                    self._motion_low_speed_since_s = None
                    motion_state = RobotState.MOVING
                else:
                    if (
                        self._motion.observed_at_s is not None
                        and sample_time - self._motion.observed_at_s
                        > self._config.odometry_max_age_s
                    ):
                        self._motion_low_speed_since_s = None
                    if self._motion_low_speed_since_s is None:
                        self._motion_low_speed_since_s = sample_time
                    motion_state = (
                        RobotState.STOPPED
                        if sample_time - self._motion_low_speed_since_s
                        >= self._config.stop_observation_window_s
                        else RobotState.STOPPING
                    )
                sample_stamp = (
                    _time_message(sample.source_stamp_ns)
                    if sample.source_stamp_ns is not None else stamp
                )
                self._motion = _Observation(motion_state, sample_time, sample_stamp)
        elif not self._motion.is_fresh(now, self._config.odometry_max_age_s):
            self._motion = replace(self._motion, state=RobotState.MOTION_UNKNOWN)
            self._motion_low_speed_since_s = None

    def _update_readiness(self, now: float) -> None:
        self._sample_backend(now)
        readiness = self._backend.readiness
        motion_fresh = self._motion.is_fresh(now, self._config.odometry_max_age_s)
        localization_fresh = self._localization.is_fresh(
            now, self._config.localization_max_age_s
        )
        self._actions.update_readiness(BackendReadiness(
            navigation_available=readiness.navigation_available,
            speech_available=readiness.speech_available,
            localization_ready=(
                localization_fresh and self._localization.state == RobotState.LOCALIZATION_READY
            ),
            map_id=readiness.map_id,
            map_version=readiness.map_version,
            navigation_idle=self._backend.active_navigation_goal_id is None,
            motion_stopped=motion_fresh and self._motion.state == RobotState.STOPPED,
            speech_idle=readiness.speech_available and self._backend.active_speech_goal_id is None,
            stop_pending=self._navigation_stop is not None,
        ))

    def _localization_is_ready(self, now: float) -> bool:
        return (
            self._localization.is_fresh(now, self._config.localization_max_age_s)
            and self._localization.state == RobotState.LOCALIZATION_READY
        )

    def _motion_is_stopped(self, now: float) -> bool:
        return (
            self._motion.is_fresh(now, self._config.odometry_max_age_s)
            and self._motion.state == RobotState.STOPPED
        )

    def _navigation_stop_confirmed(self, now: float) -> bool:
        # HIGH RISK [MW-04]: Require an idle navigation backend and fresh stopped motion.
        # A cancellation response alone cannot satisfy either condition.
        return (
            self._backend.readiness.navigation_available
            and self._backend.active_navigation_goal_id is None
            and self._navigation_stop is not None
            and self._motion_is_stopped(now)
            and self._motion.observed_at_s is not None
            and self._motion.observed_at_s >= self._navigation_stop.started_at_s
            and (
                self._navigation_stop.goal_id is None
                or (
                    self._navigation_stop.goal_exited_at_s is not None
                    and self._motion.observed_at_s
                    >= self._navigation_stop.goal_exited_at_s
                )
            )
        )

    def _navigation_exit_time(self, goal_id: UUID | None) -> float | None:
        exit_observation = self._last_navigation_exit
        if exit_observation is not None and exit_observation[0] == goal_id:
            return exit_observation[1]
        return None

    def _check_stop_recovery(self, now: float) -> None:
        stop = self._navigation_stop
        if stop is None:
            return
        if self._navigation_stop_confirmed(now):
            self._mark_stop_confirmed(stop, 'Motion stopped')
            self._navigation_stop = None
        elif now >= stop.deadline_s:
            self._mark_stop_unconfirmed(
                stop,
                ReasonCode.STOP_UNCONFIRMED,
                'Stop confirmation deadline expired',
            )

    def _mark_stop_unconfirmed(
        self, stop: _NavigationStop, reason_code: str, detail: str
    ) -> None:
        self._set_stop_state(stop, StopRecord.UNCONFIRMED, reason_code, detail)
        stop.unconfirmed_stop_request_ids.update(stop.stop_request_ids)
        stop.stop_request_ids.clear()

    def _mark_stop_confirmed(self, stop: _NavigationStop, detail: str) -> None:
        self._set_stop_state(stop, StopRecord.STOPPED, '', detail)
        self._set_stop_records(
            stop.unconfirmed_stop_request_ids,
            StopRecord.RECOVERED,
            '',
            'Stop confirmation recovered',
        )

    def _record_stop(
        self,
        request_id: str,
        status: int,
        related_action_request_id: str,
        reason_code: str,
        detail: str,
    ) -> None:
        now = monotonic()
        existing = self._stop_records.get(request_id)
        accepted_at = existing[1].accepted_at if existing is not None else Time()
        if existing is None and status != StopRecord.FAILED:
            accepted_at = self.get_clock().now().to_msg()
        terminal = status in (
            StopRecord.STOPPED, StopRecord.UNCONFIRMED,
            StopRecord.RECOVERED, StopRecord.FAILED,
        )
        record = StopRecord(
            request_id=request_id,
            status=status,
            related_action_request_id=related_action_request_id,
            reason_code=reason_code,
            accepted_at=accepted_at,
            finished_at=self.get_clock().now().to_msg() if terminal else Time(),
            detail=detail,
        )
        self._stop_records[request_id] = (now, record)

    def _set_stop_state(
        self, stop: _NavigationStop, status: int, reason_code: str, detail: str
    ) -> None:
        self._set_stop_records(stop.stop_request_ids, status, reason_code, detail)

    def _set_stop_records(
        self,
        request_ids: set[str],
        status: int,
        reason_code: str,
        detail: str,
    ) -> None:
        for request_id in tuple(request_ids):
            existing = self._stop_records.get(request_id)
            if existing is None:
                continue
            related = existing[1].related_action_request_id
            if (existing[1].status == status
                    and existing[1].reason_code == reason_code
                    and existing[1].detail == detail):
                continue
            self._record_stop(request_id, status, related, reason_code, detail)

    def _expire_stop_records(self, now: float) -> None:
        cutoff = now - self._config.action_record_retention_s
        stop = self._navigation_stop
        pending_ids = stop.stop_request_ids if stop is not None else set()
        expired = [
            request_id for request_id, (updated_at, _) in self._stop_records.items()
            if updated_at <= cutoff and request_id not in pending_ids
        ]
        for request_id in expired:
            self._stop_records.pop(request_id, None)
            self._stop_receipts.pop(request_id, None)
            if stop is not None:
                stop.unconfirmed_stop_request_ids.discard(request_id)

    def _build_state(self) -> RobotState:
        now = monotonic()
        self._update_readiness(now)
        readiness = self._backend.readiness
        current = self._actions.current_action
        motion = self._motion.state
        if (
            self._navigation_stop is not None and motion == RobotState.MOVING
        ):
            motion = RobotState.STOPPING

        nav_reason = self._actions.navigation_block_reason
        stamp = self.get_clock().now().to_msg()
        return RobotState(
            stamp=stamp,
            current_action_request_id=current.request_id if current else '',
            current_action_status=current.status if current else ActionStatus.UNKNOWN,
            navigation_ready=not nav_reason,
            navigation_block_reason=nav_reason,
            speech_ready=self._actions.speech_ready,
            localization_state=self._localization.state,
            localization_stamp=self._localization.stamp,
            motion_state=motion,
            motion_stamp=self._motion.stamp,
            map_id=readiness.map_id,
            map_version=readiness.map_version,
        )

    def _publish_state(self, now: float) -> None:
        state = self._build_state()
        signature = (
            state.current_action_request_id, state.current_action_status,
            state.navigation_block_reason, state.speech_ready, state.localization_state,
            state.motion_state, state.map_id, state.map_version,
        )
        if signature != self._state_signature or now >= self._next_publish_s:
            self._state_publisher.publish(state)
            self._state_signature = signature
            self._next_publish_s = now + self._state_period_s

    def destroy_node(self) -> bool:
        self._navigate_server.destroy()
        self._speak_server.destroy()
        return super().destroy_node()


def _valid_request_id(value: object) -> bool:
    return isinstance(value, str) and bool(value.strip()) and '\x00' not in value


def _goal_uuid(handle: ServerGoalHandle) -> UUID:
    return UUID(bytes=bytes(handle.goal_id.uuid))


def _action_message(record: ActionSnapshot) -> ActionRecord:
    return ActionRecord(
        request_id=record.request_id,
        skill=record.skill,
        status=record.status,
        place_id=record.place_id,
        reason_code=record.reason_code,
        detail=record.detail,
        has_goal_id=True,
        goal_id=UUIDMessage(uuid=list(record.goal_id.bytes)),
        catalog_revision=record.catalog_revision,
        timeout_s=record.timeout_s,
        text=record.text,
        accepted_at=_time_message(record.accepted_at_ns),
        dispatched_at=_time_message(record.dispatched_at_ns),
        finished_at=_time_message(record.finished_at_ns),
    )


def _time_message(nanoseconds: int | None) -> Time:
    seconds, remainder = divmod(nanoseconds or 0, 1_000_000_000)
    return Time(sec=seconds, nanosec=remainder)


def _mock_result_status(value: str, name: str) -> int:
    if value == 'succeeded':
        return ActionStatus.SUCCEEDED
    if value == 'failed':
        return ActionStatus.FAILED
    raise ValueError(f'{name} must be "succeeded" or "failed"')


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = None
    executor = SingleThreadedExecutor()
    try:
        node = GatewayNode()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
