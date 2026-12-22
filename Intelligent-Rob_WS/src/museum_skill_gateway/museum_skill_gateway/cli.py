"""Interactive command-line client for the museum skill gateway."""

from __future__ import annotations

from dataclasses import dataclass
import codecs
import os
import select
import shlex
import sys
import termios
from threading import Event, Lock, Thread
import tty
from time import monotonic
from uuid import UUID, uuid4

from action_msgs.srv import CancelGoal
from builtin_interfaces.msg import Time
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from unique_identifier_msgs.msg import UUID as UUIDMessage

from museum_skill_interfaces.action import NavigateTo, Speak
from museum_skill_interfaces.msg import (
    ActionRecord, ActionStatus, ReasonCode, RobotState, StopRecord,
)
from museum_skill_interfaces.srv import GetAction, GetState, GetStop, ListPlaces, StopMotion


_ACTION_STATUS_NAMES = {
    ActionStatus.UNKNOWN: 'UNKNOWN',
    ActionStatus.ACCEPTED: 'ACCEPTED',
    ActionStatus.RUNNING: 'RUNNING',
    ActionStatus.STOPPING: 'STOPPING',
    ActionStatus.SUCCEEDED: 'SUCCEEDED',
    ActionStatus.FAILED: 'FAILED',
    ActionStatus.CANCELLED: 'CANCELLED',
    ActionStatus.TIMED_OUT: 'TIMED_OUT',
    ActionStatus.REJECTED: 'REJECTED',
}

_LOCALIZATION_NAMES = {
    RobotState.LOCALIZATION_UNKNOWN: 'UNKNOWN',
    RobotState.LOCALIZATION_NOT_READY: 'NOT_READY',
    RobotState.LOCALIZATION_READY: 'READY',
}

_MOTION_NAMES = {
    RobotState.MOTION_UNKNOWN: 'UNKNOWN',
    RobotState.MOVING: 'MOVING',
    RobotState.STOPPING: 'STOPPING',
    RobotState.STOPPED: 'STOPPED',
}

_STOP_STATUS_NAMES = {
    StopRecord.ACCEPTED: 'ACCEPTED',
    StopRecord.STOPPING: 'STOPPING',
    StopRecord.STOPPED: 'STOPPED',
    StopRecord.UNCONFIRMED: 'UNCONFIRMED',
    StopRecord.RECOVERED: 'RECOVERED',
    StopRecord.FAILED: 'FAILED',
}


@dataclass(slots=True)
class _TrackedAction:
    skill: str
    generation: int
    goal_handle: object | None = None
    goal_uuid: str = ''
    expected_goal_uuid: str = ''


class _TerminalUI:
    """Serialize asynchronous output without destroying a partially typed command."""

    _EOF = object()

    def __init__(self) -> None:
        self._lock = Lock()
        self._input_fd = sys.stdin.fileno()
        self._interactive = sys.stdin.isatty() and sys.stdout.isatty()
        self._saved_terminal = None
        self._prompt_visible = False
        self._input_buffer = ''
        self._noninteractive_buffer = bytearray()
        self._decoder = codecs.getincrementaldecoder('utf-8')(errors='replace')

    def start(self) -> None:
        if self._interactive:
            self._saved_terminal = termios.tcgetattr(self._input_fd)
            tty.setcbreak(self._input_fd)

    def close(self) -> None:
        if self._saved_terminal is not None:
            termios.tcsetattr(self._input_fd, termios.TCSADRAIN, self._saved_terminal)
            self._saved_terminal = None

    def write_message(self, message: str) -> None:
        with self._lock:
            if self._prompt_visible:
                sys.stdout.write('\r\033[2K')
            sys.stdout.write(message + '\n')
            if self._prompt_visible:
                self._write_prompt()
            sys.stdout.flush()

    def show_prompt(self) -> None:
        if not self._interactive:
            return
        with self._lock:
            if not self._prompt_visible:
                self._prompt_visible = True
                self._write_prompt()
                sys.stdout.flush()

    def _write_prompt(self) -> None:
        sys.stdout.write('skill> ')
        sys.stdout.write(self._input_buffer)

    def read_line(self, timeout_s: float) -> str | object | None:
        if not self._interactive:
            return self._read_noninteractive_line(timeout_s)
        ready, _, _ = select.select([self._input_fd], [], [], timeout_s)
        if not ready:
            return None

        data = os.read(self._input_fd, 1)
        if not data:
            return self._EOF
        byte = data[0]
        with self._lock:
            if byte in (10, 13):
                line = self._input_buffer
                self._input_buffer = ''
                self._decoder.reset()
                self._prompt_visible = False
                sys.stdout.write('\r\033[2K\n')
                sys.stdout.flush()
                return line
            if byte == 3:
                raise KeyboardInterrupt
            if byte == 4:
                return self._EOF if not self._input_buffer else None
            if byte in (8, 127):
                if self._input_buffer:
                    self._input_buffer = self._input_buffer[:-1]
                    sys.stdout.write('\r\033[2K')
                    self._write_prompt()
                    sys.stdout.flush()
                return None
            if byte < 32:
                return None
            character = self._decoder.decode(data, final=False)
            if character:
                self._input_buffer += character
                sys.stdout.write(character)
                sys.stdout.flush()
        return None

    def _read_noninteractive_line(self, timeout_s: float) -> str | object | None:
        while b'\n' not in self._noninteractive_buffer:
            ready, _, _ = select.select([self._input_fd], [], [], timeout_s)
            if not ready:
                return None
            data = os.read(self._input_fd, 4096)
            if not data:
                if not self._noninteractive_buffer:
                    return self._EOF
                line = bytes(self._noninteractive_buffer).decode().rstrip('\r')
                self._noninteractive_buffer.clear()
                return line
            self._noninteractive_buffer.extend(data)

        line, _, remainder = self._noninteractive_buffer.partition(b'\n')
        self._noninteractive_buffer[:] = remainder
        return bytes(line).decode().rstrip('\r')


class SkillCliNode(Node):
    """ROS 2 client that keeps the command prompt responsive during actions."""

    def __init__(self) -> None:
        super().__init__('museum_skill_cli')
        self._output_lock = Lock()
        self._output_callback = None
        self._state_lock = Lock()
        self._catalog_revision: int | None = None
        self._catalog_available = False
        self._tracked_actions: dict[str, _TrackedAction] = {}
        self._action_generation = 0
        self._goal_handles: dict[str, object] = {}
        self._cancel_request_ids: set[str] = set()
        self._last_topic_state: tuple[object, ...] | None = None
        self._latest_state: RobotState | None = None
        self._state_received_monotonic: float | None = None
        self._last_display_freshness: tuple[bool, bool, bool] | None = None
        self._state_topic_timeout_s = self._positive_parameter('state_topic_timeout_s', 1.5)
        self._localization_max_age_s = self._positive_parameter(
            'localization_max_age_s', 0.5
        )
        self._motion_max_age_s = self._positive_parameter('odometry_max_age_s', 0.5)

        self._navigate_client = ActionClient(self, NavigateTo, '/skills/navigate_to')
        self._speak_client = ActionClient(self, Speak, '/skills/speak')
        self._places_client = self.create_client(ListPlaces, '/skills/list_places')
        self._state_client = self.create_client(GetState, '/skills/get_state')
        self._action_client = self.create_client(GetAction, '/skills/get_action')
        self._stop_status_client = self.create_client(GetStop, '/skills/get_stop')
        self._stop_client = self.create_client(StopMotion, '/skills/stop_motion')
        self._cancel_clients = {
            'navigate_to': self.create_client(
                CancelGoal, '/skills/navigate_to/_action/cancel_goal'
            ),
            'speak': self.create_client(CancelGoal, '/skills/speak/_action/cancel_goal'),
        }
        self.create_subscription(RobotState, '/skills/robot_state', self._on_state, 10)
        self._state_freshness_timer = self.create_timer(
            0.25,
            self._check_state_freshness,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )

    def _positive_parameter(self, name: str, default: float) -> float:
        self.declare_parameter(name, default)
        value = self.get_parameter(name).value
        if isinstance(value, bool) or not isinstance(value, (int, float)) or value <= 0:
            raise ValueError(f'{name} must be greater than zero')
        return float(value)

    def say(self, message: str = '') -> None:
        if self._output_callback is not None:
            self._output_callback(message)
            return
        with self._output_lock:
            print(message, flush=True)

    def set_output_callback(self, callback) -> None:
        self._output_callback = callback

    def handle_command(self, line: str) -> bool:
        """Run one command. Return true when the caller should exit."""
        try:
            words = shlex.split(line)
        except ValueError as error:
            self.say(f'命令解析失败：{error}')
            return False

        if not words:
            return False

        command, arguments = words[0], words[1:]
        if command in ('quit', 'exit'):
            return True
        if command in ('help', '?'):
            self._show_help()
        elif command == 'places' and not arguments:
            self._list_places()
        elif command == 'state' and not arguments:
            self._get_state()
        elif command == 'nav' and len(arguments) == 1:
            self._navigate(arguments[0])
        elif command == 'nav' and len(arguments) == 2 and arguments[0] == 'retry':
            self._retry_navigation(arguments[1])
        elif command == 'speak' and arguments:
            if arguments[0] == 'retry' and len(arguments) == 2:
                self._retry_speech(arguments[1])
            else:
                self._speak(' '.join(arguments))
        elif command == 'action' and len(arguments) == 1:
            self._get_action(arguments[0])
        elif command == 'cancel' and len(arguments) == 1:
            self._cancel_action(arguments[0])
        elif command == 'stop' and not arguments:
            self._stop()
        elif command == 'stop' and len(arguments) == 2 and arguments[0] == 'status':
            self._get_stop(arguments[1])
        else:
            self.say('命令或参数不正确。输入 help 查看用法。')
        return False

    def _show_help(self) -> None:
        self.say(
            '命令：places | state | nav <place_id> | nav retry <request_id> | '
            'speak "讲解文本" | speak retry <request_id> | '
            'action <request_id> | cancel <request_id> | stop | stop status <request_id> | quit'
        )

    def _retry_navigation(self, request_id: str) -> None:
        if _contains_nul(request_id):
            self._reject_nul_input()
            return
        if not self._service_ready(self._action_client, '动作记录服务'):
            return
        future = self._action_client.call_async(GetAction.Request(request_id=request_id))
        future.add_done_callback(
            lambda completed: self._on_navigation_retry_record(request_id, completed)
        )
        self.say(f'正在读取导航 {request_id} 的原始参数以重试。')

    def _on_navigation_retry_record(self, request_id: str, future) -> None:
        try:
            response = future.result()
        except Exception as error:
            self.say(f'读取导航重试参数失败：{error}')
            return
        if not response.found:
            self.say(f'动作 {request_id} 未找到，无法安全重试。')
            return
        record = response.action
        if record.skill != 'navigate_to' or not record.place_id:
            self.say(f'动作 {request_id} 不是可重试的导航记录。')
            return
        self._navigate(
            record.place_id,
            request_id=request_id,
            catalog_revision=record.catalog_revision,
            timeout_s=record.timeout_s,
            expected_goal_uuid=(
                _goal_uuid_text(record.goal_id) if record.has_goal_id else ''
            ),
        )

    def _retry_speech(self, request_id: str) -> None:
        if _contains_nul(request_id):
            self._reject_nul_input()
            return
        if not self._service_ready(self._action_client, '动作记录服务'):
            return
        future = self._action_client.call_async(GetAction.Request(request_id=request_id))
        future.add_done_callback(
            lambda completed: self._on_speech_retry_record(request_id, completed)
        )
        self.say(f'正在读取讲解 {request_id} 的原始文本以重试。')

    def _on_speech_retry_record(self, request_id: str, future) -> None:
        try:
            response = future.result()
        except Exception as error:
            self.say(f'读取讲解重试记录失败：{error}')
            return
        if not response.found or response.action.skill != 'speak':
            self.say(f'讲解动作 {request_id} 未找到，无法安全重试。')
            return
        self._speak(
            response.action.text,
            request_id=request_id,
            expected_goal_uuid=(
                _goal_uuid_text(response.action.goal_id)
                if response.action.has_goal_id else ''
            ),
        )

    def _navigate(
        self,
        place_id: str,
        *,
        request_id: str | None = None,
        catalog_revision: int | None = None,
        timeout_s: float = 0.0,
        expected_goal_uuid: str = '',
    ) -> None:
        if _contains_nul(place_id) or (
            request_id is not None and _contains_nul(request_id)
        ):
            self._reject_nul_input()
            return
        replay_only = request_id is not None
        if request_id is None:
            with self._state_lock:
                catalog_revision = self._catalog_revision
                catalog_available = self._catalog_available
            if catalog_revision is None or not catalog_available:
                self.say('请先运行 places，并确认点位目录可用。')
                return
            request_id = str(uuid4())
        elif catalog_revision is None:
            self.say('导航记录缺少原目录版本，无法安全重试。')
            return

        if not self._navigate_client.wait_for_server(timeout_sec=2.0):
            self.say('导航 Action 服务尚不可用，请稍后重试。')
            return

        goal = NavigateTo.Goal(
            request_id=request_id,
            place_id=place_id,
            catalog_revision=catalog_revision,
            timeout_s=timeout_s,
            replay_only=replay_only,
        )
        with self._state_lock:
            self._action_generation += 1
            generation = self._action_generation
            self._tracked_actions[request_id] = _TrackedAction(
                'navigate_to', generation, goal_uuid=expected_goal_uuid,
                expected_goal_uuid=expected_goal_uuid,
            )
        self.say(f'提交导航 request_id={request_id}，点位={place_id}，目录版本={catalog_revision}')
        try:
            future = self._navigate_client.send_goal_async(
                goal,
                feedback_callback=lambda message: self._on_feedback(
                    request_id, message.feedback
                ),
            )
        except (RuntimeError, ValueError) as error:
            with self._state_lock:
                tracking = self._tracked_actions.get(request_id)
                if tracking is not None and tracking.generation == generation:
                    self._tracked_actions.pop(request_id, None)
            self.say(f'提交导航失败：{error}')
            return
        future.add_done_callback(
            lambda completed: self._on_goal_response(request_id, generation, completed)
        )

    def _speak(
        self,
        text: str,
        *,
        request_id: str | None = None,
        expected_goal_uuid: str = '',
    ) -> None:
        if _contains_nul(text) or (
            request_id is not None and _contains_nul(request_id)
        ):
            self._reject_nul_input()
            return
        if not self._speak_client.wait_for_server(timeout_sec=2.0):
            self.say('讲解 Action 服务尚不可用，请稍后重试。')
            return
        goal = Speak.Goal(
            request_id=request_id or str(uuid4()), text=text, replay_only=request_id is not None
        )
        request_id = goal.request_id
        with self._state_lock:
            self._action_generation += 1
            generation = self._action_generation
            self._tracked_actions[request_id] = _TrackedAction(
                'speak', generation, goal_uuid=expected_goal_uuid,
                expected_goal_uuid=expected_goal_uuid,
            )
        self.say(f'提交讲解 request_id={request_id}')
        try:
            future = self._speak_client.send_goal_async(
                goal,
                feedback_callback=lambda message: self._on_feedback(
                    request_id, message.feedback
                ),
            )
        except (RuntimeError, ValueError) as error:
            with self._state_lock:
                tracking = self._tracked_actions.get(request_id)
                if tracking is not None and tracking.generation == generation:
                    self._tracked_actions.pop(request_id, None)
            self.say(f'提交讲解失败：{error}')
            return
        future.add_done_callback(
            lambda completed: self._on_goal_response(request_id, generation, completed)
        )

    def _get_stop(self, request_id: str) -> None:
        if _contains_nul(request_id):
            self._reject_nul_input()
            return
        if not self._service_ready(self._stop_status_client, '停车记录服务'):
            return
        future = self._stop_status_client.call_async(GetStop.Request(request_id=request_id))
        future.add_done_callback(
            lambda completed: self._on_get_stop_response(request_id, completed)
        )
        self.say(f'正在查询停车 request_id={request_id}。')

    def _on_get_stop_response(self, request_id: str, future) -> None:
        try:
            response = future.result()
        except Exception as error:
            self.say(f'查询停车状态失败：{error}')
            return
        if not response.found:
            self.say(f'停车请求 {request_id} 未找到，原因 {response.reason_code}')
            return
        record = response.record
        status = _STOP_STATUS_NAMES.get(record.status, f'UNKNOWN({record.status})')
        self.say(
            f'停车记录：request_id={record.request_id}，status={status}，'
            f'相关动作={record.related_action_request_id or "无"}，'
            f'reason_code={record.reason_code or "无"}，detail={record.detail or "无"}'
        )

    def _service_ready(self, client, label: str) -> bool:
        if client.wait_for_service(timeout_sec=2.0):
            return True
        self.say(f'{label} 尚不可用，请稍后重试。')
        return False

    def _list_places(self) -> None:
        if not self._service_ready(self._places_client, '点位目录服务'):
            return
        try:
            future = self._places_client.call_async(ListPlaces.Request())
        except (RuntimeError, ValueError) as error:
            self.say(f'查询点位目录失败：{error}')
            return
        future.add_done_callback(self._on_places_response)
        self.say('已查询点位目录。')

    def _on_places_response(self, future) -> None:
        try:
            response = future.result()
        except Exception as error:  # ROS futures may surface transport or shutdown errors.
            self.say(f'查询点位目录失败：{error}')
            return

        with self._state_lock:
            self._catalog_revision = response.catalog_revision
            self._catalog_available = response.available

        if not response.available:
            reason = f'，原因 {response.reason_code}' if response.reason_code else ''
            detail = f'：{response.detail}' if response.detail else ''
            self.say(f'点位目录不可用{reason}{detail}')
            return

        self.say(f'点位目录版本：{response.catalog_revision}')
        if not response.places:
            self.say('目录中没有点位。')
            return
        for place in response.places:
            self.say(f'  {place.place_id}\t{place.name}')

    def _get_state(self) -> None:
        if not self._service_ready(self._state_client, '状态服务'):
            return
        try:
            future = self._state_client.call_async(GetState.Request())
        except (RuntimeError, ValueError) as error:
            self.say(f'查询状态失败：{error}')
            return
        future.add_done_callback(self._on_get_state_response)
        self.say('已请求机器人状态。')

    def _on_get_state_response(self, future) -> None:
        try:
            response = future.result()
        except Exception as error:
            self.say(f'查询状态失败：{error}')
            return
        self._print_state(
            response.state,
            prefix='当前状态',
            received_monotonic=monotonic(),
            topic_fresh=True,
        )

    def _on_state(self, state: RobotState, *, prefix: str = '状态更新') -> None:
        received = monotonic()
        signature = (
            state.current_action_request_id,
            state.current_action_status,
            state.navigation_ready,
            state.navigation_block_reason,
            state.speech_ready,
            state.localization_state,
            state.motion_state,
            state.map_id,
            state.map_version,
        )
        with self._state_lock:
            previous = self._last_topic_state
            previous_freshness = self._last_display_freshness
            self._latest_state = state
            self._state_received_monotonic = received
            self._last_topic_state = signature
        freshness = self._state_freshness(state, received)
        with self._state_lock:
            self._last_display_freshness = freshness
        if signature != previous or freshness != previous_freshness or prefix != '状态更新':
            self._print_state(
                state, prefix=prefix, received_monotonic=received, topic_fresh=True
            )

    def _state_freshness(
        self, state: RobotState, received_monotonic: float
    ) -> tuple[bool, bool, bool]:
        topic_fresh = monotonic() - received_monotonic <= self._state_topic_timeout_s
        localization_fresh = _ros_stamp_is_fresh(
            self.get_clock().now().nanoseconds,
            state.localization_stamp,
            self._localization_max_age_s + self._state_topic_timeout_s,
        )
        motion_fresh = _ros_stamp_is_fresh(
            self.get_clock().now().nanoseconds,
            state.motion_stamp,
            self._motion_max_age_s + self._state_topic_timeout_s,
        )
        return topic_fresh, localization_fresh, motion_fresh

    def _check_state_freshness(self) -> None:
        with self._state_lock:
            state = self._latest_state
            received = self._state_received_monotonic
            previous = self._last_display_freshness
        if state is None or received is None:
            return
        freshness = self._state_freshness(state, received)
        if freshness != previous:
            with self._state_lock:
                self._last_display_freshness = freshness
            self._print_state(state, prefix='状态新鲜度变化', received_monotonic=received)

    def _print_state(
        self,
        state: RobotState,
        *,
        prefix: str,
        received_monotonic: float | None = None,
        topic_fresh: bool | None = None,
    ) -> None:
        if received_monotonic is None:
            received_monotonic = monotonic()
        computed_topic_fresh, localization_fresh, motion_fresh = self._state_freshness(
            state, received_monotonic
        )
        if topic_fresh is None:
            topic_fresh = computed_topic_fresh
        status = _ACTION_STATUS_NAMES.get(state.current_action_status, 'UNKNOWN')
        localization_state = (
            state.localization_state if topic_fresh and localization_fresh
            else RobotState.LOCALIZATION_UNKNOWN
        )
        motion_state = (
            state.motion_state if topic_fresh and motion_fresh
            else RobotState.MOTION_UNKNOWN
        )
        localization = _LOCALIZATION_NAMES.get(localization_state, 'UNKNOWN')
        motion = _MOTION_NAMES.get(motion_state, 'UNKNOWN')
        action = state.current_action_request_id or '无'
        ready = state.navigation_ready and topic_fresh and localization_fresh and motion_fresh
        speech_ready = state.speech_ready and topic_fresh and motion_fresh
        if not topic_fresh:
            block_reason = 'STATE_TOPIC_STALE'
        elif not localization_fresh or not motion_fresh:
            block_reason = 'OBSERVATION_STALE'
        else:
            block_reason = state.navigation_block_reason or '无'
        topic_label = '新鲜' if topic_fresh else '断流'
        localization_label = '过期/未知' if localization == 'UNKNOWN' else '新鲜'
        motion_label = '过期/未知' if motion == 'UNKNOWN' else '新鲜'
        self.say(
            f'{prefix}：navigation_ready={ready} '
            f'(原因 {block_reason})，speech_ready={speech_ready}，'
            f'定位={localization}({localization_label})，运动={motion}({motion_label})，'
            f'状态流={topic_label}，当前动作={action} ({status})，'
            f'地图={state.map_id}/{state.map_version}'
        )

    def _on_feedback(self, request_id: str, feedback) -> None:
        message = f'动作 {request_id} 阶段：{feedback.stage}'
        if hasattr(feedback, 'has_remaining_distance') and feedback.has_remaining_distance:
            message += f'，剩余距离 {feedback.remaining_distance_m:.2f} 米'
        self.say(message)

    def _on_goal_response(self, request_id: str, generation: int, future) -> None:
        try:
            goal_handle = future.result()
        except Exception as error:
            self.say(f'动作 {request_id} 的 goal 应答失败：{error}')
            return

        if not goal_handle.accepted:
            with self._state_lock:
                tracking = self._tracked_actions.get(request_id)
                retry_record = tracking is not None
                if retry_record:
                    retry_record = (
                        tracking.generation == generation and bool(
                            tracking.expected_goal_uuid
                        )
                    )
                if tracking is not None and tracking.generation == generation:
                    self._tracked_actions.pop(request_id, None)
                    if not retry_record:
                        self._cancel_request_ids.discard(request_id)
            self.say(f'动作 {request_id} 被 ROS Action 入口拒绝。')
            if retry_record:
                self._get_action(request_id)
            return

        goal_uuid = _goal_uuid_text(goal_handle.goal_id)
        with self._state_lock:
            tracking = self._tracked_actions.get(request_id)
            current_attempt = (
                tracking is not None and tracking.generation == generation
            )
            expected_goal_matches = tracking is not None
            if expected_goal_matches:
                expected_goal_matches = tracking.expected_goal_uuid == goal_uuid
            if current_attempt:
                if tracking.expected_goal_uuid and tracking.expected_goal_uuid != goal_uuid:
                    # Idempotent retry gets a new ROS UUID while the returned
                    # record continues to refer to the original business goal.
                    tracking.goal_handle = None
                    tracking.goal_uuid = tracking.expected_goal_uuid
                else:
                    tracking.goal_handle = goal_handle
                    tracking.goal_uuid = goal_uuid
                    self._goal_handles[goal_uuid] = goal_handle
            elif expected_goal_matches:
                # A late response from the first submission can still recover
                # the handle for the original UUID after a retry has started.
                self._goal_handles[goal_uuid] = goal_handle
            should_cancel = request_id in self._cancel_request_ids and (
                current_attempt or expected_goal_matches
            )
            if should_cancel:
                self._cancel_request_ids.discard(request_id)
            expected_uuid = tracking.expected_goal_uuid if tracking is not None else ''
            skill = tracking.skill if tracking is not None else ''

        self.say(f'动作 {request_id} 已获 ROS Action 接受，goal_uuid={goal_uuid}')
        if should_cancel:
            if expected_uuid and expected_uuid != goal_uuid:
                self._send_cancel_by_uuid(skill, request_id, expected_uuid)
            else:
                self._send_cancel(goal_handle, request_id, goal_uuid)

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda completed: self._on_action_result(
                request_id, generation, completed
            )
        )

    def _on_action_result(
        self, request_id: str, generation: int, future
    ) -> None:
        try:
            response = future.result()
        except Exception as error:
            self.say(f'动作 {request_id} 获取结果失败：{error}')
            return

        record = response.result.action
        self._print_action_record(record, prefix='动作结果')
        pending_cancel = False
        with self._state_lock:
            tracking = self._tracked_actions.get(request_id)
            returned_uuid = (
                _goal_uuid_text(record.goal_id) if record.has_goal_id else ''
            )
            belongs_to_current_request = tracking is not None
            if belongs_to_current_request:
                belongs_to_current_request = tracking.generation == generation
                if not belongs_to_current_request and tracking.expected_goal_uuid:
                    belongs_to_current_request = (
                        returned_uuid == tracking.expected_goal_uuid
                    )
            if belongs_to_current_request and tracking.expected_goal_uuid:
                if returned_uuid == tracking.expected_goal_uuid:
                    tracking.goal_handle = None
                    tracking.goal_uuid = returned_uuid
                    terminal = record.status in (
                        ActionStatus.SUCCEEDED, ActionStatus.FAILED,
                        ActionStatus.CANCELLED, ActionStatus.TIMED_OUT,
                        ActionStatus.REJECTED,
                    )
                    if terminal:
                        self._tracked_actions.pop(request_id, None)
                        self._goal_handles.pop(returned_uuid, None)
                elif tracking.generation == generation:
                    self._tracked_actions.pop(request_id, None)
            elif belongs_to_current_request:
                tracking = self._tracked_actions.pop(request_id, None)
                if tracking is not None and tracking.goal_uuid:
                    self._goal_handles.pop(tracking.goal_uuid, None)
            pending_cancel = request_id in self._cancel_request_ids
            if (
                pending_cancel
                and belongs_to_current_request
                and record.reason_code != ReasonCode.REQUEST_ID_CONFLICT
            ):
                self._cancel_request_ids.discard(request_id)
        if pending_cancel and record.status not in (
            ActionStatus.SUCCEEDED, ActionStatus.FAILED, ActionStatus.CANCELLED,
            ActionStatus.TIMED_OUT, ActionStatus.REJECTED,
        ):
            self._cancel_goal_by_uuid(record)
        if record.reason_code == ReasonCode.REQUEST_ID_CONFLICT:
            self.say(f'请求 ID {request_id} 参数冲突，正在查询原动作记录。')
            self._get_action(request_id)
        if record.reason_code == ReasonCode.STALE_CATALOG:
            with self._state_lock:
                self._catalog_available = False
            self.say('目录版本已过期，请运行 places 刷新后再导航。')

    def _get_action(self, request_id: str) -> None:
        if _contains_nul(request_id):
            self._reject_nul_input()
            return
        if not self._service_ready(self._action_client, '动作记录服务'):
            return
        request = GetAction.Request(request_id=request_id)
        try:
            future = self._action_client.call_async(request)
        except (RuntimeError, ValueError) as error:
            self.say(f'查询动作记录失败：{error}')
            return
        future.add_done_callback(
            lambda completed: self._on_get_action_response(request_id, completed)
        )
        self.say(f'已查询动作 request_id={request_id}。')

    def _on_get_action_response(self, request_id: str, future) -> None:
        try:
            response = future.result()
        except Exception as error:
            self.say(f'查询动作记录失败：{error}')
            return
        if not response.found:
            with self._state_lock:
                self._cancel_request_ids.discard(request_id)
            reason = f'，原因 {response.reason_code}' if response.reason_code else ''
            self.say(f'动作 {request_id} 未找到{reason}')
            return
        with self._state_lock:
            pending_cancel = request_id in self._cancel_request_ids
        if pending_cancel:
            self._cancel_action_record(request_id, response.action, prefix='动作记录')
        else:
            self._print_action_record(response.action, prefix='动作记录')

    def _reject_nul_input(self) -> None:
        self.say('ROS 字符串字段不支持内嵌 NUL，未发送请求。')

    def _cancel_action(self, request_id: str) -> None:
        if _contains_nul(request_id):
            self._reject_nul_input()
            return
        if not self._service_ready(self._action_client, '动作记录服务'):
            return
        request = GetAction.Request(request_id=request_id)
        try:
            future = self._action_client.call_async(request)
        except (RuntimeError, ValueError) as error:
            self.say(f'查询取消目标失败：{error}')
            return
        future.add_done_callback(
            lambda completed: self._on_cancel_lookup(request_id, completed)
        )
        self.say(f'正在确认动作 {request_id} 的原始 goal UUID。')

    def _on_cancel_lookup(self, request_id: str, future) -> None:
        try:
            response = future.result()
        except Exception as error:
            self.say(f'确认取消目标失败：{error}')
            return
        if not response.found:
            with self._state_lock:
                tracking = self._tracked_actions.get(request_id)
                if tracking is not None and tracking.goal_handle is not None:
                    goal_handle = tracking.goal_handle
                    goal_uuid = tracking.goal_uuid
                    self._cancel_request_ids.discard(request_id)
                elif tracking is not None and (
                    tracking.expected_goal_uuid or tracking.goal_uuid
                ):
                    skill = tracking.skill
                    goal_uuid = tracking.expected_goal_uuid or tracking.goal_uuid
                    self._cancel_request_ids.discard(request_id)
                    goal_handle = None
                elif tracking is not None:
                    self._cancel_request_ids.add(request_id)
                    self.say(f'已记录动作 {request_id} 的取消请求，等待 ROS goal 应答。')
                    return
                else:
                    tracking = None
            if tracking is not None and goal_handle is not None:
                self._send_cancel(goal_handle, request_id, goal_uuid)
                return
            if tracking is not None and goal_uuid:
                self._send_cancel_by_uuid(skill, request_id, goal_uuid)
                return
            self.say(f'动作 {request_id} 未找到，无法取消。')
            return

        self._cancel_action_record(request_id, response.action, prefix='取消目标')

    def _cancel_action_record(
        self, request_id: str, record: ActionRecord, *, prefix: str
    ) -> None:
        self._print_action_record(record, prefix=prefix)
        if record.status in (
            ActionStatus.SUCCEEDED,
            ActionStatus.FAILED,
            ActionStatus.CANCELLED,
            ActionStatus.TIMED_OUT,
            ActionStatus.REJECTED,
        ):
            with self._state_lock:
                self._cancel_request_ids.discard(request_id)
            self.say(f'动作 {request_id} 已经结束，无需取消。')
            return
        if not record.has_goal_id:
            with self._state_lock:
                self._cancel_request_ids.discard(request_id)
            self.say(f'动作 {request_id} 没有 ROS goal UUID，无法取消。')
            return

        goal_uuid = _goal_uuid_text(record.goal_id)
        with self._state_lock:
            goal_handle = self._goal_handles.get(goal_uuid)
            self._cancel_request_ids.discard(request_id)

        if goal_handle is not None:
            self._send_cancel(goal_handle, request_id, goal_uuid)
        else:
            self._cancel_goal_by_uuid(record)

    def _cancel_goal_by_uuid(self, record: ActionRecord) -> None:
        # HIGH RISK [MW-08]: Use the recorded UUID and a zero stamp for exact-goal cancellation.
        self._send_cancel_by_uuid(
            record.skill, record.request_id, _goal_uuid_text(record.goal_id)
        )

    def _send_cancel_by_uuid(
        self, skill: str, request_id: str, goal_uuid: str
    ) -> None:
        client = self._cancel_clients.get(skill)
        if client is None:
            self.say(f'未知技能 {skill}，无法取消。')
            return
        if not self._service_ready(client, f'{skill} 取消服务'):
            return

        request = CancelGoal.Request()
        request.goal_info.goal_id = UUIDMessage(
            uuid=list(UUID(goal_uuid).bytes)
        )
        request.goal_info.stamp = Time()
        try:
            future = client.call_async(request)
        except (RuntimeError, ValueError) as error:
            self.say(f'发送目标取消失败：{error}')
            return
        future.add_done_callback(
            lambda completed: self._on_cancel_service_response(
                request_id, request.goal_info.goal_id, completed
            )
        )
        self.say(
            f'已按动作记录中的原始 goal UUID '
            f'{goal_uuid} 发送取消请求。'
        )

    def _send_cancel(self, goal_handle, request_id: str, goal_uuid: str) -> None:
        if _goal_uuid_text(goal_handle.goal_id) != goal_uuid:
            self.say(f'取消目标 UUID 不匹配，未取消动作 {request_id}。')
            return
        try:
            future = goal_handle.cancel_goal_async()
        except (RuntimeError, ValueError) as error:
            self.say(f'发送取消请求失败：{error}')
            return
        future.add_done_callback(
            lambda completed: self._on_cancel_response(
                request_id, goal_uuid, completed
            )
        )
        self.say(f'已向原始 goal {goal_uuid} 发送取消请求。')

    def _on_cancel_response(self, request_id: str, goal_uuid: str, future) -> None:
        try:
            response = future.result()
        except Exception as error:
            self.say(f'动作 {request_id} 的取消应答失败：{error}')
            return
        accepted = any(
            _goal_uuid_text(goal_info.goal_id) == goal_uuid
            for goal_info in response.goals_canceling
        )
        if accepted:
            self.say(f'取消已受理：request_id={request_id}，goal_uuid={goal_uuid}')
        else:
            self.say(f'取消未受理：request_id={request_id}，goal_uuid={goal_uuid}')

    def _on_cancel_service_response(self, request_id: str, goal_id, future) -> None:
        try:
            response = future.result()
        except Exception as error:
            self.say(f'动作 {request_id} 的取消应答失败：{error}')
            return
        goal_uuid = _goal_uuid_text(goal_id)
        accepted = (
            response.return_code == CancelGoal.Response.ERROR_NONE
            and any(
                _goal_uuid_text(item.goal_id) == goal_uuid
                for item in response.goals_canceling
            )
        )
        if accepted:
            self.say(f'取消已受理：request_id={request_id}，goal_uuid={goal_uuid}')
        else:
            self.say(f'取消未受理：request_id={request_id}，goal_uuid={goal_uuid}')

    def _stop(self) -> None:
        if not self._service_ready(self._stop_client, '停车服务'):
            return
        request_id = str(uuid4())
        request = StopMotion.Request(request_id=request_id)
        try:
            future = self._stop_client.call_async(request)
        except (RuntimeError, ValueError) as error:
            self.say(f'提交停车请求失败：{error}')
            return
        future.add_done_callback(
            lambda completed: self._on_stop_response(request_id, completed)
        )
        self.say(f'提交停车 request_id={request_id}')

    def _on_stop_response(self, request_id: str, future) -> None:
        try:
            response = future.result()
        except Exception as error:
            self.say(f'停车请求 {request_id} 应答失败：{error}')
            return
        related_action = response.related_action_request_id or '无'
        reason = f'，原因 {response.reason_code}' if response.reason_code else ''
        detail = f'，{response.detail}' if response.detail else ''
        self.say(
            f'停车 request_id={request_id}，accepted={response.accepted}，'
            f'相关动作={related_action}{reason}{detail}'
        )

    def _print_action_record(self, record: ActionRecord, *, prefix: str) -> None:
        status = _ACTION_STATUS_NAMES.get(record.status, f'UNKNOWN({record.status})')
        fields = [
            f'request_id={record.request_id}',
            f'skill={record.skill}',
            f'status={status}',
        ]
        if record.place_id:
            fields.append(f'place_id={record.place_id}')
        if record.reason_code:
            fields.append(f'reason_code={record.reason_code}')
        if record.has_goal_id:
            fields.append(f'goal_uuid={_goal_uuid_text(record.goal_id)}')
        if record.detail:
            fields.append(f'detail={record.detail}')
        self.say(f'{prefix}：' + '，'.join(fields))


def _goal_uuid_text(goal_id) -> str:
    return str(UUID(bytes=bytes(goal_id.uuid)))


def _contains_nul(value: str) -> bool:
    return '\x00' in value


def _ros_stamp_is_fresh(now_ns: int, stamp: Time, max_age_s: float) -> bool:
    stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    if now_ns <= 0 or stamp_ns <= 0:
        return False
    age_s = (now_ns - stamp_ns) / 1_000_000_000
    return -0.1 <= age_s <= max_age_s


def main(args: list[str] | None = None) -> None:
    """Start the interactive CLI and its ROS executor."""
    rclpy.init(args=args)
    node = None
    executor = SingleThreadedExecutor()
    executor_stopped = Event()
    spin_thread = None
    terminal = _TerminalUI()

    def spin() -> None:
        try:
            executor.spin()
        except ExternalShutdownException:
            pass
        except Exception as error:
            if node is not None:
                node.say(f'ROS 执行器停止：{error}')
        finally:
            executor_stopped.set()

    try:
        node = SkillCliNode()
        node.set_output_callback(terminal.write_message)
        executor.add_node(node)
        spin_thread = Thread(target=spin, name='museum-skill-cli-ros', daemon=True)
        spin_thread.start()

        terminal.start()
        terminal.show_prompt()
        while not executor_stopped.is_set():
            line = terminal.read_line(0.2)
            if line is None:
                continue
            if line is terminal._EOF:
                break
            if node.handle_command(str(line)):
                break
            terminal.show_prompt()
    except KeyboardInterrupt:
        if node is not None:
            node.say('正在退出 CLI。')
    finally:
        terminal.close()
        executor.shutdown()
        if spin_thread is not None:
            spin_thread.join(timeout=2.0)
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
