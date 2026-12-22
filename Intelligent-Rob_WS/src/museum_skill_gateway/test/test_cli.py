from io import StringIO
from threading import Lock
from types import SimpleNamespace
from uuid import UUID, uuid4

from museum_skill_gateway import cli
from museum_skill_gateway.cli import SkillCliNode, _TerminalUI, _TrackedAction
from museum_skill_interfaces.msg import ActionRecord, ActionStatus, ReasonCode


class _Future:
    def __init__(self, value):
        self.value = value
        self.callback = None

    def result(self):
        return self.value

    def add_done_callback(self, callback):
        self.callback = callback


class _FailedFuture:
    def result(self):
        raise RuntimeError('goal response unavailable')


class _CompletedFuture(_Future):
    def add_done_callback(self, callback):
        callback(self)


class _GoalHandle:
    def __init__(self, goal_uuid):
        self.accepted = True
        self.goal_id = SimpleNamespace(uuid=list(UUID(goal_uuid).bytes))

    def get_result_async(self):
        return _Future(None)


class _InteractiveOutput(StringIO):
    def isatty(self):
        return True


def _bare_cli(output=None):
    node = object.__new__(SkillCliNode)
    node._state_lock = Lock()
    node._output_lock = Lock()
    messages = [] if output is None else output
    node._output_callback = messages.append
    node._tracked_actions = {}
    node._goal_handles = {}
    node._cancel_request_ids = set()
    node._action_generation = 0
    return node, messages


def _action_record(
    request_id, *, status=ActionStatus.RUNNING, reason_code='', goal_uuid=None
):
    record = ActionRecord(
        request_id=request_id,
        skill='navigate_to',
        status=status,
        reason_code=reason_code,
        has_goal_id=goal_uuid is not None,
    )
    if goal_uuid is not None:
        record.goal_id.uuid = list(UUID(goal_uuid).bytes)
    return record


def test_cancel_lookup_uses_original_uuid_without_waiting_for_local_handle():
    node, _ = _bare_cli()
    original_uuid = str(uuid4())
    node._tracked_actions['nav-1'] = _TrackedAction(
        'navigate_to', 1, expected_goal_uuid=original_uuid,
    )
    sent = []
    node._send_cancel_by_uuid = lambda *args: sent.append(args)
    response = SimpleNamespace(
        found=True,
        action=_action_record('nav-1', goal_uuid=original_uuid),
    )

    node._on_cancel_lookup('nav-1', _Future(response))

    assert sent == [('navigate_to', 'nav-1', original_uuid)]
    assert not node._cancel_request_ids


def test_cancel_lookup_uses_known_uuid_even_when_record_lookup_misses():
    node, _ = _bare_cli()
    original_uuid = str(uuid4())
    node._tracked_actions['nav-1'] = _TrackedAction(
        'navigate_to', 1, expected_goal_uuid=original_uuid,
    )
    sent = []
    node._send_cancel_by_uuid = lambda *args: sent.append(args)

    node._on_cancel_lookup('nav-1', _Future(SimpleNamespace(found=False)))

    assert sent == [('navigate_to', 'nav-1', original_uuid)]
    assert not node._cancel_request_ids


def test_late_goal_response_does_not_replace_a_newer_retry():
    node, _ = _bare_cli()
    original_uuid = str(uuid4())
    retry_tracking = _TrackedAction(
        'navigate_to', 2, goal_uuid=original_uuid,
        expected_goal_uuid=original_uuid,
    )
    node._tracked_actions['nav-1'] = retry_tracking
    late_handle = _GoalHandle(str(uuid4()))

    node._on_goal_response('nav-1', 1, _Future(late_handle))

    assert node._tracked_actions['nav-1'] is retry_tracking
    assert retry_tracking.goal_handle is None
    assert retry_tracking.goal_uuid == original_uuid
    assert not node._goal_handles


def test_late_goal_response_error_does_not_mutate_a_newer_retry():
    node, _ = _bare_cli()
    current_tracking = _TrackedAction('navigate_to', 2)
    node._tracked_actions['nav-1'] = current_tracking

    node._on_goal_response('nav-1', 1, _FailedFuture())

    assert node._tracked_actions['nav-1'] is current_tracking


def test_retry_of_record_without_goal_uuid_does_not_use_zero_uuid():
    node, _ = _bare_cli()
    nav_retry = []
    speak_retry = []
    node._navigate = lambda *args, **kwargs: nav_retry.append(kwargs)
    node._speak = lambda *args, **kwargs: speak_retry.append(kwargs)
    rejected_navigation = _action_record('nav-1', status=ActionStatus.REJECTED)
    rejected_navigation.place_id = 'exhibit_3'
    rejected_navigation.catalog_revision = 7
    rejected_speech = _action_record('speak-1', status=ActionStatus.REJECTED)
    rejected_speech.skill = 'speak'
    rejected_speech.text = 'Welcome to the gallery'

    nav_response = SimpleNamespace(found=True, action=rejected_navigation)
    node._on_navigation_retry_record('nav-1', _Future(nav_response))
    node._on_speech_retry_record(
        'speak-1', _Future(SimpleNamespace(found=True, action=rejected_speech))
    )

    assert nav_retry[0]['expected_goal_uuid'] == ''
    assert speak_retry[0]['expected_goal_uuid'] == ''


def test_request_id_conflict_queries_and_displays_the_original_action():
    node, messages = _bare_cli()
    original = _action_record(
        'shared-id', status=ActionStatus.RUNNING, goal_uuid=str(uuid4())
    )
    node._service_ready = lambda client, label: True
    node._action_client = SimpleNamespace(
        call_async=lambda request: _CompletedFuture(
            SimpleNamespace(found=True, action=original)
        )
    )
    node._cancel_request_ids.add('shared-id')
    sent_cancellations = []
    node._cancel_goal_by_uuid = lambda record: sent_cancellations.append(
        cli._goal_uuid_text(record.goal_id)
    )
    conflict = _action_record(
        'shared-id', status=ActionStatus.REJECTED,
        reason_code=ReasonCode.REQUEST_ID_CONFLICT,
    )
    result = SimpleNamespace(result=SimpleNamespace(action=conflict))

    node._on_action_result('shared-id', 1, _Future(result))

    assert any(
        message.startswith('动作记录：request_id=shared-id') for message in messages
    )
    assert sent_cancellations == [cli._goal_uuid_text(original.goal_id)]
    assert not node._cancel_request_ids


def test_topic_timeout_uses_monotonic_time_while_ros_stamp_clock_is_paused(
    monkeypatch,
):
    node, _ = _bare_cli()
    node._state_topic_timeout_s = 1.0
    node._localization_max_age_s = 0.5
    node._motion_max_age_s = 0.5
    node.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=50_000_000_000)
    )
    monkeypatch.setattr(cli, 'monotonic', lambda: 100.0)
    state = SimpleNamespace(
        localization_stamp=SimpleNamespace(sec=50, nanosec=0),
        motion_stamp=SimpleNamespace(sec=50, nanosec=0),
    )

    freshness = node._state_freshness(state, received_monotonic=98.0)

    assert freshness == (False, True, True)


def test_terminal_redraws_partial_command_after_async_output(monkeypatch):
    output = _InteractiveOutput()
    monkeypatch.setattr(
        cli.sys,
        'stdin',
        SimpleNamespace(fileno=lambda: 0, isatty=lambda: True),
    )
    monkeypatch.setattr(cli.sys, 'stdout', output)
    terminal = _TerminalUI()
    terminal._prompt_visible = True
    terminal._input_buffer = 'nav exhibit_'

    terminal.write_message('状态更新')

    assert output.getvalue() == '\r\033[2K状态更新\nskill> nav exhibit_'


def test_noninteractive_terminal_does_not_emit_a_prompt(monkeypatch):
    output = StringIO()
    monkeypatch.setattr(
        cli.sys,
        'stdin',
        SimpleNamespace(fileno=lambda: 0, isatty=lambda: False),
    )
    monkeypatch.setattr(cli.sys, 'stdout', output)
    terminal = _TerminalUI()

    terminal.show_prompt()

    assert output.getvalue() == ''


def test_cli_rejects_embedded_nul_before_ros_serialization():
    node, messages = _bare_cli()

    node._navigate('exhibit_3\x00suffix')
    node._navigate(
        'exhibit_3', request_id='retry\x00suffix', catalog_revision=7
    )
    node._speak('welcome\x00suffix')
    node._speak('welcome', request_id='retry\x00suffix')
    node._retry_navigation('retry\x00suffix')
    node._retry_speech('retry\x00suffix')
    node._get_action('request\x00suffix')
    node._cancel_action('request\x00suffix')
    node._get_stop('stop\x00suffix')

    assert len(messages) == 9
    assert all('未发送请求' in message for message in messages)
