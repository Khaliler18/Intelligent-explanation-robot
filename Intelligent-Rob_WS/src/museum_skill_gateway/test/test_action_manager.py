from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from threading import Barrier
from uuid import uuid4

import pytest

from museum_skill_gateway.action_manager import ActionManager, BackendReadiness
from museum_skill_gateway.catalog import Place, PlaceCatalog
from museum_skill_gateway.config import GatewayConfig
from museum_skill_interfaces.action import NavigateTo, Speak
from museum_skill_interfaces.msg import ActionStatus, ReasonCode


@pytest.fixture
def catalog():
    return PlaceCatalog(
        map_id='museum',
        map_version='1',
        catalog_revision=42,
        places=(Place('exhibit_3', 'Bronze Gallery', 1.0, 2.0, 0.0, 'map'),),
    )


@pytest.fixture
def ready(catalog):
    return BackendReadiness(
        navigation_available=True,
        speech_available=True,
        localization_ready=True,
        map_id=catalog.map_id,
        map_version=catalog.map_version,
        navigation_idle=True,
        motion_stopped=True,
    )


@pytest.fixture
def manager(catalog, ready):
    result = ActionManager(GatewayConfig(max_speech_chars=20), catalog)
    result.update_readiness(ready)
    return result


def nav_goal(catalog, request_id='nav-1', **overrides):
    fields = {
        'request_id': request_id,
        'place_id': 'exhibit_3',
        'catalog_revision': catalog.catalog_revision,
    }
    fields.update(overrides)
    return NavigateTo.Goal(**fields)


def test_duplicate_returns_original_running_and_terminal_records(manager, catalog):
    goal_id = uuid4()
    first = manager.submit_navigation('operator', goal_id, nav_goal(catalog))
    assert first.record.status == ActionStatus.ACCEPTED
    assert first.command.place == catalog.get_place('exhibit_3')
    assert first.command.timeout_s == GatewayConfig().default_navigation_timeout_s
    assert manager.finish(goal_id, ActionStatus.SUCCEEDED) is None

    running = manager.mark_dispatched(goal_id)
    assert running.status == ActionStatus.RUNNING
    assert manager.mark_dispatched(goal_id) is None
    retry = nav_goal(catalog, place_id=' exhibit_3 ', timeout_s=-1.0)
    result = manager.submit_navigation('operator', uuid4(), retry)
    assert result.record == running
    assert result.record.goal_id == goal_id
    assert result.command is None
    assert first.record.status == ActionStatus.ACCEPTED

    finished = manager.finish(goal_id, ActionStatus.SUCCEEDED, ReasonCode.ARRIVED)
    assert finished.status == ActionStatus.SUCCEEDED
    assert finished.reason_code == ReasonCode.ARRIVED
    assert manager.get_action('operator', retry.request_id) == finished
    repeated = manager.submit_navigation('operator', uuid4(), retry)
    assert repeated.record == finished
    assert repeated.command is None


def test_conflict_leaves_original_record_and_keeps_controller_scope(manager, catalog):
    goal = nav_goal(catalog)
    original = manager.submit_navigation('operator', uuid4(), goal).record
    changed_goals = (
        nav_goal(catalog, timeout_s=0.5),
        nav_goal(catalog, catalog_revision=catalog.catalog_revision + 1),
    )
    for changed in changed_goals:
        result = manager.submit_navigation('operator', uuid4(), changed)
        assert result.record.reason_code == ReasonCode.REQUEST_ID_CONFLICT
        assert result.command is None

    speech = Speak.Goal(request_id=goal.request_id, text='Gallery tour')
    conflict = manager.submit_speech('operator', uuid4(), speech)
    assert conflict.record.reason_code == ReasonCode.REQUEST_ID_CONFLICT
    assert manager.get_action('operator', goal.request_id) == original
    assert manager.get_action('other', goal.request_id) is None

    busy = manager.submit_speech('other', uuid4(), speech)
    assert busy.record.reason_code == ReasonCode.BUSY
    assert manager.get_action('other', goal.request_id) == busy.record
    assert manager.current_action == original


def test_busy_rejection_is_retained_until_retry_with_new_id(manager, catalog):
    speech = Speak.Goal(request_id='speak-1', text=' Gallery tour ')
    first = manager.submit_speech('operator', uuid4(), speech)
    assert first.command.text == 'Gallery tour'
    assert first.command.timeout_s == GatewayConfig().speech_timeout_s
    manager.mark_dispatched(first.record.goal_id)

    goal = nav_goal(catalog)
    busy = manager.submit_navigation('operator', uuid4(), goal)
    assert busy.record.status == ActionStatus.REJECTED
    assert busy.record.reason_code == ReasonCode.BUSY
    assert busy.command is None
    manager.finish(first.record.goal_id, ActionStatus.SUCCEEDED)

    retry = manager.submit_navigation('operator', uuid4(), goal)
    assert retry.record == busy.record
    assert retry.command is None
    new_request = manager.submit_navigation('operator', uuid4(), nav_goal(catalog, 'nav-2'))
    assert new_request.command is not None


@pytest.mark.parametrize('same_id', [False, True])
def test_concurrent_admission_returns_one_dispatch_command(manager, catalog, same_id):
    barrier = Barrier(2, timeout=5)

    def submit(request_id):
        barrier.wait()
        return manager.submit_navigation('operator', uuid4(), nav_goal(catalog, request_id))

    with ThreadPoolExecutor(max_workers=2) as pool:
        first = pool.submit(submit, 'nav-1')
        second = pool.submit(submit, 'nav-1' if same_id else 'nav-2')
        outcomes = [first.result(), second.result()]

    winner, = [result for result in outcomes if result.command is not None]
    other, = [result for result in outcomes if result.command is None]
    assert manager.current_action == winner.record
    if same_id:
        assert other.record == winner.record
    else:
        assert other.record.reason_code == ReasonCode.BUSY


@pytest.mark.parametrize(('changes', 'reason'), [
    ({'catalog_revision': 41}, ReasonCode.STALE_CATALOG),
    ({'place_id': 'missing'}, ReasonCode.UNKNOWN_PLACE),
    ({'place_id': '   '}, ReasonCode.INVALID_ARGUMENT),
    ({'timeout_s': float('nan')}, ReasonCode.INVALID_ARGUMENT),
    ({'timeout_s': float('-inf')}, ReasonCode.INVALID_ARGUMENT),
])
def test_navigation_rejections_are_idempotent(manager, catalog, changes, reason):
    goal = nav_goal(catalog, **changes)
    rejected = manager.submit_navigation('operator', uuid4(), goal)
    assert rejected.record.status == ActionStatus.REJECTED
    assert rejected.record.reason_code == reason
    assert rejected.command is None
    assert manager.current_action is None
    assert manager.submit_navigation('operator', uuid4(), goal) == rejected


@pytest.mark.parametrize(('changes', 'reason'), [
    ({'navigation_available': False}, ReasonCode.BACKEND_UNAVAILABLE),
    ({'map_version': '2'}, ReasonCode.MAP_MISMATCH),
    ({'localization_ready': False}, ReasonCode.LOCALIZATION_NOT_READY),
    ({'motion_stopped': False}, ReasonCode.STOP_UNCONFIRMED),
    ({'navigation_idle': False}, ReasonCode.STOP_UNCONFIRMED),
])
def test_navigation_requires_backend_readiness(manager, catalog, ready, changes, reason):
    manager.update_readiness(replace(ready, **changes))
    result = manager.submit_navigation('operator', uuid4(), nav_goal(catalog))
    assert result.record.reason_code == reason
    assert result.command is None
    assert manager.current_action is None


def test_missing_catalog_rejects_navigation(catalog, ready):
    unavailable = PlaceCatalog(detail='No place catalog was configured')
    manager = ActionManager(GatewayConfig(), unavailable)
    manager.update_readiness(ready)
    result = manager.submit_navigation('operator', uuid4(), nav_goal(catalog))
    assert result.record.reason_code == ReasonCode.CATALOG_UNAVAILABLE
    assert result.record.detail == unavailable.detail
    assert result.command is None


@pytest.mark.parametrize(('text', 'available', 'reason'), [
    (' ', True, ReasonCode.INVALID_ARGUMENT),
    ('x' * 21, True, ReasonCode.INVALID_ARGUMENT),
    ('Gallery tour', False, ReasonCode.BACKEND_UNAVAILABLE),
])
def test_speech_checks_text_and_availability(manager, ready, text, available, reason):
    manager.update_readiness(replace(ready, speech_available=available))
    result = manager.submit_speech('operator', uuid4(), Speak.Goal(request_id='s1', text=text))
    assert result.record.reason_code == reason
    assert result.command is None


def test_new_navigation_waits_for_stop_observation_and_ignores_old_result(manager, catalog, ready):
    old_goal_id = uuid4()
    manager.submit_navigation('operator', old_goal_id, nav_goal(catalog))
    manager.mark_dispatched(old_goal_id)
    manager.finish(old_goal_id, ActionStatus.SUCCEEDED, ReasonCode.ARRIVED)

    waiting = manager.submit_navigation('operator', uuid4(), nav_goal(catalog, 'nav-2'))
    assert waiting.record.reason_code == ReasonCode.STOP_UNCONFIRMED

    manager.update_readiness(ready)
    active = manager.submit_navigation('operator', uuid4(), nav_goal(catalog, 'nav-3'))
    assert active.command is not None
    assert manager.mark_dispatched(old_goal_id) is None
    assert manager.finish(old_goal_id, ActionStatus.FAILED, ReasonCode.BACKEND_FAILED) is None
    assert manager.current_action == active.record


def test_retention_starts_at_finish_and_uses_monotonic_time(catalog, ready):
    elapsed_s = 0.0
    ros_time_ns = 0
    manager = ActionManager(
        GatewayConfig(action_record_retention_s=10.0),
        catalog,
        monotonic_now=lambda: elapsed_s,
        stamp_now_ns=lambda: ros_time_ns,
    )
    manager.update_readiness(ready)
    goal = Speak.Goal(request_id='s1', text='Gallery tour')
    goal_id = uuid4()
    accepted = manager.submit_speech('operator', goal_id, goal).record
    assert accepted.accepted_at_ns == 0

    ros_time_ns = 3_000_000_000
    elapsed_s = 3.0
    running = manager.mark_dispatched(goal_id)
    assert running.dispatched_at_ns == ros_time_ns
    elapsed_s = 20.0
    assert manager.get_action('operator', goal.request_id) == running

    finished = manager.finish(goal_id, ActionStatus.SUCCEEDED)
    assert finished.finished_at_ns == ros_time_ns
    elapsed_s = 29.0
    assert manager.get_action('operator', goal.request_id) == finished
    elapsed_s = 30.0
    assert manager.get_action('operator', goal.request_id) is None
    retry = manager.submit_speech('operator', uuid4(), goal)
    assert retry.command is not None
    assert manager.finish(goal_id, ActionStatus.FAILED) is None


def test_terminal_record_can_hold_the_slot_until_backend_exit(manager, catalog):
    goal = Speak.Goal(request_id='speak-held', text='Gallery tour')
    goal_id = uuid4()
    manager.submit_speech('operator', goal_id, goal)
    manager.mark_dispatched(goal_id)

    failed = manager.finish(
        goal_id,
        ActionStatus.FAILED,
        ReasonCode.BACKEND_FAILED,
        'Playback stop is not yet confirmed',
        release_slot=False,
    )
    assert failed.status == ActionStatus.FAILED
    assert manager.current_action == failed
    assert manager.get_action('operator', goal.request_id) == failed

    blocked = manager.submit_navigation('operator', uuid4(), nav_goal(catalog))
    assert blocked.record.reason_code == ReasonCode.BUSY
    assert blocked.command is None

    assert manager.release(goal_id)
    assert manager.current_action is None
    allowed = manager.submit_navigation(
        'operator', uuid4(), nav_goal(catalog, 'nav-after-release')
    )
    assert allowed.command is not None


def test_replay_only_cannot_dispatch_after_record_retention(catalog, ready):
    elapsed_s = 0.0
    manager = ActionManager(
        GatewayConfig(action_record_retention_s=1.0, default_navigation_timeout_s=0.1),
        catalog,
        monotonic_now=lambda: elapsed_s,
    )
    manager.update_readiness(ready)
    goal = nav_goal(catalog)
    goal_id = uuid4()
    admission = manager.submit_navigation('operator', goal_id, goal)
    assert admission.record.timeout_s == goal.timeout_s == 0.0
    assert admission.command.timeout_s == 0.1
    manager.mark_dispatched(goal_id)
    finished = manager.finish(goal_id, ActionStatus.SUCCEEDED)

    goal.replay_only = True
    assert manager.submit_navigation('operator', uuid4(), goal).record == finished
    elapsed_s = 1.0
    replay = manager.submit_navigation('operator', uuid4(), goal)
    assert replay.command is None
    assert replay.record.reason_code == ReasonCode.NOT_FOUND
    assert manager.get_action('operator', goal.request_id) is None
