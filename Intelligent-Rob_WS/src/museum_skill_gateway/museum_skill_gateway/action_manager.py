from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, replace
from math import isfinite
from threading import Lock
from time import monotonic, time_ns
from uuid import UUID

from museum_skill_interfaces.action import NavigateTo, Speak
from museum_skill_interfaces.msg import ActionStatus, ReasonCode

from .catalog import Place, PlaceCatalog
from .config import GatewayConfig

_NAVIGATE_TO = 'navigate_to'


@dataclass(frozen=True, slots=True)
class BackendReadiness:
    navigation_available: bool = False
    speech_available: bool = False
    localization_ready: bool = False
    map_id: str = ''
    map_version: str = ''
    navigation_idle: bool = False
    motion_stopped: bool = False
    speech_idle: bool = True
    stop_pending: bool = False


@dataclass(frozen=True, slots=True)
class ActionSnapshot:
    request_id: str
    skill: str
    goal_id: UUID
    status: int = ActionStatus.ACCEPTED
    place_id: str = ''
    catalog_revision: int = 0
    timeout_s: float = 0.0
    text: str = ''
    reason_code: str = ''
    accepted_at_ns: int | None = None
    dispatched_at_ns: int | None = None
    finished_at_ns: int | None = None
    detail: str = ''


@dataclass(frozen=True, slots=True)
class NavigationCommand:
    place: Place
    timeout_s: float


@dataclass(frozen=True, slots=True)
class SpeechCommand:
    text: str
    timeout_s: float


@dataclass(frozen=True, slots=True)
class AdmissionResult:
    """Only a newly accepted request receives a command to dispatch."""

    record: ActionSnapshot
    command: NavigationCommand | SpeechCommand | None = None


@dataclass(slots=True)
class _ActionEntry:
    signature: tuple[str | int, ...]
    record: ActionSnapshot


class ActionManager:
    """Manage the single ordinary action and records for authorized controllers."""

    def __init__(
        self,
        config: GatewayConfig,
        catalog: PlaceCatalog,
        *,
        monotonic_now: Callable[[], float] = monotonic,
        stamp_now_ns: Callable[[], int] = time_ns,
    ) -> None:
        self._config = config
        self._catalog = catalog
        self._monotonic_now = monotonic_now
        self._stamp_now_ns = stamp_now_ns
        self._lock = Lock()
        self._readiness = BackendReadiness()
        self._records: dict[tuple[str, str], _ActionEntry] = {}
        self._active_key: tuple[str, str] | None = None
        self._finished: deque[tuple[float, tuple[str, str]]] = deque()

    def update_readiness(self, readiness: BackendReadiness) -> None:
        with self._lock:
            self._readiness = readiness

    @property
    def current_action(self) -> ActionSnapshot | None:
        with self._lock:
            if self._active_key is None:
                return None
            return self._records[self._active_key].record

    @property
    def navigation_block_reason(self) -> str:
        with self._lock:
            if self._readiness.stop_pending:
                return ReasonCode.STOP_UNCONFIRMED
            if self._active_key is not None:
                return ReasonCode.BUSY
            if not self._catalog.available:
                return self._catalog.reason_code
            return self._navigation_readiness()[0]

    @property
    def speech_ready(self) -> bool:
        with self._lock:
            return self._active_key is None and not self._speech_readiness()[0]

    def submit_navigation(
        self, controller_id: str, goal_id: UUID, goal: NavigateTo.Goal
    ) -> AdmissionResult:
        place_id = goal.place_id.strip()
        revision = goal.catalog_revision
        timeout_s = goal.timeout_s
        if isfinite(timeout_s) and timeout_s <= 0.0:
            timeout_s = float(self._config.default_navigation_timeout_s)

        record = ActionSnapshot(
            request_id=goal.request_id,
            skill=_NAVIGATE_TO,
            goal_id=goal_id,
            place_id=place_id if '\x00' not in place_id else '',
            catalog_revision=revision,
            timeout_s=goal.timeout_s,
        )
        # Hex strings also compare reliably for repeated NaN and infinity inputs.
        signature = (record.skill, place_id, revision, timeout_s.hex())
        with self._lock:
            return self._admit(
                controller_id,
                record,
                signature,
                lambda: self._check_navigation(place_id, revision, timeout_s),
                replay_only=goal.replay_only,
            )

    def submit_speech(
        self, controller_id: str, goal_id: UUID, goal: Speak.Goal
    ) -> AdmissionResult:
        text = goal.text.strip()
        record = ActionSnapshot(
            request_id=goal.request_id,
            skill='speak',
            goal_id=goal_id,
            text=text,
        )
        signature = (record.skill, text)
        with self._lock:
            return self._admit(
                controller_id,
                record,
                signature,
                lambda: self._check_speech(text),
                replay_only=goal.replay_only,
            )

    def get_action(self, controller_id: str, request_id: str) -> ActionSnapshot | None:
        with self._lock:
            self._expire_records(self._monotonic_now())
            entry = self._records.get((controller_id, request_id))
            return entry.record if entry is not None else None

    def mark_dispatched(self, goal_id: UUID) -> ActionSnapshot | None:
        """Transition the matching accepted goal once, before calling the backend."""
        with self._lock:
            entry = self._active_entry(goal_id)
            if entry is None or entry.record.status != ActionStatus.ACCEPTED:
                return None

            entry.record = replace(
                entry.record, status=ActionStatus.RUNNING, dispatched_at_ns=self._stamp_now_ns()
            )
            if entry.record.skill == _NAVIGATE_TO:
                # The stop observations used for admission predate this navigation.
                self._readiness = replace(
                    self._readiness, navigation_idle=False, motion_stopped=False
                )
            return entry.record

    def mark_stopping(
        self, goal_id: UUID, reason_code: str = '', detail: str = ''
    ) -> ActionSnapshot | None:
        """Keep the ordinary action slot occupied while a backend goal is stopping."""
        with self._lock:
            entry = self._active_entry(goal_id)
            if entry is None:
                return None
            if entry.record.status == ActionStatus.STOPPING:
                return entry.record
            if entry.record.status not in (ActionStatus.ACCEPTED, ActionStatus.RUNNING):
                return None
            entry.record = replace(
                entry.record,
                status=ActionStatus.STOPPING,
                reason_code=reason_code,
                detail=detail,
            )
            return entry.record

    def resume_running(self, goal_id: UUID) -> ActionSnapshot | None:
        """Restore an action when the backend explicitly rejects cancellation."""
        with self._lock:
            entry = self._active_entry(goal_id)
            if entry is None or entry.record.status != ActionStatus.STOPPING:
                return None
            entry.record = replace(
                entry.record, status=ActionStatus.RUNNING, reason_code='', detail=''
            )
            return entry.record

    def finish(
        self,
        goal_id: UUID,
        status: int,
        reason_code: str = '',
        detail: str = '',
        *,
        release_slot: bool = True,
    ) -> ActionSnapshot | None:
        """Record a terminal result, optionally retaining admission until backend exit."""
        # HIGH RISK [MW-02]: A terminal write and slot release belong to the active UUID.
        if status not in (
            ActionStatus.SUCCEEDED,
            ActionStatus.FAILED,
            ActionStatus.CANCELLED,
            ActionStatus.TIMED_OUT,
        ):
            raise ValueError('finish requires a terminal status for an accepted action')

        with self._lock:
            entry = self._active_entry(goal_id)
            if entry is None:
                return None
            if entry.record.status in (
                ActionStatus.SUCCEEDED,
                ActionStatus.FAILED,
                ActionStatus.CANCELLED,
                ActionStatus.TIMED_OUT,
            ):
                return None
            if status == ActionStatus.SUCCEEDED and entry.record.status not in (
                ActionStatus.RUNNING, ActionStatus.STOPPING
            ):
                return None

            entry.record = replace(
                entry.record,
                status=status,
                reason_code=reason_code,
                detail=detail,
                finished_at_ns=self._stamp_now_ns(),
            )
            if release_slot:
                now = self._monotonic_now()
                assert self._active_key is not None
                self._finished.append((now, self._active_key))
                self._active_key = None
                self._expire_records(now)
            return entry.record

    def release(self, goal_id: UUID) -> bool:
        """Release a terminal action after the backend confirms that it is idle."""
        with self._lock:
            entry = self._active_entry(goal_id)
            if entry is None or entry.record.status not in (
                ActionStatus.SUCCEEDED,
                ActionStatus.FAILED,
                ActionStatus.CANCELLED,
                ActionStatus.TIMED_OUT,
            ):
                return False
            now = self._monotonic_now()
            assert self._active_key is not None
            self._finished.append((now, self._active_key))
            self._active_key = None
            self._expire_records(now)
            return True

    def _admit(
        self,
        controller_id: str,
        record: ActionSnapshot,
        signature: tuple[str | int, ...],
        validate: Callable[
            [], tuple[NavigationCommand | SpeechCommand | None, str, str]
        ],
        *,
        replay_only: bool,
    ) -> AdmissionResult:
        # HIGH RISK [MW-02]: Keep deduplication, admission, and slot reservation under one lock.
        # A retained request can return a record without granting another backend dispatch.
        if not _valid_text(controller_id) or not _valid_text(record.request_id):
            raise ValueError('controller_id and request_id must be nonempty strings without NUL')
        if not isinstance(record.goal_id, UUID):
            raise ValueError('goal_id must be a UUID')

        now = self._monotonic_now()
        self._expire_records(now)
        key = (controller_id, record.request_id)
        existing = self._records.get(key)
        if existing is not None:
            if existing.signature == signature:
                return AdmissionResult(existing.record)
            return AdmissionResult(replace(
                record,
                status=ActionStatus.REJECTED,
                reason_code=ReasonCode.REQUEST_ID_CONFLICT,
                detail='This request_id is associated with a different skill or arguments',
                finished_at_ns=self._stamp_now_ns(),
            ))

        if replay_only:
            return AdmissionResult(replace(
                record,
                status=ActionStatus.REJECTED,
                reason_code=ReasonCode.NOT_FOUND,
                detail='The original action record is no longer available',
                finished_at_ns=self._stamp_now_ns(),
            ))

        if self._active_key is not None:
            command = None
            reason_code = ReasonCode.BUSY
            detail = 'An ordinary action is already active'
        else:
            command, reason_code, detail = validate()

        stamp_ns = self._stamp_now_ns()
        if reason_code:
            record = replace(
                record,
                status=ActionStatus.REJECTED,
                reason_code=reason_code,
                detail=detail,
                finished_at_ns=stamp_ns,
            )
            command = None
            self._finished.append((now, key))
        else:
            record = replace(record, accepted_at_ns=stamp_ns)
            self._active_key = key

        self._records[key] = _ActionEntry(signature, record)
        return AdmissionResult(record, command)

    def _check_navigation(
        self, place_id: str, revision: int, timeout_s: float
    ) -> tuple[NavigationCommand | None, str, str]:
        # HIGH RISK [MW-07]: Resolve the version and pose from the same catalog snapshot.
        if not _valid_text(place_id):
            return None, ReasonCode.INVALID_ARGUMENT, 'place_id must be nonempty with no NUL'
        if not isfinite(timeout_s):
            return None, ReasonCode.INVALID_ARGUMENT, 'timeout_s must be finite'
        if not self._catalog.available:
            return None, self._catalog.reason_code, self._catalog.detail
        if revision != self._catalog.catalog_revision:
            return None, ReasonCode.STALE_CATALOG, 'Refresh the place catalog before submitting'

        place = self._catalog.get_place(place_id)
        if place is None:
            return None, ReasonCode.UNKNOWN_PLACE, ''

        reason, detail = self._navigation_readiness()
        if reason:
            return None, reason, detail
        return NavigationCommand(place, timeout_s), '', ''

    def _navigation_readiness(self) -> tuple[str, str]:
        readiness = self._readiness
        if readiness.stop_pending:
            return ReasonCode.STOP_UNCONFIRMED, 'Waiting for navigation exit and stopped motion'
        if not readiness.navigation_available:
            return ReasonCode.BACKEND_UNAVAILABLE, 'Navigation backend is unavailable'
        active_map = (readiness.map_id, readiness.map_version)
        catalog_map = (self._catalog.map_id, self._catalog.map_version)
        if active_map != catalog_map:
            return ReasonCode.MAP_MISMATCH, ''
        if not readiness.localization_ready:
            return ReasonCode.LOCALIZATION_NOT_READY, ''
        if not readiness.navigation_idle or not readiness.motion_stopped:
            return ReasonCode.STOP_UNCONFIRMED, ''
        if not readiness.speech_idle:
            return ReasonCode.BUSY, 'The backend is still playing speech'
        return '', ''

    def _check_speech(self, text: str) -> tuple[SpeechCommand | None, str, str]:
        if not _valid_text(text):
            return None, ReasonCode.INVALID_ARGUMENT, 'text must be nonempty and contain no NUL'
        if len(text) > self._config.max_speech_chars:
            return None, ReasonCode.INVALID_ARGUMENT, 'text exceeds max_speech_chars'
        reason, detail = self._speech_readiness()
        if reason:
            return None, reason, detail
        return SpeechCommand(text, self._config.speech_timeout_s), '', ''

    def _speech_readiness(self) -> tuple[str, str]:
        readiness = self._readiness
        if not readiness.speech_available:
            return ReasonCode.BACKEND_UNAVAILABLE, 'Speech backend is unavailable'
        if readiness.stop_pending or not readiness.navigation_idle or not readiness.motion_stopped:
            return ReasonCode.STOP_UNCONFIRMED, 'Motion must be confirmed stopped before speech'
        if not readiness.speech_idle:
            return ReasonCode.BUSY, 'The backend is still playing speech'
        return '', ''

    def _active_entry(self, goal_id: UUID) -> _ActionEntry | None:
        if self._active_key is None:
            return None
        entry = self._records[self._active_key]
        return entry if entry.record.goal_id == goal_id else None

    def _expire_records(self, now: float) -> None:
        cutoff = now - self._config.action_record_retention_s
        while self._finished and self._finished[0][0] <= cutoff:
            _, key = self._finished.popleft()
            del self._records[key]


def _valid_text(value: object) -> bool:
    return isinstance(value, str) and bool(value.strip()) and '\x00' not in value
