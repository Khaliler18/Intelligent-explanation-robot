from collections.abc import Sequence
from dataclasses import dataclass
from enum import Enum
from typing import Protocol
from uuid import UUID

from museum_skill_interfaces.msg import ActionStatus

from .action_manager import NavigationCommand, SpeechCommand


class BackendEventKind(str, Enum):
    NAVIGATION_FEEDBACK = 'navigation_feedback'
    NAVIGATION_GOAL_TERMINATED = 'navigation_goal_terminated'
    NAVIGATION_RESULT = 'navigation_result'
    SPEECH_FEEDBACK = 'speech_feedback'
    SPEECH_PLAYBACK_ENDED = 'speech_playback_ended'
    SPEECH_RESULT = 'speech_result'
    CANCEL_RESPONSE = 'cancel_response'
    MOTION_MOVING = 'motion_moving'
    MOTION_STOPPING = 'motion_stopping'
    MOTION_STOPPED = 'motion_stopped'


@dataclass(frozen=True, slots=True)
class BackendEvent:
    kind: BackendEventKind
    goal_id: UUID | None = None
    stage: str = ''
    status: int = ActionStatus.UNKNOWN
    reason_code: str = ''
    accepted: bool = False
    detail: str = ''
    playback_interrupted: bool = False
    cancel_attempt_id: int = 0


@dataclass(frozen=True, slots=True)
class StopRequestResult:
    accepted: bool
    related_goal_id: UUID | None = None
    detail: str = ''
    cancel_attempt_id: int = 0


@dataclass(frozen=True, slots=True)
class MotionObservation:
    """A velocity sample with monotonic receipt time and optional ROS source stamp."""

    linear_speed_mps: float
    angular_speed_radps: float
    received_at_monotonic: float
    source_stamp_ns: int | None = None


class BackendReadiness(Protocol):
    navigation_available: bool
    speech_available: bool
    localization_ready: bool
    map_id: str
    map_version: str
    localization_feedback_available: bool
    motion_feedback_available: bool


class SkillBackend(Protocol):
    """Nonblocking backend used by the gateway's single executor thread.

    Keep the gateway goal UUID in emitted events, including when the backend uses
    its own UUID. Active goal properties must include pending downstream goals.
    Leave the backend unavailable while its initial goal or playback state is unknown.
    """

    @property
    def readiness(self) -> BackendReadiness: ...

    @property
    def motion_state(self) -> int: ...

    @property
    def motion_observation(self) -> MotionObservation: ...

    @property
    def active_navigation_goal_id(self) -> UUID | None: ...

    @property
    def active_speech_goal_id(self) -> UUID | None: ...

    def start_navigation(self, goal_id: UUID, command: NavigationCommand) -> None: ...

    def start_speech(self, goal_id: UUID, command: SpeechCommand) -> None: ...

    def request_cancel(self, goal_id: UUID, cancel_attempt_id: int = 0) -> bool:
        """Queue cancellation and echo the attempt ID in the eventual reply."""
        ...

    def request_stop(
        self, request_id: str, cancel_attempt_id: int = 0
    ) -> StopRequestResult:
        """Accept a motion stop and report the related goal and any queued cancellation."""
        ...

    def poll(self) -> Sequence[BackendEvent]: ...
