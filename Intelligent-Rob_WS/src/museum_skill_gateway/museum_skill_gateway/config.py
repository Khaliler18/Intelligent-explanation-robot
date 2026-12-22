from dataclasses import dataclass

from ._validation import finite_number


@dataclass(frozen=True, slots=True)
class GatewayConfig:
    """Gateway settings validated at startup."""

    catalog_path: str = ''
    default_navigation_timeout_s: float = 60.0
    speech_timeout_s: float = 30.0
    max_speech_chars: int = 1000
    action_record_retention_s: float = 600.0
    stop_confirmation_timeout_s: float = 5.0
    odometry_max_age_s: float = 0.5
    stop_observation_window_s: float = 0.5
    stop_linear_speed_threshold_mps: float = 0.02
    stop_angular_speed_threshold_radps: float = 0.05
    localization_max_age_s: float = 0.5

    def __post_init__(self) -> None:
        if not isinstance(self.catalog_path, str):
            raise ValueError('catalog_path must be a string')
        if type(self.max_speech_chars) is not int or self.max_speech_chars <= 0:
            raise ValueError('max_speech_chars must be a positive integer')

        for field in (
            'default_navigation_timeout_s',
            'speech_timeout_s',
            'action_record_retention_s',
            'stop_confirmation_timeout_s',
            'odometry_max_age_s',
            'localization_max_age_s',
            'stop_observation_window_s',
        ):
            if finite_number(getattr(self, field), field) <= 0.0:
                raise ValueError(f'{field} must be greater than zero')

        for field in ('stop_linear_speed_threshold_mps', 'stop_angular_speed_threshold_radps'):
            if finite_number(getattr(self, field), field) < 0.0:
                raise ValueError(f'{field} must be nonnegative')
