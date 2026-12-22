import pytest

from museum_skill_gateway.config import GatewayConfig


@pytest.mark.parametrize(('field', 'value'), [
    ('catalog_path', None),
    ('default_navigation_timeout_s', 0),
    ('speech_timeout_s', float('inf')),
    ('stop_confirmation_timeout_s', True),
    ('stop_linear_speed_threshold_mps', -0.1),
    ('max_speech_chars', 1.5),
])
def test_invalid_config_names_the_field(field, value):
    with pytest.raises(ValueError, match=field):
        GatewayConfig(**{field: value})
