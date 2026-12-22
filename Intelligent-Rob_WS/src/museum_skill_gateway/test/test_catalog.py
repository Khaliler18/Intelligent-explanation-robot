import pytest
import yaml

from museum_skill_gateway.catalog import load_catalog
from museum_skill_interfaces.msg import ReasonCode


@pytest.fixture
def catalog_data():
    return {
        'map_id': 'museum_test',
        'map_version': '1',
        'places': [{
            'place_id': 'exhibit_1',
            'name': 'Entrance',
            'x': 1.0,
            'y': 0.0,
            'yaw': 0.0,
            'frame_id': 'map',
        }],
    }


def test_revision_tracks_map_and_pose(tmp_path, catalog_data):
    path = tmp_path / 'places.yaml'
    path.write_text(yaml.safe_dump(catalog_data), encoding='utf-8')
    original = load_catalog(path)

    assert original.available
    assert original.reason_code == ''
    assert 0 < original.catalog_revision < 2**64
    assert original.get_place('exhibit_1').frame_id == 'map'
    assert original.get_place('unknown') is None

    path.write_text(yaml.safe_dump(catalog_data, sort_keys=False), encoding='utf-8')
    assert load_catalog(path).catalog_revision == original.catalog_revision

    catalog_data['places'][0]['x'] = 2.0
    path.write_text(yaml.safe_dump(catalog_data), encoding='utf-8')
    moved = load_catalog(path)
    assert moved.get_place('exhibit_1').x == 2.0
    assert moved.catalog_revision != original.catalog_revision

    catalog_data['map_version'] = '2'
    path.write_text(yaml.safe_dump(catalog_data), encoding='utf-8')
    assert load_catalog(path).catalog_revision != moved.catalog_revision


@pytest.mark.parametrize(('field', 'value'), [
    ('place_id', 'exhibit_1'),
    ('x', float('nan')),
    ('y', float('inf')),
    ('yaw', True),
    ('frame_id', ''),
])
def test_invalid_place_rejects_entire_catalog(tmp_path, catalog_data, field, value):
    invalid = dict(catalog_data['places'][0], place_id='exhibit_2')
    invalid[field] = value
    catalog_data['places'].append(invalid)
    path = tmp_path / 'places.yaml'
    path.write_text(yaml.safe_dump(catalog_data), encoding='utf-8')

    catalog = load_catalog(path)

    assert not catalog.available
    assert catalog.reason_code == ReasonCode.CATALOG_UNAVAILABLE
    assert catalog.catalog_revision == 0
    assert catalog.places == ()
    assert f'places[1].{field}' in catalog.detail


def test_unreadable_or_malformed_catalog(tmp_path):
    path = tmp_path / 'places.yaml'
    assert load_catalog('').reason_code == ReasonCode.CATALOG_UNAVAILABLE
    assert load_catalog(path).reason_code == ReasonCode.CATALOG_UNAVAILABLE

    path.write_text('places: [', encoding='utf-8')
    assert load_catalog(path).reason_code == ReasonCode.CATALOG_UNAVAILABLE
