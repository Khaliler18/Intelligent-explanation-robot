from dataclasses import asdict, dataclass, field
from hashlib import blake2b
import json
from pathlib import Path
from types import MappingProxyType
from typing import Mapping

from museum_skill_interfaces.msg import ReasonCode
import yaml

from ._validation import finite_number


@dataclass(frozen=True, slots=True)
class Place:
    place_id: str
    name: str
    x: float
    y: float
    yaw: float
    frame_id: str


@dataclass(frozen=True, slots=True)
class PlaceCatalog:
    map_id: str = ''
    map_version: str = ''
    catalog_revision: int = 0
    places: tuple[Place, ...] = ()
    detail: str = ''
    _place_by_id: Mapping[str, Place] = field(init=False, repr=False, compare=False)

    def __post_init__(self) -> None:
        object.__setattr__(
            self,
            '_place_by_id',
            MappingProxyType({place.place_id: place for place in self.places}),
        )

    @property
    def available(self) -> bool:
        return self.catalog_revision != 0

    @property
    def reason_code(self) -> str:
        return '' if self.available else ReasonCode.CATALOG_UNAVAILABLE

    def get_place(self, place_id: str) -> Place | None:
        return self._place_by_id.get(place_id)


def load_catalog(path: str | Path) -> PlaceCatalog:
    """Load a complete UTF-8 YAML catalog or return an unavailable snapshot."""
    if isinstance(path, str) and not path.strip():
        return PlaceCatalog(detail='Catalog path is not configured')

    try:
        source = Path(path).expanduser()
        with source.open(encoding='utf-8') as stream:
            return _parse_catalog(yaml.safe_load(stream))
    except (OSError, RuntimeError, ValueError, yaml.YAMLError) as error:
        return PlaceCatalog(detail=f'{path}: {error}')


def _parse_catalog(document: object) -> PlaceCatalog:
    if not isinstance(document, dict):
        raise ValueError('Catalog must be a mapping')

    map_id = _required_text(document.get('map_id'), 'map_id')
    map_version = _required_text(document.get('map_version'), 'map_version')
    entries = document.get('places')
    if not isinstance(entries, list) or not entries:
        raise ValueError('places must be a nonempty list')

    places: list[Place] = []
    place_ids: set[str] = set()
    for index, entry in enumerate(entries):
        field = f'places[{index}]'
        if not isinstance(entry, dict):
            raise ValueError(f'{field} must be a mapping')
        place_id = _required_text(entry.get('place_id'), f'{field}.place_id')
        if place_id in place_ids:
            raise ValueError(f'{field}.place_id duplicates {place_id!r}')
        place_ids.add(place_id)
        places.append(Place(
            place_id=place_id,
            name=_required_text(entry.get('name'), f'{field}.name'),
            x=finite_number(entry.get('x'), f'{field}.x'),
            y=finite_number(entry.get('y'), f'{field}.y'),
            yaw=finite_number(entry.get('yaw'), f'{field}.yaw'),
            frame_id=_required_text(entry.get('frame_id'), f'{field}.frame_id'),
        ))

    # HIGH RISK [MW-07]: The revision identifies the full validated catalog sent to clients.
    # Changing normalization or ordering can invalidate in-flight catalog references.
    content = json.dumps(
        {'map_id': map_id, 'map_version': map_version, 'places': [asdict(p) for p in places]},
        ensure_ascii=False,
        sort_keys=True,
    ).encode('utf-8')
    # Revision zero denotes an unavailable catalog in the ROS interface.
    digest = blake2b(content, digest_size=8).digest()
    revision = int.from_bytes(digest, 'big') or 1
    return PlaceCatalog(
        map_id=map_id,
        map_version=map_version,
        catalog_revision=revision,
        places=tuple(places),
    )


def _required_text(value: object, field: str) -> str:
    if not isinstance(value, str) or not value.strip() or '\x00' in value:
        raise ValueError(f'{field} must be a nonempty text string without NUL characters')
    return value.strip()
