"""Configurable rectangular speed limits in map-frame metres (no ROS imports)."""
from dataclasses import dataclass
import math

import yaml


def _number(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f'{label} must be a finite number')
    return float(value)


def _pair(value, label):
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise ValueError(f'{label} must contain two numbers')
    return tuple(_number(v, label) for v in value)


@dataclass(frozen=True)
class SpeedZone:
    name: str
    center: tuple
    size: tuple
    max_speed: float

    def __post_init__(self):
        if not isinstance(self.name, str) or not self.name.strip():
            raise ValueError('speed zone name must be a nonempty string')
        center = _pair(self.center, f'{self.name}: center')
        size = _pair(self.size, f'{self.name}: size')
        speed = _number(self.max_speed, f'{self.name}: max_speed')
        if min(size) <= 0 or speed <= 0:
            raise ValueError(f'{self.name}: size and max_speed must be positive')
        object.__setattr__(self, 'center', center)
        object.__setattr__(self, 'size', size)
        object.__setattr__(self, 'max_speed', speed)

    def contains(self, x, y):
        # Include the boundary so landing exactly on an edge still limits speed.
        return (abs(x - self.center[0]) <= self.size[0] / 2
                and abs(y - self.center[1]) <= self.size[1] / 2)

    def outline(self):
        x, y = self.center
        hx, hy = self.size[0] / 2, self.size[1] / 2
        return [(x - hx, y - hy), (x + hx, y - hy), (x + hx, y + hy),
                (x - hx, y + hy), (x - hx, y - hy)]


def load_speed_zones(path, world):
    """Load enabled rectangles; malformed configuration fails at startup."""
    if not path:
        return []
    with open(path) as stream:
        data = yaml.safe_load(stream)
    if data is None:
        data = {}
    if not isinstance(data, dict):
        raise ValueError('speed zones YAML must be a mapping of world names')
    entries = data.get(world, [])
    if not isinstance(entries, list):
        raise ValueError(f'speed zones for {world} must be a list')
    zones, names = [], set()
    for entry in entries:
        if not isinstance(entry, dict):
            raise ValueError('each speed zone must be a mapping')
        if not isinstance(entry.get('enabled', True), bool):
            raise ValueError('speed zone enabled must be true or false')
        if not entry.get('enabled', True):
            continue
        if entry.get('type', 'rect') != 'rect':
            raise ValueError('speed zones currently support type: rect')
        try:
            zone = SpeedZone(entry['name'], entry['center'], entry['size'], entry['max_speed'])
        except KeyError as error:
            raise ValueError(f'speed zone is missing {error.args[0]}') from error
        if zone.name in names:
            raise ValueError(f'duplicate speed zone name: {zone.name}')
        zones.append(zone)
        names.add(zone.name)
    return zones


def speed_limit_at(x, y, normal_limit, zones):
    """Return the lowest applicable limit and the names of containing zones."""
    if not all(math.isfinite(value) for value in (x, y, normal_limit)) or normal_limit < 0:
        raise ValueError('position and normal speed limit must be finite; speed cannot be negative')
    active = [zone for zone in zones if zone.contains(x, y)]
    return min([normal_limit] + [zone.max_speed for zone in active]), tuple(z.name for z in active)
