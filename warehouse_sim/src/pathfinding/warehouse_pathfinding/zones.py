"""Blackout zones: areas the robot must never enter.

Zones are defined in config/blackout_zones.yaml, per world, in MAP-frame
metres (the same coordinates RViz shows with "Publish Point"):

    ours:
      - name: maintenance_area
        type: rect                 # axis-aligned rectangle
        center: [0.0, 3.0]
        size: [3.2, 2.0]
      - name: spill
        type: polygon              # any simple polygon, >= 3 points
        points: [[1, 1], [2, 1], [2, 2]]
      - name: charger
        type: circle
        center: [5.0, -8.0]
        radius: 0.8
        enabled: false             # optional, default true
"""
from dataclasses import dataclass, field
from typing import List, Tuple

import numpy as np
import yaml


@dataclass
class Zone:
    name: str
    polygon: List[Tuple[float, float]] = field(default_factory=list)  # rect/polygon
    center: Tuple[float, float] = (0.0, 0.0)                         # circle
    radius: float = 0.0                                              # circle (0 = not a circle)

    def contains(self, x, y):
        """Vectorised point-in-zone test. x, y: numpy arrays (same shape)."""
        if self.radius > 0.0:
            cx, cy = self.center
            return (x - cx) ** 2 + (y - cy) ** 2 <= self.radius ** 2
        inside = np.zeros(np.shape(x), dtype=bool)
        pts = self.polygon
        n = len(pts)
        for i in range(n):                       # even-odd ray casting
            x1, y1 = pts[i]
            x2, y2 = pts[(i + 1) % n]
            if y1 == y2:
                continue
            crosses = (y1 > y) != (y2 > y)
            x_at = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            inside ^= crosses & (x < x_at)
        return inside

    def outline(self):
        """Closed outline for drawing (list of (x, y))."""
        if self.radius > 0.0:
            cx, cy = self.center
            a = np.linspace(0, 2 * np.pi, 33)
            return list(zip(cx + self.radius * np.cos(a), cy + self.radius * np.sin(a)))
        return list(self.polygon) + [self.polygon[0]]


def _parse(entry):
    name = str(entry.get('name', 'zone'))
    kind = entry.get('type', 'rect')
    if kind == 'rect':
        (cx, cy), (sx, sy) = entry['center'], entry['size']
        hx, hy = sx / 2.0, sy / 2.0
        return Zone(name, polygon=[(cx - hx, cy - hy), (cx + hx, cy - hy),
                                   (cx + hx, cy + hy), (cx - hx, cy + hy)])
    if kind == 'polygon':
        pts = [tuple(map(float, p)) for p in entry['points']]
        if len(pts) < 3:
            raise ValueError(f'zone {name}: polygon needs at least 3 points')
        return Zone(name, polygon=pts)
    if kind == 'circle':
        return Zone(name, center=tuple(map(float, entry['center'])),
                    radius=float(entry['radius']))
    raise ValueError(f'zone {name}: unknown type "{kind}" (use rect, polygon, circle)')


def load_zones(path, world):
    """Return the enabled zones for `world` from the YAML file (may be empty)."""
    if not path:
        return []
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    entries = data.get(world) or []
    return [_parse(e) for e in entries if e.get('enabled', True)]
