#!/usr/bin/env python3
"""Rasterize warehouse_gazebo/geometry_manifest.json into a Nav2 map
(maps/warehouse.pgm + maps/warehouse.yaml). No SLAM run needed.

Rules:
  * Any collision box whose height overlaps the robot's body band
    [Z_MIN, Z_MAX] is marked occupied (the floor and visual-only markings are not).
  * Each rack is filled as its WHOLE footprint, not just the posts the 2D lidar
    sees, so Nav2 never plans a path between rack posts.
  * The demo cart is NOT in the map on purpose: the robot must detect it live
    with the lidar via the costmaps.
Usage: python3 scripts/manifest_to_map.py
"""
import json
import math
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
MANIFEST = PKG.parent / 'warehouse_gazebo' / 'geometry_manifest.json'
OUT = PKG / 'maps'
RES = 0.05            # m / cell
MARGIN = 0.5          # m of free border beyond the walls
Z_MIN, Z_MAX = 0.02, 2.0
FREE, OCC = 254, 0


def main():
    m = json.loads(MANIFEST.read_text())
    x0, x1, y0, y1 = m['bounds']
    ox, oy = x0 - MARGIN, y0 - MARGIN
    w = int(round((x1 - x0 + 2 * MARGIN) / RES))
    h = int(round((y1 - y0 + 2 * MARGIN) / RES))
    grid = [[FREE] * w for _ in range(h)]   # row 0 = lowest y

    def fill(xa, xb, ya, yb):
        i0 = max(0, int(math.floor((xa - ox) / RES)))
        i1 = min(w, int(math.ceil((xb - ox) / RES)))
        j0 = max(0, int(math.floor((ya - oy) / RES)))
        j1 = min(h, int(math.ceil((yb - oy) / RES)))
        for j in range(j0, j1):
            row = grid[j]
            for i in range(i0, i1):
                row[i] = OCC

    racks = {}
    for o in m['objects']:
        if not o['collision']:
            continue
        (x, y, z), (a, b, c) = o['xyz'], o['size']
        box = (x - a / 2, x + a / 2, y - b / 2, y + b / 2)
        if o['group'].startswith('rack_'):
            r = racks.setdefault(o['group'], list(box))
            r[0], r[1] = min(r[0], box[0]), max(r[1], box[1])
            r[2], r[3] = min(r[2], box[2]), max(r[3], box[3])
            continue
        if z + c / 2 > Z_MIN and z - c / 2 < Z_MAX:
            fill(*box)
    for r in racks.values():
        fill(*r)

    OUT.mkdir(exist_ok=True)
    with open(OUT / 'warehouse.pgm', 'wb') as f:
        f.write(f'P5\n# generated from geometry_manifest.json\n{w} {h}\n255\n'.encode())
        for row in reversed(grid):          # PGM top row = highest y
            f.write(bytes(row))
    (OUT / 'warehouse.yaml').write_text(
        'image: warehouse.pgm\n'
        'mode: trinary\n'
        f'resolution: {RES}\n'
        f'origin: [{ox}, {oy}, 0.0]\n'
        'negate: 0\n'
        'occupied_thresh: 0.65\n'
        'free_thresh: 0.25\n')
    print(f'Wrote {OUT / "warehouse.pgm"} ({w}x{h} @ {RES} m), {len(racks)} racks filled')


if __name__ == '__main__':
    main()
