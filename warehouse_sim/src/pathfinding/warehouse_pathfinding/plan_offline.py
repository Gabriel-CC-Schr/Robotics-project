"""Run the planner without ROS and save a picture of the result.

ros2 run warehouse_pathfinding plan_offline --world ours \
    --map ../navigation/maps/warehouse.yaml --start 0 -7.65 --goal 0 7.65 --out plan.png

(Or: python3 -m warehouse_pathfinding.plan_offline ... from src/pathfinding, or jarvis plan.)
Picture: black = walls/racks, grey = unknown, red = blackout zones,
orange = keep-out margin around obstacles, blue = path, green/purple = start/goal.
"""
import argparse
import os
import struct
import sys
import time
import zlib

import numpy as np

from .map_io import load_map_yaml
from .planner import GridMap, build_cost_grid, downsample_occupancy, path_length, plan
from .zones import load_zones

HERE = os.path.dirname(os.path.abspath(__file__))


def write_png(path, rgb):
    h, w, _ = rgb.shape
    raw = b''.join(b'\x00' + rgb[r].tobytes() for r in range(h))
    def chunk(t, d):
        return struct.pack('>I', len(d)) + t + d + struct.pack('>I', zlib.crc32(t + d) & 0xffffffff)
    with open(path, 'wb') as f:
        f.write(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0))
                + chunk(b'IDAT', zlib.compress(raw, 9)) + chunk(b'IEND', b''))


def render(grid, cost, zones, points, start, goal, scale=2):
    occ = grid.data
    img = np.full(occ.shape + (3,), 255, dtype=np.uint8)
    img[~np.isfinite(cost)] = (255, 205, 150)
    img[occ < 0] = (190, 190, 190)
    img[occ >= 50] = (0, 0, 0)
    if zones:
        xs, ys = grid.cell_centres()
        for z in zones:
            img[z.contains(xs, ys)] = (225, 40, 40)

    def dot(x, y, col, rad=2):
        r, c = grid.world_to_cell(x, y)
        img[max(0, r - rad):r + rad + 1, max(0, c - rad):c + rad + 1] = col

    if points:
        for (x1, y1), (x2, y2) in zip(points, points[1:]):
            n = int(max(abs(x2 - x1), abs(y2 - y1)) / grid.res * 2) + 1
            for t in np.linspace(0, 1, n):
                dot(x1 + t * (x2 - x1), y1 + t * (y2 - y1), (30, 90, 230), 0)
    dot(*start, (20, 170, 60), 3)
    dot(*goal, (150, 40, 190), 3)
    img = np.flipud(img)                     # PNG row 0 = top = highest y
    return np.repeat(np.repeat(img, scale, 0), scale, 1)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--map', required=True, help='map YAML (map_server format)')
    ap.add_argument('--zones', default=os.path.join(HERE, '..', 'config', 'blackout_zones.yaml'),
                    help='blackout zones YAML (default: config/blackout_zones.yaml)')
    ap.add_argument('--world', default='ours', help='zones key: ours or clearpath')
    ap.add_argument('--start', nargs=2, type=float, required=True, metavar=('X', 'Y'))
    ap.add_argument('--goal', nargs=2, type=float, required=True, metavar=('X', 'Y'))
    ap.add_argument('--robot-radius', type=float, default=0.45)
    ap.add_argument('--margin', type=float, default=0.6)
    ap.add_argument('--resolution', type=float, default=0.1, help='planning cell size (m)')
    ap.add_argument('--no-zones', action='store_true', help='ignore blackout zones')
    ap.add_argument('--out', default='plan.png')
    a = ap.parse_args(argv)

    fine = load_map_yaml(a.map)
    factor = max(1, int(round(a.resolution / fine.res)))
    grid = GridMap(downsample_occupancy(fine.data, factor), fine.res * factor, fine.ox, fine.oy)
    zones = [] if a.no_zones else load_zones(a.zones, a.world)
    t0 = time.time()
    cost = build_cost_grid(grid, zones, robot_radius=a.robot_radius, safety_margin=a.margin)
    t1 = time.time()
    pts, msg = plan(grid, cost, tuple(a.start), tuple(a.goal))
    t2 = time.time()
    print(f'map {fine.shape[1]}x{fine.shape[0]} @ {fine.res} m -> planning grid '
          f'{grid.shape[1]}x{grid.shape[0]} @ {grid.res:.2f} m; {len(zones)} blackout zone(s)')
    print(f'cost grid {t1 - t0:.2f}s, A* {t2 - t1:.2f}s: {msg}')
    if pts:
        print(f'path: {len(pts)} waypoints, {path_length(pts):.2f} m')
    write_png(a.out, render(grid, cost, zones, pts, a.start, a.goal))
    print('wrote', a.out)
    return 0 if pts else 1


if __name__ == '__main__':
    sys.exit(main())
