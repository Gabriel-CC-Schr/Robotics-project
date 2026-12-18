#!/usr/bin/env python3
"""Offline A/B route validation using the exact planner from Santosh's source.

No ROS or Gazebo process is required. Outputs PNGs and a summary; use the
same x/y in run_sim.sh and send_goal.sh for the actual physical tests.
"""
import argparse
import math
from pathlib import Path
import sys

import numpy as np

DEMO = Path(__file__).resolve().parent
ROOT = DEMO.parents[1]
sys.path.insert(0, str(ROOT / 'warehouse_sim/src/pathfinding'))
from warehouse_pathfinding.map_io import load_map_yaml
from warehouse_pathfinding.plan_offline import write_png, render
from warehouse_pathfinding.planner import (GridMap, build_cost_grid, downsample_occupancy,
                                           path_length, plan)
from warehouse_pathfinding.zones import load_zones


def intersects_zone(path, zones, step=0.025):
    if not path:
        return False
    samples = []
    for (x1, y1), (x2, y2) in zip(path, path[1:]):
        count = max(2, int(math.ceil(math.hypot(x2-x1, y2-y1) / step)) + 1)
        for t in np.linspace(0, 1, count):
            samples.append((x1+(x2-x1)*t, y1+(y2-y1)*t))
    if not samples:
        return False
    a = np.array(samples)
    return any(np.any(z.contains(a[:, 0], a[:, 1])) for z in zones)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--start', nargs=2, type=float, required=True, metavar=('X','Y'))
    p.add_argument('--goal', nargs=2, type=float, required=True, metavar=('X','Y'))
    p.add_argument('--map', default=str(ROOT / 'warehouse_sim/maps/warehouse_map_clean.yaml'))
    p.add_argument('--zones', default=str(DEMO / 'zones_from_mask.yaml'))
    p.add_argument('--world', default='clearpath')
    p.add_argument('--resolution', type=float, default=0.10)
    p.add_argument('--out-dir', default=str(DEMO / 'results'))
    a = p.parse_args()
    fine = load_map_yaml(a.map)
    factor = max(1, int(round(a.resolution / fine.res)))
    grid = GridMap(downsample_occupancy(fine.data, factor),
                   fine.res * factor, fine.ox, fine.oy)
    zones = load_zones(a.zones, a.world)
    if not zones:
        print('FAIL: no blackout zones loaded for', a.world)
        return 2
    base_cost = build_cost_grid(grid, [])
    hazard_cost = build_cost_grid(grid, zones)
    start, goal = tuple(a.start), tuple(a.goal)
    a_path, a_msg = plan(grid, base_cost, start, goal)
    b_path, b_msg = plan(grid, hazard_cost, start, goal)
    out = Path(a.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    write_png(out / 'baseline.png', render(grid, base_cost, [], a_path, start, goal))
    write_png(out / 'with_hazard.png', render(grid, hazard_cost, zones, b_path, start, goal))
    print(f'start={start} goal={goal} zones={len(zones)}')
    print(f'baseline : {a_msg}; length={path_length(a_path):.2f} m' if a_path else f'baseline: {a_msg}')
    print(f'with zone: {b_msg}; length={path_length(b_path):.2f} m' if b_path else f'with zone: {b_msg}')
    print('saved:', out / 'baseline.png', 'and', out / 'with_hazard.png')
    if not a_path or not b_path:
        print('FAIL: both routes must be valid; select another start/goal or inspect map alignment.')
        return 3
    baseline_crosses = intersects_zone(a_path, zones)
    print('baseline route crosses original hazard:', baseline_crosses)
    print('hazard route crosses original hazard:', intersects_zone(b_path, zones))
    change = path_length(b_path)-path_length(a_path)
    print(f'path detour length = {change:+.2f} m')
    if not baseline_crosses or change < 0.10:
        print('NOT A COMPELLING A/B TEST: select a goal whose baseline route crosses the hazard.')
        return 4
    print('PASS: the same start/goal has different hazard-aware planning results.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
