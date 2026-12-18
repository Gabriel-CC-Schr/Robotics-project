#!/usr/bin/env python3
"""Find candidate goals from the fixed spawn that visibly detour around zones.

Offline only; does not move the robot or modify the warehouse simulation.
Scan a moderate number of map cells; requires actual A* route to touch hazard
WITHOUT zones and a valid detour WITH zones.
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
from warehouse_pathfinding.planner import GridMap, build_cost_grid, downsample_occupancy, path_length, plan
from warehouse_pathfinding.zones import load_zones
from check_routes import intersects_zone


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--start', nargs=2, type=float, default=(0.0, 7.65))
    p.add_argument('--map', default=str(ROOT / 'warehouse_sim/maps/warehouse_map_clean.yaml'))
    p.add_argument('--zones', default=str(DEMO / 'zones_from_mask.yaml'))
    p.add_argument('--world', default='clearpath')
    p.add_argument('--step', type=float, default=3.0, help='Sampling grid spacing (m)')
    p.add_argument('--max-trials', type=int, default=55)
    a = p.parse_args()
    if a.step < 1.0 or a.max_trials < 1:
        p.error('Require step >= 1.0 m and max-trials >= 1')
    fine = load_map_yaml(a.map)
    factor = max(1, int(round(0.1 / fine.res)))
    grid = GridMap(downsample_occupancy(fine.data, factor), fine.res * factor, fine.ox, fine.oy)
    zones = load_zones(a.zones, a.world)
    if not zones:
        p.error(f'No zones for world {a.world}')
    base_cost, haz_cost = build_cost_grid(grid, []), build_cost_grid(grid, zones)
    start = tuple(a.start)
    sr, sc = grid.world_to_cell(*start)
    if not grid.in_bounds(sr, sc) or not np.isfinite(base_cost[sr,sc]):
        p.error('Spawn start is outside or blocked; choose a different --start')

    xvals = np.arange(grid.ox + 1, grid.ox + grid.shape[1] * grid.res - 1, a.step)
    yvals = np.arange(grid.oy + 1, grid.oy + grid.shape[0] * grid.res - 1, a.step)
    candidates = []
    for x in xvals:
        for y in yvals:
            goal = (float(x), float(y))
            d = math.dist(start, goal)
            if not 5.0 < d < 28.0:
                continue
            r,c = grid.world_to_cell(*goal)
            if not grid.in_bounds(r,c) or not (np.isfinite(base_cost[r,c]) and np.isfinite(haz_cost[r,c])):
                continue
            # First try goals whose straight line crosses a configured zone.
            straight = intersects_zone([start, goal], zones, step=0.2)
            candidates.append((int(straight), d, goal))
    candidates.sort(reverse=True)
    tested, matches = 0, []
    print(f'Testing up to {a.max_trials} candidates from {start} for {len(zones)} mask zones...', flush=True)
    for _, _, goal in candidates:
        if tested >= a.max_trials:
            break
        tested += 1
        baseline, status = plan(grid, base_cost, start, goal)
        if not baseline or not intersects_zone(baseline, zones, step=0.07):
            continue
        detour, status2 = plan(grid, haz_cost, start, goal)
        if not detour:
            continue
        extra = path_length(detour) - path_length(baseline)
        if extra >= 0.3:
            matches.append((extra, goal, path_length(baseline), path_length(detour)))
            print(f'  candidate x={goal[0]:.2f}, y={goal[1]:.2f} '
                  f'baseline={path_length(baseline):.2f}m hazard={path_length(detour):.2f}m '
                  f'detour=+{extra:.2f}m', flush=True)
            if len(matches) >= 5:
                break
        if tested % 15 == 0:
            print(f'  checked {tested} candidates', flush=True)
    if not matches:
        print('No confirmed detour found from this spawn. Check mask alignment and try a different '
              '--start or increase --max-trials.')
        return 1
    matches.sort(reverse=True)
    best = matches[0]
    print(f'RECOMMENDED: keep spawn {start}; goal=({best[1][0]:.2f}, {best[1][1]:.2f}), detour +{best[0]:.2f} m')
    print('Confirm with: python3 check_routes.py --start '
          f'{start[0]} {start[1]} --goal {best[1][0]} {best[1][1]}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
