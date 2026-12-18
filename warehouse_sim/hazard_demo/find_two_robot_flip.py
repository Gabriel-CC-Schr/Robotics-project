#!/usr/bin/env python3
"""Find two nearby Ridgeback spawns + one destination that reverse A* assignment.

Run from the Robotics-project repository root (with numpy/scipy/Pillow installed
as required by the existing warehouse_pathfinding.map_io module):
    python3 /path/to/find_two_robot_flip.py --max-goals 20

Uses the repository's EXACT map loader, A*, inflation, and original hazard YAML.
No ROS, Gazebo, robots or modifications needed. Saves coordinates only after
verifying all FOUR actual A* routes exist and the robot choice flips.
"""
import argparse
from collections import defaultdict
import heapq
import itertools
import math
from pathlib import Path
import sys
import time

import numpy as np

ROOT = Path.cwd()
sys.path.insert(0, str(ROOT / 'warehouse_sim/src/pathfinding'))
from warehouse_pathfinding.map_io import load_map_yaml
from warehouse_pathfinding.planner import (GridMap, build_cost_grid,
                                            downsample_occupancy, plan, path_length)
from warehouse_pathfinding.zones import load_zones


MOVES = [(-1, 0, 1.), (1, 0, 1.), (0, -1, 1.), (0, 1, 1.),
         (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)),
         (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]


def reverse_dijkstra(cost, goal):
    """Cost-to-goal for every cell, matching planner.astar's 8-way edge weights."""
    h, w = cost.shape
    dist = np.full((h, w), np.inf, dtype=np.float64)
    if not np.isfinite(cost[goal]):
        return dist
    dist[goal] = 0.
    todo = [(0., goal[0] * w + goal[1])]
    cflat = cost.ravel()
    dflat = dist.ravel()
    while todo:
        cur, idx = heapq.heappop(todo)
        if cur > dflat[idx]:
            continue
        r, c = divmod(idx, w)
        v = cflat[idx]
        for dr, dc, step in MOVES:
            rr, cc = r + dr, c + dc
            if rr < 0 or rr >= h or cc < 0 or cc >= w:
                continue
            j = rr * w + cc
            neighbor = cflat[j]
            if not math.isfinite(neighbor):
                continue
            if dr and dc and (not math.isfinite(cflat[r * w + cc])
                              or not math.isfinite(cflat[rr * w + c])):
                continue
            new_cost = cur + step * (v + neighbor) / 2.
            if new_cost < dflat[j]:
                dflat[j] = new_cost
                heapq.heappush(todo, (new_cost, j))
    return dist


def point_is_safe(grid, costs, point, max_cost=1.5):
    r, c = grid.world_to_cell(*point)
    return grid.in_bounds(r, c) and all(
        math.isfinite(float(cost[r, c])) and float(cost[r, c]) <= max_cost
        for cost in costs)


def sample(grid, costs, space, bounds=None, max_cost=1.5):
    step = max(1, int(round(space / grid.res)))
    h, w = grid.shape
    for r in range(step // 2, h, step):
        for c in range(step // 2, w, step):
            point = grid.cell_to_world(r, c)
            if bounds:
                x0, y0, x1, y1 = bounds
                if not (x0 <= point[0] <= x1 and y0 <= point[1] <= y1):
                    continue
            if point_is_safe(grid, costs, point, max_cost):
                yield r, c, point


def nearby_pairs(starts, max_sep=5., min_sep=2.2):
    """Spatial hash avoids quadratic pair generation for a large map."""
    bins = defaultdict(list)
    for idx, (r, c, (x, y)) in enumerate(starts):
        key = (math.floor(x / max_sep), math.floor(y / max_sep))
        bins[key].append(idx)
    for idx, (_, _, (x, y)) in enumerate(starts):
        kx, ky = math.floor(x / max_sep), math.floor(y / max_sep)
        for dx, dy in itertools.product((-1, 0, 1), repeat=2):
            for j in bins.get((kx + dx, ky + dy), []):
                if j <= idx:
                    continue
                distance = math.dist((x, y), starts[j][2])
                if min_sep <= distance <= max_sep:
                    yield idx, j, distance


def candidate_goals(grid, normal, hazard, zones, limit):
    """Prioritize known navigable goals and both sides of zone boundaries."""
    seeds = [(0., 6.), (11.2, -1.5), (0., 5.5), (10.5, -1.5),
             (0., -5.5), (0., 7.65), (11., 6.), (-2., 7.),
             (-2., -5.), (12., -6.), (10., 10.), (-10., 3.),
             (0., -11.), (12., -11.), (2., 10.)]
    for zone in zones:
        if not zone.polygon:
            continue
        xs, ys = zip(*zone.polygon)
        left, right, bottom, top = min(xs), max(xs), min(ys), max(ys)
        mx, my = (left + right) / 2., (bottom + top) / 2.
        for offset in (1.6, 3.0):
            seeds += [(left - offset, my), (right + offset, my),
                      (mx, bottom - offset), (mx, top + offset),
                      (left - offset, bottom - offset),
                      (right + offset, bottom - offset),
                      (left - offset, top + offset),
                      (right + offset, top + offset)]
    out, visited = [], set()
    for pt in seeds:
        r, c = grid.world_to_cell(*pt)
        if (r, c) in visited or not grid.in_bounds(r, c):
            continue
        if point_is_safe(grid, [normal, hazard], pt):
            out.append((r, c, grid.cell_to_world(r, c)))
            visited.add((r, c))
    # Fall back to points close to the zones when fixed seeds are obstructed.
    if len(out) < limit:
        allfree = list(sample(grid, [normal, hazard], 2.0, max_cost=1.2))
        def distance_to_zones(item):
            x, y = item[2]
            best = math.inf
            for z in zones:
                if not z.polygon:
                    continue
                xs, ys = zip(*z.polygon)
                dx = max(min(xs) - x, 0., x - max(xs))
                dy = max(min(ys) - y, 0., y - max(ys))
                best = min(best, math.hypot(dx, dy))
            return best
        allfree.sort(key=lambda p: (distance_to_zones(p), p[0], p[1]))
        for r, c, pt in allfree:
            if (r, c) not in visited:
                visited.add((r, c)); out.append((r, c, pt))
            if len(out) >= limit:
                break
    return out[:limit]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', default='warehouse_sim/maps/warehouse_map_clean.yaml')
    parser.add_argument('--zones', default='warehouse_sim/hazard_demo/zones_from_mask.yaml')
    parser.add_argument('--max-goals', type=int, default=20)
    parser.add_argument('--start-spacing', type=float, default=0.9)
    parser.add_argument('--min-separation', type=float, default=2.2)
    parser.add_argument('--max-separation', type=float, default=5.5)
    parser.add_argument('--min-route-gap', type=float, default=0.8,
                        help='Each scenario must favor a different robot by this many metres')
    parser.add_argument('--max-route-length', type=float, default=42.)
    args = parser.parse_args()
    if args.max_goals < 1 or args.start_spacing <= 0 or not 0 < args.min_separation <= args.max_separation:
        parser.error('Invalid goals/spacing/separation parameters')
    for name in (args.map, args.zones):
        if not Path(name).is_file():
            parser.error(f'Missing {name} (run from Robotics-project root)')
    fine = load_map_yaml(args.map)
    factor = max(1, int(round(0.10 / fine.res)))
    grid = GridMap(downsample_occupancy(fine.data, factor), fine.res * factor,
                   fine.ox, fine.oy)
    zones = load_zones(args.zones, 'clearpath')
    if len(zones) != 4:
        parser.error(f'Expected four original clearpath hazards, loaded {len(zones)}')
    print(f'Map {grid.shape[1]}x{grid.shape[0]} at {grid.res:.2f}m; {len(zones)} original hazards', flush=True)
    normal = build_cost_grid(grid, [])
    blocked = build_cost_grid(grid, zones)
    starts = list(sample(grid, [normal, blocked], args.start_spacing))
    pairs = list(nearby_pairs(starts, args.max_separation, args.min_separation))
    goals = candidate_goals(grid, normal, blocked, zones, args.max_goals)
    print(f'{len(starts)} safe start candidates; {len(pairs)} nearby pairs; '
          f'{len(goals)} candidate destinations', flush=True)
    if not starts or not pairs or not goals:
        return 2
    winner = None
    best_score = -math.inf
    for count, (gr, gc, goal) in enumerate(goals, 1):
        print(f'Goal {count}/{len(goals)}: {tuple(round(v,2) for v in goal)}', flush=True)
        d_on = reverse_dijkstra(blocked, (gr, gc))
        d_off = reverse_dijkstra(normal, (gr, gc))
        proposals = []
        for i, j, separation in pairs:
            ar, ac, A = starts[i]
            br, bc, B = starts[j]
            ad, bd = d_on[ar, ac] * grid.res, d_on[br, bc] * grid.res
            an, bn = d_off[ar, ac] * grid.res, d_off[br, bc] * grid.res
            if not all(math.isfinite(v) for v in (ad, bd, an, bn)):
                continue
            if min(an, bn, ad, bd) < 3. or max(an, bn, ad, bd) > args.max_route_length:
                continue
            # Flip starts if necessary: Robot 1 wins ON, Robot 2 wins OFF.
            if ad > bd:
                (i, j), (ad, bd), (an, bn) = (j, i), (bd, ad), (bn, an)
            if bd - ad < args.min_route_gap or an - bn < args.min_route_gap:
                continue
            # Best proposal balances clear selection margins, short trips and close spawns.
            score = min(bd - ad, an - bn) + 0.08 * (bd - ad + an - bn) - 0.10 * separation - 0.03 * (ad + bn)
            proposals.append((score, i, j, separation))
        for score, i, j, sep in sorted(proposals, reverse=True)[:12]:
            A, B = starts[i][2], starts[j][2]
            a_on, _ = plan(grid, blocked, A, goal)
            b_on, _ = plan(grid, blocked, B, goal)
            a_off, _ = plan(grid, normal, A, goal)
            b_off, _ = plan(grid, normal, B, goal)
            if not all((a_on, b_on, a_off, b_off)):
                continue
            lengths = [path_length(p) for p in (a_on, b_on, a_off, b_off)]
            if (lengths[0] + args.min_route_gap < lengths[1] and
                    lengths[3] + args.min_route_gap < lengths[2]):
                # Prefer a strong flip but not excessively long footage.
                exact_score = min(lengths[1] - lengths[0], lengths[2] - lengths[3]) - 0.08 * (lengths[0] + lengths[3]) - 0.15 * sep
                if exact_score > best_score:
                    best_score = exact_score
                    winner = (A, B, goal, lengths, [a_on, b_on, a_off, b_off], sep)
                    print(f'  VERIFIED! ON R1 {lengths[0]:.1f} < R2 {lengths[1]:.1f}; '
                          f'OFF R2 {lengths[3]:.1f} < R1 {lengths[2]:.1f}; separation {sep:.1f} m', flush=True)
        if winner is not None:
            break  # one confirmed pair is enough to make the recording
    if winner is None:
        print('No verified flip with these constraints. Try --max-goals 45 --max-separation 7.0 '
              '--min-route-gap 0.5; do not use unverified coordinates.')
        return 3
    A, B, goal, lengths, paths, sep = winner
    demo = ROOT / 'warehouse_sim/hazard_demo'
    env = demo / 'selected_two_robot_flip.env'
    env.write_text(
        '# Verified static A* route-length flip; inspect in Gazebo before recording.\n'
        f'R1_X={A[0]:.4f}\nR1_Y={A[1]:.4f}\n'
        f'R2_X={B[0]:.4f}\nR2_Y={B[1]:.4f}\n'
        f'GOAL_X={goal[0]:.4f}\nGOAL_Y={goal[1]:.4f}\n'
        f'R1_HAZARD_METERS={lengths[0]:.3f}\nR2_HAZARD_METERS={lengths[1]:.3f}\n'
        f'R1_BASELINE_METERS={lengths[2]:.3f}\nR2_BASELINE_METERS={lengths[3]:.3f}\n')
    print('\n=== VERIFIED STATIC A* SELECTION FLIP ===')
    print(f'Robot 1 spawn {A}; Robot 2 spawn {B}; separation {sep:.2f} m; goal {goal}')
    print(f'With your FOUR hazards: Robot 1 {lengths[0]:.2f}m, Robot 2 {lengths[1]:.2f}m -> choose Robot 1')
    print(f'Without hazards:       Robot 1 {lengths[2]:.2f}m, Robot 2 {lengths[3]:.2f}m -> choose Robot 2')
    print('Saved:', env)
    try:
        from warehouse_pathfinding.plan_offline import render, write_png
        out = demo / 'results'
        out.mkdir(exist_ok=True)
        for name, cost, zlist, path, start in (
            ('flip_hazards_robot1.png', blocked, zones, paths[0], A),
            ('flip_hazards_robot2.png', blocked, zones, paths[1], B),
            ('flip_baseline_robot1.png', normal, [], paths[2], A),
            ('flip_baseline_robot2.png', normal, [], paths[3], B),
        ):
            write_png(out / name, render(grid, cost, zlist, path, start, goal))
        print('Saved four route preview PNGs in', out)
    except Exception as exc:
        print('Optional route PNG rendering unavailable:', exc)
    print('IMPORTANT: Map-only paths do not model the other robot or live lidar obstacles.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
