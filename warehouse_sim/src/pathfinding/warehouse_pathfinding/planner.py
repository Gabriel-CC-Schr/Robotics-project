"""Grid planning: occupancy map -> cost grid -> A* path. No ROS imports, so
it can be tested and run offline (see plan_offline.py).

Cost grid rules
  * occupied map cells (>= occupied_threshold) are lethal
  * unknown cells (-1) are lethal unless unknown_is_free
  * blackout-zone cells are lethal
  * every lethal cell is grown by robot_radius (robot centre can't go closer)
  * cells within safety_margin beyond that get an extra cost, so paths keep
    to the middle of aisles instead of scraping racks
"""
import heapq
import math

import numpy as np

LETHAL = np.inf


class GridMap:
    """A 2D grid in the map frame. data[row, col]; row 0 is the LOWEST y
    (same convention as nav_msgs/OccupancyGrid)."""

    def __init__(self, data, resolution, origin_x, origin_y):
        self.data = data
        self.res = float(resolution)
        self.ox = float(origin_x)
        self.oy = float(origin_y)

    @property
    def shape(self):
        return self.data.shape

    def world_to_cell(self, x, y):
        return int(math.floor((y - self.oy) / self.res)), int(math.floor((x - self.ox) / self.res))

    def cell_to_world(self, r, c):
        return self.ox + (c + 0.5) * self.res, self.oy + (r + 0.5) * self.res

    def in_bounds(self, r, c):
        h, w = self.data.shape
        return 0 <= r < h and 0 <= c < w

    def cell_centres(self):
        h, w = self.data.shape
        xs = self.ox + (np.arange(w) + 0.5) * self.res
        ys = self.oy + (np.arange(h) + 0.5) * self.res
        return np.meshgrid(xs, ys)


def downsample_occupancy(occ, factor):
    """Max-pool an int8 occupancy array (-1 unknown, 0..100) by `factor`.
    A coarse cell is occupied if ANY fine cell is occupied (conservative);
    unknown only if ALL fine cells are unknown."""
    if factor <= 1:
        return occ
    h, w = occ.shape
    H, W = -(-h // factor), -(-w // factor)
    padded = np.full((H * factor, W * factor), -1, dtype=np.int16)
    padded[:h, :w] = occ
    blocks = padded.reshape(H, factor, W, factor).swapaxes(1, 2).reshape(H, W, -1)
    out = blocks.max(axis=2)                      # highest occupancy wins
    all_unknown = (blocks == -1).all(axis=2)
    out[all_unknown] = -1
    out[(~all_unknown) & (out < 0)] = 0
    return out.astype(np.int8)


def _disk_offsets(radius_cells):
    r = int(math.ceil(radius_cells))
    offs = []
    for dr in range(-r, r + 1):
        for dc in range(-r, r + 1):
            d = math.hypot(dr, dc)
            if d <= radius_cells:
                offs.append((d, dr, dc))
    offs.sort()
    return offs


def distance_to_lethal(lethal, max_cells):
    """Approximate distance (in cells) from each cell to the nearest lethal
    cell, capped at max_cells (cells farther away get +inf)."""
    h, w = lethal.shape
    dist = np.full((h, w), np.inf, dtype=np.float32)
    dist[lethal] = 0.0
    for d, dr, dc in _disk_offsets(max_cells):
        if d == 0:
            continue
        # shifted[r, c] = lethal[r - dr, c - dc]
        src = lethal[max(0, -dr):h - max(0, dr), max(0, -dc):w - max(0, dc)]
        dst = dist[max(0, dr):h - max(0, -dr), max(0, dc):w - max(0, -dc)]
        np.minimum(dst, np.where(src, d, np.inf), out=dst)
    return dist


def build_cost_grid(grid, zones=(), extra_obstacles=None, robot_radius=0.45,
                    safety_margin=0.6, margin_weight=4.0, occupied_threshold=50,
                    unknown_is_free=False):
    """Return (cost, lethal_static) arrays matching grid.shape.
    cost: 1.0 = free, >1 = near obstacles, inf = forbidden."""
    occ = grid.data
    lethal = occ >= occupied_threshold
    if not unknown_is_free:
        lethal |= occ < 0
    if zones:
        xs, ys = grid.cell_centres()
        for z in zones:
            lethal |= z.contains(xs, ys)
    if extra_obstacles is not None:
        lethal |= extra_obstacles
    r_cells = robot_radius / grid.res
    m_cells = (robot_radius + safety_margin) / grid.res
    dist = distance_to_lethal(lethal, m_cells)
    cost = np.ones(occ.shape, dtype=np.float32)
    near = dist <= m_cells
    frac = (m_cells - dist[near]) / max(m_cells - r_cells, 1e-6)
    cost[near] += margin_weight * np.clip(frac, 0.0, 1.0) ** 2
    cost[dist <= r_cells] = LETHAL
    return cost


def nearest_free(cost, r, c, max_cells):
    """Closest non-lethal cell to (r, c) within max_cells, or None."""
    h, w = cost.shape
    for _, dr, dc in _disk_offsets(max_cells):
        rr, cc = r + dr, c + dc
        if 0 <= rr < h and 0 <= cc < w and np.isfinite(cost[rr, cc]):
            return rr, cc
    return None


_MOVES = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
          (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)),
          (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]


def astar(cost, start, goal):
    """8-connected A* on a cost grid. start/goal: (row, col).
    Step cost = move length * mean(cost of the two cells).
    Diagonal moves may not cut the corner of a lethal cell.
    Returns a list of (row, col) from start to goal, or None."""
    h, w = cost.shape
    if not (np.isfinite(cost[start]) and np.isfinite(cost[goal])):
        return None
    cflat = cost.ravel()
    gr, gc = goal
    sidx = start[0] * w + start[1]
    gidx = gr * w + gc
    g = {sidx: 0.0}
    parent = {sidx: -1}
    closed = set()
    heap = [(math.hypot(start[0] - gr, start[1] - gc), sidx)]
    while heap:
        _, idx = heapq.heappop(heap)
        if idx in closed:
            continue
        if idx == gidx:
            path = []
            while idx != -1:
                path.append(divmod(idx, w))
                idx = parent[idx]
            return path[::-1]
        closed.add(idx)
        r, c = divmod(idx, w)
        base = g[idx]
        ccur = cflat[idx]
        for dr, dc, step in _MOVES:
            rr, cc = r + dr, c + dc
            if rr < 0 or rr >= h or cc < 0 or cc >= w:
                continue
            nidx = rr * w + cc
            cn = cflat[nidx]
            if cn == LETHAL or nidx in closed:
                continue
            if dr and dc and (cflat[r * w + cc] == LETHAL or cflat[rr * w + c] == LETHAL):
                continue
            ng = base + step * 0.5 * (ccur + cn)
            if ng < g.get(nidx, math.inf):
                g[nidx] = ng
                parent[nidx] = idx
                heapq.heappush(heap, (ng + math.hypot(rr - gr, cc - gc), nidx))
    return None


def simplify(path_cells, cost):
    """Drop cells that lie on a straight, equally cheap line (keeps corners).
    Keeps the path shape that A* chose; only reduces the point count."""
    if len(path_cells) < 3:
        return path_cells
    out = [path_cells[0]]
    for i in range(1, len(path_cells) - 1):
        a, b, c = out[-1], path_cells[i], path_cells[i + 1]
        d1 = (b[0] - a[0], b[1] - a[1])
        d2 = (c[0] - b[0], c[1] - b[1])
        n1 = (np.sign(d1[0]), np.sign(d1[1]))
        n2 = (np.sign(d2[0]), np.sign(d2[1]))
        if n1 != n2 or cost[b] > 1.0:
            out.append(b)
    out.append(path_cells[-1])
    return out


def path_length(points):
    return sum(math.hypot(x2 - x1, y2 - y1) for (x1, y1), (x2, y2) in zip(points, points[1:]))


def plan(grid, cost, start_xy, goal_xy, snap_radius=0.6):
    """Plan from start to goal (map-frame metres). Returns (points, message).
    points is a list of (x, y) or None on failure."""
    sr, sc = grid.world_to_cell(*start_xy)
    gr, gc = grid.world_to_cell(*goal_xy)
    if not grid.in_bounds(sr, sc):
        return None, 'start is outside the map'
    if not grid.in_bounds(gr, gc):
        return None, 'goal is outside the map'
    snap = snap_radius / grid.res
    if not np.isfinite(cost[sr, sc]):
        s = nearest_free(cost, sr, sc, snap)
        if s is None:
            return None, 'start is inside an obstacle or blackout zone'
        sr, sc = s
    if not np.isfinite(cost[gr, gc]):
        g = nearest_free(cost, gr, gc, snap)
        if g is None:
            return None, 'goal is inside an obstacle or blackout zone'
        gr, gc = g
    cells = astar(cost, (sr, sc), (gr, gc))
    if cells is None:
        return None, 'no path (blocked by obstacles or blackout zones)'
    cells = simplify(cells, cost)
    pts = [grid.cell_to_world(r, c) for r, c in cells]
    pts[0] = tuple(start_xy)
    pts[-1] = grid.cell_to_world(gr, gc) if (gr, gc) != grid.world_to_cell(*goal_xy) \
        else tuple(goal_xy)
    return pts, 'ok'


def densify(points, step):
    """Resample a polyline so consecutive points are at most `step` apart."""
    if len(points) < 2:
        return list(points)
    out = [points[0]]
    for (x1, y1), (x2, y2) in zip(points, points[1:]):
        n = max(1, int(math.ceil(math.hypot(x2 - x1, y2 - y1) / step)))
        for k in range(1, n + 1):
            t = k / n
            out.append((x1 + t * (x2 - x1), y1 + t * (y2 - y1)))
    return out
