#!/usr/bin/env python3
"""Convert a Nav2 black=occupied PGM mask to Santosh blackout-zone rectangles.

Uses the mask YAML origin and resolution, so a rotated / shifted mask is
handled correctly as long as its YAML describes the final placement.
Does not touch the input mask or original zones file.
"""
import argparse
from collections import Counter
from pathlib import Path
import sys

import numpy as np
import yaml


def read_pgm(path):
    with open(path, 'rb') as f:
        def token():
            word = bytearray()
            while True:
                b = f.read(1)
                if not b:
                    raise ValueError('Unexpected end of PGM header')
                if b == b'#':
                    f.readline()
                    continue
                if not b.isspace():
                    word.extend(b)
                    break
            while True:
                b = f.read(1)
                if not b or b.isspace():
                    break
                word.extend(b)
            return bytes(word)

        magic = token()
        if magic not in (b'P2', b'P5'):
            raise ValueError(f'Unsupported PGM magic {magic!r}; expected P2/P5')
        width, height, maxval = int(token()), int(token()), int(token())
        if maxval < 1 or maxval > 65535:
            raise ValueError(f'Unsupported maxval {maxval}')
        if magic == b'P5':
            dt = '>u2' if maxval > 255 else 'u1'
            needed = width * height * (2 if maxval > 255 else 1)
            blob = f.read(needed)
            if len(blob) != needed:
                raise ValueError('PGM data truncated')
            a = np.frombuffer(blob, dtype=dt).reshape(height, width)
        else:
            a = np.fromiter((int(token()) for _ in range(width * height)),
                            dtype=np.uint16, count=width * height).reshape(height, width)
        return a, maxval


def rectangle_runs(bits):
    """Lossless rectangle decomposition of the marked cells."""
    live = {}
    rectangles = []
    for y in range(bits.shape[0]):
        xs = np.flatnonzero(bits[y])
        if len(xs) == 0:
            runs = []
        else:
            cuts = np.flatnonzero(np.diff(xs) > 1) + 1
            parts = np.split(xs, cuts)
            runs = [(int(p[0]), int(p[-1]) + 1) for p in parts]
        cur = set(runs)
        for run, start_y in live.items():
            if run not in cur:
                rectangles.append((run[0], run[1], start_y, y))
        live = {run: live.get(run, y) for run in runs}
    for run, start_y in live.items():
        rectangles.append((run[0], run[1], start_y, bits.shape[0]))
    return rectangles


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--mask', required=True, help='Nav2 keepout YAML (NOT bare PGM)')
    p.add_argument('--out', required=True, help='Destination blackout zones YAML')
    p.add_argument('--world', default='clearpath')
    p.add_argument('--force', action='store_true', help='Overwrite ONLY --out')
    a = p.parse_args()
    source = Path(a.mask).resolve()
    dest = Path(a.out).resolve()
    if dest.exists() and not a.force:
        p.error(f'{dest} already exists; choose a new --out or explicitly pass --force')
    with source.open() as f:
        cfg = yaml.safe_load(f) or {}
    img = (source.parent / cfg['image']).resolve()
    pixels, maxval = read_pgm(img)
    res = float(cfg['resolution'])
    ox, oy, theta = (float(n) for n in cfg['origin'])
    if res <= 0 or abs(theta) > 1e-8:
        p.error('Expected resolution > 0 and mask origin yaw=0; cannot safely convert')
    if int(cfg.get('negate', 0)) != 0:
        p.error('Mask has negate != 0; review occupancy convention first')
    occ_threshold = float(cfg.get('occupied_thresh', 0.65))
    if not 0 < occ_threshold < 1:
        p.error('Unexpected occupied_thresh; inspect mask configuration')
    # MapServer uses dark pixels as occupied when negate=0.
    occupied = (1.0 - pixels.astype(float) / maxval) > occ_threshold
    occupied = np.flipud(occupied)   # PGM first row = largest map Y
    rects = rectangle_runs(occupied)
    if not rects:
        p.error('No occupied (dark) mask cells found; check the input PGM')
    if len(rects) > 2500:
        p.error(f'{len(rects)} rectangles: too complex for YAML zones; inspect mask first')
    zones = []
    for i, (x0, x1, y0, y1) in enumerate(rects, 1):
        zones.append({
            'name': f'original_keepout_{i:03d}',
            'type': 'rect',
            'center': [round(ox + (x0 + x1) * res / 2, 5),
                       round(oy + (y0 + y1) * res / 2, 5)],
            'size': [round((x1 - x0) * res, 5), round((y1 - y0) * res, 5)],
        })
    dest.parent.mkdir(parents=True, exist_ok=True)
    with dest.open('w') as f:
        yaml.safe_dump({a.world: zones}, f, sort_keys=False)
    iy, ix = np.where(occupied)
    print(f'Mask: {source} -> {img}')
    print(f'  Grid {pixels.shape[1]}x{pixels.shape[0]} @ {res:g} m; dark occupied cells {len(ix):,}')
    print(f'  Pixel sample: {Counter(pixels.ravel().tolist()).most_common(6)}')
    print(f'  Hazard extents: X=[{ox + ix.min() * res:.2f}, {ox + (ix.max()+1)*res:.2f}] '
          f'Y=[{oy + iy.min()*res:.2f}, {oy + (iy.max()+1)*res:.2f}]')
    print(f'  Saved {len(zones)} exact rectangular zones for {a.world} in {dest}')
    print('NOTE: Check alignment with your clean warehouse map in offline PNGs before Gazebo.')


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, KeyError) as e:
        print(f'ERROR: {e}', file=sys.stderr)
        raise SystemExit(2)
