"""Load a map_server style map (YAML + PGM) without ROS, for offline use."""
import os
import re

import numpy as np
import yaml

from .planner import GridMap


def load_map_yaml(path):
    with open(path) as f:
        meta = yaml.safe_load(f)
    image = meta['image']
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(os.path.abspath(path)), image)
    with open(image, 'rb') as image_file:
        raw = image_file.read()
    m = re.match(rb'P5\s+(?:#[^\n]*\n\s*)*(\d+)\s+(?:#[^\n]*\n\s*)*(\d+)\s+(?:#[^\n]*\n\s*)*(\d+)\s', raw)
    if not m:
        raise ValueError(f'{image}: only binary PGM (P5) maps are supported')
    w, h, maxval = map(int, m.groups())
    px = np.frombuffer(raw[m.end():m.end() + w * h], dtype=np.uint8).reshape(h, w)
    px = np.flipud(px).astype(np.float32)          # row 0 = lowest y
    if meta.get('negate', 0):
        px = maxval - px
    p_occ = (maxval - px) / maxval                  # map_server convention
    occ = np.zeros((h, w), dtype=np.int8)
    occ[p_occ > meta.get('occupied_thresh', 0.65)] = 100
    unknown = (p_occ >= meta.get('free_thresh', 0.25)) & (p_occ <= meta.get('occupied_thresh', 0.65))
    occ[unknown] = -1
    ox, oy = meta['origin'][0], meta['origin'][1]
    return GridMap(occ, meta['resolution'], ox, oy)
