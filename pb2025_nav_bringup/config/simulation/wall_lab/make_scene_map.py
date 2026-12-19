#!/usr/bin/env python3
"""Generate a trinary prebuilt occupancy map from a wall_lab scene's wall boxes."""
import argparse
from pathlib import Path

import numpy as np
import yaml

from scene import World


def build_map(scene, prefix, resolution=0.05, margin=0.5):
    world = World(scene, Path(f'/tmp/{scene}_map_world.sdf'))
    boxes = [b for b in world.boxes]
    min_x = min(b[0] for b in boxes) - margin
    min_y = min(b[1] for b in boxes) - margin
    max_x = max(b[2] for b in boxes) + margin
    max_y = max(b[3] for b in boxes) + margin
    width = int(np.ceil((max_x - min_x) / resolution))
    height = int(np.ceil((max_y - min_y) / resolution))
    xs = min_x + (np.arange(width) + 0.5) * resolution
    ys = min_y + (np.arange(height) + 0.5) * resolution
    grid_x, grid_y = np.meshgrid(xs, ys)
    occupied = np.zeros((height, width), dtype=bool)
    for x0, y0, x1, y1 in boxes:
        occupied |= ((grid_x >= x0) & (grid_x <= x1) &
                     (grid_y >= y0) & (grid_y <= y1))
    inside = ((grid_x >= min(b[0] for b in boxes)) &
              (grid_x <= max(b[2] for b in boxes)) &
              (grid_y >= min(b[1] for b in boxes)) &
              (grid_y <= max(b[3] for b in boxes)))
    bottom_up = np.full((height, width), 205, dtype=np.uint8)
    bottom_up[inside] = 254
    bottom_up[occupied] = 0
    image = np.flipud(bottom_up)
    prefix = Path(prefix)
    prefix.parent.mkdir(parents=True, exist_ok=True)
    with open(prefix.with_suffix('.pgm'), 'wb') as stream:
        stream.write(f'P5\n{width} {height}\n255\n'.encode())
        stream.write(image.tobytes())
    prefix.with_suffix('.yaml').write_text(yaml.safe_dump(dict(
        image=prefix.with_suffix('.pgm').name, mode='trinary',
        resolution=resolution, origin=[float(min_x), float(min_y), 0.0],
        negate=0, occupied_thresh=0.65, free_thresh=0.25), sort_keys=False))
    print(f'{prefix}.yaml: {width}x{height} origin=({min_x:.2f},{min_y:.2f})')
    return world


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('scene')
    parser.add_argument('prefix')
    args = parser.parse_args()
    build_map(args.scene, args.prefix)


if __name__ == '__main__':
    main()
