"""Loads maps in the ROS map_server format (yaml + image)."""
from dataclasses import dataclass
import math
import os

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
import yaml

SPAWN_CLEARANCE_M = 0.4


@dataclass
class GridMap:
    name: str
    resolution: float
    origin: tuple            # pose of the lower left corner (x, y, yaw)
    occupancy: np.ndarray    # int8, row 0 at the bottom: 0 free, 100 occupied, -1 unknown
    distance: np.ndarray     # metres to the closest wall, same layout
    start: tuple             # start pose from the yaml, or None

    @property
    def height(self):
        return self.occupancy.shape[0]

    @property
    def width(self):
        return self.occupancy.shape[1]

    def clearance(self, x, y):
        """Distance to the closest wall; negative outside the map."""
        dx, dy = x - self.origin[0], y - self.origin[1]
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        col = math.floor((c * dx + s * dy) / self.resolution)
        row = math.floor((-s * dx + c * dy) / self.resolution)
        if 0 <= row < self.height and 0 <= col < self.width:
            return float(self.distance[row, col])
        return -1.0

    def spawn_near(self, x, y, taken=(), circles=(), gap=1.5):
        """Closest spot to (x, y) that is clear of walls, `gap` away from the taken positions
        and outside the circles (x, y, radius)."""
        rows, cols = np.nonzero(self.distance >= SPAWN_CLEARANCE_M)
        lx, ly = (cols + 0.5) * self.resolution, (rows + 0.5) * self.resolution
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        px = self.origin[0] + c * lx - s * ly
        py = self.origin[1] + s * lx + c * ly
        ok = np.ones(len(px), dtype=bool)
        for tx, ty in taken:
            ok &= np.hypot(px - tx, py - ty) >= gap
        for tx, ty, radius in circles:
            ok &= np.hypot(px - tx, py - ty) >= radius
        if not ok.any():
            raise ValueError(f"no free space for a car in map '{self.name}'")
        px, py = px[ok], py[ok]
        i = np.argmin(np.hypot(px - x, py - y))
        return float(px[i]), float(py[i])


def list_maps(folder):
    """Names of all yaml files in folder whose image exists."""
    names = []
    for file in sorted(os.listdir(folder)):
        if not file.endswith(('.yaml', '.yml')):
            continue
        try:
            with open(os.path.join(folder, file)) as f:
                image = yaml.safe_load(f)['image']
            if os.path.isfile(os.path.join(folder, image)):
                names.append(os.path.splitext(file)[0])
        except (OSError, yaml.YAMLError, KeyError, TypeError):
            continue
    return names


def load_map(path):
    with open(path) as f:
        spec = yaml.safe_load(f)
    image = Image.open(os.path.join(os.path.dirname(path), spec['image'])).convert('L')
    pixels = np.asarray(image, dtype=np.uint8)[::-1]
    if spec.get('negate', 0):
        pixels = 255 - pixels
    p = (255.0 - pixels) / 255.0
    occupancy = np.full(pixels.shape, -1, dtype=np.int8)  # same rule as map_server
    occupancy[p > spec.get('occupied_thresh', 0.65)] = 100
    occupancy[p < spec.get('free_thresh', 0.196)] = 0
    resolution = float(spec['resolution'])
    start = spec.get('start_pose')
    return GridMap(
        name=os.path.splitext(os.path.basename(path))[0],
        resolution=resolution,
        origin=tuple(float(v) for v in spec['origin']),
        occupancy=occupancy,
        # The cells /map calls occupied, so a localization node and the physics see one map.
        distance=resolution * (distance_transform_edt(occupancy != 100) if (occupancy == 100).any()
                               else np.full(pixels.shape, 1e6)),
        start=None if start is None else tuple(float(v) for v in start),
    )
