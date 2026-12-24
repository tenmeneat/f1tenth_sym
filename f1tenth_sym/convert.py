"""ROS message contents -> plain JSON-ready values in the map frame. No ROS imports."""
import math
import struct
import zlib

import numpy as np

MARKER_TYPES = {0: 'arrow', 1: 'cube', 2: 'sphere', 3: 'cylinder', 4: 'line_strip',
                5: 'line_list', 6: 'cube_list', 7: 'sphere_list', 8: 'points',
                9: 'text', 10: 'mesh', 11: 'triangle_list'}


def num(v, digits=4):
    """JSON has no NaN/Infinity, so those become null."""
    return round(v, digits) if math.isfinite(v) else None


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """Pose b, given in frame a, expressed in a's parent frame."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def pose2d(pose):
    return (pose.position.x, pose.position.y, yaw_of(pose.orientation))


def pose_out(p):
    return [num(p[0]), num(p[1]), num(math.atan2(math.sin(p[2]), math.cos(p[2])))]


def points_out(frame, points):
    if not points:
        return []
    c, s = math.cos(frame[2]), math.sin(frame[2])
    return [[num(frame[0] + c * p.x - s * p.y, 3), num(frame[1] + s * p.x + c * p.y, 3)]
            for p in points]


def color_out(c):
    return [num(c.r, 3), num(c.g, 3), num(c.b, 3), num(c.a, 3)]


def scan_ranges_mm(ranges, range_min, range_max):
    """Ranges as integer millimetres; null where the beam has no valid return."""
    r = np.asarray(ranges, dtype=np.float64)
    # Some drivers send 0 for a beam without a return, even with range_min 0.
    ok = np.isfinite(r) & (r > 0.0) & (r >= range_min) & (r < range_max)
    mm = np.rint(np.where(ok, r, 0.0) * 1000).astype(int).tolist()
    return [v if good else None for v, good in zip(mm, ok.tolist())]


def place_points(frame, x, y, limit=2000):
    ok = np.isfinite(x) & np.isfinite(y)
    x, y = x[ok], y[ok]
    every = max(1, math.ceil(len(x) / limit))
    x, y = x[::every], y[::every]
    c, s = math.cos(frame[2]), math.sin(frame[2])
    return np.round(np.stack([frame[0] + c * x - s * y, frame[1] + s * x + c * y], 1),
                    3).tolist()


def wall_points(frame, grid):
    """Centres of the occupied cells of an occupancy grid."""
    info = grid.info
    cells = np.asarray(grid.data, dtype=np.int16).reshape(info.height, info.width)
    row, col = np.nonzero(cells >= 65)
    return place_points(compose(frame, pose2d(info.origin)), (col + 0.5) * info.resolution,
                        (row + 0.5) * info.resolution, limit=6000)


def scan_ranges(scan):
    """Ranges in metres, NaN where nothing came back."""
    r = np.asarray(scan.ranges, dtype=np.float64)
    return np.where((r > 0.0) & (r >= scan.range_min) & (r < scan.range_max), r, np.nan)


def scan_points(frame, scan):
    r = scan_ranges(scan)
    a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
    return place_points(frame, r * np.cos(a), r * np.sin(a))


def cloud_points(frame, cloud):
    at = {f.name: f.offset for f in cloud.fields if f.datatype == 7}  # FLOAT32
    if 'x' not in at or 'y' not in at:
        raise ValueError('the point cloud has no float x and y')
    kind = np.dtype({'names': ['x', 'y'], 'formats': ['>f4' if cloud.is_bigendian else '<f4'] * 2,
                     'offsets': [at['x'], at['y']], 'itemsize': cloud.point_step})
    n = cloud.width * cloud.height
    p = np.frombuffer(bytes(cloud.data), dtype=kind, count=n)
    return place_points(frame, p['x'].astype(float), p['y'].astype(float))


def grid_png(data, width, height):
    """Occupancy grid -> grayscale PNG, north (max y) up: free 255, unknown 205, occupied 0."""
    grid = np.asarray(data, dtype=np.int16).reshape(height, width)
    img = np.where(grid < 0, 205, 255 - np.clip(grid, 0, 100) * 255 // 100).astype(np.uint8)[::-1]
    raw = np.hstack([np.zeros((height, 1), np.uint8), img]).tobytes()

    def chunk(tag, body):
        return (struct.pack('>I', len(body)) + tag + body
                + struct.pack('>I', zlib.crc32(tag + body)))
    return (b'\x89PNG\r\n\x1a\n'
            + chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 0, 0, 0, 0))
            + chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))


def values_out(msg, limit=24):
    """Any message as {field path: value}, long lists as their length and first numbers."""
    out = {}

    def walk(v, path):
        if len(out) >= limit:
            return
        if hasattr(v, 'get_fields_and_field_types'):
            if path.endswith('orientation') or path.endswith('rotation'):
                out[path + ' (yaw)'] = num(yaw_of(v), 3)
                return
            for name in v.get_fields_and_field_types():
                walk(getattr(v, name), f'{path}.{name}' if path else name)
        elif isinstance(v, (bool, str)):
            out[path] = v if isinstance(v, bool) else v[:80]
        elif isinstance(v, (int, float, np.generic)):
            x = float(v)
            out[path] = (int(v) if x.is_integer() and isinstance(v, (int, np.integer))
                         else round(x, 4) if math.isfinite(x) else str(x))
        elif isinstance(v, (bytes, bytearray)):
            out[path] = f'{len(v)} bytes'
        else:
            first = list(v[:3])
            if first and hasattr(first[0], 'get_fields_and_field_types'):
                out[path] = f'{len(v)} items'
                walk(first[0], path + '[0]')
            else:
                shown = ', '.join(str(x)[:20] if isinstance(x, (str, bool))
                                  else str(round(float(x), 3)) for x in first)
                out[path] = shown if len(v) <= 3 else f'{len(v)}: {shown}, ...'
    walk(msg, '')
    return {k: v for k, v in out.items()
            if not k.startswith('header.stamp') and not k.endswith('covariance')}


class MarkerStore:
    """Applies ADD/DELETE/DELETEALL and lifetimes, like RViz does."""

    def __init__(self):
        self._items = {}

    def apply(self, marker, frame, now):
        key = (marker.ns, marker.id)
        if marker.action == 3:
            self._items.clear()
        elif marker.action == 2:
            self._items.pop(key, None)
        else:
            life = marker.lifetime.sec + marker.lifetime.nanosec * 1e-9
            self._items[key] = (now + life if life > 0 else math.inf, marker_out(marker, frame))

    def expire(self, now):
        """Returns True when something disappeared."""
        old = [k for k, (end, _) in self._items.items() if end <= now]
        for k in old:
            del self._items[k]
        return bool(old)

    def items(self):
        return [m for _, m in self._items.values()]


def marker_out(m, frame):
    pose = compose(frame, pose2d(m.pose))
    return {
        'ns': m.ns, 'id': m.id, 'shape': MARKER_TYPES.get(m.type, 'unknown'),
        'pose': pose_out(pose),
        'scale': [num(m.scale.x), num(m.scale.y), num(m.scale.z)],
        'color': color_out(m.color),
        'points': points_out(pose, m.points),
        'colors': [color_out(c) for c in m.colors],
        'text': m.text,
    }
