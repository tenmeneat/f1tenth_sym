"""2D LiDAR and body collisions against the map and other cars.

get_blocked_view_indices, get_trmtx and get_vertices are taken from f1tenth_gym
(https://github.com/f1tenth/f1tenth_gym, commit bdaec14); ray_cast is rewritten without
allocations, with the same result. The rest is new.
MIT License, Copyright (c) 2020 Joseph Auckley, Matthew O'Kelly, Aman Sinha, Hongrui Zheng.
See LICENSE.f1tenth_gym.
"""
from numba import njit
import numpy as np


@njit(cache=True)
def trace_ray(x, y, c, s, distance, max_range):
    """Exact distance from (x, y) to the first wall cell along (c, s); all in cells.

    `distance` is the distance between cell centres, so any point of a cell is at least
    distance - sqrt(2) away from a wall. That much is skipped at once; close to walls the
    ray goes cell by cell. f1tenth_gym jumps by the full distance, which can cross a thin wall.
    """
    height, width = distance.shape
    t = 0.0
    while t < max_range:
        px, py = x + t * c, y + t * s
        i, j = int(np.floor(px)), int(np.floor(py))
        if i < 0 or j < 0 or i >= width or j >= height:
            return max_range
        d = distance[j, i]
        if d == 0.0:
            return t
        if d > 2.5:
            t += d - 1.4143
            continue
        tx = (i + 1 - px) / c if c > 1e-12 else (i - px) / c if c < -1e-12 else np.inf
        ty = (j + 1 - py) / s if s > 1e-12 else (j - py) / s if s < -1e-12 else np.inf
        t += min(tx, ty) + 1e-7
    return max_range


@njit(cache=True)
def get_scan(pose, angles, origin, resolution, distance, max_range):
    """Range in metres per beam. pose is the LiDAR in the map frame, origin the map's pose."""
    c, s = np.cos(origin[2]), np.sin(origin[2])
    dx, dy = pose[0] - origin[0], pose[1] - origin[1]
    x, y = (c * dx + s * dy) / resolution, (-s * dx + c * dy) / resolution
    scan = np.empty(len(angles))
    for i in range(len(angles)):
        a = pose[2] + angles[i] - origin[2]
        scan[i] = resolution * trace_ray(x, y, np.cos(a), np.sin(a), distance,
                                         max_range / resolution)
    return scan


@njit(cache=True)
def touches_wall(vertices, origin, resolution, distance):
    """True if the outline of the body crosses a wall cell or leaves the map."""
    height, width = distance.shape
    c, s = np.cos(origin[2]), np.sin(origin[2])
    for k in range(4):
        ax, ay = vertices[k, 0] - origin[0], vertices[k, 1] - origin[1]
        bx, by = vertices[(k + 1) % 4, 0] - origin[0], vertices[(k + 1) % 4, 1] - origin[1]
        n = int(np.ceil(np.hypot(bx - ax, by - ay) / 0.01))
        for q in range(n):
            x, y = ax + (bx - ax) * q / n, ay + (by - ay) * q / n
            i = int(np.floor((c * x + s * y) / resolution))
            j = int(np.floor((-s * x + c * y) / resolution))
            if i < 0 or j < 0 or i >= width or j >= height or distance[j, i] == 0.0:
                return True
    return False


@njit(cache=True)
def bodies_overlap(a, b):
    """Separating axis test for two rectangles given by their corners in order."""
    for p in (a, b):
        for k in range(2):
            nx, ny = p[k + 1, 0] - p[k, 0], p[k + 1, 1] - p[k, 1]
            pa, pb = a[:, 0] * nx + a[:, 1] * ny, b[:, 0] * nx + b[:, 1] * ny
            if pa.max() < pb.min() or pb.max() < pa.min():
                return False
    return True


@njit(cache=True)
def get_blocked_view_indices(pose, vertices, scan_angles):
    """
    Get the indices of the start and end of blocked fov in scans by another vehicle

    Args:
        pose (np.ndarray(3, )): pose of the scanning vehicle
        vertices (np.ndarray(4, 2)): four vertices of a vehicle pose
        scan_angles (np.ndarray(num_beams, )): corresponding beam angles
    """
    # find four vectors formed by pose and 4 vertices:
    vecs = vertices - pose[:2]
    vec_sq = np.square(vecs)
    norms = np.sqrt(vec_sq[:, 0] + vec_sq[:, 1])
    unit_vecs = vecs / norms.reshape(norms.shape[0], 1)

    # find angles between all four and pose vector
    ego_x_vec = np.array([[np.cos(pose[2])], [np.sin(pose[2])]])

    angles_with_x = np.empty((4,))
    for i in range(4):
        angle = np.arctan2(ego_x_vec[1], ego_x_vec[0]) - np.arctan2(
            unit_vecs[i, 1], unit_vecs[i, 0]
        )
        if angle > np.pi:
            angle = angle - 2 * np.pi
        elif angle < -np.pi:
            angle = angle + 2 * np.pi
        angles_with_x[i] = -angle[0]

    ind1 = int(np.argmin(np.abs(scan_angles - angles_with_x[0])))
    ind2 = int(np.argmin(np.abs(scan_angles - angles_with_x[1])))
    ind3 = int(np.argmin(np.abs(scan_angles - angles_with_x[2])))
    ind4 = int(np.argmin(np.abs(scan_angles - angles_with_x[3])))
    inds = [ind1, ind2, ind3, ind4]
    return min(inds), max(inds)


@njit(cache=True)
def get_trmtx(pose):
    """
    Get transformation matrix of vehicle frame -> global frame

    Args:
        pose (np.ndarray (3, )): current pose of the vehicle

    return:
        H (np.ndarray (4, 4)): transformation matrix
    """
    x = pose[0]
    y = pose[1]
    th = pose[2]
    cos = np.cos(th)
    sin = np.sin(th)
    H = np.array(
        [
            [cos, -sin, 0.0, x],
            [sin, cos, 0.0, y],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )
    return H


@njit(cache=True)
def get_vertices(pose, length, width):
    """
    Utility function to return vertices of the car body given pose and size

    Args:
        pose (np.ndarray, (3, )): current world coordinate pose of the vehicle
        length (float): car length
        width (float): car width

    Returns:
        vertices (np.ndarray, (4, 2)): corner vertices of the vehicle body
    """
    H = get_trmtx(pose)
    rl = H.dot(np.asarray([[-length / 2], [width / 2], [0.0], [1.0]])).flatten()
    rr = H.dot(np.asarray([[-length / 2], [-width / 2], [0.0], [1.0]])).flatten()
    fl = H.dot(np.asarray([[length / 2], [width / 2], [0.0], [1.0]])).flatten()
    fr = H.dot(np.asarray([[length / 2], [-width / 2], [0.0], [1.0]])).flatten()
    rl = rl / rl[3]
    rr = rr / rr[3]
    fl = fl / fl[3]
    fr = fr / fr[3]
    vertices = np.asarray(
        [[rl[0], rl[1]], [rr[0], rr[1]], [fr[0], fr[1]], [fl[0], fl[1]]]
    )
    return vertices


@njit(cache=True)
def ray_cast(pose, scan, scan_angles, vertices):
    """Shorten the beams of scan, in place, that hit the car body given by vertices."""
    ox, oy = pose[0], pose[1]
    low, high = np.inf, -np.inf
    for j in range(4):
        a = np.arctan2(vertices[j, 1] - oy, vertices[j, 0] - ox) - pose[2]
        a = (a + np.pi) % (2 * np.pi) - np.pi
        low, high = min(low, a), max(high, a)
    if high - low > np.pi:  # behind the LiDAR, across the direction where angles wrap
        first, last = 0, len(scan) - 1
    else:
        first, last = get_blocked_view_indices(pose, vertices, scan_angles)
    for i in range(first, last + 1):
        angle = pose[2] + scan_angles[i]
        nx, ny = np.cos(angle + np.pi / 2.0), np.sin(angle + np.pi / 2.0)
        for j in range(4):
            ax, ay = vertices[j, 0], vertices[j, 1]
            ex, ey = vertices[(j + 1) % 4, 0] - ax, vertices[(j + 1) % 4, 1] - ay
            denom = ex * nx + ey * ny
            if denom == 0.0:
                continue  # parallel to this edge; the beam meets a neighbouring edge
            wx, wy = ox - ax, oy - ay
            dist = (ex * wy - ey * wx) / denom
            along = (wx * nx + wy * ny) / denom
            if dist >= 0.0 and 0.0 <= along <= 1.0 and dist < scan[i]:
                scan[i] = dist
    return scan
