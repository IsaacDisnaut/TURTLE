"""Correlative scan-to-map matcher (numpy/scipy, no ROS) used by scan_map_corrector_node.

The map is turned into a likelihood field: L(cell) = exp(-d^2 / (2 sigma^2)), d = distance
to the nearest occupied map cell. A pose is scored by the mean likelihood of the scan points
placed with that pose (1.0 = every point exactly on a wall). match() searches a window of
x/y/yaw offsets around the current estimate (coarse grid, then a finer grid around the best)
and returns the best pose with its score and the score of the current estimate.
"""
import math

import numpy as np
from scipy.ndimage import distance_transform_edt


class LikelihoodField:
    def __init__(self, occupancy, resolution, origin_x, origin_y, sigma=0.05,
                 occupied_threshold=65):
        """occupancy: 2D int array [row=y, col=x] in ROS OccupancyGrid units (-1, 0..100)."""
        occ = np.asarray(occupancy) >= occupied_threshold
        self.res = float(resolution)
        self.ox = float(origin_x)
        self.oy = float(origin_y)
        self.h, self.w = occ.shape
        if occ.any():
            dist = distance_transform_edt(~occ) * self.res
        else:
            dist = np.full(occ.shape, 1e3)
        self.field = np.exp(-(dist ** 2) / (2.0 * sigma ** 2))

    def score(self, px, py):
        cx = np.floor((px - self.ox) / self.res).astype(np.int64)
        cy = np.floor((py - self.oy) / self.res).astype(np.int64)
        ok = (cx >= 0) & (cx < self.w) & (cy >= 0) & (cy < self.h)
        if px.size == 0:
            return 0.0
        vals = np.zeros(px.shape)
        vals[ok] = self.field[cy[ok], cx[ok]]
        return float(vals.mean())


def scan_points(ranges, angle_min, angle_increment, min_range=0.12, max_range=3.5,
                max_points=180):
    """Scan -> (angles, ranges) of valid beams in the scanner frame, evenly subsampled."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(r.size)
    ok = np.isfinite(r) & (r >= min_range) & (r <= max_range)
    a, r = a[ok], r[ok]
    if r.size > max_points:
        idx = np.linspace(0, r.size - 1, max_points).astype(int)
        a, r = a[idx], r[idx]
    return a, r


def place(angles, ranges, x, y, yaw, sensor_offset=(0.0, 0.0)):
    """Scan points in map frame for a robot pose (x, y, yaw); sensor_offset in robot frame."""
    sx = x + math.cos(yaw) * sensor_offset[0] - math.sin(yaw) * sensor_offset[1]
    sy = y + math.sin(yaw) * sensor_offset[0] + math.cos(yaw) * sensor_offset[1]
    th = angles + yaw
    return sx + ranges * np.cos(th), sy + ranges * np.sin(th)


def match(field, angles, ranges, x, y, yaw, sensor_offset=(0.0, 0.0),
          lin_window=0.2, ang_window=math.radians(20.0), lin_step=0.025,
          ang_step=math.radians(1.0), prior_weight=0.05):
    """Return (best_x, best_y, best_yaw, best_score, current_score).

    prior_weight penalises big corrections: the search maximises
    score - prior_weight * ((d_xy / lin_window)^2 + (d_yaw / ang_window)^2), so among
    near-equal fits (e.g. along a featureless corridor) the smallest correction wins.
    best_score is the plain match score of the chosen pose.
    """
    current = field.score(*place(angles, ranges, x, y, yaw, sensor_offset))
    x0, y0, yaw0 = x, y, yaw

    def search(cx, cy, cyaw, lw, aw, ls, as_):
        best = (cx, cy, cyaw, -1e9, 0.0)
        dyaws = np.arange(-aw, aw + 1e-9, as_)
        offs = np.arange(-lw, lw + 1e-9, ls)
        for dyaw in dyaws:
            th = cyaw + dyaw
            px, py = place(angles, ranges, 0.0, 0.0, th, sensor_offset)
            # all x/y offsets at once: (n_off_x, n_off_y, n_points)
            gx = cx + offs[:, None, None] + px[None, None, :]
            gy = cy + offs[None, :, None] + py[None, None, :]
            cxi = np.floor((gx - field.ox) / field.res).astype(np.int64)
            cyi = np.floor((gy - field.oy) / field.res).astype(np.int64)
            ok = (cxi >= 0) & (cxi < field.w) & (cyi >= 0) & (cyi < field.h)
            vals = np.where(ok, field.field[np.clip(cyi, 0, field.h - 1),
                                            np.clip(cxi, 0, field.w - 1)], 0.0)
            s = vals.mean(axis=2)
            ddx = (cx + offs - x0)[:, None]
            ddy = (cy + offs - y0)[None, :]
            pen = prior_weight * ((ddx ** 2 + ddy ** 2) / lin_window ** 2 +
                                  ((th - yaw0) / ang_window) ** 2)
            obj = s - pen
            i, j = np.unravel_index(np.argmax(obj), obj.shape)
            if obj[i, j] > best[3]:
                best = (cx + offs[i], cy + offs[j], th, float(obj[i, j]), float(s[i, j]))
        return best

    best = search(x, y, yaw, lin_window, ang_window, 2 * lin_step, 2 * ang_step)
    best = search(best[0], best[1], best[2], 2 * lin_step, 2 * ang_step, lin_step / 2,
                  ang_step / 2)
    bx, by, byaw, _, bs = best
    return bx, by, byaw, bs, current
