"""LiDAR + camera (YOLO) fusion: name the obstacles the robot sees ahead.

Pure numpy, no ROS, so it can be unit tested.

Pipeline (one LaserScan + the latest YOLO detections):
  1. scan -> 2D points, split into clusters at range/gap jumps   (cluster_scan)
  2. each cluster -> robot frame (in-path test) and camera frame
  3. camera-frame points -> image column u with the pinhole model
       u = cx - fx * y_cam / x_cam        (x_cam forward, y_cam left)
     so a cluster covers the image columns [u_min, u_max]
  4. each YOLO box [u0, u1] is given to the NEAREST cluster that it covers well
     enough (the front object hides what is behind it inside the same box)
  5. clusters with no box get a geometric label: 'wall' (long) or 'unknown'

Only the horizontal image axis is used, because a 2D LiDAR has no height information.
"""

from dataclasses import dataclass, field
import math

import numpy as np


@dataclass
class Detection:
    label: str
    score: float
    u_min: float
    u_max: float


@dataclass
class Cluster:
    points: np.ndarray                 # (N, 2) in the robot (base) frame
    u_min: float = math.nan            # image column span, nan if not in view
    u_max: float = math.nan
    in_view: bool = False
    label: str = 'unknown'
    score: float = 0.0
    source: str = 'lidar'              # 'camera' (YOLO) | 'lidar' (geometric) | 'memory'
    track_id: int = -1
    extras: dict = field(default_factory=dict)

    @property
    def centroid(self):
        return self.points.mean(axis=0)

    @property
    def distance(self):
        """Distance from the robot origin to the closest point of the cluster."""
        return float(np.min(np.hypot(self.points[:, 0], self.points[:, 1])))

    @property
    def bearing(self):
        c = self.centroid
        return float(math.atan2(c[1], c[0]))

    @property
    def extent(self):
        """Largest dimension of the cluster (first to last point)."""
        return float(np.hypot(*(self.points[-1] - self.points[0])))


# --------------------------------------------------------------------- geometry
def scan_to_points(ranges, angle_min, angle_increment, range_min, range_max):
    """Valid scan beams -> (points (N, 2) in the scan frame, beam indices (N,))."""
    r = np.asarray(ranges, dtype=float)
    idx = np.nonzero(np.isfinite(r) & (r >= range_min) & (r <= range_max))[0]
    a = angle_min + idx * angle_increment
    pts = np.column_stack((r[idx] * np.cos(a), r[idx] * np.sin(a)))
    return pts, idx


def transform_2d(points, tx, ty, yaw):
    """Apply the planar transform (tx, ty, yaw): child-frame points -> parent frame."""
    c, s = math.cos(yaw), math.sin(yaw)
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    return np.column_stack((c * pts[:, 0] - s * pts[:, 1] + tx,
                            s * pts[:, 0] + c * pts[:, 1] + ty))


def cluster_scan(points, beam_idx, n_beams, gap=0.15, min_points=3, max_beam_skip=3):
    """Split scan-ordered points into clusters.

    A new cluster starts where consecutive points are more than `gap` metres apart or
    more than `max_beam_skip` beams apart. The first and last clusters are merged when
    they touch across the +-pi seam (a full 360 deg scan). Returns index arrays into
    `points`, each in scan order.
    """
    n = len(points)
    if n == 0:
        return []
    jumps = np.hypot(*np.diff(points, axis=0).T) > gap
    jumps |= np.diff(beam_idx) > max_beam_skip
    starts = np.concatenate(([0], np.nonzero(jumps)[0] + 1))
    ends = np.concatenate((starts[1:], [n]))
    groups = [np.arange(s, e) for s, e in zip(starts, ends)]

    if len(groups) > 1:
        wrap_beams = (beam_idx[0] + n_beams) - beam_idx[-1]
        if (wrap_beams <= max_beam_skip
                and np.hypot(*(points[0] - points[-1])) <= gap):
            groups[0] = np.concatenate((groups[-1], groups[0]))
            groups.pop()
    return [g for g in groups if len(g) >= min_points]


def project_columns(points_cam, fx, cx, min_depth=0.05):
    """Camera-frame points (x forward, y left) -> image columns u; nan behind the camera."""
    x, y = points_cam[:, 0], points_cam[:, 1]
    u = np.full(len(points_cam), np.nan)
    ok = x > min_depth
    u[ok] = cx - fx * y[ok] / x[ok]
    return u


def fx_from_hfov(hfov_rad, width):
    return (width / 2.0) / math.tan(hfov_rad / 2.0)


def in_path(cluster, half_width, max_range):
    """True if any point lies inside the rectangle the robot drives through."""
    p = cluster.points
    return bool(np.any((p[:, 0] > 0.0) & (p[:, 0] <= max_range)
                       & (np.abs(p[:, 1]) <= half_width)))


# ----------------------------------------------------------------------- fusion
def set_image_span(cluster, points_cam, fx, cx, width):
    u = project_columns(points_cam, fx, cx)
    u = u[np.isfinite(u)]
    u = u[(u >= 0.0) & (u <= width)]
    if len(u) == 0:
        cluster.in_view = False
        cluster.u_min = cluster.u_max = math.nan
        return
    cluster.in_view = True
    cluster.u_min, cluster.u_max = float(u.min()), float(u.max())


def coverage(cluster, det, min_span_px=4.0):
    """Fraction of the cluster's image span that lies inside the detection box."""
    if not cluster.in_view:
        return 0.0
    lo, hi = cluster.u_min, cluster.u_max
    if hi - lo < min_span_px:                      # very thin cluster: widen a little
        mid = 0.5 * (lo + hi)
        lo, hi = mid - min_span_px / 2, mid + min_span_px / 2
    inter = min(hi, det.u_max) - max(lo, det.u_min)
    return max(0.0, inter) / (hi - lo)


def assign_labels(clusters, detections, min_coverage=0.5, wall_min_extent=0.8,
                  same_object_depth=0.4):
    """Label clusters in place: YOLO box -> nearest well-covered cluster(s), else geometry.

    Besides the nearest covered cluster, every other covered cluster less than
    same_object_depth behind it gets the same label: one object often shows up as several
    LiDAR clusters (a person's two legs, chair legs). Things further behind (the wall
    behind a person) stay unlabelled.
    """
    for det in sorted(detections, key=lambda d: -d.score):
        candidates = [c for c in clusters
                      if c.source != 'camera' and coverage(c, det) >= min_coverage]
        if not candidates:
            continue
        nearest = min(c.distance for c in candidates)
        for c in candidates:
            if c.distance - nearest <= same_object_depth:
                c.label, c.score, c.source = det.label, float(det.score), 'camera'
    for c in clusters:
        if c.source != 'camera':
            c.label = 'wall' if c.extent >= wall_min_extent else 'unknown'
            c.score, c.source = 0.0, 'lidar'
    return clusters


class LabelMemory:
    """Keeps a camera label on a LiDAR cluster after YOLO loses it.

    YOLO misses frames, runs slower than the LiDAR and only sees the camera's field of view.
    Close up it often cannot recognise the object at all (a person becomes two legs), so:
      * normal classes keep their label hold_time s after the last camera sighting
      * sticky_classes (person) keep it as long as the LiDAR keeps tracking the cluster,
        up to sticky_max_time s after the last camera sighting (only clusters up to
        sticky_max_extent wide: a wall that takes over the track is not a person)
      * a new small cluster (<= inherit_max_extent) that appears within inherit_radius of a
        sticky track inherits its label (a walking person's legs split and merge)
    Clusters are matched to tracks by centroid distance in a fixed frame (to_fixed =
    (tx, ty, yaw) robot -> odom), so turning the robot does not break the tracks.
    """

    def __init__(self, match_radius=0.35, hold_time=1.5, sticky_classes=(),
                 sticky_max_time=60.0, inherit_radius=0.5, inherit_max_extent=0.3,
                 sticky_max_extent=0.6):
        self.match_radius = match_radius
        self.hold_time = hold_time
        self.sticky = set(sticky_classes)
        self.sticky_max_time = sticky_max_time
        self.inherit_radius = inherit_radius
        self.inherit_max_extent = inherit_max_extent
        self.sticky_max_extent = sticky_max_extent
        self.tracks = {}          # id -> dict(centroid, label, score, t_label, t_seen)
        self._next_id = 0

    def _hold(self, label):
        return self.sticky_max_time if label in self.sticky else self.hold_time

    def update(self, clusters, now, to_fixed=None):
        used = set()
        for c in sorted(clusters, key=lambda c: c.distance):
            cen = c.centroid
            if to_fixed is not None:
                cen = transform_2d(cen, *to_fixed)[0]
            best, best_d = None, self.match_radius
            for tid, tr in self.tracks.items():
                d = float(np.hypot(*(tr['centroid'] - cen)))
                if tid not in used and d < best_d:
                    best, best_d = tid, d
            if best is None:
                tr = {'centroid': cen, 'label': None, 'score': 0.0, 't_label': -math.inf}
                # inherit from a nearby sticky track (leg split off a tracked person)
                parent, parent_d = None, self.inherit_radius
                for other in (self.tracks.values() if c.extent <= self.inherit_max_extent
                              else ()):        # only small clusters (legs), never a wall
                    d = float(np.hypot(*(other['centroid'] - cen)))
                    if (other['label'] in self.sticky and d < parent_d
                            and now - other['t_label'] <= self.sticky_max_time):
                        parent, parent_d = other, d
                if parent is not None:
                    tr.update(label=parent['label'], score=parent['score'],
                              t_label=parent['t_label'])
                best = self._next_id
                self._next_id += 1
                self.tracks[best] = tr
            used.add(best)
            tr = self.tracks[best]
            tr['centroid'] = cen
            tr['t_seen'] = now
            c.track_id = best
            if c.source == 'camera':
                tr.update(label=c.label, score=c.score, t_label=now)
            elif tr['label'] is not None and now - tr['t_label'] <= self._hold(tr['label']):
                if tr['label'] in self.sticky and c.extent > self.sticky_max_extent:
                    continue        # a wall took this track's place: do not call it a person
                c.label, c.score, c.source = tr['label'], tr['score'], 'memory'

        # forget tracks the LiDAR has not seen recently
        for tid in [t for t, tr in self.tracks.items()
                    if now - tr.get('t_seen', now) > self.hold_time]:
            del self.tracks[tid]
        return clusters


def nearest_in_path(clusters, half_width, max_range):
    ahead = [c for c in clusters if in_path(c, half_width, max_range)]
    return min(ahead, key=lambda c: c.distance) if ahead else None


def cluster_to_dict(c, ahead=False):
    cen = c.centroid
    return {
        'label': c.label,
        'confidence': round(c.score, 3),
        'source': c.source,
        'distance': round(c.distance, 3),
        'bearing_deg': round(math.degrees(c.bearing), 1),
        'x': round(float(cen[0]), 3),
        'y': round(float(cen[1]), 3),
        'extent': round(c.extent, 3),
        'in_view': c.in_view,
        'in_path': ahead,
        'track_id': c.track_id,
    }


# ------------------------------------------------- pass-through (drive through) classes
def pass_through_points(clusters, classes, max_extent):
    """Points of the clusters Nav2 should ignore (e.g. a bottle): camera-labelled, small."""
    pts = [c.points for c in clusters
           if c.label in classes and c.source in ('camera', 'memory')
           and c.extent <= max_extent]
    return np.vstack(pts) if pts else np.zeros((0, 2))


def beams_near(points, valid, targets, radius):
    """Boolean mask: valid beam points within `radius` of any target point."""
    mask = np.zeros(len(points), dtype=bool)
    if len(targets) == 0:
        return mask
    d = np.min(np.hypot(points[:, None, 0] - targets[None, :, 0],
                        points[:, None, 1] - targets[None, :, 1]), axis=1)
    mask[valid] = d[valid] <= radius
    return mask


def remove_beams(ranges, mask, range_min, range_max, clear_range, margin=0.15):
    """Replace masked beams with what is behind the removed object.

    Each run of masked beams gets the farther of its two valid neighbour beams (the
    background, e.g. the wall behind a bottle), at least `margin` behind the removed
    object. Without valid neighbours it gets `clear_range`: pick it between the costmap's
    obstacle_max_range and raytrace_max_range so the beam clears the cells but marks nothing.
    """
    r = np.array(ranges, dtype=float)
    n = len(r)
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    out = r.copy()
    i = 0
    while i < n:
        if not mask[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and mask[j + 1]:
            j += 1
        neigh = [r[k % n] for k in (i - 1, j + 1) if ok[k % n] and not mask[k % n]]
        removed = r[i:j + 1][ok[i:j + 1]]
        fill = max(neigh) if neigh else clear_range
        if len(removed):
            fill = max(fill, float(removed.max()) + margin)
        out[i:j + 1] = min(fill, range_max) if neigh else clear_range
        i = j + 1
    return out
