"""Lidar noise filter (pure Python, no ROS) used by scan_filter_node.

Steps, per scan:
  1. range check: readings outside [min_range, max_range] or non-finite -> inf (no return)
  2. speckle filter: a reading is kept if at least `min_neighbors` of the beams within
     `window` beams either side hit a point within `neighbor_distance` [m] of it, OR the
     previous scan had a return within `neighbor_distance` within `window` beams.
     Isolated one-scan returns (dust, reflections, edge noise) are removed; real objects
     either cover several beams or persist between scans (a small object far away may be
     a single beam, it is kept from its second scan on).
  3. optional temporal filter: a reading is kept only if the same beam also saw a point within
     `temporal_tolerance` [m] in at least `temporal_min_hits` of the last `temporal_window`
     scans. Removes flickering returns; off by default (window 1) because it lags while turning.
"""
import math
from collections import deque

INF = float('inf')


def range_check(ranges, min_range, max_range):
    return [r if (math.isfinite(r) and min_range <= r <= max_range) else INF for r in ranges]


def point_distance(r1, r2, dtheta):
    """Distance between two polar points with the same origin."""
    return math.sqrt(max(0.0, r1 * r1 + r2 * r2 - 2.0 * r1 * r2 * math.cos(dtheta)))


def speckle_filter(ranges, angle_increment, window=3, neighbor_distance=0.1, min_neighbors=1,
                   wrap=True, previous=None):
    n = len(ranges)
    out = list(ranges)
    for i, r in enumerate(ranges):
        if not math.isfinite(r):
            continue
        hits = 0
        for k in range(1, window + 1):
            for j in (i - k, i + k):
                if wrap:
                    j %= n
                elif j < 0 or j >= n:
                    continue
                rj = ranges[j]
                if math.isfinite(rj) and point_distance(r, rj, k * angle_increment) <= neighbor_distance:
                    hits += 1
        if hits < min_neighbors and not _seen_before(previous, i, r, angle_increment,
                                                     neighbor_distance, wrap, window):
            out[i] = INF
    return out


def _seen_before(previous, i, r, angle_increment, neighbor_distance, wrap, window=1):
    if not previous:
        return False
    n = len(previous)
    for k in range(-window, window + 1):
        j = i + k
        if wrap:
            j %= n
        elif j < 0 or j >= n:
            continue
        rp = previous[j]
        if math.isfinite(rp) and point_distance(r, rp, abs(k) * angle_increment) <= neighbor_distance:
            return True
    return False


class TemporalFilter:
    def __init__(self, window=1, min_hits=1, tolerance=0.05):
        self.window = max(1, int(window))
        self.min_hits = max(1, min(int(min_hits), self.window))
        self.tolerance = tolerance
        self.history = deque(maxlen=self.window - 1)

    def __call__(self, ranges):
        if self.window <= 1:
            return list(ranges)
        out = []
        for i, r in enumerate(ranges):
            if not math.isfinite(r):
                out.append(r)
                continue
            hits = 1  # this scan
            for past in self.history:
                if i < len(past) and math.isfinite(past[i]) and abs(past[i] - r) <= self.tolerance:
                    hits += 1
            out.append(r if hits >= self.min_hits else INF)
        self.history.append(list(ranges))
        return out


def full_circle(angle_min, angle_increment, n):
    return abs(n * angle_increment - 2.0 * math.pi) < 2.0 * abs(angle_increment)
