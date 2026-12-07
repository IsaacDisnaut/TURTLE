import math

import numpy as np
import pytest

from turtlebot3_reactive_nav.obstacle_fusion import (
    Cluster, Detection, LabelMemory, assign_labels, cluster_scan, coverage, fx_from_hfov,
    in_path, nearest_in_path, project_columns, scan_to_points, set_image_span, transform_2d)

W = 320
FX = fx_from_hfov(math.radians(62.2), W)
CX = W / 2.0


def make_scan(objects, n=360, background=None):
    """360-beam scan (angle_min -pi) with circular objects [(x, y, radius)] in front."""
    angles = -math.pi + np.arange(n) * (2 * math.pi / n)
    ranges = np.full(n, np.inf if background is None else background)
    for ox, oy, r in objects:
        for i, a in enumerate(angles):
            # ray / circle intersection
            d = np.array([math.cos(a), math.sin(a)])
            b = d @ np.array([ox, oy])
            disc = b * b - (ox * ox + oy * oy - r * r)
            if disc >= 0 and b > 0:
                ranges[i] = min(ranges[i], b - math.sqrt(disc))
    return ranges, -math.pi, 2 * math.pi / n


def clusters_from(ranges, a0, da, cam=(0.0, 0.0, 0.0)):
    pts, beams = scan_to_points(ranges, a0, da, 0.12, 3.5)
    out = []
    for idx in cluster_scan(pts, beams, len(ranges), gap=0.15, min_points=2):
        c = Cluster(points=pts[idx])
        set_image_span(c, transform_2d(pts[idx], *cam), FX, CX, W)
        out.append(c)
    return out


def box_for(x, y, half_width, fx=FX, cx=CX):
    """YOLO box columns for an object of the given half width at (x, y) (camera frame)."""
    return cx - fx * (y + half_width) / x, cx - fx * (y - half_width) / x


# ------------------------------------------------------------------- geometry
def test_projection_centre_left_right():
    u = project_columns(np.array([[1.0, 0.0], [1.0, 0.5], [1.0, -0.5], [-1.0, 0.0]]), FX, CX)
    assert u[0] == pytest.approx(CX)
    assert u[1] < CX < u[2]          # left of the robot = left of the image (small u)
    assert math.isnan(u[3])          # behind the camera


def test_fx_matches_hfov_edge():
    # a point on the edge of the 62.2 deg field of view lands on column 0
    a = math.radians(31.1)
    u = project_columns(np.array([[math.cos(a), math.sin(a)]]), FX, CX)
    assert u[0] == pytest.approx(0.0, abs=1e-6)


def test_transform_2d():
    p = transform_2d([[1.0, 0.0]], 0.5, 0.0, math.pi / 2)
    assert p[0] == pytest.approx([0.5, 1.0])


def test_clusters_split_by_depth_and_merge_at_seam():
    ranges, a0, da = make_scan([(1.0, 0.0, 0.1), (2.0, 0.6, 0.1)])
    clusters = clusters_from(ranges, a0, da)
    assert len(clusters) == 2
    # an object straight behind the robot straddles the +-pi seam: still one cluster
    ranges, a0, da = make_scan([(-1.0, 0.0, 0.15)])
    assert len(clusters_from(ranges, a0, da)) == 1


# --------------------------------------------------------------------- fusion
def test_person_ahead_is_labelled():
    ranges, a0, da = make_scan([(1.0, 0.0, 0.12)])
    clusters = clusters_from(ranges, a0, da)
    u0, u1 = box_for(1.0, 0.0, 0.25)                 # box wider than the LiDAR cluster
    assign_labels(clusters, [Detection('person', 0.8, u0, u1)])
    ahead = nearest_in_path(clusters, 0.25, 1.5)
    assert ahead is not None
    assert ahead.label == 'person' and ahead.source == 'camera'
    assert ahead.distance == pytest.approx(0.88, abs=0.03)


def test_box_goes_to_front_object_not_background():
    # chair at 1 m, a bigger object behind it at 2 m sticking out on both sides; the
    # parts of it inside the chair box must not steal the label
    ranges, a0, da = make_scan([(1.0, 0.0, 0.12), (2.0, 0.0, 0.5)])
    clusters = clusters_from(ranges, a0, da)
    u0, u1 = box_for(1.0, 0.0, 0.3)
    assign_labels(clusters, [Detection('chair', 0.7, u0, u1)])
    front = min(clusters, key=lambda c: c.distance)
    assert len(clusters) >= 2
    assert front.label == 'chair'
    assert all(c.label == 'unknown' for c in clusters if c is not front)


def test_two_objects_two_labels():
    ranges, a0, da = make_scan([(1.5, 0.4, 0.12), (1.5, -0.4, 0.12)])
    clusters = clusters_from(ranges, a0, da)
    dets = [Detection('person', 0.9, *box_for(1.5, 0.4, 0.2)),
            Detection('chair', 0.6, *box_for(1.5, -0.4, 0.2))]
    assign_labels(clusters, dets)
    left = max(clusters, key=lambda c: c.centroid[1])
    right = min(clusters, key=lambda c: c.centroid[1])
    assert (left.label, right.label) == ('person', 'chair')


def test_box_beside_the_object_does_not_match():
    ranges, a0, da = make_scan([(1.0, 0.0, 0.12)])
    clusters = clusters_from(ranges, a0, da)
    assign_labels(clusters, [Detection('person', 0.9, *box_for(1.0, 0.6, 0.15))])
    assert clusters[0].label == 'unknown'


def test_long_unlabelled_cluster_is_wall():
    # wall across the path at x = 1 m
    n = 360
    angles = -math.pi + np.arange(n) * (2 * math.pi / n)
    ranges = np.full(n, np.inf)
    front = np.abs(angles) < math.radians(50)
    ranges[front] = 1.0 / np.cos(angles[front])
    clusters = clusters_from(ranges, -math.pi, 2 * math.pi / n)
    assign_labels(clusters, [])
    ahead = nearest_in_path(clusters, 0.25, 1.5)
    assert ahead.label == 'wall'


def test_out_of_view_object_not_labelled():
    ranges, a0, da = make_scan([(0.0, 1.0, 0.12)])     # 90 deg to the left
    clusters = clusters_from(ranges, a0, da)
    assert not clusters[0].in_view
    assert coverage(clusters[0], Detection('person', 0.9, 0, W)) == 0.0


def test_camera_offset_is_used():
    # camera 0.1 m left of the scan origin: an object straight ahead of the LiDAR appears
    # right of the image centre. Points scan->camera: subtract the camera position.
    ranges, a0, da = make_scan([(1.0, 0.0, 0.05)])
    clusters = clusters_from(ranges, a0, da, cam=(0.0, -0.1, 0.0))
    mid = 0.5 * (clusters[0].u_min + clusters[0].u_max)
    assert mid > CX + 10


def test_in_path():
    assert in_path(Cluster(points=np.array([[1.0, 0.1]])), 0.25, 1.5)
    assert not in_path(Cluster(points=np.array([[1.0, 0.5]])), 0.25, 1.5)
    assert not in_path(Cluster(points=np.array([[-1.0, 0.0]])), 0.25, 1.5)
    assert not in_path(Cluster(points=np.array([[2.0, 0.0]])), 0.25, 1.5)


# --------------------------------------------------------------------- memory
def test_memory_holds_label_then_forgets():
    mem = LabelMemory(match_radius=0.35, hold_time=1.0)
    pts = np.array([[1.0, -0.05], [1.0, 0.05]])

    c = Cluster(points=pts.copy(), label='person', score=0.8, source='camera')
    mem.update([c], now=0.0)

    c = Cluster(points=pts + [0.05, 0.0])            # YOLO missed this frame
    mem.update([c], now=0.5)
    assert (c.label, c.source) == ('person', 'memory')

    c = Cluster(points=pts + [0.1, 0.0])
    mem.update([c], now=2.0)                         # held too long
    assert c.label == 'unknown'


def test_memory_does_not_move_label_to_other_object():
    mem = LabelMemory(match_radius=0.35, hold_time=1.0)
    mem.update([Cluster(points=np.array([[1.0, 0.0], [1.0, 0.1]]), label='person',
                        score=0.8, source='camera')], now=0.0)
    other = Cluster(points=np.array([[1.0, 1.0], [1.0, 1.1]]))
    mem.update([other], now=0.2)
    assert other.label == 'unknown'


# --------------------------------------------------------------- pass-through
def test_bottle_beams_replaced_by_wall_behind():
    from turtlebot3_reactive_nav.obstacle_fusion import (beams_near, pass_through_points,
                                                         remove_beams)
    # bottle (r 3.5 cm) 1 m ahead in front of a wall 2 m ahead
    n = 360
    angles = -math.pi + np.arange(n) * (2 * math.pi / n)
    ranges = np.full(n, np.inf)
    front = np.abs(angles) < math.radians(40)
    ranges[front] = 2.0 / np.cos(angles[front])
    bottle, a0, da = make_scan([(1.0, 0.0, 0.035)])
    ranges = np.minimum(ranges, bottle)
    clusters = clusters_from(ranges, a0, da)
    assign_labels(clusters, [Detection('bottle', 0.7, *box_for(1.0, 0.0, 0.05))])
    targets = pass_through_points(clusters, {'bottle'}, 0.3)
    assert len(targets) > 0

    pts, beams = scan_to_points(ranges, a0, da, 0.12, 3.5)
    all_pts = np.zeros((n, 2))
    valid = np.zeros(n, dtype=bool)
    all_pts[beams], valid[beams] = pts, True
    mask = beams_near(all_pts, valid, targets, 0.08)
    out = remove_beams(ranges, mask, 0.12, 3.5, clear_range=2.9)
    ahead = np.abs(angles) < math.radians(1.5)
    assert np.all(out[ahead] == pytest.approx(2.0, abs=0.01))     # the wall, not the bottle
    assert np.array_equal(out[~mask], ranges[~mask])               # nothing else touched


def test_people_and_big_objects_never_removed():
    from turtlebot3_reactive_nav.obstacle_fusion import pass_through_points
    small = Cluster(points=np.array([[1.0, 0.0], [1.0, 0.05]]), label='bottle',
                    source='camera')
    big = Cluster(points=np.array([[1.0, -0.5], [1.0, 0.5]]), label='bottle',
                  source='camera')
    person = Cluster(points=np.array([[1.0, 0.0], [1.0, 0.1]]), label='person',
                     source='camera')
    lidar_only = Cluster(points=np.array([[2.0, 0.0], [2.0, 0.05]]), label='bottle',
                         source='lidar')
    pts = pass_through_points([small, big, person, lidar_only], {'bottle'}, 0.3)
    assert pts.tolist() == small.points.tolist()


def test_removed_beam_without_background_clears():
    from turtlebot3_reactive_nav.obstacle_fusion import remove_beams
    ranges = np.array([np.inf, 1.0, 1.0, np.inf])
    out = remove_beams(ranges, np.array([False, True, True, False]), 0.12, 3.5, 2.9)
    assert out.tolist() == [np.inf, 2.9, 2.9, np.inf]


# ---------------------------------------------------- close-up person tracking
def test_both_legs_get_the_person_label():
    # two legs 0.25 m apart at 1 m, a wall 1 m behind them, one YOLO box over the person
    ranges, a0, da = make_scan([(1.0, 0.12, 0.05), (1.0, -0.12, 0.05), (2.0, 0.0, 0.6)])
    clusters = clusters_from(ranges, a0, da)
    assign_labels(clusters, [Detection('person', 0.9, *box_for(1.0, 0.0, 0.3))])
    legs = [c for c in clusters if c.distance < 1.2]
    assert len(legs) == 2
    assert all(c.label == 'person' for c in legs)
    assert all(c.label != 'person' for c in clusters if c.distance > 1.2)   # wall behind


def test_person_label_sticks_while_lidar_tracks_it():
    mem = LabelMemory(hold_time=1.5, sticky_classes=('person',), sticky_max_time=60.0)
    pts = np.array([[1.0, -0.05], [1.0, 0.05]])
    mem.update([Cluster(points=pts.copy(), label='person', score=0.9, source='camera')], 0.0)
    # robot drives closer for 10 s; YOLO no longer recognises the legs
    for k in range(1, 51):
        c = Cluster(points=pts - [0.015 * k, 0.0])
        mem.update([c], now=0.2 * k)
    assert (c.label, c.source) == ('person', 'memory')


def test_bottle_label_still_expires():
    mem = LabelMemory(hold_time=1.5, sticky_classes=('person',))
    pts = np.array([[1.0, -0.03], [1.0, 0.03]])
    mem.update([Cluster(points=pts.copy(), label='bottle', score=0.6, source='camera')], 0.0)
    for k in range(1, 16):
        c = Cluster(points=pts.copy())
        mem.update([c], now=0.2 * k)
    assert c.label == 'unknown'                          # 3 s > hold_time


def test_split_leg_inherits_person():
    mem = LabelMemory(sticky_classes=('person',))
    both = np.array([[1.0, -0.1], [1.0, 0.1]])
    mem.update([Cluster(points=both, label='person', score=0.9, source='camera')], 0.0)
    left = Cluster(points=np.array([[1.0, 0.08], [1.0, 0.14]]))
    right = Cluster(points=np.array([[1.0, -0.14], [1.0, -0.08]]))
    mem.update([left, right], now=0.2)                   # legs now seen separately
    assert left.label == right.label == 'person'


def test_wall_next_to_person_does_not_inherit():
    mem = LabelMemory(sticky_classes=('person',))
    mem.update([Cluster(points=np.array([[1.0, -0.1], [1.0, 0.1]]), label='person',
                        score=0.9, source='camera')], 0.0)
    wall = Cluster(points=np.array([[1.3, -0.5], [1.3, 0.5]]))   # 1 m long, appears nearby
    mem.update([wall], now=0.2)
    assert wall.label == 'unknown'


def test_tracking_in_odom_survives_turning():
    mem = LabelMemory(hold_time=1.5, sticky_classes=('person',))
    # person at odom (1, 0); robot at odom (0, 0) turning 90 deg left over 1 s
    mem.update([Cluster(points=np.array([[1.0, -0.05], [1.0, 0.05]]), label='person',
                        score=0.9, source='camera')], 0.0, to_fixed=(0.0, 0.0, 0.0))
    c = None
    for k in range(1, 6):
        yaw = math.radians(18 * k)
        # same person seen from the turned robot: robot frame = rotate odom point by -yaw
        p = np.array([[math.cos(-yaw), -math.sin(-yaw)], [math.sin(-yaw), math.cos(-yaw)]]) \
            @ np.array([[1.0, 1.0], [-0.05, 0.05]])
        c = Cluster(points=p.T)
        mem.update([c], now=0.2 * k, to_fixed=(0.0, 0.0, yaw))
    assert c.label == 'person'
