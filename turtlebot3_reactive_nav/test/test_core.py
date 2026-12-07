import math
import os

import numpy as np
import pytest
import yaml

from turtlebot3_reactive_nav.ekf_core import DiffDriveEKF, TH, V, W, X, Y, wrap_angle
from turtlebot3_reactive_nav.param_utils import build_nav2_params
from turtlebot3_reactive_nav.pid import PID

PKG_DIR = os.path.join(os.path.dirname(__file__), '..')


def make_ekf():
    return DiffDriveEKF([1e-4, 1e-4, 1e-4, 0.5, 1.0], [1e-3, 1e-3, 1e-3, 1e-2, 1e-2])


# ------------------------------------------------------------------------ EKF
def test_ekf_straight_line():
    ekf = make_ekf()
    dt = 0.02
    for _ in range(250):              # 5 s at 0.2 m/s
        ekf.predict(dt)
        ekf.update([0.2, 0.0], [V, W], [0.0025, 0.01])
    assert ekf.s[X] == pytest.approx(1.0, abs=0.03)
    assert ekf.s[Y] == pytest.approx(0.0, abs=1e-6)
    assert ekf.s[V] == pytest.approx(0.2, abs=1e-3)


def test_ekf_circle_returns_home():
    ekf = make_ekf()
    v, w, dt = 0.2, 0.5, 0.01
    steps = int(round(2 * math.pi / w / dt))
    for _ in range(steps):
        ekf.predict(dt)
        ekf.update([v, w], [V, W], [0.0025, 0.01])
    # after one full revolution we should be back near the start
    assert math.hypot(ekf.s[X], ekf.s[Y]) < 0.05
    assert abs(wrap_angle(ekf.s[TH])) < 0.05


def test_ekf_gyro_dominates_slipping_wheels():
    """Wheels report a turn (slip) but the gyro says straight: trust the gyro more."""
    ekf = make_ekf()
    for _ in range(100):
        ekf.predict(0.02)
        ekf.update([0.2, 0.3], [V, W], [0.0025, 0.01])     # wheel w (noisy)
        ekf.update([0.0], [W], [0.0004])                    # gyro w (precise)
    assert abs(ekf.s[W]) < 0.05


def test_ekf_angle_wrap_update():
    ekf = make_ekf()
    ekf.reset(theta=math.pi - 0.01)
    ekf.update([-math.pi + 0.01], [TH], [1e-4])
    # innovation is +0.02 across the wrap, not -2pi
    assert abs(wrap_angle(ekf.s[TH] - math.pi)) < 0.02


def test_ekf_covariance_stays_symmetric_pd():
    ekf = make_ekf()
    rng = np.random.default_rng(0)
    for _ in range(500):
        ekf.predict(0.02)
        ekf.update(rng.normal([0.1, 0.2], 0.05), [V, W], [0.0025, 0.01])
    assert np.allclose(ekf.P, ekf.P.T)
    assert np.all(np.linalg.eigvalsh(ekf.P) > 0)


def test_ekf_gating_rejects_outlier():
    ekf = DiffDriveEKF([1e-4] * 5, [1e-4] * 5, mahalanobis_threshold=9.0)
    assert not ekf.update([5.0], [V], [1e-4])
    assert ekf.s[V] == 0.0


# ------------------------------------------------------------------------ PID
def simulate(pid, ref, plant_gain=0.7, tau=0.1, steps=300, dt=0.02):
    """First-order plant with gain < 1 (e.g. load/battery sag)."""
    y = 0.0
    for _ in range(steps):
        u, _ = pid.step(ref, y, dt)
        y += dt / tau * (plant_gain * u - y)
    return y


def test_pid_removes_steady_state_error():
    open_loop = simulate(PID(kp=0, ki=0, kff=1.0, out_limit=1.0), 0.2)
    closed = simulate(PID(kp=0.5, ki=1.0, kff=1.0, i_limit=0.2, out_limit=1.0), 0.2)
    assert open_loop == pytest.approx(0.14, abs=0.005)
    assert closed == pytest.approx(0.2, abs=0.005)


def test_pid_output_saturates():
    pid = PID(kp=10.0, ki=10.0, kff=1.0, i_limit=10.0, out_limit=0.22)
    u, _ = pid.step(1.0, 0.0, 0.02)
    assert u == pytest.approx(0.22)


def test_pid_anti_windup():
    pid = PID(kp=0.0, ki=5.0, kff=1.0, i_limit=10.0, out_limit=0.22)
    for _ in range(200):               # saturated the whole time
        pid.step(0.22, 0.0, 0.02)
    assert pid.i_term < 0.05           # integrator did not wind up


# --------------------------------------------------------------------- params
@pytest.mark.parametrize('controller,plugin', [
    ('dwb', 'dwb_core::DWBLocalPlanner'),
    ('mppi', 'nav2_mppi_controller::MPPIController'),
])
def test_param_merge(controller, plugin):
    p = build_nav2_params(
        os.path.join(PKG_DIR, 'param', 'nav2_base.yaml'),
        os.path.join(PKG_DIR, 'param', 'controllers', f'{controller}.yaml'),
        'waffle', controller, 'custom', True)
    cs = p['controller_server']['ros__parameters']
    assert cs['FollowPath']['plugin'] == plugin
    assert cs['odom_topic'] == '/odometry/filtered'
    assert cs['general_goal_checker']['xy_goal_tolerance'] == 0.15     # base kept
    assert p['local_costmap']['local_costmap']['ros__parameters']['robot_radius'] == 0.22
    with open(os.path.join(PKG_DIR, 'param', 'nav2_base.yaml')) as f:
        base = yaml.safe_load(f)
    for cm in ('local_costmap', 'global_costmap'):
        # inflation comes straight from nav2_base.yaml, not from the model overlay
        assert (p[cm][cm]['ros__parameters']['inflation_layer']
                == base[cm][cm]['ros__parameters']['inflation_layer'])
    cm = p['collision_monitor']['ros__parameters']
    assert cm['cmd_vel_out_topic'] == 'cmd_vel_ref'
    assert cm['PolygonStop']['radius'] == pytest.approx(0.125)       # from nav2_base.yaml
    assert cm['polygons'] == ['PolygonStop', 'FootprintApproach']    # no slowdown zone
    vs = p['velocity_smoother']['ros__parameters']
    assert vs['max_velocity'][0] == 0.08 and vs['min_velocity'][0] == -0.08
    if controller == 'mppi':
        assert cs['FollowPath']['vx_max'] == 0.08            # from mppi.yaml, not the model
        assert cs['FollowPath']['model_dt'] == pytest.approx(1.0 / cs['controller_frequency'])
    else:
        assert cs['FollowPath']['max_vel_x'] == 0.08         # from dwb.yaml, not the model


def test_param_merge_no_pid_no_ekf():
    p = build_nav2_params(
        os.path.join(PKG_DIR, 'param', 'nav2_base.yaml'),
        os.path.join(PKG_DIR, 'param', 'controllers', 'dwb.yaml'),
        'burger', 'dwb', 'none', False)
    assert p['collision_monitor']['ros__parameters']['cmd_vel_out_topic'] == 'cmd_vel'
    assert p['bt_navigator']['ros__parameters']['odom_topic'] == '/odom'


# ----------------------------------------------------------------- scan filter
def test_speckle_filter_removes_isolated_return_keeps_small_object():
    import math
    from turtlebot3_reactive_nav.scan_filter import INF, range_check, speckle_filter
    inc = math.radians(1.0)
    r = [2.0] * 360                       # wall all around at 2 m
    r[100] = 0.6                          # single-beam spike: noise
    for i in range(200, 204):             # 4-beam object at 0.5 m (~3.5 cm wide)
        r[i] = 0.5
    r[300] = 0.0                          # no return
    r = range_check(r, 0.12, 3.5)
    out = speckle_filter(r, inc, window=2, neighbor_distance=0.1, min_neighbors=1)
    assert out[100] == INF
    assert all(out[i] == 0.5 for i in range(200, 204))
    assert out[300] == INF
    assert sum(1 for x in out if x == 2.0) >= 350   # wall untouched
    # a single-beam return that persists from the previous scan is a real (small/far) object
    prev = list(r)
    out2 = speckle_filter(r, inc, window=2, neighbor_distance=0.1, min_neighbors=1, previous=prev)
    assert out2[100] == 0.6


def test_temporal_filter_drops_flicker():
    from turtlebot3_reactive_nav.scan_filter import INF, TemporalFilter
    f = TemporalFilter(window=3, min_hits=2, tolerance=0.05)
    assert f([1.0, INF]) == [INF, INF]             # first scan: no support yet
    out = f([1.0, 0.7])                              # beam 1 appears once -> dropped
    assert out[0] == 1.0 and out[1] == INF
    assert TemporalFilter(window=1)([0.3]) == [0.3]  # window 1 = off


# ----------------------------------------------------------- scan-to-map matcher
def _room_and_scan(true_pose, res=0.05):
    from turtlebot3_reactive_nav.scan_matcher import LikelihoodField
    w, h = 80, 60                                   # 4 x 3 m room
    occ = np.zeros((h, w), dtype=int)
    occ[0, :] = occ[-1, :] = occ[:, 0] = occ[:, -1] = 100
    occ[20:28, 50:54] = 100                         # a box so the room is not symmetric
    field = LikelihoodField(occ, res, 0.0, 0.0, sigma=0.05)
    x, y, yaw = true_pose
    angles = np.radians(np.arange(360.0)) - math.pi
    ranges = []
    for a in angles:                                # ray-cast in 1 cm steps
        r = 0.12
        while r < 3.5:
            px, py = x + r * math.cos(yaw + a), y + r * math.sin(yaw + a)
            if occ[int(py / res), int(px / res)] == 100:
                break
            r += 0.01
        ranges.append(r if r < 3.5 else float('inf'))
    return field, angles, ranges


def test_scan_matcher_recovers_pose_offset():
    from turtlebot3_reactive_nav.scan_matcher import match, scan_points
    true = (1.5, 1.0, 0.3)
    field, angles, ranges = _room_and_scan(true)
    a, r = scan_points(ranges, angles[0], angles[1] - angles[0])
    guess = (true[0] + 0.12, true[1] - 0.08, true[2] + math.radians(15))
    bx, by, byaw, best, cur = match(field, a, r, *guess, ang_window=math.radians(25))
    assert best > cur + 0.3
    assert abs(bx - true[0]) < 0.03 and abs(by - true[1]) < 0.03
    assert abs(math.degrees(byaw - true[2])) < 2.0


def test_scan_matcher_keeps_correct_pose():
    from turtlebot3_reactive_nav.scan_matcher import match, scan_points
    true = (2.2, 1.6, -1.0)
    field, angles, ranges = _room_and_scan(true)
    a, r = scan_points(ranges, angles[0], angles[1] - angles[0])
    bx, by, byaw, best, cur = match(field, a, r, *true)
    assert best - cur < 0.05                         # nothing to gain -> corrector stays quiet
    assert math.hypot(bx - true[0], by - true[1]) < 0.03


def test_semantic_mask_overlay_adds_keepout_to_both_costmaps():
    from turtlebot3_reactive_nav.param_utils import deep_merge, semantic_mask_overlay
    params = build_nav2_params(
        os.path.join(PKG_DIR, 'param', 'nav2_base.yaml'),
        os.path.join(PKG_DIR, 'param', 'controllers', 'mppi.yaml'),
        'burger', 'mppi', 'custom', True)
    merged = deep_merge(params, semantic_mask_overlay())
    for name in ('local_costmap', 'global_costmap'):
        p = merged[name][name]['ros__parameters']
        assert p['filters'] == ['semantic_keepout']
        assert p['semantic_keepout']['plugin'] == 'nav2_costmap_2d::KeepoutFilter'
        assert p['semantic_keepout']['filter_info_topic'] == '/semantic_map/filter_info'
        # the normal layers are untouched
        assert p['plugins'] == params[name][name]['ros__parameters']['plugins']


def test_drive_through_overlay_switches_nav2_scans():
    from turtlebot3_reactive_nav.param_utils import deep_merge, drive_through_overlay
    params = build_nav2_params(
        os.path.join(PKG_DIR, 'param', 'nav2_base.yaml'),
        os.path.join(PKG_DIR, 'param', 'controllers', 'dwb.yaml'),
        'burger', 'dwb', 'custom', True)
    merged = deep_merge(params, drive_through_overlay())
    for name in ('local_costmap', 'global_costmap'):
        scan = merged[name][name]['ros__parameters']['obstacle_layer']['scan']
        assert scan['topic'] == '/scan_filtered_semantic'
        assert scan['marking'] and scan['clearing']           # rest of the source kept
        assert scan['obstacle_max_range'] < 2.9 < scan['raytrace_max_range']   # clear_range
    assert merged['collision_monitor']['ros__parameters']['scan']['topic'] == 'scan_semantic'
    assert merged['amcl']['ros__parameters']['scan_topic'] == 'scan'          # AMCL untouched
