import math
import os

import numpy as np
import pytest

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
    cm = p['collision_monitor']['ros__parameters']
    assert cm['cmd_vel_out_topic'] == 'cmd_vel_ref'
    assert cm['PolygonStop']['radius'] == pytest.approx(0.27)
    if controller == 'mppi':
        assert cs['FollowPath']['vx_max'] == 0.26
        assert cs['FollowPath']['model_dt'] == pytest.approx(1.0 / cs['controller_frequency'])
    else:
        assert cs['FollowPath']['max_vel_x'] == 0.26


def test_param_merge_no_pid_no_ekf():
    p = build_nav2_params(
        os.path.join(PKG_DIR, 'param', 'nav2_base.yaml'),
        os.path.join(PKG_DIR, 'param', 'controllers', 'dwb.yaml'),
        'burger', 'dwb', 'none', False)
    assert p['collision_monitor']['ros__parameters']['cmd_vel_out_topic'] == 'cmd_vel'
    assert p['bt_navigator']['ros__parameters']['odom_topic'] == '/odom'
