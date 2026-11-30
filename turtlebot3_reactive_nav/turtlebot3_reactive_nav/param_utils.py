"""Build the final Nav2 parameter file from base + controller + model + wiring overlays."""

import copy
import os
import tempfile

import yaml

CONTROLLERS = ('dwb', 'mppi')
EKF_TYPES = ('custom', 'robot_localization', 'none')

# Physical / navigation limits per TurtleBot3 model.
MODEL_LIMITS = {
    'burger': {'robot_radius': 0.105, 'max_v': 0.22, 'max_w': 1.5},
    'waffle': {'robot_radius': 0.22, 'max_v': 0.26, 'max_w': 1.0},
    'waffle_pi': {'robot_radius': 0.22, 'max_v': 0.26, 'max_w': 1.0},
}


def deep_merge(base, overlay):
    """Recursively merge overlay into a copy of base (overlay wins)."""
    out = copy.deepcopy(base)
    for key, val in overlay.items():
        if isinstance(val, dict) and isinstance(out.get(key), dict):
            out[key] = deep_merge(out[key], val)
        else:
            out[key] = copy.deepcopy(val)
    return out


def model_overlay(model, controller):
    lim = MODEL_LIMITS[model]
    r, v, w = lim['robot_radius'], lim['max_v'], lim['max_w']

    if controller == 'dwb':
        follow = {'max_vel_x': v, 'max_speed_xy': v, 'max_vel_theta': w}
    else:
        follow = {'vx_max': v, 'wz_max': w}

    return {
        'controller_server': {'ros__parameters': {'FollowPath': follow}},
        'local_costmap': {'local_costmap': {'ros__parameters': {'robot_radius': r}}},
        'global_costmap': {'global_costmap': {'ros__parameters': {'robot_radius': r}}},
        'velocity_smoother': {'ros__parameters': {
            'max_velocity': [v, 0.0, w],
            'min_velocity': [-v, 0.0, -w],
        }},
        'collision_monitor': {'ros__parameters': {
            'PolygonStop': {'radius': round(r + 0.05, 3)},
            'PolygonSlow': {'radius': round(r + 0.20, 3)},
        }},
    }


def wiring_overlay(odom_topic, use_pid):
    """Point Nav2 at the EKF output and route collision_monitor into the PID."""
    return {
        'bt_navigator': {'ros__parameters': {'odom_topic': odom_topic}},
        'controller_server': {'ros__parameters': {'odom_topic': odom_topic}},
        'velocity_smoother': {'ros__parameters': {'odom_topic': odom_topic}},
        'collision_monitor': {'ros__parameters': {
            'cmd_vel_out_topic': 'cmd_vel_ref' if use_pid else 'cmd_vel',
        }},
    }


def odom_topic_for(ekf_type):
    return '/odom' if ekf_type == 'none' else '/odometry/filtered'


def build_nav2_params(base_file, controller_file, model, controller, ekf_type, use_pid):
    with open(base_file) as f:
        params = yaml.safe_load(f)
    with open(controller_file) as f:
        params = deep_merge(params, yaml.safe_load(f))
    params = deep_merge(params, model_overlay(model, controller))
    params = deep_merge(params, wiring_overlay(odom_topic_for(ekf_type), use_pid))
    return params


def write_temp_yaml(data, prefix):
    fd, path = tempfile.mkstemp(prefix=prefix, suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump(data, f, default_flow_style=False, sort_keys=False)
    return path
