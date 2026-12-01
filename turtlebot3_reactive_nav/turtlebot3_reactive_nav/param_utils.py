"""Build the final Nav2 parameter file from base + controller + model + wiring overlays."""

import copy
import os
import tempfile

import yaml

CONTROLLERS = ('dwb', 'mppi')
EKF_TYPES = ('custom', 'robot_localization', 'none')

# Robot radius per TurtleBot3 model. Speeds and inflation are set in the param files.
MODEL_LIMITS = {
    'burger': {'robot_radius': 0.105},
    'waffle': {'robot_radius': 0.22},
    'waffle_pi': {'robot_radius': 0.22},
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
    r = MODEL_LIMITS[model]['robot_radius']
    # Velocities, inflation and collision-monitor zones are NOT set here: edit the param files.
    return {
        'local_costmap': {'local_costmap': {'ros__parameters': {'robot_radius': r}}},
        'global_costmap': {'global_costmap': {'ros__parameters': {'robot_radius': r}}},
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
