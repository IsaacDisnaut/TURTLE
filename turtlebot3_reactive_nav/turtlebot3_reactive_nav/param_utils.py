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


def semantic_mask_overlay(filter_info_topic='/semantic_map/filter_info'):
    """Add the semantic object keep-out mask (semantic_map_node) to both costmaps.

    KeepoutFilter runs after the layers (after inflation) and only raises costs.
    override_lethal_cost lets the robot drive out if a zone appears on top of it
    (e.g. a person walks up to the robot).
    """
    keepout = {'semantic_keepout': {
        'plugin': 'nav2_costmap_2d::KeepoutFilter',
        'enabled': True,
        'filter_info_topic': filter_info_topic,
        'override_lethal_cost': True,
        'lethal_override_cost': 200,
    }}
    return {
        name: {name: {'ros__parameters': dict(filters=['semantic_keepout'], **keepout)}}
        for name in ('local_costmap', 'global_costmap')
    }


def drive_through_overlay(costmap_scan='/scan_filtered_semantic',
                          collision_scan='scan_semantic'):
    """Nav2 reads the scans without drive-through objects (obstacle_identifier_node).

    Costmaps: /scan_filtered -> /scan_filtered_semantic; collision_monitor: scan ->
    scan_semantic. Everything else (AMCL, scan-map corrector, semantic map) keeps the raw
    scan. If the identifier stops, these topics stop too and Nav2 stops the robot.
    """
    layer = {'obstacle_layer': {'scan': {'topic': costmap_scan}}}
    return {
        'local_costmap': {'local_costmap': {'ros__parameters': layer}},
        'global_costmap': {'global_costmap': {'ros__parameters': layer}},
        'collision_monitor': {'ros__parameters': {'scan': {'topic': collision_scan}}},
    }


def _topic(name, durability='Volatile', depth=10):
    return {'Depth': depth, 'Durability Policy': durability, 'History Policy': 'Keep Last',
            'Reliability Policy': 'Reliable', 'Value': name}


# RViz displays for the camera + YOLO + LiDAR fusion (like object_detection_tracking's
# fusion.rviz), appended to whatever RViz config Nav2 uses.
PERCEPTION_DISPLAYS = [
    {'Class': 'rviz_default_plugins/Map', 'Name': 'Semantic keep-out mask', 'Enabled': True,
     'Alpha': 0.5, 'Color Scheme': 'costmap', 'Draw Behind': False,
     'Topic': _topic('/semantic_map/mask', 'Transient Local', 1),
     'Update Topic': _topic('/semantic_map/mask_updates'), 'Use Timestamp': False,
     'Value': True},
    {'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Semantic map (labels)',
     'Enabled': True, 'Namespaces': {'semantic_map': True},
     'Topic': _topic('/semantic_map/markers', 'Transient Local', 1), 'Value': True},
    {'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Obstacles (camera + LiDAR)',
     'Enabled': True, 'Namespaces': {'obstacles': True},
     'Topic': _topic('/obstacles/markers'), 'Value': True},
    {'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Camera FOV + YOLO detections',
     'Enabled': True, 'Namespaces': {'camera_fov': True, 'detections': True},
     'Topic': _topic('/fusion_viz/markers'), 'Value': True},
    {'Class': 'rviz_default_plugins/Image', 'Name': 'Camera (YOLO)', 'Enabled': True,
     'Normalize Range': True, 'Topic': _topic('/detections/image', depth=1), 'Value': True},
]


def add_perception_displays(rviz_config):
    """Copy of an RViz config with PERCEPTION_DISPLAYS appended. Returns the dict."""
    with open(rviz_config) as f:
        data = yaml.safe_load(f)
    displays = data['Visualization Manager']['Displays']
    names = {d.get('Name') for d in displays}
    displays.extend(copy.deepcopy(d) for d in PERCEPTION_DISPLAYS if d['Name'] not in names)
    return data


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


def write_temp_yaml(data, prefix, suffix='.yaml'):
    fd, path = tempfile.mkstemp(prefix=prefix, suffix=suffix)
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump(data, f, default_flow_style=False, sort_keys=False)
    return path
