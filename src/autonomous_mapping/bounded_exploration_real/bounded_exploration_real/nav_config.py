"""Adapt Yumi's installed Nav2 parameters for a live SLAM exploration session."""

import math
import tempfile
from pathlib import Path

import yaml


FILTER_INFO_TOPIC = '/bounded_exploration/filter_info'
GOAL_XY_TOLERANCE = 0.25
GOAL_YAW_TOLERANCE = 0.25
MAPPING_MAX_LINEAR_SPEED = 0.20
# Slow turns keep slam_toolbox scan matching clean while mapping.
MAPPING_MAX_ANGULAR_SPEED = 0.10
MAPPING_FORWARD_DEADBAND = 0.20
ODOM_TOPIC = '/odometry/filtered'
PLANNER_GOAL_TOLERANCE = 0.5
# Yumi measured body 1.04 x 0.88 m (yumi_robot_pkg/config/yumi_geometry.yaml).
DEFAULT_FOOTPRINT = [[0.52, 0.44], [0.52, -0.44], [-0.52, -0.44], [-0.52, 0.44]]
INFLATION_CLEARANCE = 0.05


def load_footprint(geometry_file=None):
    """Read Yumi's footprint polygon; fall back to the measured default."""
    if geometry_file and Path(geometry_file).is_file():
        with open(geometry_file, encoding='utf-8') as stream:
            data = yaml.safe_load(stream) or {}
        footprint = data.get('footprint', DEFAULT_FOOTPRINT)
    else:
        footprint = DEFAULT_FOOTPRINT
    if (not isinstance(footprint, list) or len(footprint) < 3 or
            not all(len(p) == 2 and all(math.isfinite(float(v)) for v in p) for p in footprint)):
        raise ValueError('Invalid Yumi footprint polygon')
    return [[float(x), float(y)] for x, y in footprint]


def circumradius(footprint):
    return max(math.hypot(x, y) for x, y in footprint)


def _footprint_string(footprint):
    return '[' + ', '.join(f'[{x:.3f}, {y:.3f}]' for x, y in footprint) + ']'


def _tune_controller(follow, wmax):
    plugin = follow.get('plugin', '')
    if 'RotationShimController' in plugin:
        # The shim shares FollowPath's namespace with its primary controller.
        follow.update({'rotate_to_heading_angular_vel': wmax, 'max_angular_accel': .3})
        plugin = follow.get('primary_controller', '')
    if 'RegulatedPurePursuit' in plugin:
        follow.update({
            'desired_linear_vel': MAPPING_MAX_LINEAR_SPEED,
            'rotate_to_heading_angular_vel': wmax,
            'max_angular_accel': .3,
            'allow_reversing': False,
            'use_collision_detection': True,
        })
    elif 'MPPIController' in plugin:
        follow.update({
            'vx_max': MAPPING_MAX_LINEAR_SPEED, 'vx_min': 0., 'wz_max': wmax,
            'ax_max': .25, 'ax_min': -.25, 'az_max': .3})
        critics = follow.setdefault('critics', [])
        if 'VelocityDeadbandCritic' not in critics:
            critics.append('VelocityDeadbandCritic')
        follow['VelocityDeadbandCritic'] = {
            'enabled': True, 'cost_power': 1, 'cost_weight': 35.0,
            'deadband_velocities': [MAPPING_FORWARD_DEADBAND, 0.0, 0.0]}
    else:
        raise ValueError(f'Unsupported FollowPath controller for exploration: {plugin}')


def adapt_nav2_config(source, footprint=None, use_camera=False, allow_unknown=True,
                      max_angular_speed=MAPPING_MAX_ANGULAR_SPEED):
    wmax = float(max_angular_speed)
    if not 0.05 <= wmax <= 0.5:
        raise ValueError('max_angular_speed must be in [0.05, 0.5] rad/s')
    """Keep Yumi's tuning; use the real footprint and the live ROI keepout filter."""
    if use_camera:
        raise ValueError('Yumi has no depth camera pipeline for exploration yet')
    footprint = footprint or DEFAULT_FOOTPRINT
    with open(source, encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict):
        raise ValueError('Invalid Yumi Nav2 parameters')

    inflation = circumradius(footprint) + INFLATION_CLEARANCE
    for costmap_name in ('local_costmap', 'global_costmap'):
        params = config[costmap_name][costmap_name]['ros__parameters']
        if params.get('robot_base_frame') != 'base_link':
            raise ValueError(f'{costmap_name} robot frame must be base_link')
        if 'obstacle_layer' not in params.get('plugins', []):
            raise ValueError(f'{costmap_name} must use an obstacle layer')
        if params['obstacle_layer']['scan'].get('topic') != '/merged':
            raise ValueError(f'{costmap_name} must use the real /merged LiDAR')
        params['use_sim_time'] = False
        params.pop('robot_radius', None)
        params['footprint'] = _footprint_string(footprint)
        layer = params.get('inflation_layer')
        if isinstance(layer, dict):
            layer['inflation_radius'] = max(float(layer.get('inflation_radius', 0.)), inflation)
        # Replace Yumi's static keepout map with the mission's live ROI mask.
        params['filters'] = ['keepout_filter']
        params['keepout_filter'] = {
            'plugin': 'nav2_costmap_2d::KeepoutFilter',
            'enabled': True,
            'filter_info_topic': FILTER_INFO_TOPIC,
            'override_lethal_cost': False,
        }
        params.pop('speed_filter', None)
    global_params = config['global_costmap']['global_costmap']['ros__parameters']
    if global_params.get('global_frame') != 'map':
        raise ValueError('global_costmap must be in the SLAM map frame')
    global_params['track_unknown_space'] = True

    controller = config['controller_server']['ros__parameters']
    _tune_controller(controller['FollowPath'], wmax)
    controller['odom_topic'] = ODOM_TOPIC
    controller['goal_checker'].update({
        'xy_goal_tolerance': GOAL_XY_TOLERANCE,
        'yaw_goal_tolerance': GOAL_YAW_TOLERANCE})
    config['behavior_server']['ros__parameters'].update({
        'max_rotational_vel': wmax, 'min_rotational_vel': min(.05, wmax),
        'rotational_acc_lim': .3})
    bt = config['bt_navigator']['ros__parameters']
    bt['odom_topic'] = ODOM_TOPIC
    # $(find-pkg-share ...) is only expanded by nav2_bringup's RewrittenYaml.
    bt.pop('bt_search_directories', None)
    grid = config['planner_server']['ros__parameters']['GridBased']
    grid['allow_unknown'] = bool(allow_unknown)
    # Frontier goals sit on the free/unknown border or next to inflated walls;
    # let Smac end within 0.5 m of them instead of aborting.
    grid['tolerance'] = max(float(grid.get('tolerance', 0.)), PLANNER_GOAL_TOLERANCE)

    # Nav2 -> velocity_smoother -> collision_monitor -> /cmd_vel_sources/navigation
    # -> velocity_arbiter (sole /cmd_vel publisher).
    smoother = config['velocity_smoother']['ros__parameters']
    smoother.update({
        'max_velocity': [MAPPING_MAX_LINEAR_SPEED, 0., wmax],
        'min_velocity': [0., 0., -wmax],
        'max_accel': [.25, 0., .3], 'max_decel': [-.25, 0., -.3],
        'odom_topic': ODOM_TOPIC, 'use_sim_time': False})
    monitor = config['collision_monitor']['ros__parameters']
    monitor['use_sim_time'] = False
    monitor['cmd_vel_in_topic'] = '/cmd_vel_smoothed'
    monitor['cmd_vel_out_topic'] = '/cmd_vel_sources/navigation'
    if monitor.get('scan', {}).get('topic') != '/merged':
        raise ValueError('Collision monitor must use the real /merged LiDAR')
    for name in ('controller_server', 'planner_server', 'behavior_server', 'bt_navigator'):
        config[name]['ros__parameters']['use_sim_time'] = False
    return config


def write_session_config(source, footprint=None, use_camera=False, allow_unknown=True,
                         max_angular_speed=MAPPING_MAX_ANGULAR_SPEED):
    """Write one session copy; never change yumi_robot_pkg's shared config."""
    config = adapt_nav2_config(source, footprint, use_camera, allow_unknown, max_angular_speed)
    with tempfile.NamedTemporaryFile(mode='w', prefix='bounded_exploration_yumi_nav2_',
                                     suffix='.yaml', dir='/tmp', delete=False,
                                     encoding='utf-8') as stream:
        yaml.safe_dump(config, stream, sort_keys=False)
        return str(Path(stream.name))
