"""Real Yumi: hardware SLAM, live keepout Nav2, explorer and mission."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, EmitEvent)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from bounded_exploration_real.nav_config import (
    MAPPING_MAX_ANGULAR_SPEED, MAPPING_MAX_LINEAR_SPEED, circumradius, load_footprint,
    write_session_config)


def launch_real(context):
    robot_share = Path(get_package_share_directory('yumi_robot_pkg'))
    share = Path(get_package_share_directory('bounded_exploration_real'))
    hardware_config = LaunchConfiguration('nav2_params_file').perform(context) or str(
        robot_share / 'config' / 'nav2_gostraight.yaml')
    use_camera = LaunchConfiguration('use_camera').perform(context).lower() == 'true'
    if use_camera:
        raise RuntimeError('Yumi chưa có pipeline camera độ sâu cho exploration; dùng use_camera:=false')
    allow_unknown = LaunchConfiguration('allow_unknown').perform(context).lower() == 'true'
    # Read now: the MAP_GENERATING include below sets 'rviz' to false in the
    # shared launch context (its own RViz is replaced by exploration.rviz).
    max_angular_speed = float(LaunchConfiguration('max_angular_speed').perform(context))
    start_rviz = LaunchConfiguration('rviz').perform(context).lower() == 'true'
    session_dir = LaunchConfiguration('session_dir').perform(context)
    if session_dir:
        from bounded_exploration_real.preflight import check_graph
        check_graph()
    footprint = load_footprint(robot_share / 'config' / 'yumi_geometry.yaml')
    session_config = write_session_config(hardware_config, footprint,
                                          allow_unknown=allow_unknown,
                                          max_angular_speed=max_angular_speed)
    nav_enabled = IfCondition(LaunchConfiguration('start_nav2'))
    nav_specs = [
        ('nav2_controller', 'controller_server',
         [('cmd_vel', '/cmd_vel_nav'), ('/cmd_vel', '/cmd_vel_nav')]),
        ('nav2_planner', 'planner_server', []),
        ('nav2_behaviors', 'behavior_server',
         [('cmd_vel', '/cmd_vel_nav'), ('/cmd_vel', '/cmd_vel_nav')]),
        ('nav2_velocity_smoother', 'velocity_smoother',
         [('cmd_vel', '/cmd_vel_nav'), ('/cmd_vel', '/cmd_vel_nav')]),
        ('nav2_collision_monitor', 'collision_monitor', []),
        ('nav2_bt_navigator', 'bt_navigator', []),
    ]
    nav_nodes = [Node(package=package, executable=executable, name=executable,
                      parameters=[session_config], remappings=remaps,
                      condition=nav_enabled, output='screen')
                 for package, executable, remaps in nav_specs]
    nav_nodes.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_bounded_exploration_real',
        parameters=[{'use_sim_time': False, 'autostart': True,
                     'bond_timeout': 4.0,
                     'node_names': [name for _, name, _ in nav_specs]}],
        condition=nav_enabled, output='screen'))

    hardware = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(robot_share / 'launch' /
                                          'MAP_GENERATING.launch.py')),
        launch_arguments={
            'start_robot': LaunchConfiguration('start_hardware'),
            'start_slam': LaunchConfiguration('start_slam'),
            'rviz': 'false',
            'start_agent': LaunchConfiguration('start_agent'),
        }.items())
    # Yumi's MAP_GENERATING does not own the arbiter; this session starts it
    # together with the hardware so Nav2 output reaches /cmd_vel.
    arbiter = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(robot_share / 'launch' / 'velocity_arbiter.launch.py')),
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('start_hardware'), "'.lower() == 'true' and '",
            LaunchConfiguration('start_velocity_arbiter'), "'.lower() == 'true'"])))
    explorer = Node(
        package='frontier_exploration_ros2', executable='frontier_explorer',
        name='frontier_explorer',
        parameters=[str(share / 'config' / 'explorer.yaml'), {
            'use_sim_time': False,
            'max_linear_speed_vmax': MAPPING_MAX_LINEAR_SPEED,
            'max_angular_speed_wmax': max_angular_speed}],
        output='screen')
    mission = Node(
        package='bounded_exploration_real', executable='mission',
        name='bounded_exploration_mission', parameters=[{
            'use_sim_time': False,
            'auto_save': ParameterValue(LaunchConfiguration('auto_save'),value_type=bool),
            'use_camera': False,
            'footprint_circumradius_m': circumradius(footprint),
            'footprint_margin_m': ParameterValue(LaunchConfiguration('footprint_margin_m'),
                                                 value_type=float),
            'half_length_m': ParameterValue(LaunchConfiguration('half_length_m'),
                                            value_type=float),
            'half_width_m': ParameterValue(LaunchConfiguration('half_width_m'),
                                           value_type=float),
            'observation_points_enabled': ParameterValue(
                LaunchConfiguration('observation_points_enabled'), value_type=bool),
            'observation_spacing_m': ParameterValue(
                LaunchConfiguration('observation_spacing_m'), value_type=float),
            'observation_max_points': ParameterValue(
                LaunchConfiguration('observation_max_points'), value_type=int),
            'map_output_dir': LaunchConfiguration('map_output_dir'),
        }], output='screen')
    # If an owned navigation component dies, stop this launch. The arbiter's
    # command timeout also stops robot output when navigation goes silent.
    handlers = [RegisterEventHandler(OnProcessExit(
        target_action=node,
        on_exit=[EmitEvent(event=Shutdown(reason='Exploration Nav2 node exited'))]))
        for node in [*nav_nodes, explorer, mission]]
    visualizer = Node(package='bounded_exploration_real', executable='goal_visualizer',
                      name='bounded_exploration_goal_visualizer', output='screen')
    rviz = Node(package='rviz2', executable='rviz2', name='rviz_exploration',
                arguments=['-d', str(share / 'rviz' / 'exploration.rviz')],
                parameters=[{'use_sim_time': False}],
                output='screen')
    extras = [visualizer] + ([rviz] if start_rviz else [])
    if session_dir:
        bridge=Node(package='bounded_exploration_real',executable='ui_bridge',
                    parameters=[{'session_dir':session_dir}])
        extras += [bridge, RegisterEventHandler(OnProcessExit(target_action=bridge,
                     on_exit=[EmitEvent(event=Shutdown(reason='Mapping UI bridge exited'))]))]
    return [hardware, arbiter, *nav_nodes, explorer, mission, *extras, *handlers]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('session_dir', default_value=''),
        DeclareLaunchArgument('auto_save', default_value='true'),
        DeclareLaunchArgument('use_camera', default_value='false',
                              description='Not supported on Yumi yet'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('max_angular_speed', default_value=str(MAPPING_MAX_ANGULAR_SPEED),
                              description='Max turn rate (rad/s) for Nav2 while mapping'),
        DeclareLaunchArgument('nav2_params_file', default_value='',
                              description='Yumi Nav2 YAML to adapt; default nav2_gostraight.yaml (RPP)'),
        DeclareLaunchArgument('allow_unknown', default_value='true',
                              description='Let the planner reach frontier goals next to unknown cells'),
        DeclareLaunchArgument('footprint_margin_m', default_value='0.80',
                              description='ROI inset for robot centre; >= Yumi circumradius 0.68 m'),
        DeclareLaunchArgument('start_hardware', default_value='true',
                              description='Start Yumi drivers, TF, EKF and LiDARs'),
        DeclareLaunchArgument('start_agent', default_value='true',
                              description='false when micro_ros_agent already runs on port 8888'),
        DeclareLaunchArgument('start_velocity_arbiter', default_value='true',
                              description='Start velocity_arbiter with the hardware'),
        DeclareLaunchArgument('start_slam', default_value='true',
                              description='Start Yumi live SLAM on /merged'),
        DeclareLaunchArgument('start_nav2', default_value='true',
                              description='Start this mission\'s Nav2 with live ROI filters'),
        DeclareLaunchArgument('half_length_m', default_value='5.0'),
        DeclareLaunchArgument('half_width_m', default_value='5.0'),
        DeclareLaunchArgument('observation_points_enabled', default_value='true'),
        DeclareLaunchArgument('observation_spacing_m', default_value='2.0'),
        DeclareLaunchArgument('observation_max_points', default_value='6'),
        DeclareLaunchArgument('map_output_dir',
                              default_value='~/yumi_maps/bounded_exploration'),
        OpaqueFunction(function=launch_real),
    ])
