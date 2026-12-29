"""Docking tren robot that: robot + AMCL + Nav2 (RPP), camera, node docking va cua so.

ros2 launch yumi_apriltag_real docking_real.launch.py

Robot va Nav2 chay bang NAV2_BRINGUP.launch.py co san cua yumi_robot_pkg, file do khong bi sua.
Nav2 giong het Nav2 cua robot_ui, chi khac sai so toi dich (config/nav2_real.yaml).
robot_ui da mo Nav2 roi thi launch nay tu nhan ra va chi mo them camera, docking, cua so, RViz.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, Shutdown)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as Cfg
from launch_ros.actions import Node

from yumi_apriltag_real import settings

SHARE = Path(get_package_share_directory('yumi_apriltag_real'))
ROBOT = Path(get_package_share_directory('yumi_robot_pkg'))

ARGS = {
    'measured_file': (str(SHARE / 'config' / 'measured.yaml'), 'file so do tren robot'),
    'docking_file': (str(SHARE / 'config' / 'docking.yaml'), 'tham so docking'),
    'map': (str(ROBOT / 'maps' / 'X5_19102026.yaml'), 'map cho AMCL va Nav2'),
    'nav2_file': (str(ROBOT / 'config' / 'nav2_gostraight.yaml'), 'file RPP goc cua robot'),
    'start_nav2': ('auto', 'auto = chi mo robot va Nav2 khi chua co (vd. robot_ui da mo); hoac true, false'),
    'start_hardware': ('true', 'false = khong mo STM32, EKF, lidar'),
    'start_agent': (settings.needs_agent(), 'mo micro-ROS agent; may da co agent o cong 8888 thi tu tat'),
    'start_camera': ('true', 'false = khong mo camera va apriltag'),
    'rviz': (settings.has_screen(), 'mo RViz; khong co man hinh thi tu tat'),
    'gui': (settings.has_screen(), 'mo cua so docking; khong co man hinh thi tu tat'),
}


def start(context):
    v = {name: Cfg(name).perform(context) for name in ARGS}
    attached = v['start_nav2'] == 'auto' and settings.nav2_running()
    if v['start_nav2'] == 'auto':
        v['start_nav2'] = 'false' if attached else 'true'
    on = {name for name, text in v.items() if text.lower() in ('1', 'true', 'yes')}
    measured = settings.load(v['measured_file'])
    rviz_file = str(SHARE / 'rviz' / 'docking.rviz')

    def include(folder, name, **arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(folder / 'launch' / name)),
            launch_arguments=arguments.items())

    actions = []
    if attached:
        actions.append(LogInfo(msg='Nav2 đang chạy sẵn (robot_ui): dùng luôn, không mở Nav2 thứ hai. '
                                   'Map trong robot_ui phải là map đã lưu pre-dock.'))
    if 'start_nav2' in on:
        actions.append(include(
            ROBOT, 'NAV2_BRINGUP.launch.py', map=v['map'], start_robot=v['start_hardware'],
            start_agent=v['start_agent'],
            params_file=settings.merged_file(v['nav2_file'], SHARE / 'config' / 'nav2_real.yaml'),
            rviz=v['rviz'], rviz_config=rviz_file))
    elif 'rviz' in on:
        actions.append(Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_file]))
    if 'start_camera' in on:
        actions.append(include(SHARE, 'camera.launch.py', measured_file=v['measured_file'],
                               depth=settings.uses_depth(v['docking_file']), gui='false'))
    # Nav2 do noi khac mo (robot_ui) thi launch nay chi co phan docking: dock_node chet thi thoat luon,
    # de robot_ui bao loi. Con neu launch nay mo ca robot va Nav2 thi khong duoc keo chung chet theo.
    actions.append(Node(package='yumi_apriltag_real', executable='dock_node', output='screen',
                        parameters=[v['docking_file'], settings.dock_params(measured)],
                        on_exit=None if 'start_nav2' in on else Shutdown(reason='dock_node da thoat')))
    if 'gui' in on:
        actions.append(include(SHARE, 'window.launch.py', measured_file=v['measured_file'],
                               docking_file=v['docking_file']))
    return actions


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default, description=text)
         for name, (default, text) in ARGS.items()] + [OpaqueFunction(function=start)])
