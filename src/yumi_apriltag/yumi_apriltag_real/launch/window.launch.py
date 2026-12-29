"""Cua so docking. Lo dong thi mo lai bang lenh nay, xe va Nav2 van chay binh thuong.

ros2 launch yumi_apriltag_real window.launch.py
ros2 launch yumi_apriltag_real window.launch.py with_rviz:=true     # tren laptop, robot chay o may khac
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration as Cfg
from launch_ros.actions import Node

from yumi_apriltag_real import settings

SHARE = Path(get_package_share_directory('yumi_apriltag_real'))
CONFIG = SHARE / 'config'
ARGS = {
    'measured_file': (str(CONFIG / 'measured.yaml'), 'file so do tren robot'),
    'docking_file': (str(CONFIG / 'docking.yaml'), 'tham so docking'),
    'image_topic': (settings.SMALL_IMAGE[1], 'anh hien tren cua so (mo phong khong co ban thu nho)'),
    'with_rviz': ('false', 'mo them RViz'),
}


def start(context):
    path = Cfg('measured_file').perform(context)
    measured = settings.load(path)
    image = [(settings.SMALL_IMAGE[0], Cfg('image_topic').perform(context))]
    nodes = [Node(package='yumi_apriltag_real', executable='dock_panel', output='screen',
                  remappings=image,
                  parameters=[Cfg('docking_file').perform(context), settings.dock_params(measured),
                              {'poses_file': settings.poses_file(path)}])]
    if Cfg('with_rviz').perform(context).lower() in ('1', 'true', 'yes'):
        nodes.append(Node(package='rviz2', executable='rviz2',
                          arguments=['-d', str(SHARE / 'rviz' / 'docking.rviz')]))
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default, description=text)
         for name, (default, text) in ARGS.items()] + [OpaqueFunction(function=start)])
