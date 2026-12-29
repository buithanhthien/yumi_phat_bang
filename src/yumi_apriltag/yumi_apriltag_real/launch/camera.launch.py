"""Camera D435i that: driver -> nan anh -> nhan dien tag -> khung dock_tag, kem vi tri camera tren xe.
Bat them do sau (anh nho 212x120) de dock_node thay vat thap tren duong lui.

ros2 launch yumi_apriltag_real camera.launch.py
ros2 launch yumi_apriltag_real camera.launch.py color_profile:=1280x720x30    # nhin xa hon, ton CPU hon
ros2 launch yumi_apriltag_real camera.launch.py depth:=false                   # khong bat do sau, de so toc do

Khong gui lenh chay nao, dung de lap va hieu chinh camera. docking_real.launch.py goi lai file nay.

Driver, nan anh va apriltag chay chung MOT tien trinh: anh 1,2 MB chuyen thang trong bo nho.
Moi node mot tien trinh thi phan lon anh bi roi tren duong DDS, tag chi con 2 toi 3 Hz.
"""
import runpy
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration as Cfg
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

from yumi_apriltag_real import settings

SHARE = Path(get_package_share_directory('yumi_apriltag_real'))
COLOR = '/camera/camera/color'
# 424x240: do duoc vat gan toi 10,5 cm (848x480 thi phai tu 19,5 cm). Driver gop 2x2 thanh 212x120, 51 kB mot anh,
# nen gui sang tien trinh khac duoc, khac voi anh mau 1,2 MB.
DEPTH = {'enable_depth': True, 'depth_module.depth_profile': '424x240x15', 'decimation_filter.enable': True}

ARGS = {
    'measured_file': (str(SHARE / 'config' / 'measured.yaml'), 'file so do tren robot'),
    'color_profile': ('848x480x30', 'do phan giai mat mau, rong x cao x so anh moi giay'),
    'depth': (settings.uses_depth(SHARE / 'config' / 'docking.yaml'),
              'bat do sau de thay vat thap; mac dinh theo depth.use trong docking.yaml'),
    'gui': (settings.has_screen(), 'mo cua so xem anh va tag (chi xem, khong lai); khong co man hinh thi tu tat'),
}


def driver_defaults():
    """Tham so mac dinh cua driver, doc tu chinh rs_launch.py dang cai tren may."""
    path = Path(get_package_share_directory('realsense2_camera')) / 'launch' / 'rs_launch.py'
    values = {p['name']: yaml.safe_load(p['default'])
              for p in runpy.run_path(str(path))['configurable_parameters']}
    return {name: '' if value is None else value for name, value in values.items()}


def component(package, plugin, name, namespace='', parameters=(), topics=None):
    return ComposableNode(package=package, plugin=plugin, name=name, namespace=namespace,
                          parameters=list(parameters), remappings=list((topics or {}).items()),
                          extra_arguments=[{'use_intra_process_comms': True}])


def start(context):
    measured = settings.load(Cfg('measured_file').perform(context))
    pose = [text for name, value in measured['camera'].items() for text in (f'--{name}', str(value))]
    depth = Cfg('depth').perform(context).lower() in ('1', 'true', 'yes')
    driver = {**driver_defaults(), **(DEPTH if depth else {'enable_depth': False}),
              'rgb_camera.color_profile': Cfg('color_profile').perform(context)}
    nodes = [
        ComposableNodeContainer(
            package='rclcpp_components', executable='component_container_isolated',
            name='camera_container', namespace='', output='screen',
            composable_node_descriptions=[
                component('realsense2_camera', 'realsense2_camera::RealSenseNodeFactory',
                          'camera', 'camera', [driver]),
                # apriltag khong biet do meo ong kinh nen phai nan anh truoc.
                component('image_proc', 'image_proc::RectifyNode', 'rectify', topics={
                    'image': f'{COLOR}/image_raw', 'camera_info': f'{COLOR}/camera_info',
                    'image_rect': f'{COLOR}/image_rect'}),
                component('apriltag_ros', 'AprilTagNode', 'apriltag', parameters=[
                    str(SHARE / 'config' / 'apriltag.yaml'), settings.tag_params(measured)], topics={
                    'image_rect': f'{COLOR}/image_rect', 'camera_info': f'{COLOR}/camera_info',
                    'detections': '/detections'}),
                # Cua so va RViz la tien trinh khac nen chi nhan anh nho mot nua.
                component('image_proc', 'image_proc::ResizeNode', 'resize', parameters=[
                    {'use_scale': True, 'scale_width': 0.5, 'scale_height': 0.5}], topics={
                    'image/image_raw': f'{COLOR}/image_rect', 'image/camera_info': f'{COLOR}/camera_info',
                    'resize/image_raw': settings.SMALL_IMAGE[1],
                    'resize/camera_info': f'{COLOR}/small/camera_info'}),
            ]),
        # Driver tu phat cac khung ben trong camera; day la khung noi camera vao xe.
        Node(package='tf2_ros', executable='static_transform_publisher', name='camera_mount',
             arguments=[*pose, '--frame-id', 'base_link', '--child-frame-id', 'camera_link']),
        Node(package='yumi_apriltag_real', executable='tag_target', output='screen',
             parameters=[settings.target_params(measured)],
             remappings=[('camera_info', f'{COLOR}/camera_info')]),
    ]
    if Cfg('gui').perform(context).lower() in ('1', 'true', 'yes'):
        nodes.append(Node(
            package='yumi_apriltag_real', executable='tag_view', output='screen',
            remappings=[settings.SMALL_IMAGE],
            # Chua chay robot thi chua co odom, nen so do tinh thang tu base_link.
            parameters=[{'fixed_frame': 'base_link', **settings.view_params(measured)}]))
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default, description=text)
         for name, (default, text) in ARGS.items()] + [OpaqueFunction(function=start)])
