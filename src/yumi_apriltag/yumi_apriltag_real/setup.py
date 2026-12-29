from glob import glob
from setuptools import setup

package_name = 'yumi_apriltag_real'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Khoa',
    maintainer_email='khoa@example.com',
    description='Docking lui theo AprilTag bang camera D435i cho robot Yumi that.',
    license='BSD-3-Clause',
    entry_points={'console_scripts': [
        'dock_node = yumi_apriltag_real.dock_node:main',
        'dock_panel = yumi_apriltag_real.dock_panel:main',
        'tag_view = yumi_apriltag_real.wasd_view:main',
        'measure = yumi_apriltag_real.measure:main',
        'depth_check = yumi_apriltag_real.depth_check:main',
        'tag_target = yumi_apriltag_real.tag_target:main',
    ]},
)
