#!/usr/bin/python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_r3plus = get_package_share_directory('r3plus_bringup')
    pkg_ydlidar = get_package_share_directory('ydlidar_ros2_driver')
    pkg_slam = get_package_share_directory('slam_gmapping')

    r3plus_params = os.path.join(pkg_r3plus, 'config', 'r3plus.yaml')

    r3plus_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_r3plus, 'launch', 'bringup.launch.py')
        ),
        launch_arguments={
            'params_file': r3plus_params,
            'use_rviz': 'false',
        }.items(),
    )

    ydlidar_params = os.path.join(pkg_ydlidar, 'params', 'X3_pro.yaml')
    ydlidar_node = Node(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        output='screen',
        emulate_tty=True,
        parameters=[ydlidar_params],
    )

    camera_params = {
        'camera_name': 'camera',
        'depth_registration': False,
        'enable_point_cloud': True,
        'enable_colored_point_cloud': False,
        'connection_delay': 100,
        'color_width': 640,
        'color_height': 480,
        'color_fps': 30,
        'enable_color': True,
        'depth_width': 640,
        'depth_height': 480,
        'depth_fps': 30,
        'enable_depth': True,
        'ir_width': 640,
        'ir_height': 480,
        'ir_fps': 30,
        'enable_ir': True,
        'publish_tf': True,
        'tf_publish_rate': 10.0,
        'use_uvc_camera': True,
        'uvc_vendor_id': '0x2bc5',
        'uvc_product_id': '0x0501',
        'uvc_retry_count': 100,
        'uvc_camera_format': 'mjpeg',
    }
    camera_node = Node(
        package='astra_camera',
        executable='astra_camera_node',
        name='camera',
        namespace='camera',
        output='screen',
        parameters=[camera_params],
    )

    slam_params = os.path.join(pkg_slam, 'params', 'slam_gmapping.yaml')
    slam_node = Node(
        package='slam_gmapping',
        executable='slam_gmapping',
        name='slam_gmapping',
        output='screen',
        parameters=[slam_params],
    )

    return LaunchDescription([
        r3plus_launch,
        ydlidar_node,
        camera_node,
        slam_node,
    ])
