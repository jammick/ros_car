import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_r3plus = get_package_share_directory('r3plus_bringup')
    params_file_default = os.path.join(pkg_r3plus, 'config', 'r3plus.yaml')

    driver_node = Node(
        package='r3plus_bringup',
        executable='r3plus_driver',
        name='r3plus_driver',
        parameters=[LaunchConfiguration('params_file')],
        output='screen',
    )

    tf_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_laser',
        arguments=['0', '0', '0.15', '0', '0', '0', 'base_link', 'laser_frame'],
    )

    tf_camera = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_camera',
        arguments=['0.12', '0', '0.25', '0', '0', '0', 'base_link', 'camera_link'],
    )

    tf_imu = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_imu',
        arguments=['-0.06', '0.01', '0.01', '0', '0', '0', 'base_link', 'imu_link'],
    )

    ld = LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=params_file_default),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        driver_node,
        tf_laser,
        tf_camera,
        tf_imu,
    ])

    return ld
