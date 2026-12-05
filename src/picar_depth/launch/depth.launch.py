import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('picar_depth')
    default_config = os.path.join(pkg_share, 'config', 'depth_params.yaml')

    config_arg = DeclareLaunchArgument(
        'depth_config_file',
        default_value=default_config,
        description='Pfad zur YAML-Konfiguration fuer picar_depth (depth_node)'
    )

    depth_node = Node(
        package='picar_depth',
        executable='depth_node',
        name='depth_node',
        output='screen',
        parameters=[LaunchConfiguration('depth_config_file')],
    )

    return LaunchDescription([
        config_arg,
        depth_node,
    ])
