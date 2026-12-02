import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('picar_ws2812')
    default_config = os.path.join(pkg_share, 'config', 'ws2812_params.yaml')

    config_arg = DeclareLaunchArgument(
        'ws2812_config_file',
        default_value=default_config,
        description='Pfad zur YAML-Konfiguration fuer picar_ws2812 (ws2812_mode_node)'
    )

    mode_node = Node(
        package='picar_ws2812',
        executable='ws2812_mode_node',
        name='ws2812_mode_node',
        output='screen',
        parameters=[LaunchConfiguration('ws2812_config_file')],
    )

    return LaunchDescription([
        config_arg,
        mode_node,
    ])
