import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('picar_abs')
    default_config = os.path.join(pkg_share, 'config', 'abs_params.yaml')

    config_arg = DeclareLaunchArgument(
        'abs_config_file',
        default_value=default_config,
        description='Pfad zur YAML-Konfiguration fuer picar_abs (abs_node)'
    )

    abs_node = Node(
        package='picar_abs',
        executable='abs_node',
        name='abs_node',
        output='screen',
        parameters=[LaunchConfiguration('abs_config_file')],
    )

    return LaunchDescription([
        config_arg,
        abs_node,
    ])
