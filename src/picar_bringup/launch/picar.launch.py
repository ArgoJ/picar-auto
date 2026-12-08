#!/usr/bin/env python3
"""
picar.launch.py - Zentraler Systemstart fuer PiCar-Treiber, Teleop und Roboterarm
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource


def generate_launch_description():
    drivers_share = get_package_share_directory('picar_drivers')
    description_share = get_package_share_directory('picar_description')
    abs_share = get_package_share_directory('picar_abs')
    ws2812_share = get_package_share_directory('picar_ws2812')
    arm_launch_share = get_package_share_directory('picar_arm_launch')
    foxglove_share = get_package_share_directory('foxglove_bridge')

    default_config = os.path.join(drivers_share, 'config', 'picar_params.yaml')
    default_abs_config = os.path.join(abs_share, 'config', 'abs_params.yaml')
    default_ws2812_config = os.path.join(ws2812_share, 'config', 'ws2812_params.yaml')
    try:
        default_safety_config = os.path.join(
            get_package_share_directory('picar_arm_safety'),
            'config',
            'safety_params.yaml',
        )
        if not os.path.isfile(default_safety_config):
            default_safety_config = ''
    except PackageNotFoundError:
        default_safety_config = ''

    config_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config,
        description='Pfad zur zentralen YAML-Konfiguration fuer picar_drivers und Teleop'
    )

    abs_config_arg = DeclareLaunchArgument(
        'abs_config_file',
        default_value=default_abs_config,
        description='Pfad zur YAML-Konfiguration fuer picar_abs (abs_node)'
    )

    ws2812_config_arg = DeclareLaunchArgument(
        'ws2812_config_file',
        default_value=default_ws2812_config,
        description='Pfad zur YAML-Konfiguration fuer picar_ws2812 (ws2812_mode_node)'
    )

    safety_config_arg = DeclareLaunchArgument(
        'safety_config_file',
        default_value=default_safety_config,
        description='Pfad zur YAML-Konfiguration fuer picar_arm_safety_node'
    )

    log_level_arg = DeclareLaunchArgument(
        'log_level',
        default_value='info',
        description='Log-Level fuer den Roboterarm (debug, info, warn, error)'
    )

    launch_drivers_arg = DeclareLaunchArgument(
        'launch_drivers',
        default_value='true',
        description='Startet picar_drivers (inkl. motor_node, servo_node, Sensoren, camera_ros & joy/teleop)'
    )

    launch_camera_arg = DeclareLaunchArgument(
        'launch_camera',
        default_value='true',
        description='Startet die Pi-Kamera (camera_ros) innerhalb von picar_drivers'
    )

    launch_arm_camera_arg = DeclareLaunchArgument(
        'launch_arm_camera',
        default_value='true',
        description='Startet die 2. USB-Kamera am Roboterarm (arm_camera) innerhalb von picar_drivers'
    )

    launch_imu_filter_arg = DeclareLaunchArgument(
        'launch_imu_filter',
        default_value='true',
        description='Startet imu_filter_madgwick (picar/imu/data -> picar/imu/data_filtered)'
    )

    launch_arm_arg = DeclareLaunchArgument(
        'launch_arm',
        default_value='true',
        description='Startet das PiCar-Arm System (picar_arm_safety + arm_handler_node)'
    )

    launch_kalibration_arg = DeclareLaunchArgument(
        'launch_kalibration',
        default_value='false',
        description='Optional: Startet zusaetzlich kalibration_service_node'
    )

    launch_foxglove_arg = DeclareLaunchArgument(
        'launch_foxglove',
        default_value='false',
        description='Startet foxglove_bridge fuer Foxglove Studio'
    )

    foxglove_port_arg = DeclareLaunchArgument(
        'foxglove_port',
        default_value='8765',
        description='WebSocket-Port fuer foxglove_bridge'
    )

    launch_description_arg = DeclareLaunchArgument(
        'launch_description',
        default_value='true',
        description='Startet robot_state_publisher mit dem PiCar-URDF-Modell'
    )

    launch_abs_arg = DeclareLaunchArgument(
        'launch_abs',
        default_value='true',
        description='Startet picar_abs (ABS-Bremse auf Joystick-Taste B / /picar/brake)'
    )

    launch_ws2812_arg = DeclareLaunchArgument(
        'launch_ws2812',
        default_value='true',
        description='Startet picar_ws2812 (Lichtmodi Normal/Atmen/Polizei + ABS-Bremslicht)'
    )

    launch_app_bridge_arg = DeclareLaunchArgument(
        'launch_app_bridge',
        default_value='true',
        description='Startet picar_app_bridge statt joy_node/joy_teleop (exklusiv)'
    )

    app_bridge_port_arg = DeclareLaunchArgument(
        'app_bridge_port',
        default_value='8080',
        description='HTTP/WebSocket-Port fuer picar_app_bridge'
    )

    # 1. Alle PiCar Hardware-Treiber & Controller (inkl. motor_node, servo_node & camera_ros)
    drivers_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(drivers_share, 'launch', 'drivers.launch.py')
        ),
        launch_arguments={
            'config_file': LaunchConfiguration('config_file'),
            'launch_camera': LaunchConfiguration('launch_camera'),
            'launch_arm_camera': LaunchConfiguration('launch_arm_camera'),
            'launch_imu_filter': LaunchConfiguration('launch_imu_filter'),
            'launch_joy': PythonExpression([
                "'false' if '", LaunchConfiguration('launch_app_bridge'), "'.lower() == 'true' else 'true'"
            ]),
            'launch_camera_tf': PythonExpression([
                "'false' if '", LaunchConfiguration('launch_description'), "'.lower() == 'true' else 'true'"
            ]),
            'teleop_cmd_vel_topic': PythonExpression([
                "'/cmd_vel_raw' if '", LaunchConfiguration('launch_abs'), "'.lower() == 'true' else '/cmd_vel'"
            ]),
        }.items(),
        condition=IfCondition(LaunchConfiguration('launch_drivers')),
    )

    # 2. Roboterarm (Safety MPC + Arm Handler); servo_node nur mitstarten, wenn drivers aus sind
    arm_launch_args = {
        'config_file': LaunchConfiguration('config_file'),
        'launch_driver': PythonExpression([
            "'false' if '", LaunchConfiguration('launch_drivers'), "'.lower() == 'true' else 'true'"
        ]),
        'log_level': LaunchConfiguration('log_level'),
    }
    if default_safety_config:
        arm_launch_args['safety_config_file'] = LaunchConfiguration('safety_config_file')

    arm_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(arm_launch_share, 'launch', 'arm_mpc.launch.py')
        ),
        launch_arguments=arm_launch_args.items(),
        condition=IfCondition(LaunchConfiguration('launch_arm')),
    )

    # 3. Optionaler Kalibrierungsservice
    kalibration_node = Node(
        package='picar_kalibration',
        executable='kalibration_service_node',
        name='kalibration_service_node',
        output='screen',
        parameters=[{'config_file': LaunchConfiguration('config_file')}],
        condition=IfCondition(LaunchConfiguration('launch_kalibration')),
    )

    # 4. Foxglove Bridge (WebSocket-Server fuer Foxglove Studio)
    foxglove_launch = IncludeLaunchDescription(
        XMLLaunchDescriptionSource(
            os.path.join(foxglove_share, 'launch', 'foxglove_bridge_launch.xml')
        ),
        launch_arguments={
            'port': LaunchConfiguration('foxglove_port'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('launch_foxglove')),
    )

    # 5. URDF / robot_state_publisher (statische & dynamische Robot-Transforms)
    description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(description_share, 'launch', 'description.launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('launch_description')),
    )

    # 6. IMU-gestuetztes ABS-Bremssystem (Taste B am Joystick + /picar/brake)
    abs_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(abs_share, 'launch', 'abs.launch.py')
        ),
        launch_arguments={
            'abs_config_file': LaunchConfiguration('abs_config_file'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('launch_abs')),
    )

    # 7. WS2812 Lichtmodi (Normal, Atmen, Polizei) + ABS-Rotlicht
    ws2812_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ws2812_share, 'launch', 'ws2812.launch.py')
        ),
        launch_arguments={
            'ws2812_config_file': LaunchConfiguration('ws2812_config_file'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('launch_ws2812')),
    )

    # 8. Mobile App Bridge (HTTP MJPEG Streams + WebSocket Steuerung/Telemetrie) - exklusiv zu joy/teleop
    app_bridge_node = Node(
        package='picar_app_bridge',
        executable='app_bridge_node',
        name='app_bridge_node',
        output='screen',
        parameters=[{
            'port': ParameterValue(LaunchConfiguration('app_bridge_port'), value_type=int),
            'cmd_vel_topic': PythonExpression([
                "'/cmd_vel_raw' if '", LaunchConfiguration('launch_abs'), "'.lower() == 'true' else '/cmd_vel'"
            ]),
        }],
        condition=IfCondition(LaunchConfiguration('launch_app_bridge')),
    )

    return LaunchDescription([
        config_arg,
        abs_config_arg,
        ws2812_config_arg,
        safety_config_arg,
        log_level_arg,
        launch_drivers_arg,
        launch_camera_arg,
        launch_arm_camera_arg,
        launch_imu_filter_arg,
        launch_arm_arg,
        launch_kalibration_arg,
        launch_foxglove_arg,
        foxglove_port_arg,
        launch_description_arg,
        launch_abs_arg,
        launch_ws2812_arg,
        launch_app_bridge_arg,
        app_bridge_port_arg,
        drivers_launch,
        arm_launch,
        kalibration_node,
        foxglove_launch,
        description_launch,
        abs_launch,
        ws2812_launch,
        app_bridge_node,
    ])
