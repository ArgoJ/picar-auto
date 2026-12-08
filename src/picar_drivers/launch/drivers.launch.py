import math
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('picar_drivers')
    default_config = os.path.join(pkg_share, 'config', 'picar_params.yaml')

    config_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config,
        description='Pfad zur zentralen YAML-Konfiguration fuer die PiCar Treiber'
    )

    launch_camera_arg = DeclareLaunchArgument(
        'launch_camera',
        default_value='true',
        description='Startet die Pi-Kamera (camera_ros)'
    )

    launch_arm_camera_arg = DeclareLaunchArgument(
        'launch_arm_camera',
        default_value='true',
        description='Startet die 2. USB-Kamera am Roboterarm (camera_ros / arm_camera)'
    )

    launch_camera_tf_arg = DeclareLaunchArgument(
        'launch_camera_tf',
        default_value='true',
        description='Startet statische Kamera-TF2-Transforms (deaktivieren, wenn URDF/robot_state_publisher aktiv ist)'
    )

    launch_imu_filter_arg = DeclareLaunchArgument(
        'launch_imu_filter',
        default_value='true',
        description='Startet imu_filter_madgwick (picar/imu/data -> picar/imu/data_filtered mit 3D-Orientierung)'
    )

    launch_joy_arg = DeclareLaunchArgument(
        'launch_joy',
        default_value='true',
        description='Startet joy_node und joy_teleop (bei App-Bridge-Betrieb deaktivieren)'
    )

    teleop_cmd_vel_topic_arg = DeclareLaunchArgument(
        'teleop_cmd_vel_topic',
        default_value='/cmd_vel',
        description='Ziel-Topic fuer joy_teleop (z.B. /cmd_vel_raw wenn picar_abs vorgeschaltet ist)'
    )

    config_file = LaunchConfiguration('config_file')
    teleop_cmd_vel_topic = LaunchConfiguration('teleop_cmd_vel_topic')
    servo_aux_cmd_vel = PythonExpression([
        "'picar/motor/cmd_vel' if '", teleop_cmd_vel_topic, "' == '/cmd_vel' else '", teleop_cmd_vel_topic, "'"
    ])
    camera_tf_condition = IfCondition(PythonExpression([
        "'", LaunchConfiguration('launch_camera'), "'.lower() == 'true' and '",
        LaunchConfiguration('launch_camera_tf'), "'.lower() == 'true'"
    ]))

    # System-libcamera vor /opt/ros/lyrical/lib laden, damit Pi-5 rp1_cfe_downstream erkannt wird
    sys_lib_dir = '/usr/lib/aarch64-linux-gnu'
    existing_ld = os.environ.get('LD_LIBRARY_PATH', '')
    camera_ld_path = f'{sys_lib_dir}:{existing_ld}' if existing_ld else sys_lib_dir

    nodes = [
        Node(
            package='picar_drivers',
            executable='led_node',
            name='led_node',
            output='screen',
            parameters=[config_file]
        ),
        Node(
            package='picar_drivers',
            executable='ws2812_node',
            name='ws2812_node',
            output='screen',
            parameters=[config_file]
        ),
        Node(
            package='picar_drivers',
            executable='buzzer_node',
            name='buzzer_node',
            output='screen',
            parameters=[config_file]
        ),
        Node(
            package='picar_drivers',
            executable='ultrasonic_node',
            name='ultrasonic_node',
            output='screen',
            parameters=[config_file]
        ),
        Node(
            package='picar_drivers',
            executable='oled_node',
            name='oled_node',
            output='screen',
            parameters=[config_file]
        ),
        Node(
            package='picar_drivers',
            executable='motor_node',
            name='motor_node',
            output='screen',
            parameters=[config_file]
        ),
        Node(
            package='picar_drivers',
            executable='servo_node',
            name='servo_node',
            output='screen',
            parameters=[config_file],
            remappings=[('picar/motor/cmd_vel', servo_aux_cmd_vel)]
        ),
        Node(
            package='picar_drivers',
            executable='mpu6050_node',
            name='mpu6050_node',
            output='screen',
            parameters=[config_file]
        ),
        Node(
            package='imu_filter_madgwick',
            executable='imu_filter_madgwick_node',
            name='imu_filter',
            output='screen',
            parameters=[config_file],
            remappings=[
                ('imu/data_raw', 'picar/imu/data'),
                ('imu/data', 'picar/imu/data_filtered'),
            ],
            condition=IfCondition(LaunchConfiguration('launch_imu_filter'))
        ),
        Node(
            package='picar_drivers',
            executable='battery_node',
            name='battery_node',
            output='screen',
            parameters=[config_file]
        ),
        Node(
            package='camera_ros',
            executable='camera_node',
            name='camera',
            output='screen',
            parameters=[config_file],
            additional_env={'LD_LIBRARY_PATH': camera_ld_path},
            condition=IfCondition(LaunchConfiguration('launch_camera'))
        ),
        Node(
            package='camera_ros',
            executable='camera_node',
            name='arm_camera',
            output='screen',
            parameters=[config_file],
            remappings=[('set_camera_info', 'arm_camera/set_camera_info')],
            additional_env={'LD_LIBRARY_PATH': camera_ld_path},
            condition=IfCondition(LaunchConfiguration('launch_arm_camera'))
        ),
        # Kamera-TF2: Querformat (physisch 180° kopfueber, per camera_ros orientation=180 aufgerichtet -> roll=0) -> REP-103 Optical Frame
        # TODO: x, y, z [m] & ggf. pitch [rad] relativ zu base_link am PiCar ausmessen
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_link_tf_pub',
            output='screen',
            arguments=[
                '--x', '0.0', '--y', '0.0', '--z', '0.0',
                '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                '--frame-id', 'base_link', '--child-frame-id', 'camera_link',
            ],
            condition=camera_tf_condition
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_optical_tf_pub',
            output='screen',
            arguments=[
                '--x', '0.0', '--y', '0.0', '--z', '0.0',
                '--roll', str(-math.pi / 2), '--pitch', '0.0', '--yaw', str(-math.pi / 2),
                '--frame-id', 'camera_link', '--child-frame-id', 'camera_optical_frame',
            ],
            condition=camera_tf_condition
        ),

        # Joystick Node
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen',
            parameters=[config_file],
            condition=IfCondition(LaunchConfiguration('launch_joy'))
        ),

        # Teleop Node
        Node(
            package='joy_teleop',
            executable='joy_teleop',
            name='joy_teleop',
            output='screen',
            parameters=[config_file],
            remappings=[('/cmd_vel', teleop_cmd_vel_topic)],
            condition=IfCondition(LaunchConfiguration('launch_joy'))
        ),
    ]

    return LaunchDescription([
        config_arg,
        launch_camera_arg,
        launch_arm_camera_arg,
        launch_camera_tf_arg,
        launch_imu_filter_arg,
        launch_joy_arg,
        teleop_cmd_vel_topic_arg,
    ] + nodes)

