#!/usr/bin/env python3

import os
import uuid

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_bringup = get_package_share_directory('bringup')
    pkg_description = get_package_share_directory('description')
    pkg_driver = get_package_share_directory('driver')
    pkg_nav2 = get_package_share_directory('nav2')

    # Аргументы запуска
    declare_enable_camera = DeclareLaunchArgument(
        'enable_camera',
        default_value='false',
        description='Запускать ли RealSense D435 и глубинный скан /depth/scan (по умолчанию false, RealSense снята)'
    )

    declare_enable_motors = DeclareLaunchArgument(
        'enable_motors',
        default_value='true',
        description='Запускать ли ноду драйвера сервоприводов STS3215'
    )

    declare_enable_lidar = DeclareLaunchArgument(
        'enable_lidar',
        default_value='true',
        description='Запускать ли драйвер RPLIDAR A2M8 и публиковать LaserScan в /scan'
    )

    declare_lidar_serial_port = DeclareLaunchArgument(
        'lidar_serial_port',
        default_value='/dev/ttyUSB0',
        description='Последовательный порт RPLIDAR; приводы используют /dev/ttySTS'
    )

    declare_lidar_serial_baudrate = DeclareLaunchArgument(
        'lidar_serial_baudrate',
        default_value='115200',
        description='Скорость последовательного порта RPLIDAR A2M8'
    )

    declare_mock_hardware = DeclareLaunchArgument(
        'mock_hardware',
        default_value='false',
        description='Симуляция моторов без UART (false на реальном роботе)'
    )

    declare_enable_twist_mux = DeclareLaunchArgument(
        'enable_twist_mux', default_value='true',
        description='Арбитраж команд /cmd_vel_joy, /cmd_vel_sm и /cmd_vel_emergency'
    )

    declare_color_profile = DeclareLaunchArgument(
        'color_profile',
        default_value='1920x1080x15',
        description='Профиль цветной камеры RealSense: разрешение и FPS'
    )

    declare_depth_profile = DeclareLaunchArgument(
        'depth_profile',
        default_value='848x480x15',
        description='Профиль модуля глубины RealSense: разрешение и FPS'
    )

    declare_scan_config_file = DeclareLaunchArgument(
        'scan_config_file',
        default_value=os.path.join(pkg_bringup, 'config', 'realsense_laserscan.yaml'),
        description='Путь к конфигурационному файлу для depthimage_to_laserscan'
    )

    declare_driver_params_file = DeclareLaunchArgument(
        'driver_params_file',
        default_value=os.path.join(pkg_driver, 'config', 'params.yaml'),
        description='Путь к конфигурационному файлу драйвера STS3215'
    )

    declare_max_linear_velocity = DeclareLaunchArgument(
        'max_linear_velocity',
        default_value='0.25',
        description='Аппаратный потолок линейной скорости в драйвере (м/с)'
    )

    declare_motors_serial_port = DeclareLaunchArgument(
        'motors_serial_port',
        default_value='/dev/ttySTS',
        description='Последовательный порт драйвера моторов STS3215'
    )

    declare_wheel_diameter = DeclareLaunchArgument(
        'wheel_diameter',
        default_value='0.075',
        description='Калиброванный диаметр колес (м)'
    )

    declare_wheel_separation = DeclareLaunchArgument(
        'wheel_separation',
        default_value='0.225',
        description='Калиброванная колея ведущих колес (м)'
    )

    enable_camera = LaunchConfiguration('enable_camera')
    enable_motors = LaunchConfiguration('enable_motors')
    enable_lidar = LaunchConfiguration('enable_lidar')
    lidar_serial_port = LaunchConfiguration('lidar_serial_port')
    lidar_serial_baudrate = LaunchConfiguration('lidar_serial_baudrate')
    mock_hardware = LaunchConfiguration('mock_hardware')
    color_profile = LaunchConfiguration('color_profile')
    depth_profile = LaunchConfiguration('depth_profile')
    scan_config_file = LaunchConfiguration('scan_config_file')
    driver_params_file = LaunchConfiguration('driver_params_file')
    max_linear_velocity = LaunchConfiguration('max_linear_velocity')
    motors_serial_port = LaunchConfiguration('motors_serial_port')
    wheel_diameter = LaunchConfiguration('wheel_diameter')
    wheel_separation = LaunchConfiguration('wheel_separation')

    # 1. Описание робота и публикация TF-дерева (Robot State Publisher)
    rsp_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_description, 'launch', 'rsp.launch.py')
        ),
        launch_arguments={
            'robot_model': LaunchConfiguration('robot_model'),
            'sensor_mounts_file': LaunchConfiguration('sensor_mounts_file'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
    )

    # 2. Сенсорный пайплайн (RealSense D435 + LaserScan)
    realsense_laserscan_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_bringup, 'launch', 'realsense_laserscan.launch.py')
        ),
        condition=IfCondition(enable_camera),
        launch_arguments={
            'color_profile': color_profile,
            'depth_profile': depth_profile,
            'scan_config_file': scan_config_file,
        }.items()
    )

    # 3. Драйвер приводов STS3215 (C++ нода из пакета driver)
    motor_driver_node = Node(
        package='driver',
        executable='diff_drive_node',
        name='diff_drive_node',
        output='screen',
        parameters=[
            driver_params_file,
            {
                'mock_hardware': ParameterValue(mock_hardware, value_type=bool),
                'max_linear_velocity': ParameterValue(max_linear_velocity, value_type=float),
                'serial_port': motors_serial_port,
                'wheel_diameter': ParameterValue(wheel_diameter, value_type=float),
                'wheel_separation': ParameterValue(wheel_separation, value_type=float),
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            }
        ],
        condition=IfCondition(enable_motors),
        remappings=[('cmd_vel', LaunchConfiguration('motor_cmd_vel_topic'))],
    )

    twist_mux_node = Node(
        package='twist_mux', executable='twist_mux', name='twist_mux',
        output='screen',
        parameters=[os.path.join(pkg_nav2, 'config', 'twist_mux.yaml')],
        remappings=[('cmd_vel_out', '/cmd_vel_mux')],
        condition=IfCondition(LaunchConfiguration('enable_twist_mux')),
    )

    rplidar_node = Node(
        package='bringup',
        executable='sensor_supervisor.py',
        arguments=['lidar'],
        name='rplidar_a2m8',
        output='screen',
        parameters=[{
            'channel_type': 'serial',
            'serial_port': lidar_serial_port,
            'serial_baudrate': lidar_serial_baudrate,
            'frame_id': 'lidar_link',
            # Mirror left/right for the installed lidar; mounting yaw stays in TF.
            'inverted': True,
            'angle_compensate': True,
            'scan_mode': 'Standard',
        }],
        remappings=[('scan', '/scan_raw')],
        condition=IfCondition(enable_lidar)
    )

    lidar_self_filter = Node(
        package='laser_filters',
        executable='scan_to_scan_filter_chain',
        output='screen',
        parameters=[os.path.join(pkg_bringup, 'config', 'lidar_self_filter.yaml')],
        remappings=[('scan', '/scan_raw'), ('scan_filtered', '/scan')],
        condition=IfCondition(enable_lidar)
    )

    return LaunchDescription([
        DeclareLaunchArgument('robot_model', default_value='legacy'),
        DeclareLaunchArgument('sensor_mounts_file', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('motor_cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('monitor_cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('enable_brushes', default_value='false'),
        DeclareLaunchArgument('brush_port', default_value='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C4C203898-if00'),
        Node(package='bringup', executable='brush_driver.py', output='screen',
             parameters=[{'port': LaunchConfiguration('brush_port')}],
             condition=IfCondition(LaunchConfiguration('enable_brushes'))),
        declare_enable_camera,
        declare_enable_motors,
        declare_enable_lidar,
        declare_lidar_serial_port,
        declare_lidar_serial_baudrate,
        declare_mock_hardware,
        declare_enable_twist_mux,
        declare_color_profile,
        declare_depth_profile,
        declare_scan_config_file,
        declare_driver_params_file,
        declare_max_linear_velocity,
        declare_motors_serial_port,
        declare_wheel_diameter,
        declare_wheel_separation,
        rsp_launch,
        realsense_laserscan_launch,
        motor_driver_node,
        twist_mux_node,
        Node(package='bringup', executable='robot_monitor.py', name='ijk_robot_monitor', output='screen',
             remappings=[('/cmd_vel', LaunchConfiguration('monitor_cmd_vel_topic'))],
             parameters=[{'launch_session':uuid.uuid4().hex}], respawn=True, respawn_delay=.2),
        rplidar_node,
        lidar_self_filter,
    ])
