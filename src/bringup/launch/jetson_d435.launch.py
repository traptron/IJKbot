"""Run the Jetson D435 and optional QR reader on a local ROS graph."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    SetEnvironmentVariable,
    UnsetEnvironmentVariable,
)
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


BENCH_DOMAIN = '88'
LOOPBACK_DDS = (
    '<CycloneDDS><Domain><General><Interfaces>'
    '<NetworkInterface name="lo"/></Interfaces>'
    '<AllowMulticast>false</AllowMulticast></General>'
    '<Discovery><ParticipantIndex>auto</ParticipantIndex>'
    '<Peers><Peer address="127.0.0.1"/></Peers></Discovery>'
    '</Domain></CycloneDDS>'
)


def generate_launch_description() -> LaunchDescription:
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(__file__).with_name('realsense_laserscan.launch.py'))
        ),
        launch_arguments={
            'color_profile': LaunchConfiguration('color_profile'),
            'depth_profile': LaunchConfiguration('depth_profile'),
            'enable_depth_scan': 'false',
        }.items(),
    )
    qr = Node(
        package='vision_cpp',
        executable='qr_reader_node',
        name='jetson_bench_qr',
        condition=LaunchConfigurationEquals('qr_backend', 'opencv'),
        parameters=[{
            'image_topic': '/camera/color/image_raw/compressed',
            'trigger_topic': '~/take_photo',
            'state_filter_enabled': False,
            'snapshot_mode': False,
            'confirm_frames': 3,
            'save_snapshot': False,
        }],
        output='screen',
    )
    zxing_qr = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('vision'), 'launch', 'zxing_qr.launch.py',
        ])),
        condition=LaunchConfigurationEquals('qr_backend', 'zxing'),
        launch_arguments={
            'require_trigger': LaunchConfiguration('require_trigger'),
            'image_reliability': LaunchConfiguration('image_reliability'),
        }.items(),
    )
    aruco = Node(
        package='vision', executable='aruco_reader_node', name='jetson_bench_aruco',
        condition=IfCondition(LaunchConfiguration('enable_aruco')),
        parameters=[{
            'image_topic': '/camera/color/image_raw/compressed',
            'dictionary': LaunchConfiguration('aruco_dictionary'),
        }],
        output='screen',
    )
    return LaunchDescription([
        DeclareLaunchArgument('network_mode', default_value='bench', choices=['bench', 'shared'],
                              description='bench: локальный стенд; shared: общий ROS-граф с ноутбуком'),
        DeclareLaunchArgument('domain_id', default_value='42',
                              description='ROS_DOMAIN_ID общего графа в режиме shared'),
        DeclareLaunchArgument('enable_qr', default_value='false',
                              description='Decode QR locally from D435'),
        DeclareLaunchArgument('enable_aruco', default_value='false',
                              description='Read ArUco marker IDs locally from D435'),
        DeclareLaunchArgument('aruco_dictionary', default_value='DICT_6X6_250'),
        DeclareLaunchArgument('qr_backend', default_value='opencv', choices=['opencv', 'zxing']),
        DeclareLaunchArgument('require_trigger', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('image_reliability', default_value='best_effort',
                              choices=['best_effort', 'reliable']),
        DeclareLaunchArgument('color_profile', default_value='1920x1080x15'),
        DeclareLaunchArgument('depth_profile', default_value='848x480x15'),
        GroupAction([
            # Replace CLI peer settings and bind DDS traffic to loopback.
            SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp'),
            SetEnvironmentVariable('ROS_DOMAIN_ID', BENCH_DOMAIN,
                                   condition=LaunchConfigurationEquals('network_mode', 'bench')),
            SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('domain_id'),
                                   condition=LaunchConfigurationEquals('network_mode', 'shared')),
            SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'SYSTEM_DEFAULT',
                                   condition=LaunchConfigurationEquals('network_mode', 'bench')),
            SetEnvironmentVariable('CYCLONEDDS_URI', LOOPBACK_DDS,
                                   condition=LaunchConfigurationEquals('network_mode', 'bench')),
            UnsetEnvironmentVariable('ROS_STATIC_PEERS',
                                     condition=LaunchConfigurationEquals('network_mode', 'bench')),
            UnsetEnvironmentVariable('ROS_LOCALHOST_ONLY'),
            LogInfo(msg=f'D435 bench: CycloneDDS loopback, domain {BENCH_DOMAIN}',
                    condition=LaunchConfigurationEquals('network_mode', 'bench')),
            LogInfo(msg=['D435 shared: ROS domain ', LaunchConfiguration('domain_id'),
                         ', CycloneDDS network discovery'],
                    condition=LaunchConfigurationEquals('network_mode', 'shared')),
            camera,
            GroupAction([qr, zxing_qr], condition=IfCondition(LaunchConfiguration('enable_qr'))),
            aruco,
        ]),
    ])
