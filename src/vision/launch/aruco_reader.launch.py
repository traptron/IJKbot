"""Start ArUco recognition on an existing D435 compressed colour topic."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('image_topic', default_value='/camera/color/image_raw/compressed'),
        DeclareLaunchArgument('dictionary', default_value='DICT_6X6_250'),
        Node(
            package='vision', executable='aruco_reader_node', name='aruco_reader_node',
            output='screen', parameters=[{
                'image_topic': LaunchConfiguration('image_topic'),
                'dictionary': LaunchConfiguration('dictionary'),
            }],
        ),
    ])
