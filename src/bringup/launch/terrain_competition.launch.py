"""Onboard competition with a measured bridge reference and AMCL."""

import json
from pathlib import Path
import tempfile
import sys

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def bridge_costmaps(params, reference):
    for name in ('local_costmap', 'global_costmap'):
        local = name == 'local_costmap'
        costmap = params[name][name]['ros__parameters']
        costmap['global_frame'] = 'map'
        costmap['update_frequency'] = 5.
        costmap['plugins'].insert(-1, 'bridge_layer')
        costmap['bridge_layer'] = {
            'plugin': 'terrain::BridgeLayer', 'block_unobserved': local,
        }
        if not reference.get('crossings'):
            continue
        if not local:
            costmap['bridge_layer']['topic'] = '/terrain/planner_grid'
        if reference.get('filter_lidar_surface'):
            obstacles = costmap['obstacle_layer']
            obstacles['observation_sources'] = 'scan bridge_scan'
            obstacles['bridge_scan'] = dict(obstacles['scan'], topic='/terrain/obstacle_scan', clearing=False)
            obstacles['scan']['marking'] = False
        depth = dict(topic='/navigation/depth_points', data_type='PointCloud2',
                     min_obstacle_height=.025, max_obstacle_height=.40, sensor_frame='camera_link',
                     marking=True, clearing=False, expected_update_rate=.5,
                     obstacle_min_range=.15, obstacle_max_range=2.5,
                     raytrace_min_range=0., raytrace_max_range=2.5)
        costmap['plugins'].insert(costmap['plugins'].index('bridge_layer'), 'depth_voxels')
        costmap['depth_voxels'] = {
            'plugin': 'terrain::FloorVoxelLayer', 'observation_sources': 'depth depth_clear',
            'origin_z': 0., 'z_resolution': .025, 'z_voxels': 16, 'max_obstacle_height': .40,
            'mark_threshold': 0, 'unknown_threshold': 15, 'depth': depth,
            'depth_clear': dict(depth, min_obstacle_height=-.035, marking=False, clearing=True),
        }


def setup(context, temporary):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    bringup = Path(get_package_share_directory('bringup'))
    nav2 = Path(get_package_share_directory('nav2'))
    reference = Path(arg('bridge_reference')).expanduser().resolve(strict=True)
    data = json.loads(reference.read_text())
    x, y, yaw = map(float, data['start_pose'])
    speed = float(data['calibration']['max_speed_m_s'])
    if not 0.03 <= speed <= .15:
        raise ValueError('Calibrate the bridge speed on the bench first')
    map_path = Path(arg('map')).resolve(strict=True)
    if data.get('crossings'):
        sys.path.insert(0, str(Path(get_package_prefix('terrain')) / 'lib/terrain'))
        from surface import navigation_map

        map_path = navigation_map(map_path, reference, Path(temporary.name))

    params = yaml.safe_load((nav2 / 'config/nav2_params.yaml').read_text())
    bridge_costmaps(params, data)
    amcl = params['amcl']['ros__parameters']
    # Keep the estimate stamped on every scan, including while waiting at a ramp.
    amcl.update(update_min_a=-1., update_min_d=-1., transform_tolerance=.15)
    params['planner_server']['ros__parameters']['GridBased']['allow_unknown'] = False
    controller = params['controller_server']['ros__parameters']
    controller['FollowPath']['desired_linear_vel'] = speed
    if data.get('crossings'):
        params['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = str(
            bringup/'config/competition_to_pose.xml')
        controller['general_goal_checker'].update(xy_goal_tolerance=.05, yaw_goal_tolerance=.15)
        controller['controller_plugins'].append('CrossBridge')
        controller['goal_checker_plugins'].append('bridge_goal_checker')
        controller['CrossBridge'] = dict(controller['FollowPath'], use_rotate_to_heading=False,
                                         allow_reversing=False, lookahead_dist=.20)
        controller['bridge_goal_checker'] = dict(controller['general_goal_checker'], xy_goal_tolerance=.035,
                                                 yaw_goal_tolerance=3.15)
    params_file = Path(temporary.name) / 'nav2.yaml'
    params_file.write_text(yaml.safe_dump(params))

    def include(path, **arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items())

    sim = arg('use_sim_time')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    actions = [
        include(bringup / 'launch/robot.launch.py',
                enable_camera='false', enable_lidar='false' if arg('replay') == 'true' else arg('enable_lidar'),
                enable_motors='false' if arg('replay') == 'true' else arg('enable_motors'),
                mock_hardware=arg('mock_hardware'), max_linear_velocity=str(speed),
                robot_model=arg('robot_model'),
                wheel_diameter=arg('wheel_diameter'), wheel_separation=arg('wheel_separation'),
                lidar_serial_port=arg('lidar_serial_port'), lidar_serial_baudrate=arg('lidar_serial_baudrate'),
                motors_serial_port=arg('motors_serial_port'),
                motor_cmd_vel_topic='/cmd_vel_terrain_safe',
                monitor_cmd_vel_topic='/cmd_vel_terrain_input',
                sensor_mounts_file=arg('sensor_mounts_file'), use_sim_time=sim),
        include(bringup / 'launch/rgbd.launch.py', replay=arg('replay'), use_sim_time=sim,
                color_profile=arg('color_profile')),
        include(nav2 / 'launch/navigation.launch.py', use_amcl='true', use_twist_mux='false',
                params_file=str(params_file), map=str(map_path), use_sim_time=sim,
                initial_x=str(x), initial_y=str(y), initial_yaw=str(yaw)),
        Node(package='terrain', executable='bridge_guard.py', output='screen', parameters=[{
            'reference': str(reference), 'use_sim_time': use_sim_time,
        }]),
        Node(package='terrain', executable='replay_odometry.py', output='screen',
             condition=IfCondition(LaunchConfiguration('replay')),
             parameters=[{'use_sim_time': use_sim_time}]),
        Node(
            package='vision_cpp', executable='qr_reader_node', output='screen',
            condition=IfCondition(LaunchConfiguration('enable_qr')),
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ]
    if model_path := arg('victim_model_path'):
        vision = Path(get_package_share_directory('vision'))
        actions.append(include(vision / 'launch/victim_yolo.launch.py',
                               model_path=model_path, use_sim_time=sim))
    return actions


def generate_launch_description():
    temporary = tempfile.TemporaryDirectory(prefix='ijk-terrain-')
    defaults = {
        'map': '', 'bridge_reference': '', 'mock_hardware': 'true', 'enable_lidar': 'true', 'enable_motors': 'true',
        'replay': 'false', 'use_sim_time': 'false', 'sensor_mounts_file': '',
        'robot_model': 'locking_deck',
        'enable_qr': 'true', 'lidar_serial_port': '/dev/ttyUSB0',
        'victim_model_path': '',
        'color_profile': '640x480x15',
        'lidar_serial_baudrate': '115200', 'motors_serial_port': '/dev/ttySTS',
        'wheel_diameter': '.075', 'wheel_separation': '.225',
    }
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()),
        OpaqueFunction(function=setup, args=[temporary]),
    ])
