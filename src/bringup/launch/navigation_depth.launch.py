"""Navigate a saved RGB-D map projection with live small-obstacle voxel layers."""

from pathlib import Path
import sys
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


MAX_LINEAR_VELOCITY = 0.20
GOAL_APPROACH_DISTANCE = 0.25


def navigation_params(params, speed_limit):
    """Use live 3D observations in both costmaps while retaining lidar and inflation."""
    inflation_cost_scaling_factor = 20.0
    for name in ('local_costmap', 'global_costmap'):
        costmap = params[name][name]['ros__parameters']
        # Keep the footprint clearance and inflation radius. A steeper gradient
        # makes the surrounding traversable cells less expensive in narrow lanes.
        costmap['inflation_layer']['cost_scaling_factor'] = inflation_cost_scaling_factor
        costmap['plugins'].insert(-1, 'depth_voxels')
        costmap['depth_voxels'] = {
            'plugin': 'terrain::FloorVoxelLayer',
            'enabled': True,
            'origin_z': 0.0, 'z_resolution': 0.025, 'z_voxels': 16,
            'max_obstacle_height': 0.4,
            'mark_threshold': 0, 'unknown_threshold': 15,
            'observation_sources': 'depth depth_clear',
            'depth': {
                'topic': '/navigation/depth_points', 'data_type': 'PointCloud2',
                'min_obstacle_height': 0.025, 'max_obstacle_height': 0.4,
                'marking': True, 'clearing': False,
                'observation_persistence': 0.0, 'expected_update_rate': 0.5,
                'obstacle_min_range': 0.15, 'obstacle_max_range': 2.5,
                'raytrace_min_range': 0.0, 'raytrace_max_range': 2.5,
            },
        }
        # Clearing uses floor returns too. The marking source's height filter
        # would otherwise discard those rays and leave removed objects occupied.
        costmap['depth_voxels']['depth_clear'] = {
            **costmap['depth_voxels']['depth'],
            'min_obstacle_height': -0.035, 'marking': False, 'clearing': True,
        }
    local = params['local_costmap']['local_costmap']['ros__parameters']
    local.update(resolution=0.02, width=3, height=3)
    controller = params['controller_server']['ros__parameters']
    controller['general_goal_checker'].update(xy_goal_tolerance=0.07, yaw_goal_tolerance=0.20)
    controller['progress_checker'].update(
        plugin='nav2_controller::PoseProgressChecker', required_movement_angle=0.35)
    # Keep the 18 cm lookahead at low speed and look farther ahead at cruise speed.
    controller['FollowPath'].update(
        desired_linear_vel=speed_limit,
        use_velocity_scaled_lookahead_dist=True,
        min_lookahead_dist=0.18,
        max_lookahead_dist=0.24,
        lookahead_time=1.2,
        approach_velocity_scaling_dist=GOAL_APPROACH_DISTANCE,
        cost_scaling_dist=0.24,
        inflation_cost_scaling_factor=inflation_cost_scaling_factor,
    )
    smoother = params['velocity_smoother']['ros__parameters']
    smoother['max_velocity'][0] = speed_limit
    smoother['min_velocity'][0] = max(smoother['min_velocity'][0], -speed_limit)
    params['planner_server']['ros__parameters']['GridBased']['allow_unknown'] = False
    return params


def setup(context, temporary):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    bringup = Path(get_package_share_directory('bringup'))
    nav2 = Path(get_package_share_directory('nav2'))
    map_path = Path(arg('map')).expanduser().resolve(strict=True)
    speed_limit = float(arg('max_linear_velocity'))
    if not 0 < speed_limit <= MAX_LINEAR_VELOCITY:
        raise ValueError(f'max_linear_velocity must be in (0, {MAX_LINEAR_VELOCITY}] m/s')
    reference = None
    if profile := arg('ramp_profile'):
        if arg('use_amcl') != 'true':
            raise ValueError('The ramp profile requires AMCL localization')
        sys.path.insert(0, str(Path(get_package_prefix('terrain')) / 'lib/terrain'))
        from ramp_profile import MAX_SPEED, build_ramp

        map_path, reference = build_ramp(map_path, Path(profile), Path(temporary.name))
        speed_limit = min(speed_limit, MAX_SPEED)
    params = navigation_params(
        yaml.safe_load((nav2 / 'config/nav2_params.yaml').read_text()), speed_limit)
    params['bt_navigator']['ros__parameters'].update(
        default_server_timeout=500,  # milliseconds for action acknowledgement on Orin
        default_nav_to_pose_bt_xml=str(bringup / 'config/navigate_depth_to_pose.xml'),
        goal_reached_tol=GOAL_APPROACH_DISTANCE,
    )
    if reference is not None:
        params['amcl']['ros__parameters'].update(update_min_a=-1., update_min_d=-1., transform_tolerance=.15)
        for name in ('global_costmap', 'local_costmap'):
            costmap = params[name][name]['ros__parameters']
            costmap.update(global_frame='map', update_frequency=5.)
            for source in ('depth', 'depth_clear'):
                costmap['depth_voxels'][source]['sensor_frame'] = 'camera_link'
            costmap['plugins'].insert(-1, 'bridge_layer')
            costmap['bridge_layer'] = {
                'plugin': 'terrain::BridgeLayer', 'block_unobserved': name == 'local_costmap',
            }
        controller = params['controller_server']['ros__parameters']
        controller['general_goal_checker'].update(xy_goal_tolerance=.035, yaw_goal_tolerance=3.15)
        controller['FollowPath'].update(use_rotate_to_heading=False)
        params['bt_navigator']['ros__parameters'].update(
            navigators=['navigate_to_pose'],
            default_nav_to_pose_bt_xml=str(bringup / 'config/navigate_ramp_to_pose.xml'),
        )
    params_path = Path(temporary.name) / 'nav2.yaml'
    params_path.write_text(yaml.safe_dump(params))

    def include(path, **arguments):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                        launch_arguments=arguments.items())
    actions = [
        include(bringup / 'launch/robot.launch.py',
                enable_brushes='true' if arg('ice_mission') == 'true' and arg('mock_hardware') == 'false' else 'false',
                enable_camera='false', enable_lidar=arg('enable_lidar'),
                mock_hardware=arg('mock_hardware'), max_linear_velocity=str(speed_limit),
                lidar_serial_port=arg('lidar_serial_port'), lidar_serial_baudrate=arg('lidar_serial_baudrate'),
                motors_serial_port=arg('motors_serial_port'),
                wheel_diameter=arg('wheel_diameter'), wheel_separation=arg('wheel_separation'),
                robot_model='locking_deck', sensor_mounts_file=arg('sensor_mounts_file'),
                motor_cmd_vel_topic='/cmd_vel_depth_safe',
                monitor_cmd_vel_topic='/cmd_vel_terrain_input' if reference else '/cmd_vel_depth_input',
                use_sim_time=arg('use_sim_time')),
        include(bringup / 'launch/rgbd.launch.py',
                depth_navigation='false' if reference else 'true',
                ramp_navigation='true' if reference else 'false', replay=arg('replay'),
                color_profile='640x480x15' if reference else arg('color_profile'), use_sim_time=arg('use_sim_time')),
        include(nav2 / 'launch/navigation.launch.py',
                map=str(map_path), use_amcl=arg('use_amcl'), use_twist_mux='false',
                set_initial_pose='false' if reference else 'true',
                params_file=str(params_path), use_sim_time=arg('use_sim_time')),
    ]
    if reference is not None:
        actions.append(Node(
            package='terrain', executable='bridge_guard.py', output='screen',
            remappings=[('/cmd_vel_terrain_safe', '/cmd_vel_depth_safe')],
            parameters=[{'reference': str(reference), 'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool)}],
        ))
    if arg('ice_mission') == 'true':
        actions.append(Node(package='vision', executable='aruco_reader_node', output='screen',
                            parameters=[{'image_topic': '/camera/preview/image_raw/compressed'}]))
        if arg('mock_hardware') == 'false':
            model_path = Path(arg('ice_model_path')).expanduser()
            if not model_path.is_file():
                raise FileNotFoundError(f'Не найдены веса ледяной YOLO: {model_path}')
            actions.append(Node(package='vision', executable='ice_detector_node', output='screen',
                                parameters=[{'model_path': str(model_path)}]))
        actions.append(Node(package='brain', executable='ice_executor', output='screen'))
    return actions


def generate_launch_description():
    temporary = tempfile.TemporaryDirectory(prefix='ijk-depth-nav-')
    defaults = {
        'ice_mission': 'false', 'ice_model_path': '/home/orin/IJKbot/models/all_elements_v6_best.onnx',
        'map': '', 'use_amcl': 'true', 'mock_hardware': 'false',
        'enable_lidar': 'true', 'replay': 'false', 'use_sim_time': 'false',
        'sensor_mounts_file': '', 'color_profile': '1920x1080x15', 'ramp_profile': '',
        'max_linear_velocity': str(MAX_LINEAR_VELOCITY),
        'lidar_serial_port': '/dev/ttyUSB0', 'lidar_serial_baudrate': '115200',
        'motors_serial_port': '/dev/ttySTS', 'wheel_diameter': '0.075', 'wheel_separation': '0.225',
    }
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()),
        OpaqueFunction(function=setup, args=[temporary]),
    ])
