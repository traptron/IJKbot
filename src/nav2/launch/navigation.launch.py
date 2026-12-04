#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import AndSubstitution, LaunchConfiguration, NotSubstitution
from launch_ros.actions import Node
from launch.substitution import Substitution
from launch_ros.descriptions import ParameterFile
from launch_ros.parameter_descriptions import ParameterValue

try:
    from nav2_common.launch import RewrittenYaml
except ImportError:
    class RewrittenYaml(Substitution):
        def __init__(self, source_file, param_rewrites=None, value_rewrites=None, convert_types=True):
            super().__init__()
            self.source_file = source_file
        def perform(self, context):
            if hasattr(self.source_file, 'perform'):
                return self.source_file.perform(context)
            return str(self.source_file)


def generate_launch_description():
    pkg_nav2 = get_package_share_directory('nav2')

    # Аргументы запуска
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Использовать ли симуляционное время (/clock)'
    )

    declare_params_file = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(pkg_nav2, 'config', 'nav2_params.yaml'),
        description='Полный путь к конфигурационному файлу nav2_params.yaml'
    )

    declare_map = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(pkg_nav2, 'maps', 'polygon_empty_4x4.yaml'),
        description='Полный путь к файлу статической карты полигона (.yaml)'
    )

    declare_autostart = DeclareLaunchArgument(
        'autostart',
        default_value='true',
        description='Автоматический переход lifecycle нод в состояние Active'
    )

    declare_use_localization = DeclareLaunchArgument(
        'use_localization',
        default_value='true',
        description='Запускать ли карту и локализацию (false при использовании slam_toolbox)'
    )

    declare_use_amcl = DeclareLaunchArgument(
        'use_amcl',
        default_value='false',
        description='Использовать ли AMCL для вероятностной локализации (false: навигация чисто по одометрии + static TF map->odom)'
    )

    declare_initial_x = DeclareLaunchArgument(
        'initial_x',
        default_value='0.4',
        description='Начальная координата X робота на карте полигона (м)'
    )

    declare_initial_y = DeclareLaunchArgument(
        'initial_y',
        default_value='0.4',
        description='Начальная координата Y робота на карте полигона (м)'
    )

    declare_initial_yaw = DeclareLaunchArgument(
        'initial_yaw',
        default_value='0.0',
        description='Начальный угол рыскания Yaw робота на карте (рад)'
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    map_yaml_file = LaunchConfiguration('map')
    autostart = LaunchConfiguration('autostart')
    use_localization = LaunchConfiguration('use_localization')
    use_amcl = LaunchConfiguration('use_amcl')
    initial_x = LaunchConfiguration('initial_x')
    initial_y = LaunchConfiguration('initial_y')
    initial_yaw = LaunchConfiguration('initial_yaw')
    set_initial_pose = LaunchConfiguration('set_initial_pose')

    # Переопределение параметра yaml_filename в map_server на переданный аргумент map
    param_substitutions = {
        'use_sim_time': use_sim_time,
        'yaml_filename': map_yaml_file
    }

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            param_rewrites=param_substitutions,
            convert_types=True
        ),
        allow_substs=True
    )

    # 1. Ноды локализации и карты (map_server + статический TF или AMCL)
    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[
            configured_params,
            {
                'use_sim_time': use_sim_time,
                'yaml_filename': map_yaml_file
            }
        ]
    )

    # Режим А (по умолчанию): навигация чисто по идеальной колесной одометрии
    # Статический TF map -> odom жестко фиксирует начало отсчета одометрии на карте
    static_tf_map_to_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_map_to_odom',
        output='screen',
        arguments=[
            '--x', initial_x,
            '--y', initial_y,
            '--z', '0.0',
            '--yaw', initial_yaw,
            '--pitch', '0.0',
            '--roll', '0.0',
            '--frame-id', 'map',
            '--child-frame-id', 'odom'
        ],
        condition=UnlessCondition(use_amcl)
    )

    # Режим Б: AMCL (если явно указано use_amcl:=true)
    amcl_node = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[
            configured_params,
            {
                'use_sim_time': use_sim_time,
                'set_initial_pose': ParameterValue(set_initial_pose, value_type=bool),
                'initial_pose.x': initial_x,
                'initial_pose.y': initial_y,
                'initial_pose.z': 0.0,
                'initial_pose.yaw': initial_yaw
            }
        ],
        condition=IfCondition(use_amcl)
    )

    localization_group = GroupAction(
        condition=IfCondition(use_localization),
        actions=[
            map_server_node,
            static_tf_map_to_odom,
            amcl_node
        ]
    )

    # 2. Ноды навигации (Controller, Smoother, Planner, Behaviors, BT Navigator)
    controller_node = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[configured_params],
        remappings=[('cmd_vel', 'cmd_vel_raw')]
    )

    smoother_node = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        name='velocity_smoother',
        output='screen',
        parameters=[configured_params],
        remappings=[
            ('cmd_vel', 'cmd_vel_raw'),
            ('cmd_vel_smoothed', 'cmd_vel_nav')
        ]
    )

    planner_node = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[configured_params]
    )

    behavior_server_node = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[configured_params],
        remappings=[('cmd_vel', 'cmd_vel_raw')]
    )

    bt_navigator_node = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[configured_params],
        remappings=[('goal_pose', LaunchConfiguration('goal_pose_topic'))]
    )

    # При автоматическом задании позы единый Lifecycle Manager поднимает весь стек.
    # Последовательность строго определена:
    # 1. map_server (загружает статическую карту)
    # 2. amcl (подключается к карте и начинает публиковать TF map -> odom)
    # 3. controller_server, velocity_smoother, planner_server, behavior_server, bt_navigator
    # При ручном задании позы контроллер ждёт фактического появления TF map.
    wait_for_pose = AndSubstitution(use_amcl, AndSubstitution(autostart, NotSubstitution(set_initial_pose)))
    navigation_nodes = [
        'controller_server', 'velocity_smoother', 'planner_server', 'behavior_server', 'bt_navigator',
    ]
    lifecycle_manager_amcl = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'node_names': ['map_server', 'amcl', *navigation_nodes],
            'bond_timeout': 30.0,
            'attempt_respawn_reconnection': True
        }],
        condition=IfCondition(AndSubstitution(use_amcl, NotSubstitution(wait_for_pose)))
    )

    manual_pose_startup = GroupAction(
        condition=IfCondition(wait_for_pose),
        actions=[
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_localization', output='screen', parameters=[{
                     'use_sim_time': use_sim_time, 'autostart': True, 'node_names': ['map_server', 'amcl'],
                     'bond_timeout': 30., 'attempt_respawn_reconnection': True,
                 }]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_navigation', output='screen', parameters=[{
                     'use_sim_time': use_sim_time, 'autostart': False, 'node_names': navigation_nodes,
                     'bond_timeout': 30., 'attempt_respawn_reconnection': True,
                 }]),
            Node(package='nav2', executable='start_after_localization.py', output='screen',
                 parameters=[{'use_sim_time': use_sim_time}]),
        ],
    )

    lifecycle_manager_odom = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'node_names': [
                'map_server',
                'controller_server',
                'velocity_smoother',
                'planner_server',
                'behavior_server',
                'bt_navigator'
            ],
            'bond_timeout': 30.0,
            'attempt_respawn_reconnection': True
        }],
        condition=UnlessCondition(use_amcl)
    )

    lifecycle_manager_localization_group = GroupAction(
        condition=IfCondition(use_localization),
        actions=[
            lifecycle_manager_amcl,
            lifecycle_manager_odom,
            manual_pose_startup,
        ]
    )

    lifecycle_manager_slam = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'node_names': [
                'controller_server',
                'velocity_smoother',
                'planner_server',
                'behavior_server',
                'bt_navigator'
            ],
            'bond_timeout': 30.0,
            'attempt_respawn_reconnection': True
        }],
        condition=UnlessCondition(use_localization)
    )

    declare_twist_mux_config = DeclareLaunchArgument(
        'twist_mux_config',
        default_value=os.path.join(pkg_nav2, 'config', 'twist_mux.yaml'),
        description='Полный путь к конфигурационному файлу twist_mux.yaml'
    )

    declare_use_twist_mux = DeclareLaunchArgument(
        'use_twist_mux',
        default_value='true',
        description='Запускать ли twist_mux для арбитража /cmd_vel'
    )

    twist_mux_node = Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        output='screen',
        parameters=[LaunchConfiguration('twist_mux_config')],
        remappings=[('cmd_vel_out', '/cmd_vel')],
        condition=IfCondition(LaunchConfiguration('use_twist_mux'))
    )

    return LaunchDescription([
        DeclareLaunchArgument('goal_pose_topic', default_value='/goal_pose'),
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        declare_use_sim_time,
        declare_params_file,
        declare_map,
        DeclareLaunchArgument('set_initial_pose', default_value='true'),
        declare_autostart,
        declare_use_localization,
        declare_use_amcl,
        declare_initial_x,
        declare_initial_y,
        declare_initial_yaw,
        declare_twist_mux_config,
        declare_use_twist_mux,

        # Локализация (чисто одометрия + static TF по умолчанию, либо AMCL)
        localization_group,

        # Навигация
        controller_node,
        smoother_node,
        planner_node,
        behavior_server_node,
        bt_navigator_node,
        lifecycle_manager_localization_group,
        lifecycle_manager_slam,

        # Арбитраж скоростей (/cmd_vel)
        twist_mux_node
    ])

