import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_dir = get_package_share_directory('autonomous_vacuum')

    keepout_yaml = os.path.join(pkg_dir, 'maps', 'keepout_map.yaml')
    nav2_params_file = os.path.join(pkg_dir, 'config', 'nav2_params.yaml')

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('turtlebot3_gazebo'),
                'launch', 'turtlebot3_house.launch.py'
            )
        )
    )

    turtlebot_nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('turtlebot3_navigation2'), 'launch', 'navigation2.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'True',
            'map': os.path.join(pkg_dir, 'maps', 'map.yaml'),
            'params_file': nav2_params_file
        }.items()
    )

    keepout_map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='keepout_filter_mask_server',
        output='screen',
        parameters=[
            nav2_params_file,
            {'yaml_filename': keepout_yaml}
        ]
    )

    costmap_filter_info_server = Node(
        package='nav2_map_server',
        executable='costmap_filter_info_server',
        name='keepout_costmap_filter_info_server',
        output='screen',
        parameters=[
            nav2_params_file
        ]
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_costmap_filters',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'autostart': True},
            {'node_names': ['keepout_filter_mask_server', 'keepout_costmap_filter_info_server']}
        ]
    )

    evaluator_node = Node(
        package='evaluator_core',
        executable='evaluator_node',
        output='screen',
    )

    return LaunchDescription([
        gazebo_launch,
        TimerAction(period=5.0, actions=[
            turtlebot_nav_launch,
            keepout_map_server,
            costmap_filter_info_server,
            lifecycle_manager,
            evaluator_node,
        ]),
    ])