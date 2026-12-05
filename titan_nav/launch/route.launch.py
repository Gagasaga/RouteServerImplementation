# Copyright (c) 2023 Open Navigation LLC
# Licensed under the Apache License, Version 2.0

import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    package_name = 'titan_nav'
    share = get_package_share_directory(package_name)

    params_file = os.path.join(share, 'config', 'route.yaml')
    map_file = os.path.join(share, 'maps', 'warehouse_map.yaml')
    graph_file = os.path.join(share, 'maps', 'warehouse_graph_fixed.geojson')
    route_bt_xml = os.path.join(share, 'config', 'route_nav.xml')
    rviz_config = os.path.join(share, 'config', 'route.rviz')

    remappings = [
        ('/tf', 'tf'),
        ('/tf_static', 'tf_static'),
    ]

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'yaml_filename': map_file,
        }],
        remappings=remappings,
    )

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[params_file],
        remappings=remappings,
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[params_file],
        remappings=remappings,
    )

    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[params_file],
        remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
    )

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[params_file],
        remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
    )

    route_server = Node(
        package='nav2_route',
        executable='route_server',
        name='route_server',
        output='screen',
        parameters=[params_file, {'graph_filepath': graph_file}],
        remappings=remappings,
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[params_file, {
            'default_nav_to_pose_bt_xml': route_bt_xml,
            'default_nav_through_poses_bt_xml': route_bt_xml,
        }],
        remappings=remappings,
    )

    velocity_smoother = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        name='velocity_smoother',
        output='screen',
        parameters=[params_file],
        remappings=remappings + [
            ('cmd_vel', 'cmd_vel_nav'),
            ('cmd_vel_smoothed', 'cmd_vel'),
        ],
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': [
                'map_server',
                'amcl',
                'planner_server',
                'controller_server',
                'route_server',
                'behavior_server',
                'bt_navigator',
                'velocity_smoother',
            ],
        }],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
    )

    # rsp.launch.py spawns the robot at (0, 0, yaw 0), which is the map origin.
    # Publishing /initialpose after AMCL is active is the same as a 2D Pose
    # Estimate, and it is what actually seeds the particle filter.
    set_initial_pose = ExecuteProcess(
        cmd=['python3', os.path.join(share, 'launch', 'set_initial_pose.py')],
        output='screen',
    )

    return LaunchDescription([
        map_server,
        amcl,
        planner_server,
        controller_server,
        behavior_server,
        route_server,
        bt_navigator,
        velocity_smoother,
        lifecycle_manager,
        rviz,
        set_initial_pose,
    ])
