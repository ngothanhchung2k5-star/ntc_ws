
# Copyright (c) 2021 Juan Miguel Jimeno
#
# Licensed under the Apache License, Version 2.0

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition


def generate_launch_description():

    use_sim_time = True

    # =========================================================
    # GAZEBO SYSTEM PLUGIN PATH
    # Ensure Gazebo can locate the MecanumDrive system plugin.
    # =========================================================

    gz_plugin_candidates = [
        '/opt/ros/jazzy/opt/gz_sim_vendor/lib/gz-sim-8/plugins',
        '/usr/lib/x86_64-linux-gnu/gz-sim-8/plugins',
    ]

    existing_plugin_paths = os.environ.get(
        'GZ_SIM_SYSTEM_PLUGIN_PATH', ''
    ).split(os.pathsep)

    for plugin_path in gz_plugin_candidates:
        if os.path.isdir(plugin_path):
            if plugin_path not in existing_plugin_paths:
                existing_plugin_paths.insert(0, plugin_path)

    os.environ['GZ_SIM_SYSTEM_PLUGIN_PATH'] = os.pathsep.join(
        path for path in existing_plugin_paths if path
    )

    print(
        '[Linorobot2] GZ_SIM_SYSTEM_PLUGIN_PATH = '
        + os.environ['GZ_SIM_SYSTEM_PLUGIN_PATH']
    )

    # =========================================================
    # ROBOT CONFIGURATION
    # =========================================================

    robot_base = os.getenv('LINOROBOT2_BASE')

    if not robot_base:
        raise RuntimeError(
            'LINOROBOT2_BASE is not set. '
            'Please export LINOROBOT2_BASE=mecanum before launching.'
        )

    urdf_path = PathJoinSubstitution([
        FindPackageShare('linorobot2_description'),
        'urdf',
        'robots',
        f'{robot_base}.urdf.xacro'
    ])

    gazebo_launch_path = PathJoinSubstitution([
        FindPackageShare('ros_gz_sim'),
        'launch',
        'gz_sim.launch.py'
    ])

    ekf_config_path = PathJoinSubstitution([
        FindPackageShare('linorobot2_base'),
        'config',
        'ekf.yaml'
    ])

    description_launch_path = PathJoinSubstitution([
        FindPackageShare('linorobot2_description'),
        'launch',
        'description.launch.py'
    ])

    # =========================================================
    # LAUNCH DESCRIPTION
    # =========================================================

    return LaunchDescription([

        DeclareLaunchArgument(
            name='gui',
            default_value='true',
            description='Enable Gazebo Client'
        ),

        DeclareLaunchArgument(
            name='urdf',
            default_value=urdf_path,
            description='URDF path'
        ),

        DeclareLaunchArgument(
            name='odom_topic',
            default_value='/odom',
            description='EKF output odometry topic'
        ),

        DeclareLaunchArgument(
            name='world_name',
            default_value='empty_world',
            description='Gazebo world name'
        ),

        DeclareLaunchArgument(
            name='world_path',
            default_value=[
                FindPackageShare('linorobot2_gazebo'),
                '/worlds/',
                LaunchConfiguration('world_name'),
                '.sdf'
            ],
            description='Full path to Gazebo world SDF'
        ),

        DeclareLaunchArgument(
            name='spawn_x',
            default_value='0.5',
            description='Robot spawn position X'
        ),

        DeclareLaunchArgument(
            name='spawn_y',
            default_value='0.5',
            description='Robot spawn position Y'
        ),

        DeclareLaunchArgument(
            name='spawn_z',
            default_value='0.05',
            description='Robot spawn position Z'
        ),

        DeclareLaunchArgument(
            name='spawn_yaw',
            default_value='0.0',
            description='Robot spawn heading'
        ),

        # =====================================================
        # GAZEBO SERVER
        # =====================================================

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch_path),
            launch_arguments={
                'gz_args': [
                    ' -r -s ',
                    LaunchConfiguration('world_path')
                ]
            }.items()
        ),

        # =====================================================
        # GAZEBO GUI
        # =====================================================

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch_path),
            condition=IfCondition(LaunchConfiguration('gui')),
            launch_arguments={
                'gz_args': [' -g']
            }.items()
        ),

        # =====================================================
        # SPAWN ROBOT
        # =====================================================

        Node(
            package='ros_gz_sim',
            executable='create',
            output='screen',
            arguments=[
                '-topic', 'robot_description',
                '-entity', 'linorobot2',
                '-x', LaunchConfiguration('spawn_x'),
                '-y', LaunchConfiguration('spawn_y'),
                '-z', LaunchConfiguration('spawn_z'),
                '-Y', LaunchConfiguration('spawn_yaw'),
            ]
        ),

        # =====================================================
        # ROS-GAZEBO BRIDGE
        # =====================================================

        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            output='screen',
            arguments=[

                # Gazebo -> ROS
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',

                # ROS -> Gazebo (Mecanum velocity command)
                '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',

                # Gazebo -> ROS
                '/odom/unfiltered@nav_msgs/msg/Odometry[gz.msgs.Odometry',

                '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU',

                '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',

                '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',

                '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',

                '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',

                '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',

                '/camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
            ],

            remappings=[
                ('/camera/camera_info', '/camera/color/camera_info'),
                ('/camera/image', '/camera/color/image_raw'),
                ('/camera/depth_image', '/camera/depth/image_rect_raw'),
                ('/camera/points', '/camera/depth/color/points'),
            ]
        ),

        # =====================================================
        # COMMAND TIMEOUT
        # =====================================================

        Node(
            package='linorobot2_gazebo',
            executable='command_timeout',
            name='command_timeout',
            output='screen'
        ),

        # =====================================================
        # ROBOT LOCALIZATION - EKF
        # =====================================================

        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time},
                ekf_config_path
            ],
            remappings=[
                ('odometry/filtered', LaunchConfiguration('odom_topic'))
            ]
        ),

        # =====================================================
        # ROBOT STATE PUBLISHER
        # =====================================================

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(description_launch_path),
            launch_arguments={
                'use_sim_time': str(use_sim_time),
                'publish_joints': 'false',
                'urdf': LaunchConfiguration('urdf')
            }.items()
        )
    ])
