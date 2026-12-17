import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    map_file = LaunchConfiguration('map')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    base_frame = LaunchConfiguration('base_frame')
    scan_topic = LaunchConfiguration('scan_topic')
    odom_topic = LaunchConfiguration('odom_topic')
    rviz = LaunchConfiguration('rviz')

    default_map = os.path.join(
        get_package_share_directory('linorobot2_navigation'),
        'maps',
        '22_10_c7.yaml',
    )

    try:
        rviz_config = os.path.join(
            get_package_share_directory('nav2_bringup'),
            'rviz',
            'nav2_default_view.rviz',
        )
    except Exception:
        rviz_config = ''

    rviz_args = ['-d', rviz_config] if rviz_config and os.path.exists(rviz_config) else []

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=default_map,
            description='Đường dẫn đầy đủ tới file map .yaml đã lưu',
        ),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('base_frame', default_value='base_footprint'),
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('rviz', default_value='true'),

        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'yaml_filename': map_file,
            }],
        ),

        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'global_frame_id': 'map',
                'odom_frame_id': 'odom',
                'base_frame_id': base_frame,
                'scan_topic': scan_topic,
                'robot_model_type': 'nav2_amcl::OmniMotionModel',
                'tf_broadcast': True,
                'transform_tolerance': 1.0,
                'laser_model_type': 'likelihood_field',
                'max_beams': 60,
                'min_particles': 500,
                'max_particles': 2000,
                'update_min_d': 0.10,
                'update_min_a': 0.10,
            }],
        ),

        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': True,
                'bond_timeout': 10.0,
                'node_names': ['map_server', 'amcl'],
            }],
        ),

        Node(
            package='mecanum_apf',
            executable='apf_node',
            name='apf_node',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'base_frame': base_frame,
                'scan_topic': scan_topic,
                'odom_topic': odom_topic,
                'max_vel': 0.22,
                'max_wz': 0.60,
                'd_safe': 0.30,
                'd_influence': 0.58,
                'kp_yaw': 0.90,
            }],
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=rviz_args,
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(rviz),
            output='screen',
        ),
    ])
