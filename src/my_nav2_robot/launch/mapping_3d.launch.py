"""GICP + global 3D keyframe mapping; no AMCL, 2D SLAM or map -> odom publisher."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    robot = get_package_share_directory('my_nav2_robot')
    mapper = get_package_share_directory('my_nav2_mapping')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('lidar_type', default_value='gpu_ray', choices=['gpu_ray', 'ray']),
        DeclareLaunchArgument('local_only', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('mapping_directory', default_value=''),
        DeclareLaunchArgument('mapping_params_file',
                              default_value=os.path.join(mapper, 'config', 'mapping_params.yaml')),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(robot, 'launch', 'gazebo_sim.launch.py')), launch_arguments={
                'gui': LaunchConfiguration('gui'), 'use_rviz': 'false',
                'lidar_type': LaunchConfiguration('lidar_type'),
                'local_only': LaunchConfiguration('local_only'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'odom_source': 'gicp', 'frontend_mode': 'scan_to_submap', 'mapping_3d': 'true',
                'mapping_directory': LaunchConfiguration('mapping_directory'),
                'mapping_params_file': LaunchConfiguration('mapping_params_file'),
            }.items()),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(mapper, 'rviz', 'mapping.rviz')],
             parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
             condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ])
