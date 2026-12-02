"""View a saved PCD/snapshot without Gazebo, TF publishers or live mapping."""
import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _view_setup(context):
    share = get_package_share_directory('my_nav2_mapping')
    path = os.path.expanduser(LaunchConfiguration('map_file').perform(context))
    frame = LaunchConfiguration('map_frame').perform(context)
    if os.path.isdir(path):
        with open(os.path.join(path, 'metadata.yaml'), encoding='utf-8') as stream:
            frame = yaml.safe_load(stream)['frame_id']
    return [
        Node(package='my_nav2_mapping', executable='cloud_mapper', name='cloud_mapper',
             parameters=[{'load_path': path, 'map_frame': frame, 'use_sim_time': False}],
             output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(share, 'rviz', 'mapping.rviz'), '-f', frame],
             condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_file', description='Snapshot directory or PCD path'),
        DeclareLaunchArgument('map_frame', default_value='odom'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=_view_setup),
    ])
