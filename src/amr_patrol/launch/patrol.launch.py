"""Start the patrol and human_detector nodes against an already-running Nav2 stack."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('amr_patrol')
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    rviz = LaunchConfiguration('rviz')

    common = [params_file, {'use_sim_time': use_sim_time}]

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'params_file', default_value=os.path.join(pkg, 'config', 'patrol.yaml')),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),

        Node(package='amr_patrol', executable='human_detector', name='human_detector',
             parameters=common, output='screen'),
        Node(package='amr_patrol', executable='patrol', name='patrol',
             parameters=common, output='screen'),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(pkg, 'rviz', 'patrol.rviz')],
             parameters=[{'use_sim_time': use_sim_time}],
             condition=IfCondition(rviz), output='log'),
    ])
