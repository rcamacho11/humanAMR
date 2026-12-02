"""One-command demo: Gazebo warehouse + Nav2 (from MRTP) + patrol + detector + RViz.

MRTP's tb4_warehouse.launch.py already brings up Gazebo, map_server, AMCL
(with the initial pose set) and the full Nav2 stack, so nothing else needs to
be started. The patrol nodes wait for /map, TF and the Nav2 action server on
their own, so no sleep-based sequencing is required.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg = get_package_share_directory('amr_patrol')
    mrtp = get_package_share_directory('gazeboenvs')
    headless = LaunchConfiguration('headless')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(mrtp, 'launch', 'tb4_warehouse.launch.py')),
        launch_arguments={'use_rviz': 'false', 'headless': headless}.items(),
    )
    patrol = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'patrol.launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='False',
                              description='Run Gazebo without its GUI'),
        simulation,
        patrol,
    ])
