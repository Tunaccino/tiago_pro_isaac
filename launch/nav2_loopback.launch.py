"""TIAGo Pro: nur Nav2 mit nav2_loopback_sim (Basis), ohne MoveIt.

Bindet bringup.launch.py mit hardware:=mock moveit:=false ein. Argument map wie dort.
Arme und Torso stehen in PALs home-Pose (Startwerte des Mock-Blocks), /joint_states
kommen vom joint_state_broadcaster.

Startpose per RViz "2D Pose Estimate" innerhalb von etwa 60 s nach dem Start setzen
(Begründung in bringup.launch.py).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(get_package_share_directory('pal_maps'),
                                       'maps', 'pal_office', 'map.yaml'),
            description='Pfad zur Karten-YAML'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('tiago_pro_isaac'), 'launch', 'bringup.launch.py')),
            launch_arguments={
                'hardware': 'mock',
                'moveit': 'false',
                'map': LaunchConfiguration('map'),
            }.items()),
    ])
