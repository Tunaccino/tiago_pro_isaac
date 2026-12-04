"""TIAGo Pro: nur MoveIt 2 (Arme), ohne Nav2.

Bindet bringup.launch.py mit navigation:=false ein. Argument hardware:=mock|isaac wie dort.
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
            'hardware', default_value='mock', choices=['mock', 'isaac'],
            description='mock: mock_components/GenericSystem, '
                        'isaac: Controller Manager läuft in Isaac Sim'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('tiago_pro_isaac'), 'launch', 'bringup.launch.py')),
            launch_arguments={
                'hardware': LaunchConfiguration('hardware'),
                'navigation': 'false',
            }.items()),
    ])
