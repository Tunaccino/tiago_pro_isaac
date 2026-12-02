"""TIAGo Pro: Nav2 mit nav2_loopback_sim statt Physik-Simulator.

Aufbau wie nav2_bringup/launch/tb4_loopback_simulation.launch.py:
  - robot_state_publisher (PALs Launch) und joint_state_publisher (Arme und Torso in PALs home-Pose)
  - map_server mit eigenem Lifecycle-Manager (Standardkarte: pal_maps/pal_office)
  - nav2_bringup/bringup_launch.py ohne Lokalisierung: der Loopback-Simulator
    veröffentlicht map->odom selbst und ersetzt AMCL
  - loopback_simulator: /cmd_vel -> /odom, TF odom->base_footprint, /scan, /clock
  - RViz mit Nav2-Ansicht

Alle Knoten außer dem Simulator laufen mit use_sim_time:=true, der Simulator ist die Uhr.

Startpose per RViz "2D Pose Estimate" (/initialpose), vorher bewegt sich nichts. Innerhalb von
etwa 60 s nach dem Start setzen: Erst danach gibt es map->odom, und ohne dieses TF bricht der
globale Costmap seine Aktivierung ab (initial_transform_timeout), dann startet Nav2 nicht.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# PALs Bewegung "home", dieselben Werte wie in urdf/tiago_pro_mock.ros2_control.xacro.
# Bei 0 stünden die Arme weit außerhalb des Footprints.
HOME_POSE = {
    'torso_lift_joint': 0.1,
    'arm_left_1_joint': 0.36, 'arm_left_2_joint': -1.83, 'arm_left_3_joint': 0.47,
    'arm_left_4_joint': -2.35, 'arm_left_5_joint': 0.0, 'arm_left_6_joint': -1.2,
    'arm_left_7_joint': 0.0,
    'arm_right_1_joint': -0.36, 'arm_right_2_joint': -1.83, 'arm_right_3_joint': -0.47,
    'arm_right_4_joint': -2.35, 'arm_right_5_joint': 0.0, 'arm_right_6_joint': -1.2,
    'arm_right_7_joint': 0.0,
}


def generate_launch_description():
    nav2_params = os.path.join(get_package_share_directory('tiago_pro_isaac'),
                               'config', 'nav2_params.yaml')
    bringup_launch_dir = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')
    map_yaml = LaunchConfiguration('map')

    declare_map = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(get_package_share_directory('pal_maps'),
                                   'maps', 'pal_office', 'map.yaml'),
        description='Pfad zur Karten-YAML')

    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('tiago_pro_description'),
            'launch', 'robot_state_publisher.launch.py')),
        launch_arguments={'use_sim_time': 'True'}.items())

    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        parameters=[{'use_sim_time': True, 'zeros': HOME_POSE}])

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[nav2_params, {'use_sim_time': True, 'yaml_filename': map_yaml}])

    lifecycle_manager_map_server = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map_server',
        output='screen',
        parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': ['map_server']}])

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_launch_dir, 'bringup_launch.py')),
        launch_arguments={
            'params_file': nav2_params,
            'map': map_yaml,
            'use_sim_time': 'True',
            'use_localization': 'False',  # Loopback-Simulator ersetzt AMCL
            'use_composition': 'True',    # alle Nav2-Server in einem Prozess, spart RAM
        }.items())

    # Ohne use_sim_time: der Simulator veröffentlicht /clock selbst
    loopback_simulator = Node(
        package='nav2_loopback_sim',
        executable='loopback_simulator',
        name='loopback_simulator',
        output='screen',
        parameters=[nav2_params])

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_launch_dir, 'rviz_launch.py')),
        launch_arguments={'use_sim_time': 'True'}.items())

    return LaunchDescription([
        declare_map,
        robot_state_publisher,
        joint_state_publisher,
        map_server,
        lifecycle_manager_map_server,
        navigation,
        loopback_simulator,
        rviz,
    ])
