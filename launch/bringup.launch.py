"""TIAGo Pro: gemeinsamer Bringup für MoveIt 2 (Arme) und Nav2 (Basis).

moveit.launch.py und nav2_loopback.launch.py binden diese Datei mit festen Schaltern ein.

Launch-Argumente:
  hardware   mock (Standard): mock_components/GenericSystem und nav2_loopback_sim, Systemzeit.
             isaac: Isaac Sim liefert /clock, /isaac_joint_states und die Rohscans beider Laser
             (/scan_raw, /scan_rear_raw). scan_fov_filter.py blendet je den eigenen Roboter aus,
             scan_merger.py macht daraus den 360°-Scan /scan. Der Controller
             Manager läuft hier mit JointStateTopicSystem und schickt /isaac_joint_commands.
             /odom und TF odom->base_footprint kommen vom virtual_base_driver (virtual_base:=true).
             Alle Knoten mit use_sim_time:=true.
  moveit     true | false: move_group starten
  navigation true | false: Nav2 starten
  map        Karten-YAML (Standard: pal_maps/pal_office)
  slam       false | true: nur bei isaac, slam_toolbox statt AMCL und Karte
  rviz       true | false: ein RViz mit config/tiago_pro.rviz
  virtual_base false | true: nur bei isaac mit tiago_pro_virtual_base.urdf (docs/base_strategy.md).
             Startet scripts/virtual_base_driver.py (Befehle direkt an Isaac, /isaac_base_commands),
             der /cmd_vel umrechnet und /odom plus TF odom->base_footprint liefert.
             Die virtual-base-URDF ist nur für den Import in Isaac. robot_state_publisher
             bekommt immer PALs URDF ohne world und virtuelle Gelenke.

Immer: genau ein robot_state_publisher, ein ros2_control_node und der Spawner. /joint_states
kommen vom joint_state_broadcaster.

Uhr bei mock: Systemzeit, der Loopback-Simulator veröffentlicht kein /clock (publish_clock in
nav2_params.yaml). Sonst liefe alles mit seiner 10-Hz-Uhr, auch die Arm-Controller.

Nav2 bei mock: Startpose per RViz "2D Pose Estimate" innerhalb von etwa 60 s nach dem Start.
Erst dann gibt es map->odom, ohne dieses TF bricht der globale Costmap seine Aktivierung ab
(initial_transform_timeout) und Nav2 startet nicht. Bei isaac gilt dasselbe für AMCL.

move_group wird hier statt über PALs move_group.launch.py gestartet, weil PALs
ompl_planning.yaml noch das Humble-Format hat (request_adapters als String).
Alle übrigen MoveIt-Dateien kommen unverändert aus tiago_pro_moveit_config.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder
import xacro


def build_robot_description(hardware):
    pal_xacro = os.path.join(get_package_share_directory('tiago_pro_description'),
                             'robots', 'tiago_pro.urdf.xacro')
    mock_xacro = os.path.join(get_package_share_directory('tiago_pro_isaac'),
                              'urdf', 'tiago_pro_mock.ros2_control.xacro')

    # camera_model: Default von PALs Launch-Dateien (xacro-Default wäre realsense-d435i)
    doc = xacro.process_file(pal_xacro, mappings={'camera_model': 'realsense-d435'})
    robot = doc.documentElement

    for block in robot.getElementsByTagName('ros2_control'):
        robot.removeChild(block)

    control = xacro.process_file(mock_xacro, mappings={'hardware': hardware})
    for block in control.documentElement.getElementsByTagName('ros2_control'):
        robot.appendChild(doc.importNode(block, True))

    return doc.toxml()


def build_moveit_config():
    moveit_share = get_package_share_directory('tiago_pro_moveit_config')

    # Gleiche Dateien und Defaults wie PALs move_group.launch.py
    srdf_args = {
        'arm_type_right': 'tiago-pro', 'arm_type_left': 'tiago-pro',
        'end_effector_right': 'pal-pro-gripper', 'end_effector_left': 'pal-pro-gripper',
        'ft_sensor_right': 'no-ft-sensor', 'ft_sensor_left': 'no-ft-sensor',
        'wrist_model_right': 'spherical-wrist', 'wrist_model_left': 'spherical-wrist',
        'base_type': 'omni_base', 'has_teleop_arms': 'False',
    }
    moveit_config = (
        MoveItConfigsBuilder('tiago_pro')
        .robot_description_semantic(
            file_path=os.path.join(moveit_share, 'config', 'srdf', 'tiago_pro.srdf.xacro'),
            mappings=srdf_args)
        .robot_description_kinematics(file_path='config/kinematics_kdl.yaml')
        .trajectory_execution(
            'config/controllers/controllers_pal-pro-gripper_pal-pro-gripper.yaml')
        .joint_limits(file_path='config/joint_limits.yaml')
        .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
        .planning_scene_monitor({
            'publish_planning_scene': True,
            'publish_geometry_updates': True,
            'publish_state_updates': True,
            'publish_transforms_updates': True,
        })
        .pilz_cartesian_limits(file_path='config/pilz_cartesian_limits.yaml')
        # Bewusst immer geladen (wie PALs Default use_sensor_manager:=True).
        # Ohne Punktwolke auf dem Topic bleibt die Octomap einfach leer.
        .sensors_3d('config/sensors_3d.yaml')
        .to_moveit_configs()
    )

    # Jazzy-Format statt PALs Humble-Strings (Werte = moveit_configs_utils/default_configs)
    moveit_config.planning_pipelines['ompl'].update({
        'planning_plugins': ['ompl_interface/OMPLPlanner'],
        'request_adapters': [
            'default_planning_request_adapters/ResolveConstraintFrames',
            'default_planning_request_adapters/ValidateWorkspaceBounds',
            'default_planning_request_adapters/CheckStartStateBounds',
            'default_planning_request_adapters/CheckStartStateCollision',
        ],
        'response_adapters': [
            'default_planning_response_adapters/AddTimeOptimalParameterization',
            'default_planning_response_adapters/ValidateSolution',
            'default_planning_response_adapters/DisplayMotionPath',
        ],
    })

    # Jazzy-TOTG bricht ohne Beschleunigungslimits ab. 1.0 ist ein Platzhalter,
    # PAL gibt keine Beschleunigungsgrenzen an (Kopf und Greifer fehlen in joint_limits.yaml ganz).
    joint_limits = moveit_config.joint_limits['robot_description_planning']['joint_limits']
    for joint in ['head_1_joint', 'head_2_joint',
                  'gripper_left_finger_joint', 'gripper_right_finger_joint']:
        joint_limits.setdefault(joint, {})
    for limits in joint_limits.values():
        limits.update(has_acceleration_limits=True, max_acceleration=1.0)

    return moveit_config


def launch_setup(context):
    hardware = LaunchConfiguration('hardware').perform(context)
    moveit = LaunchConfiguration('moveit').perform(context) == 'true'
    navigation = LaunchConfiguration('navigation').perform(context) == 'true'
    slam = LaunchConfiguration('slam').perform(context) == 'true'
    rviz = LaunchConfiguration('rviz').perform(context) == 'true'
    virtual_base = LaunchConfiguration('virtual_base').perform(context) == 'true'
    map_yaml = LaunchConfiguration('map').perform(context)
    use_sim_time = hardware == 'isaac'

    pkg_share = get_package_share_directory('tiago_pro_isaac')
    nav2_params = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    moveit_config = build_moveit_config()

    # Gilt für alle danach gestarteten Knoten, auch in eingebundenen Launch-Dateien
    actions = [SetParameter(name='use_sim_time', value=use_sim_time)]

    # Roboter: immer
    actions.append(Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='both',
        parameters=[{'robot_description': ParameterValue(build_robot_description(hardware),
                                                         value_type=str)}],
    ))
    # Liest robot_description vom Topic /robot_description
    actions.append(Node(
        package='controller_manager',
        executable='ros2_control_node',
        output='both',
        parameters=[os.path.join(pkg_share, 'config', 'controllers.yaml')],
    ))
    actions.append(Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster',
                   'torso_controller',
                   'head_controller',
                   'arm_left_controller',
                   'arm_right_controller',
                   'gripper_left_controller',
                   'gripper_right_controller'],
    ))
    if virtual_base and hardware == 'isaac':
        # Isaac fährt die drei virtuellen Gelenke über /isaac_base_commands (eigener Subscriber
        # und Articulation Controller im Action Graph), nicht über ros2_control.
        actions.append(Node(
            package='tiago_pro_isaac',
            executable='virtual_base_driver.py',
            output='screen',
        ))
    elif virtual_base:
        actions.append(LogInfo(msg='virtual_base:=true wird bei hardware:=mock ignoriert.'))

    if hardware == 'isaac':
        # Isaac veröffentlicht die 360°-Rohscans beider Laser (/scan_raw vorn, /scan_rear_raw hinten).
        # Je ein Filter blendet den eigenen Roboter hinter dem Sensor aus, der Merger macht daraus
        # einen 360°-Scan /scan für slam_toolbox, Costmaps, collision_monitor und RViz.
        for side, raw in (('front', 'scan_raw'), ('rear', 'scan_rear_raw')):
            actions.append(Node(
                package='tiago_pro_isaac',
                executable='scan_fov_filter.py',
                name=f'scan_fov_filter_{side}',
                output='screen',
                remappings=[('scan_raw', raw), ('scan', f'scan_{side}')],
            ))
        actions.append(Node(
            package='tiago_pro_isaac',
            executable='scan_merger.py',
            output='screen',
        ))

    if moveit:
        actions.append(Node(
            package='moveit_ros_move_group',
            executable='move_group',
            output='screen',
            parameters=[
                moveit_config.to_dict(),
                {
                    'publish_robot_description_semantic': True,
                    'robot_description_timeout': 60.0,
                    'capabilities': 'move_group/ExecuteTaskSolutionCapability',
                },
            ],
        ))
        # Fügt den Boden als Kollisionsobjekt hinzu (wie in PALs move_group.launch.py)
        actions.append(Node(
            package='tiago_pro_moveit_config',
            executable='add_ground_node.py',
            output='screen',
        ))

    if navigation:
        if hardware == 'mock':
            if slam:
                actions.append(LogInfo(msg='slam:=true wird bei hardware:=mock ignoriert '
                                           '(der Loopback-Simulator liefert map->odom).'))
            # map_server mit eigenem Lifecycle-Manager, wie in nav2_bringups
            # tb4_loopback_simulation.launch.py (Nav2 selbst läuft ohne Lokalisierung)
            actions.append(Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server',
                output='screen',
                parameters=[nav2_params, {'yaml_filename': map_yaml}],
            ))
            actions.append(Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_map_server',
                output='screen',
                parameters=[{'autostart': True, 'node_names': ['map_server']}],
            ))
            # /cmd_vel -> /odom, TF map->odom->base_footprint, /scan
            actions.append(Node(
                package='nav2_loopback_sim',
                executable='loopback_simulator',
                name='loopback_simulator',
                output='screen',
                parameters=[nav2_params],
            ))
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py')),
            launch_arguments={
                'params_file': nav2_params,
                'map': map_yaml,
                'use_sim_time': str(use_sim_time),
                # mock: der Loopback-Simulator ersetzt AMCL. isaac: AMCL bzw. slam_toolbox
                'use_localization': str(hardware == 'isaac'),
                'slam': str(slam),
                'use_composition': 'True',  # alle Nav2-Server in einem Prozess, spart RAM
            }.items(),
        ))

    if rviz:
        # Ohne Nav2 gibt es keinen map-Frame
        fixed_frame = [] if navigation else ['-f', 'base_footprint']
        actions.append(Node(
            package='rviz2',
            executable='rviz2',
            output='log',
            arguments=['-d', os.path.join(pkg_share, 'config', 'tiago_pro.rviz')] + fixed_frame,
            # Für das MotionPlanning-Display (wie in PALs moveit_rviz.launch.py)
            parameters=[
                moveit_config.robot_description_semantic,
                moveit_config.planning_pipelines,
                moveit_config.robot_description_kinematics,
            ],
        ))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'hardware', default_value='mock', choices=['mock', 'isaac'],
            description='mock: Mock-Hardware und Loopback-Simulator, isaac: Isaac Sim'),
        DeclareLaunchArgument(
            'moveit', default_value='true', choices=['true', 'false'],
            description='move_group starten'),
        DeclareLaunchArgument(
            'navigation', default_value='true', choices=['true', 'false'],
            description='Nav2 starten'),
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(get_package_share_directory('pal_maps'),
                                       'maps', 'pal_office', 'map.yaml'),
            description='Pfad zur Karten-YAML'),
        DeclareLaunchArgument(
            'slam', default_value='false', choices=['true', 'false'],
            description='Nur bei hardware:=isaac: slam_toolbox statt AMCL'),
        DeclareLaunchArgument(
            'rviz', default_value='true', choices=['true', 'false'],
            description='RViz mit config/tiago_pro.rviz starten'),
        DeclareLaunchArgument(
            'virtual_base', default_value='false', choices=['true', 'false'],
            description='Nur bei hardware:=isaac: virtuelle Basis (export_urdf.py --virtual-base)'),
        OpaqueFunction(function=launch_setup),
    ])
