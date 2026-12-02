"""TIAGo Pro: MoveIt 2 mit Mock-Hardware oder Isaac Sim.

Launch-Argument hardware:
  mock  (Standard): mock_components/GenericSystem, eigener ros2_control_node.
  isaac: Isaac Sim startet den Controller Manager selbst und baut den
         ros2_control-Block aus dem USD. /clock kommt aus Isaac.

Ablauf:
  1. PALs tiago_pro.urdf.xacro auswerten (Standard-Konfiguration).
  2. Alle PAL-<ros2_control>-Blöcke entfernen.
  3. Nur mock: eigenen Block aus urdf/tiago_pro_mock.ros2_control.xacro einsetzen.
  4. robot_state_publisher, (nur mock: ros2_control_node), Spawner, move_group
     und PALs RViz starten. Bei isaac mit use_sim_time:=true für alle Knoten.

move_group wird hier statt über PALs move_group.launch.py gestartet, weil PALs
ompl_planning.yaml noch das Humble-Format hat (request_adapters als String).
Alle übrigen MoveIt-Dateien kommen unverändert aus tiago_pro_moveit_config.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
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

    if hardware == 'mock':
        for block in xacro.process_file(mock_xacro).documentElement.getElementsByTagName('ros2_control'):
            robot.appendChild(doc.importNode(block, True))

    return doc.toxml()


def build_move_group():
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

    return Node(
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
    )


def launch_setup(context):
    hardware = LaunchConfiguration('hardware').perform(context)
    controllers_yaml = os.path.join(get_package_share_directory('tiago_pro_isaac'),
                                    'config', 'controllers.yaml')
    moveit_launch_dir = os.path.join(get_package_share_directory('tiago_pro_moveit_config'),
                                     'launch')

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='both',
        parameters=[{'robot_description': ParameterValue(build_robot_description(hardware),
                                                         value_type=str)}],
    )

    # Liest robot_description vom Topic /robot_description
    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        output='both',
        parameters=[controllers_yaml],
    )

    spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster',
                   'torso_controller',
                   'head_controller',
                   'arm_left_controller',
                   'arm_right_controller',
                   'gripper_left_controller',
                   'gripper_right_controller'],
    )

    # Fügt den Boden als Kollisionsobjekt hinzu (wie in PALs move_group.launch.py)
    add_ground = Node(
        package='tiago_pro_moveit_config',
        executable='add_ground_node.py',
        output='screen',
    )

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(moveit_launch_dir, 'moveit_rviz.launch.py')))

    actions = []
    if hardware == 'isaac':
        # Gilt für alle danach gestarteten Knoten, auch für PALs RViz im Include
        actions.append(SetParameter(name='use_sim_time', value=True))
    actions.append(robot_state_publisher)
    if hardware == 'mock':
        actions.append(ros2_control_node)
    actions += [spawner, build_move_group(), add_ground, rviz]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'hardware', default_value='mock', choices=['mock', 'isaac'],
            description='mock: mock_components/GenericSystem, '
                        'isaac: Controller Manager läuft in Isaac Sim'),
        OpaqueFunction(function=launch_setup),
    ])
