#!/usr/bin/env python3
"""Vor dem Fahren: Torso auf 0,15 m, dann beide Arme in PALs home-Pose (geplant über MoveIt).

Nav2 kennt nur die Grundfläche der Basis. Ausgestreckte Arme stoßen beim Fahren an, deshalb vor
jeder Navigation diese Pose. Die Armwerte sind PALs Motion "home"
(tiago_pro_bringup/config/motions/tiago_pro_motions_general_spherical-wrist.yaml, dieselben
Startwerte wie im Mock-Block). Der Torso fährt zuerst hoch: Bei Torso 0 kollidiert der Weg der
Arme mit der Basis, MoveIt lehnt dann ab (Lab-Tag 11.12.2026).

Aufruf (Launch läuft):
  ros2 run tiago_pro_isaac home_pose.py
"""

import sys

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
import rclpy
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

TORSO = 0.15  # m
HOME = {
    'arm_left': [0.36, -1.83, 0.47, -2.35, 0.0, -1.2, 0.0],
    'arm_right': [-0.36, -1.83, -0.47, -2.35, 0.0, -1.2, 0.0],
}
TOLERANCE = 0.01  # rad, je Gelenk


def wait(node, future, timeout):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    return future.result()


def main():
    rclpy.init(args=sys.argv)
    node = rclpy.create_node('home_pose')
    state = {}
    node.create_subscription(JointState, '/joint_states',
                             lambda m: state.update(zip(m.name, m.position)), 10)

    # 1. Torso
    torso = ActionClient(node, FollowJointTrajectory, '/torso_controller/follow_joint_trajectory')
    if not torso.wait_for_server(timeout_sec=30.0):
        sys.exit('torso_controller nicht erreichbar, läuft das Launch?')
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = ['torso_lift_joint']
    goal.trajectory.points = [JointTrajectoryPoint(positions=[TORSO], time_from_start=Duration(sec=3))]
    handle = wait(node, torso.send_goal_async(goal), 10.0)
    result = wait(node, handle.get_result_async(), 60.0).result
    # Der Controller meldet nach der Trajektorienzeit Erfolg, der Torso kann in Isaac noch unterwegs
    # sein (mit PALs 2000 N braucht er etwas länger). Bis zu 15 s auf die Zielhöhe warten.
    state.clear()
    end = node.get_clock().now().nanoseconds + 15 * 10**9
    while abs(state.get('torso_lift_joint', 0.0) - TORSO) > 0.005 and node.get_clock().now().nanoseconds < end:
        rclpy.spin_once(node, timeout_sec=0.2)
    print(f'Torso: Soll {TORSO:.2f} m | erreicht {state.get("torso_lift_joint", float("nan")):.3f} m | '
          f'Code {result.error_code}')

    # 2. Arme über MoveIt, nacheinander
    move = ActionClient(node, MoveGroup, '/move_action')
    if not move.wait_for_server(timeout_sec=30.0):
        sys.exit('/move_action nicht erreichbar, läuft move_group?')
    all_ok = True
    for group, target in HOME.items():
        side = group.split('_')[1]
        joints = [f'arm_{side}_{i}_joint' for i in range(1, 8)]
        goal = MoveGroup.Goal()
        goal.request.group_name = group
        goal.request.num_planning_attempts = 3
        goal.request.allowed_planning_time = 5.0
        goal.request.max_velocity_scaling_factor = 0.5
        goal.request.max_acceleration_scaling_factor = 0.5
        goal.request.goal_constraints.append(Constraints(joint_constraints=[
            JointConstraint(joint_name=j, position=p, tolerance_above=TOLERANCE,
                            tolerance_below=TOLERANCE, weight=1.0)
            for j, p in zip(joints, target)]))
        goal.planning_options.plan_only = False
        handle = wait(node, move.send_goal_async(goal), 10.0)
        result = wait(node, handle.get_result_async(), 60.0).result
        state.clear()
        while not all(j in state for j in joints):
            rclpy.spin_once(node, timeout_sec=0.5)
        error = max(abs(state[j] - p) for j, p in zip(joints, target))
        ok = result.error_code.val == MoveItErrorCodes.SUCCESS
        print(f'{group}: {"home erreicht" if ok else f"FEHLER (error_code {result.error_code.val})"} | '
              f'größte Abweichung {error:.3f} rad')
        all_ok &= ok

    print('BEREIT ZUM FAHREN' if all_ok else 'HOME-POSE NICHT VOLLSTÄNDIG, nicht losfahren')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
