#!/usr/bin/env python3
"""Skript-Test für MoveIt über die MoveGroup-Action (/move_action): planen und ausführen.

Fährt pro Arm ein Gelenkziel an und vergleicht danach /joint_states mit dem Ziel.
Ohne Argument beide Arme nacheinander, sonst die genannten Gruppen.

Aufruf (Launch muss laufen):
  ros2 run tiago_pro_isaac moveit_goal_test.py [arm_left] [arm_right]
Bei hardware:=isaac zusätzlich: --ros-args -p use_sim_time:=true
"""

import sys

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
import rclpy
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState

# Gelenkziele, frei und erreichbar aus PALs home-Pose (Startpose des Mock-Blocks)
TARGETS = {
    'arm_left': [0.6, -1.5, 0.47, -2.0, 0.3, -1.0, 0.2],
    'arm_right': [-0.6, -1.5, -0.47, -2.0, -0.3, -1.0, -0.2],
}
TOLERANCE = 0.01  # rad, je Gelenk


def main():
    rclpy.init(args=sys.argv)
    groups = [a for a in rclpy.utilities.remove_ros_args(sys.argv)[1:]] or list(TARGETS)
    node = rclpy.create_node('moveit_goal_test')
    client = ActionClient(node, MoveGroup, '/move_action')
    if not client.wait_for_server(timeout_sec=30.0):
        print('/move_action nicht erreichbar, läuft move_group?')
        sys.exit(1)

    state = {}
    node.create_subscription(JointState, '/joint_states',
                             lambda m: state.update(zip(m.name, m.position)), 10)

    all_ok = True
    for group in groups:
        side = group.split('_')[1]
        joints = [f'arm_{side}_{i}_joint' for i in range(1, 8)]
        target = TARGETS[group]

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

        send = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, send)
        result_future = send.result().get_result_async()
        rclpy.spin_until_future_complete(node, result_future, timeout_sec=60.0)
        result = result_future.result().result

        state.clear()
        while not state:
            rclpy.spin_once(node, timeout_sec=0.5)
        reached = [round(state[j], 3) for j in joints]
        max_error = max(abs(a - b) for a, b in zip(reached, target))
        ok = result.error_code.val == MoveItErrorCodes.SUCCESS
        print(f'{group}: {"SUCCEEDED" if ok else f"FEHLER (error_code {result.error_code.val})"} | '
              f'{len(result.planned_trajectory.joint_trajectory.points)} Trajektorienpunkte | '
              f'größte Abweichung zum Ziel {max_error:.3f} rad')
        print(f'  erreicht: {reached}')
        all_ok &= ok

    print('ALLE ARME ERREICHT' if all_ok else 'MINDESTENS EIN ARM FEHLGESCHLAGEN')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
