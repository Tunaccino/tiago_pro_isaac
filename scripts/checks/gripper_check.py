#!/usr/bin/env python3
"""Greifer in Isaac prüfen: öffnen und schließen über gripper_<seite>_controller, danach jedes
Mimic-Gelenk mit dem Wert vergleichen, den die URDF verlangt.

Hintergrund: Isaac las die Mimic-Faktoren in Grad statt rad, die sichtbaren Finger bewegten sich
kaum (setup_scene.py, Schritt mimic). Nach dem Fix sollten Soll und Isaac übereinstimmen.

Aufruf im ROS-Container, Launch mit hardware:=isaac läuft:
  python3 ~/tiago_pro_ws/src/tiago_pro_isaac/scripts/checks/gripper_check.py [left|right]
"""
import math
import os
import sys
import time
import xml.etree.ElementTree as ET

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

URDF = os.path.expanduser("~/isaac_export/tiago_pro_virtual_base.urdf")
TOLERANCE = 0.05  # rad bzw. m


def main():
    side = sys.argv[1] if len(sys.argv) > 1 else "left"
    finger = f"gripper_{side}_finger_joint"
    joints = {j.get("name"): j for j in ET.parse(URDF).getroot().findall("joint")}
    limit = joints[finger].find("limit")
    lower, upper = float(limit.get("lower")), float(limit.get("upper"))
    mimics = [(name, j.find("mimic")) for name, j in joints.items()
              if name.startswith(f"gripper_{side}_") and j.find("mimic") is not None]

    rclpy.init()
    node = rclpy.create_node("gripper_check")
    state = {}
    node.create_subscription(JointState, "/isaac_joint_states",
                             lambda msg: state.update(zip(msg.name, msg.position)), 10)
    client = ActionClient(node, FollowJointTrajectory, f"/gripper_{side}_controller/follow_joint_trajectory")
    if not client.wait_for_server(timeout_sec=5.0):
        sys.exit("Kein Action-Server: läuft das Launch mit hardware:=isaac?")

    worst = 0.0
    for label, target in (("offen", upper), ("zu", lower)):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [finger]
        goal.trajectory.points = [JointTrajectoryPoint(positions=[target], time_from_start=Duration(sec=2))]
        sent = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, sent)
        handle = sent.result()
        if not handle.accepted:
            print(f"{label}: Ziel abgelehnt")
            worst = math.inf
            continue
        done = handle.get_result_async()
        rclpy.spin_until_future_complete(node, done)
        end = time.time() + 1.5
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        q = state.get(finger, math.nan)
        print(f"{label}: {finger} Soll {target:.3f} | Isaac {q:.3f} | Code {done.result().result.error_code}")
        for name, mimic in mimics:
            ref = state.get(mimic.get("joint"), math.nan)
            soll = float(mimic.get("multiplier", 1.0)) * ref + float(mimic.get("offset", 0.0))
            ist = state.get(name, math.nan)
            diff = abs(ist - soll)
            worst = math.inf if math.isnan(diff) else max(worst, diff)
            print(f"   {name:42s} Soll {soll:+.3f} | Isaac {ist:+.3f}")
    verdict = "OK" if worst < TOLERANCE else "zu groß"
    print(f"Größte Mimic-Abweichung: {worst:.3f} ({verdict}, Grenze {TOLERANCE})")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
