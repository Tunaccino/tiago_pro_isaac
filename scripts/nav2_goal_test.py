#!/usr/bin/env python3
"""Skript-Test für Nav2 (bringup.launch.py oder nav2_loopback.launch.py) über die NavigateToPose-Action.

Setzt die Startpose (0, 0, 0), wartet auf Nav2 und fährt zwei Ziele in pal_office an:
  1. vorwärts nach (3.0, -0.5), Ausrichtung 0
  2. rein seitwärts 1 m nach links nach (3.0, 0.5), gleiche Ausrichtung
Pro Ziel: Ergebnis, Endpose (TF map->base_footprint) und die größten Werte von
linear.y und angular.z auf /cmd_vel. linear.y != 0 zeigt holonomes Fahren.

Aufruf (Launch muss laufen): ros2 run tiago_pro_isaac nav2_goal_test.py
Bei hardware:=isaac zusätzlich: --ros-args -p use_sim_time:=true
"""

import math

from geometry_msgs.msg import PoseStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy
from tf2_ros import Buffer, TransformListener

GOALS = [
    ('Ziel 1 (vorwärts)', 3.0, -0.5, 0.0),
    ('Ziel 2 (seitwärts)', 3.0, 0.5, 0.0),
]


def make_pose(nav, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(yaw / 2)
    pose.pose.orientation.w = math.cos(yaw / 2)
    return pose


def set_initial_pose(nav, tf_buffer, pose):
    # Erst senden, wenn der Simulator abonniert hat, sonst geht die Nachricht verloren.
    # Angekommen ist sie, sobald der Simulator map->base_footprint veröffentlicht.
    while nav.initial_pose_pub.get_subscription_count() == 0:
        rclpy.spin_once(nav, timeout_sec=0.1)
    while not tf_buffer.can_transform('map', 'base_footprint', rclpy.time.Time()):
        nav.setInitialPose(pose)
        for _ in range(20):
            rclpy.spin_once(nav, timeout_sec=0.1)


def wait_until_active(nav, node_name):
    # Wie BasicNavigator._waitForNodeToActivate, aber mit Timeout und Wiederholung:
    # unter Last kann die Antwort des allerersten Service-Aufrufs verloren gehen.
    client = nav.create_client(GetState, f'{node_name}/get_state')
    while True:
        client.wait_for_service()
        future = client.call_async(GetState.Request())
        rclpy.spin_until_future_complete(nav, future, timeout_sec=2.0)
        if future.done() and future.result().current_state.label == 'active':
            return
        rclpy.spin_once(nav, timeout_sec=1.0)


def main():
    rclpy.init()  # übernimmt --ros-args aus sys.argv, z. B. use_sim_time
    nav = BasicNavigator()

    peak = {'vy': 0.0, 'wz': 0.0}

    def on_cmd_vel(msg):
        peak['vy'] = max(peak['vy'], abs(msg.linear.y))
        peak['wz'] = max(peak['wz'], abs(msg.angular.z))

    nav.create_subscription(Twist, 'cmd_vel', on_cmd_vel, 10)
    tf_buffer = Buffer()
    TransformListener(tf_buffer, nav)

    # Startpose zuerst: Ohne map->odom kann der globale Costmap nicht aktivieren (ca. 60 s Timeout)
    set_initial_pose(nav, tf_buffer, make_pose(nav, 0.0, 0.0, 0.0))
    wait_until_active(nav, 'bt_navigator')

    all_ok = True
    for name, x, y, yaw in GOALS:
        peak.update(vy=0.0, wz=0.0)
        start = nav.get_clock().now()
        nav.goToPose(make_pose(nav, x, y, yaw))
        while not nav.isTaskComplete():
            pass  # isTaskComplete() verarbeitet dabei auch /cmd_vel und /tf
        result = nav.getResult()
        duration = (nav.get_clock().now() - start).nanoseconds / 1e9

        t = tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
        end_yaw = 2 * math.atan2(t.rotation.z, t.rotation.w)
        error = math.hypot(t.translation.x - x, t.translation.y - y)

        print(f'{name}: {result.name} nach {duration:.1f} s | '
              f'Endpose ({t.translation.x:.2f}, {t.translation.y:.2f}, {end_yaw:.2f} rad), '
              f'Abstand zum Ziel {error:.2f} m | '
              f'max |vy| {peak["vy"]:.2f} m/s, max |wz| {peak["wz"]:.2f} rad/s')
        all_ok &= result == TaskResult.SUCCEEDED

    print('ALLE ZIELE ERREICHT' if all_ok else 'MINDESTENS EIN ZIEL FEHLGESCHLAGEN')
    nav.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
