#!/usr/bin/env python3
"""Blendet den eigenen Roboter aus dem Isaac-Scan aus: scan_raw -> scan (Namen per Remapping).

bringup.launch.py startet ihn zweimal: /scan_raw -> /scan_front und /scan_rear_raw -> /scan_rear.
scan_merger.py macht daraus den 360°-Scan /scan.

Isaacs Lidar (Example_Rotary_2D) scannt 360°. Hinter dem Sensor trifft es die eigene Basis:
Bei frei stehendem Roboter lagen alle Treffer unter 1 m bei |Winkel| >= 120° (14.12.2026,
scripts/checks/scan_check.py). Der echte Laser sieht nur nach vorn. Ohne Filter trägt
slam_toolbox den Roboter als Hindernis in die Karte ein, und Nav2 hält die eigene Basis für
ein Hindernis.

Strahlen außerhalb von ±fov_deg/2 werden auf inf gesetzt ("kein Treffer"). Winkelbereich,
Strahlenzahl und Zeitstempel bleiben gleich, damit slam_toolbox jeden Scan annimmt.

Parameter: fov_deg (Standard 230, also ±115°, 5° Abstand zum ersten Treffer auf dem Roboter)
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanFovFilter(Node):
    def __init__(self):
        super().__init__("scan_fov_filter")
        self.half = math.radians(self.declare_parameter("fov_deg", 230.0).value) / 2.0
        self.beams = -1  # Strahlenzahl, für die self.cut berechnet ist
        self.cut = []
        # Zuverlässig veröffentlichen: passt zu RViz (reliable) und zu Nav2/slam_toolbox (best effort)
        self.pub = self.create_publisher(LaserScan, "scan", 10)
        self.create_subscription(LaserScan, "scan_raw", self.on_scan, qos_profile_sensor_data)

    def on_scan(self, scan):
        if len(scan.ranges) != self.beams:
            self.beams = len(scan.ranges)
            self.cut = [i for i in range(self.beams)
                        if abs(scan.angle_min + i * scan.angle_increment) > self.half]
            self.get_logger().info(
                f"{len(self.cut)} von {self.beams} Strahlen ausgeblendet "
                f"(außerhalb ±{math.degrees(self.half):.0f}°)")
        for i in self.cut:
            scan.ranges[i] = math.inf
        self.pub.publish(scan)


def main():
    rclpy.init()
    node = ScanFovFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
