#!/usr/bin/env python3
"""Einen LaserScan auswerten: Strahlen, Treffer, nächste Hindernisse und Treffer unter 1 m nach
Richtung (30°-Sektoren, 0° = nach vorn im Frame des Lasers).

Steht der Roboter frei, sind Treffer unter 1 m der Roboter selbst. So lässt sich prüfen, ob die
Mindestreichweite (setup_scene.py, LIDAR_NEAR_M) den eigenen Körper ausblendet.

Aufruf im ROS-Container: python3 ~/tiago_pro_ws/src/tiago_pro_isaac/scripts/checks/scan_check.py [/scan]
"""
import math
import sys
import time

import rclpy
from sensor_msgs.msg import LaserScan


def main():
    topic = sys.argv[1] if len(sys.argv) > 1 else "/scan"
    rclpy.init()
    node = rclpy.create_node("scan_check")
    scans = []
    node.create_subscription(LaserScan, topic, scans.append, 10)
    end = time.time() + 10.0
    while not scans and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
    if not scans:
        sys.exit(f"Kein Scan auf {topic} in 10 s: Play gedrückt und attach_scan_writer.py ausgeführt?")

    scan = scans[-1]
    hits = [(math.degrees(scan.angle_min + i * scan.angle_increment), r)
            for i, r in enumerate(scan.ranges)
            if math.isfinite(r) and scan.range_min <= r <= scan.range_max]
    print(f"{topic}: {len(scan.ranges)} Strahlen, {math.degrees(scan.angle_min):.1f}° bis "
          f"{math.degrees(scan.angle_max):.1f}°, range_min {scan.range_min:.2f} m, {len(hits)} Treffer")
    print("Nächste (Winkel, m):", [(round(a), round(r, 2)) for a, r in sorted(hits, key=lambda h: h[1])[:8]])

    near = {}
    for angle, r in hits:
        if r < 1.0:
            sector = int((angle + 180.0) // 30.0) * 30 - 180
            near.setdefault(sector, []).append(r)
    if not near:
        print("Keine Treffer unter 1 m")
    for sector in sorted(near):
        rs = near[sector]
        print(f"  {sector:+4d}° bis {sector + 30:+4d}°: {len(rs):4d} Treffer unter 1 m, nächster {min(rs):.2f} m")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
