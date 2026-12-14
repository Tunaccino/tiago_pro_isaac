#!/usr/bin/env python3
"""Führt die Scans beider Laser zu einem 360°-Scan zusammen: /scan_front + /scan_rear -> /scan.

PALs TIAGo Pro hat zwei Laser an diagonalen Ecken der Basis. Jeder sieht nach dem Ausblenden des
eigenen Roboters (scan_fov_filter.py) gut 230°, zusammen ringsum. slam_toolbox nimmt nur einen
Scan, deshalb hier ein gemeinsamer Scan im Frame virtual_base_laser_link aus PALs URDF (Mitte der
Basis, derselbe Frame wie beim Loopback-Simulator). Nav2-Costmaps, collision_monitor, slam_toolbox
und RViz lesen weiter /scan, ihre Konfiguration bleibt unverändert.

Jeder Treffer wird per TF in den Ziel-Frame umgerechnet und in einen Winkelschritt einsortiert,
pro Schritt zählt der nächste Treffer. Gesendet wird bei jedem vorderen Scan, zusammen mit dem
letzten hinteren Scan, wenn er nicht älter als max_age ist.
Nach dem Start wartet der Merger bis zu wait_for_rear (Sim-Zeit) auf den hinteren Laser:
slam_toolbox baut seine Karte aus dem ersten Scan und nimmt neue erst nach einer Bewegung dazu.
Ein erster Scan nur von vorn ließe die Karte links hinten leer, solange der Roboter steht.
Kommt der hintere Laser nicht, gibt es /scan danach nur aus dem vorderen (mit Warnung).

Parameter: frame (virtual_base_laser_link), resolution_deg (0.25), range_min (0.05),
           range_max (25.0), max_age (0.3 s), wait_for_rear (5.0 s)
"""
import math

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class ScanMerger(Node):
    def __init__(self):
        super().__init__("scan_merger")
        self.frame = self.declare_parameter("frame", "virtual_base_laser_link").value
        self.step = math.radians(self.declare_parameter("resolution_deg", 0.25).value)
        self.range_min = self.declare_parameter("range_min", 0.05).value
        self.range_max = self.declare_parameter("range_max", 25.0).value
        self.max_age = Duration(seconds=self.declare_parameter("max_age", 0.3).value)
        self.wait_rear = Duration(seconds=self.declare_parameter("wait_for_rear", 5.0).value)
        self.first_front = None  # Zeitstempel des ersten vorderen Scans
        self.beams = int(round(2 * math.pi / self.step))
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.poses = {}  # Laser-Frame -> (Rotation, Verschiebung) im Ziel-Frame, die Laser sitzen fest
        self.rear = None
        self.pub = self.create_publisher(LaserScan, "scan", 10)
        self.create_subscription(LaserScan, "scan_rear", self.on_rear, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "scan_front", self.on_front, qos_profile_sensor_data)

    def on_rear(self, scan):
        self.rear = scan

    def pose(self, frame):
        if frame not in self.poses:
            t = self.tf.lookup_transform(self.frame, frame, Time()).transform
            self.poses[frame] = (rotation(t.rotation),
                                 np.array([t.translation.x, t.translation.y, t.translation.z]))
        return self.poses[frame]

    def points(self, scan):
        """Treffer des Scans als x, y im Ziel-Frame."""
        r = np.asarray(scan.ranges, dtype=np.float64)
        a = scan.angle_min + scan.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max)
        r, a = r[ok], a[ok]
        rot, shift = self.pose(scan.header.frame_id)
        local = np.stack([r * np.cos(a), r * np.sin(a), np.zeros_like(r)])
        world = rot @ local + shift[:, None]
        return world[0], world[1]

    def on_front(self, front):
        if self.rear is None:
            stamp = Time.from_msg(front.header.stamp)
            if self.first_front is None:
                self.first_front = stamp
            if stamp - self.first_front < self.wait_rear:
                return  # noch auf den hinteren Laser warten, damit SLAM mit dem vollen Scan beginnt
            self.get_logger().warn("Kein hinterer Scan (/scan_rear), /scan nur aus dem vorderen Laser",
                                   throttle_duration_sec=30.0)
        scans = [front]
        if self.rear is not None and \
                Time.from_msg(front.header.stamp) - Time.from_msg(self.rear.header.stamp) <= self.max_age:
            scans.append(self.rear)
        try:
            xy = [self.points(s) for s in scans]
        except Exception as error:  # TF noch nicht da
            self.get_logger().warn(f"TF fehlt: {error}", throttle_duration_sec=5.0)
            return
        x = np.concatenate([p[0] for p in xy])
        y = np.concatenate([p[1] for p in xy])
        dist = np.hypot(x, y)
        keep = (dist >= self.range_min) & (dist <= self.range_max)
        index = (np.floor((np.arctan2(y[keep], x[keep]) + math.pi) / self.step).astype(int)) % self.beams
        ranges = np.full(self.beams, np.inf)
        np.minimum.at(ranges, index, dist[keep])

        out = LaserScan()
        out.header.stamp = front.header.stamp
        out.header.frame_id = self.frame
        out.angle_min = -math.pi
        out.angle_increment = self.step
        out.angle_max = -math.pi + self.step * (self.beams - 1)
        out.scan_time = front.scan_time
        out.range_min = self.range_min
        out.range_max = self.range_max
        out.ranges = ranges.astype(np.float32).tolist()
        self.pub.publish(out)
        self.get_logger().info(
            f"/scan: {self.beams} Strahlen in {self.frame} aus {len(scans)} Laser(n), "
            f"{int(np.isfinite(ranges).sum())} Treffer", throttle_duration_sec=10.0)


def main():
    rclpy.init()
    node = ScanMerger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
