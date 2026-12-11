#!/usr/bin/env python3
"""Treiber für die virtuelle Basis in Isaac Sim (export_urdf.py --virtual-base).

Die Basis hängt an drei Gelenken: virtual_x_joint und virtual_y_joint (Schub, Welt-Frame)
und virtual_yaw_joint (Drehung). Isaac fährt sie per Geschwindigkeit: ein eigener
ROS2 Subscribe Joint State plus Articulation Controller im Action Graph (nicht ros2_control).

  /cmd_vel (Twist, Roboter-Frame)         ->  /isaac_base_commands (JointState, velocity [vx, vy, wz] im Welt-Frame)
  /isaac_joint_states (virtuelle Gelenke) ->  /odom und TF odom -> base_footprint

Der Ursprung von odom ist die Startpose in Isaac (alle virtuellen Gelenke auf 0).
Kommt länger als cmd_vel_timeout kein /cmd_vel, wird 0 gesendet.
Bei Isaac mit --ros-args -p use_sim_time:=true starten (bringup.launch.py macht das).
"""

import math

from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

JOINTS = ['virtual_x_joint', 'virtual_y_joint', 'virtual_yaw_joint']


class VirtualBaseDriver(Node):

    def __init__(self):
        super().__init__('virtual_base_driver')
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.cmd_vel_timeout = self.declare_parameter('cmd_vel_timeout', 0.5).value

        self.cmd = Twist()
        self.cmd_time = None
        self.yaw = None  # bekannt, sobald die ersten /isaac_joint_states da sind

        self.command_pub = self.create_publisher(JointState, '/isaac_base_commands', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.create_subscription(JointState, '/isaac_joint_states', self.on_joint_states, 10)
        self.create_timer(0.02, self.send_command)  # 50 Hz

    def on_cmd_vel(self, msg):
        self.cmd = msg
        self.cmd_time = self.get_clock().now()

    def send_command(self):
        if self.yaw is None:
            return
        cmd = self.cmd
        if self.cmd_time is None or \
                (self.get_clock().now() - self.cmd_time).nanoseconds * 1e-9 > self.cmd_vel_timeout:
            cmd = Twist()
        # Roboter-Frame -> Welt-Frame: um den aktuellen Gierwinkel drehen
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        vx_world = c * cmd.linear.x - s * cmd.linear.y
        vy_world = s * cmd.linear.x + c * cmd.linear.y
        command = JointState(name=JOINTS, velocity=[vx_world, vy_world, cmd.angular.z])
        command.header.stamp = self.get_clock().now().to_msg()
        self.command_pub.publish(command)

    def on_joint_states(self, msg):
        index = {name: i for i, name in enumerate(msg.name)}
        if not all(j in index for j in JOINTS):
            return  # Nachricht ohne die virtuellen Gelenke (z. B. von einem anderen Broadcaster)
        x, y, yaw = (msg.position[index[j]] for j in JOINTS)
        has_velocity = len(msg.velocity) == len(msg.name)
        vx_world, vy_world, wz = ((msg.velocity[index[j]] for j in JOINTS) if has_velocity
                                  else (0.0, 0.0, 0.0))
        self.yaw = yaw

        stamp = msg.header.stamp
        qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = self.odom_frame
        tf.child_frame_id = self.base_frame
        tf.transform.translation.x = x
        tf.transform.translation.y = y
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        # Geschwindigkeit im Roboter-Frame (wie bei jeder Odometrie)
        c, s = math.cos(yaw), math.sin(yaw)
        odom.twist.twist.linear.x = c * vx_world + s * vy_world
        odom.twist.twist.linear.y = -s * vx_world + c * vy_world
        odom.twist.twist.angular.z = wz
        self.odom_pub.publish(odom)


def main():
    rclpy.init()
    try:
        rclpy.spin(VirtualBaseDriver())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Strg+C bzw. Launch beendet: kein Fehler


if __name__ == '__main__':
    main()
