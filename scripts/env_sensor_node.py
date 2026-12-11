#!/usr/bin/env python3
"""US-05: publica datos ambientales georreferenciados en /env_data.

Suscribe /simple_drone/gt_pose (geometry_msgs/Pose) y, a `publish_rate` Hz,
publica agri_orchard_drone/msg/EnvironmentalData con header.frame_id = "world".

  ros2 run agri_orchard_drone env_sensor_node --ros-args -p publish_rate:=2.0
  ros2 topic echo /env_data
"""
import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from agri_orchard_drone.msg import EnvironmentalData
from orchard_lib import environment


class EnvSensorNode(Node):
    def __init__(self):
        super().__init__('env_sensor')
        self.declare_parameter('pose_topic', '/simple_drone/gt_pose')
        self.declare_parameter('publish_rate', 2.0)
        self.declare_parameter('noise', True)
        self.declare_parameter('seed', 0)

        seed = int(self.get_parameter('seed').value)
        self._rng = (np.random.default_rng(seed or None)
                     if self.get_parameter('noise').value else None)
        self._pose = None

        self.create_subscription(Pose, self.get_parameter('pose_topic').value,
                                 self._on_pose, qos_profile_sensor_data)
        self._pub = self.create_publisher(EnvironmentalData, '/env_data', 10)

        rate = float(self.get_parameter('publish_rate').value)
        if rate <= 0.0:
            self.get_logger().warn('publish_rate <= 0; usando 2.0 Hz')
            rate = 2.0
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(f"env_sensor: {rate:.1f} Hz -> /env_data (esperando gt_pose)")

    def _on_pose(self, msg: Pose):
        self._pose = msg

    def _tick(self):
        if self._pose is None:
            return
        p = self._pose.position
        s = environment.sample(p.x, p.y, p.z, self._rng)
        out = EnvironmentalData()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'world'
        out.position.x, out.position.y, out.position.z = p.x, p.y, p.z
        out.temperature = float(s.temperature)
        out.humidity = float(s.humidity)
        out.ndvi = float(s.ndvi)
        out.zone_status = s.zone_status
        self._pub.publish(out)


def main():
    rclpy.init()
    node = EnvSensorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
