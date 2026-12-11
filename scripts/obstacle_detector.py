#!/usr/bin/env python3
"""Nodo obstacle_detector (Tarea 2).

Suscribe /scan (LaserScan) y /simple_drone/gt_pose, filtra lecturas invalidas
(inf / nan / fuera de rango), descarta los puntos de arboles conocidos y publica:
  /agri_orchard/obstacle_alert   (ObstacleAlert: CLEAR / WARNING / CRITICAL)
  /agri_orchard/obstacle_markers (MarkerArray para RViz2: esferas rojas + zona de seguridad)
"""
import math
import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, Pose
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray

from agri_orchard_drone.msg import ObstacleAlert
from orchard_lib import perception, planner

NAMES = {0: 'CLEAR', 1: 'WARNING', 2: 'CRITICAL'}


class ObstacleDetector(Node):

    def __init__(self):
        super().__init__('obstacle_detector')
        default_trees = os.path.join(
            get_package_share_directory('agri_orchard_drone'), 'config', 'orchard_trees.yaml')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('pose_topic', '/simple_drone/gt_pose')
        self.declare_parameter('trees_file', default_trees)
        self.declare_parameter('front_half_angle_deg', 30.0)   # cono frontal de avance
        self.declare_parameter('warn_distance', 3.0)           # m -> WARNING
        self.declare_parameter('critical_distance', 1.5)       # m -> CRITICAL (frenar / esquivar)
        self.declare_parameter('tree_clearance', 1.25)         # m al tronco: se considera arbol mapeado
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.half = math.radians(float(g('front_half_angle_deg')))
        self.warn, self.crit = float(g('warn_distance')), float(g('critical_distance'))
        self.tree_clear = float(g('tree_clearance'))
        self.trees = [(t.x, t.y) for t in planner.load_trees(g('trees_file'))]
        self.pose = None
        self.last_state = None
        self.create_subscription(Pose, g('pose_topic'), self._on_pose, qos_profile_sensor_data)
        self.create_subscription(LaserScan, g('scan_topic'), self._on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(ObstacleAlert, '/agri_orchard/obstacle_alert', 10)
        self.pub_mk = self.create_publisher(MarkerArray, '/agri_orchard/obstacle_markers', 10)
        self.get_logger().info(
            f'obstacle_detector: cono +-{g("front_half_angle_deg")} deg, aviso {self.warn} m, '
            f'critico {self.crit} m, {len(self.trees)} arboles mapeados')

    def _on_pose(self, m):
        q = m.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (m.position.x, m.position.y, yaw)

    def _on_scan(self, scan):
        if self.pose is None:
            return
        res = perception.process_scan(
            scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max,
            self.pose, self.trees, self.tree_clear, self.half, self.warn, self.crit)
        a = ObstacleAlert()
        a.header.stamp = scan.header.stamp
        a.header.frame_id = 'world'
        a.state = res['state']
        a.front_distance = float(res['front_distance'])
        a.nearest_distance = float(res['nearest_distance'])
        a.nearest_bearing = float(res['nearest_bearing'])
        a.points_world = [Point(x=x, y=y, z=1.0) for x, y in res['points']]
        a.valid_rays, a.invalid_rays = res['valid_rays'], res['invalid_rays']
        self.pub.publish(a)
        self._markers(a)
        if a.state != self.last_state:
            self.last_state = a.state
            self.get_logger().info(
                f'{NAMES[a.state]}: frontal={a.front_distance:.2f} m, '
                f'mas cercano={a.nearest_distance:.2f} m (rumbo {math.degrees(a.nearest_bearing):.0f} deg), '
                f'rayos validos/invalidos={a.valid_rays}/{a.invalid_rays}')

    def _markers(self, a):
        arr = MarkerArray()
        pts = Marker()
        pts.header.frame_id, pts.header.stamp = 'world', a.header.stamp
        pts.ns, pts.id, pts.type, pts.action = 'unmapped', 0, Marker.SPHERE_LIST, Marker.ADD
        pts.scale.x = pts.scale.y = pts.scale.z = 0.12
        pts.color.r, pts.color.g, pts.color.b, pts.color.a = 1.0, 0.1, 0.1, 1.0
        pts.points = list(a.points_world)
        arr.markers.append(pts)
        txt = Marker()
        txt.header.frame_id, txt.header.stamp = 'world', a.header.stamp
        txt.ns, txt.id, txt.type, txt.action = 'state', 1, Marker.TEXT_VIEW_FACING, Marker.ADD
        txt.pose.position.x, txt.pose.position.y = self.pose[0], self.pose[1]
        txt.pose.position.z = 2.2
        txt.scale.z = 0.35
        col = {0: (0.2, 0.9, 0.2), 1: (1.0, 0.8, 0.0), 2: (1.0, 0.1, 0.1)}[a.state]
        txt.color.r, txt.color.g, txt.color.b, txt.color.a = (*col, 1.0)
        txt.text = f'{NAMES[a.state]}  d={a.front_distance:.1f} m' if math.isfinite(
            a.front_distance) else NAMES[a.state]
        arr.markers.append(txt)
        self.pub_mk.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
