#!/usr/bin/env python3
"""US-06: diagnostico y estado de la mision en /agri_state.

Suscribe /simple_drone/gt_pose (geometry_msgs/Pose, se usa z),
/agri_orchard/tree_report (TreeReport: cada mensaje = un arbol inspeccionado) y
/agri_orchard/obstacle_alert (ObstacleAlert, campo `state` 0/1/2). A
`publish_rate` Hz publica agri_orchard_drone/msg/MissionDiagnostics.

  ros2 run agri_orchard_drone diagnostics_node --ros-args -p battery_drain_rate:=0.05
  ros2 param set /diagnostics_node battery_drain_rate 5.0     # en caliente
  ros2 topic echo /agri_state
"""
import rclpy
from geometry_msgs.msg import Pose
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from agri_orchard_drone.msg import MissionDiagnostics, ObstacleAlert, TreeReport
from orchard_lib import diagnostics_logic as diag

LEVELS = {ObstacleAlert.CLEAR: 'CLEAR', ObstacleAlert.WARNING: 'WARNING',
          ObstacleAlert.CRITICAL: 'CRITICAL'}


class DiagnosticsNode(Node):
    def __init__(self):
        super().__init__('diagnostics_node')
        self.declare_parameter('pose_topic', '/simple_drone/gt_pose')
        self.declare_parameter('battery_drain_rate', 0.05)    # % por segundo
        self.declare_parameter('total_trees', 18)
        self.declare_parameter('publish_rate', 2.0)

        self._model = diag.DiagnosticsModel(
            total_trees=int(self.get_parameter('total_trees').value),
            battery_drain_rate=float(self.get_parameter('battery_drain_rate').value))
        self._altitude = 0.0
        self._trees = 0
        self._level = 'CLEAR'
        self._last = None

        self.create_subscription(Pose, self.get_parameter('pose_topic').value,
                                 self._on_pose, qos_profile_sensor_data)
        self.create_subscription(TreeReport, '/agri_orchard/tree_report', self._on_tree, 10)
        self.create_subscription(ObstacleAlert, '/agri_orchard/obstacle_alert',
                                 self._on_alert, 10)
        self._pub = self.create_publisher(MissionDiagnostics, '/agri_state', 10)

        rate = float(self.get_parameter('publish_rate').value)
        if rate <= 0.0:
            self.get_logger().warn('publish_rate <= 0; usando 2.0 Hz')
            rate = 2.0
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(
            f'diagnostics_node: {rate:.1f} Hz -> /agri_state, '
            f'{self._model.total_trees} arboles, descarga {self._model.battery_drain_rate} %/s')

    def _on_pose(self, msg: Pose):
        self._altitude = float(msg.position.z)

    def _on_tree(self, msg: TreeReport):
        self._trees = min(self._trees + 1, self._model.total_trees)

    def _on_alert(self, msg: ObstacleAlert):
        self._level = LEVELS.get(msg.state, 'CLEAR')

    def _tick(self):
        now = self.get_clock().now()
        dt = 0.0 if self._last is None else (now - self._last).nanoseconds * 1e-9
        self._last = now
        # se lee en cada ciclo para que `ros2 param set` funcione en caliente
        rate = float(self.get_parameter('battery_drain_rate').value)
        s = self._model.update(dt, self._altitude, self._trees, self._level, rate)

        if s.crossed_threshold:
            self.get_logger().warn(
                f'Bateria baja: {s.battery_percentage:.1f}% (< {self._model.threshold:.1f}%)')
        if s.crossed_critical:
            self.get_logger().error(
                f'Bateria critica: {s.battery_percentage:.1f}% (<= {diag.CRITICAL_BATTERY:.1f}%)')

        out = MissionDiagnostics()
        out.flight_state = s.flight_state
        out.mission_progress = float(s.mission_progress)
        out.trees_inspected = int(s.trees_inspected)
        out.total_trees = int(s.total_trees)
        out.battery_percentage = float(s.battery_percentage)
        out.low_battery_alert = bool(s.low_battery_alert)
        out.status_message = s.status_message
        self._pub.publish(out)


def main():
    rclpy.init()
    node = DiagnosticsNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
