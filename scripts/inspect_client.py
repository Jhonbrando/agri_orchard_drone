#!/usr/bin/env python3
"""Cliente de InspectOrchard: envia la mision y muestra feedback y resultado."""
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from agri_orchard_drone.action import InspectOrchard


class InspectClient(Node):

    def __init__(self):
        super().__init__('inspect_client')
        self.declare_parameter('cruise_speed', 1.2)
        self.declare_parameter('inspect_speed', 0.4)
        self.declare_parameter('orbit_radius', 1.6)
        self.declare_parameter('hover_time', 2.0)
        self.declare_parameter('max_trees', 0)       # 0 = todos; usa 1 o 2 para probar
        self._client = ActionClient(self, InspectOrchard, 'inspect_orchard')
        self._last = None

    def send_goal(self):
        g = InspectOrchard.Goal()
        g.cruise_speed = float(self.get_parameter('cruise_speed').value)
        g.inspect_speed = float(self.get_parameter('inspect_speed').value)
        g.orbit_radius = float(self.get_parameter('orbit_radius').value)
        g.hover_time = float(self.get_parameter('hover_time').value)
        g.max_trees = int(self.get_parameter('max_trees').value)
        self.get_logger().info('Esperando al servidor inspect_orchard...')
        self._client.wait_for_server()
        self.get_logger().info(
            f'Meta: crucero={g.cruise_speed} m/s, cerca={g.inspect_speed} m/s, '
            f'radio={g.orbit_radius} m, hover={g.hover_time} s, max_trees={g.max_trees}')
        self._client.send_goal_async(g, feedback_callback=self._feedback).add_done_callback(
            self._accepted)

    def _feedback(self, msg):
        f = msg.feedback
        key = (f.tree_index, f.phase)
        if key != self._last:                         # solo al cambiar de arbol/fase
            self._last = key
            self.get_logger().info(
                f'Arbol {f.tree_index}/{f.total_trees} {f.tree_id}: {f.phase} '
                f'(v={f.speed:.2f} m/s, d={f.distance_to_tree:.1f} m, vuelta={f.orbit_progress*100:.0f}%)')

    def _accepted(self, fut):
        h = fut.result()
        if not h.accepted:
            self.get_logger().error('Meta rechazada')
            rclpy.shutdown()
            return
        self.get_logger().info('Meta aceptada')
        h.get_result_async().add_done_callback(self._result)

    def _result(self, fut):
        r = fut.result().result
        self.get_logger().info(
            f'FIN: exito={r.success}, arboles={r.trees_inspected}, con fruto={r.trees_with_fruit}, esquives={r.obstacles_avoided}, '
            f'tiempo={r.total_time:.0f} s. {r.summary}')
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = InspectClient()
    node.send_goal()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
