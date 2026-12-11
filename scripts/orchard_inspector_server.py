#!/usr/bin/env python3
"""Servidor de accion InspectOrchard: el dron SJTU da una vuelta a cada arbol.

Fases por arbol:  TRANSIT (rapido por el pasillo)  ->  APPROACH (frena al acercarse)
-> ORBIT (vuelta completa a velocidad baja) con CHECK_FRUIT en 4 vistas
(hover + analisis de la camara frontal buscando el fruto).
Al terminar todos los arboles: RETURN a casa y LANDING.
Control en lazo cerrado con /simple_drone/gt_pose (posicion y orientacion reales).

Evitacion de obstaculos (Tarea 3): el nodo obstacle_detector publica los puntos del
LiDAR que NO pertenecen a ningun arbol. En cada tramo (TRANSIT/APPROACH/RETURN) el
SegmentNavigator frena si hay un obstaculo en el pasillo de vuelo, se desvia
lateralmente a altitud constante (fase AVOID), lo supera, regresa a la ruta y
continua hacia el mismo waypoint. Durante la ORBIT el dron se detiene si algo
bloquea su avance y reanuda cuando se libera.
"""
import math
import os
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, Twist
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Empty, Int8

from agri_orchard_drone.action import InspectOrchard
from agri_orchard_drone.msg import ObstacleAlert, TreeReport
from orchard_lib import avoidance, planner, vision

DT = 0.05  # periodo del lazo de control (20 Hz)


class MissionError(Exception):
    pass


class MissionCancelled(Exception):
    pass


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class OrchardInspector(Node):

    def __init__(self):
        super().__init__('orchard_inspector')
        default_trees = os.path.join(
            get_package_share_directory('agri_orchard_drone'), 'config', 'orchard_trees.yaml')
        self.declare_parameter('drone_ns', '/simple_drone')
        self.declare_parameter('trees_file', default_trees)
        self.declare_parameter('altitude', 1.0)          # m; a la altura de las mazorcas
        self.declare_parameter('fruit_pixel_threshold', 150)
        self.declare_parameter('avoid_enabled', True)
        self.declare_parameter('warn_distance', 3.0)       # m: reduce a velocidad de inspeccion
        self.declare_parameter('critical_distance', 1.5)   # m: frena y esquiva
        self.declare_parameter('avoid_offset', 1.0)        # m de desvio lateral minimo
        ns = self.get_parameter('drone_ns').value
        self.alt = float(self.get_parameter('altitude').value)
        self.fruit_thr = int(self.get_parameter('fruit_pixel_threshold').value)
        self.trees = planner.load_trees(self.get_parameter('trees_file').value)
        self.tree_xy = [(t.x, t.y) for t in self.trees]
        self.avoid_on = bool(self.get_parameter('avoid_enabled').value)
        self.avoid_cfg = avoidance.AvoidConfig(
            warn_distance=float(self.get_parameter('warn_distance').value),
            critical_distance=float(self.get_parameter('critical_distance').value),
            offset=float(self.get_parameter('avoid_offset').value))
        self.alert = None
        self.alert_t = 0.0
        self.avoided = 0
        self.get_logger().info(f'{len(self.trees)} arboles cargados')

        cb = ReentrantCallbackGroup()
        self.pose = None
        self.img = None
        self.state = 0
        self.create_subscription(Pose, f'{ns}/gt_pose', self._on_pose,
                                 qos_profile_sensor_data, callback_group=cb)
        self.create_subscription(Image, f'{ns}/front/image_raw', self._on_img,
                                 qos_profile_sensor_data, callback_group=cb)
        self.create_subscription(Int8, f'{ns}/state', self._on_state,
                                 qos_profile_sensor_data, callback_group=cb)
        self.create_subscription(ObstacleAlert, '/agri_orchard/obstacle_alert', self._on_alert,
                                 10, callback_group=cb)
        self.pub_cmd = self.create_publisher(Twist, f'{ns}/cmd_vel', 2)
        self.pub_takeoff = self.create_publisher(Empty, f'{ns}/takeoff', 2)
        self.pub_land = self.create_publisher(Empty, f'{ns}/land', 2)
        self.pub_report = self.create_publisher(TreeReport, '/agri_orchard/tree_report', 10)

        self._fb_t = 0.0
        self._yaw_ref = 0.0
        self._server = ActionServer(
            self, InspectOrchard, 'inspect_orchard', self._execute,
            goal_callback=lambda g: GoalResponse.ACCEPT,
            cancel_callback=lambda g: CancelResponse.ACCEPT,
            callback_group=cb)
        self.get_logger().info("Accion 'inspect_orchard' lista")

    # ---------------- sensores ----------------
    def _on_pose(self, m):
        q = m.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (m.position.x, m.position.y, m.position.z, yaw)

    def _on_img(self, m):
        self.img = m

    def _on_state(self, m):
        self.state = m.data

    def _on_alert(self, m):
        self.alert = m
        self.alert_t = time.monotonic()

    def _obstacle_points(self):
        """Puntos no mapeados recientes (vacio si el detector no esta publicando)."""
        if not self.avoid_on or self.alert is None or time.monotonic() - self.alert_t > 1.0:
            return []
        return [(p.x, p.y) for p in self.alert.points_world]

    # ---------------- utilidades de vuelo ----------------
    def _cmd(self, vx_w, vy_w, vz, wz):
        yaw = self.pose[3]
        t = Twist()
        t.linear.x = math.cos(yaw) * vx_w + math.sin(yaw) * vy_w     # marco del dron
        t.linear.y = -math.sin(yaw) * vx_w + math.cos(yaw) * vy_w
        t.linear.z = vz
        t.angular.z = wz
        self.pub_cmd.publish(t)

    def _stop(self):
        self.pub_cmd.publish(Twist())

    def _vz(self):
        return clamp(1.0 * (self.alt - self.pose[2]), -0.6, 0.6)

    def _check(self, gh):
        if gh.is_cancel_requested:
            raise MissionCancelled()
        if not rclpy.ok():
            raise MissionError('ROS apagado')

    def _fb(self, gh, idx, total, tree_id, phase, speed=0.0, dist=0.0, prog=0.0, force=False):
        now = time.monotonic()
        if not force and now - self._fb_t < 0.5:
            return
        self._fb_t = now
        f = InspectOrchard.Feedback()
        f.tree_index, f.total_trees, f.tree_id, f.phase = idx, total, tree_id, phase
        f.speed, f.distance_to_tree, f.orbit_progress = float(speed), float(dist), float(prog)
        gh.publish_feedback(f)

    def _wait_pose(self, timeout):
        t0 = time.monotonic()
        while self.pose is None and time.monotonic() - t0 < timeout:
            time.sleep(0.1)
        return self.pose is not None

    def _takeoff(self, gh):
        self.get_logger().info('Despegando...')
        self.pub_takeoff.publish(Empty())
        t0 = time.monotonic()
        while time.monotonic() - t0 < 20.0:
            self._check(gh)
            if self.state == 1 and self.pose[2] > self.alt - 0.15:
                break
            if self.state == 1:
                self._cmd(0.0, 0.0, self._vz(), 0.0)
            self._fb(gh, 0, 0, '', 'TAKEOFF')
            time.sleep(DT)
        else:
            raise MissionError('No se alcanzo la altura de vuelo')
        self._stop()
        time.sleep(0.5)

    def _land(self):
        self._stop()
        self.pub_land.publish(Empty())
        time.sleep(3.0)

    def _fly_to(self, gh, wp, tol, speed_fn, ctx, phase, face=None):
        """Vuela hasta `wp`; si hay un obstaculo no mapeado lo esquiva y reanuda el rumbo."""
        self._yaw_ref = self.pose[3]
        self.avoid_cfg.slow_speed = ctx.get('slow', 0.5)
        nav = avoidance.SegmentNavigator(wp, tol, speed_fn, self.tree_xy, self.avoid_cfg)
        t0 = time.monotonic()
        counted = 0
        prev_state = 'FLY'
        while True:
            self._check(gh)
            x, y, z, yaw = self.pose
            if time.monotonic() - t0 > 240.0:
                raise MissionError(f'Tiempo agotado hacia {wp}')
            cmd = nav.step((x, y), self._obstacle_points(), DT)
            if nav.failed:
                self._stop()
                raise MissionError('Esquive bloqueado: hay otro obstaculo en el desvio')
            if nav.avoided > counted:
                counted = nav.avoided
                self.avoided += 1
                self.get_logger().info(f'  obstaculo superado; reanudando hacia {wp}')
            if nav.done:
                return
            yaw_t = self._yaw_ref
            if face is not None:
                yaw_t = math.atan2(face[1] - y, face[0] - x)
            self._cmd(cmd['vx'], cmd['vy'], self._vz(), clamp(1.5 * wrap(yaw_t - yaw), -1.0, 1.0))
            ph = phase if cmd['state'] == 'FLY' else 'AVOID'
            tree_d = math.hypot(x - ctx['tree'].x, y - ctx['tree'].y)
            self._fb(gh, ctx['idx'], ctx['total'], ctx['tree'].id, ph, cmd['speed'], tree_d,
                     force=(ph == 'AVOID' and cmd['state'] == avoidance.BRAKE))
            if cmd['state'] != prev_state and cmd['state'] != 'FLY':
                self.get_logger().warn(f'  OBSTACULO NO MAPEADO en la ruta: {cmd["state"]} ({phase})')
            prev_state = cmd['state']
            time.sleep(DT)

    def _hold_and_look(self, gh, ctx, secs, R, view_name):
        """Hover mirando al arbol y cuenta pixeles de fruto en la camara frontal."""
        t = ctx['tree']
        t0 = time.monotonic()
        while time.monotonic() - t0 < secs:
            self._check(gh)
            x, y, z, yaw = self.pose
            r = max(1e-3, math.hypot(x - t.x, y - t.y))
            er = clamp(R - r, -0.4, 0.4)
            vx, vy = er * (x - t.x) / r, er * (y - t.y) / r
            yaw_t = math.atan2(t.y - y, t.x - x)
            self._cmd(vx, vy, self._vz(), clamp(1.5 * wrap(yaw_t - yaw), -1.0, 1.0))
            self._fb(gh, ctx['idx'], ctx['total'], t.id, 'CHECK_FRUIT', 0.0, r,
                     ctx.get('prog', 0.0))
            time.sleep(DT)
        m = self.img
        n = -1 if m is None else vision.count_fruit_pixels(
            m.height, m.width, m.step, m.encoding, m.data)
        self.get_logger().info(f'  [{t.id}] vista {view_name}: {n} px de fruto')
        return n

    def _orbit(self, gh, ctx, R, v_t, hover):
        t = ctx['tree']
        x, y = self.pose[0], self.pose[1]
        last = math.atan2(y - t.y, x - t.x)
        acc = 0.0
        views = []
        checks = [0.0, 0.25, 0.5, 0.75]
        names = ['0', '90', '180', '270']
        blocked_t = 0.0
        while acc < 2 * math.pi - 0.1:
            self._check(gh)
            x, y, z, yaw = self.pose
            th = math.atan2(y - t.y, x - t.x)
            acc += wrap(th - last)
            last = th
            ctx['prog'] = clamp(acc / (2 * math.pi), 0.0, 1.0)
            if checks and ctx['prog'] >= checks[0]:
                checks.pop(0)
                views.append(self._hold_and_look(gh, ctx, hover, R, names[len(views)]))
                continue
            r = max(1e-3, math.hypot(x - t.x, y - t.y))
            rx, ry = (x - t.x) / r, (y - t.y) / r
            er = clamp(R - r, -0.4, 0.4)
            if avoidance.corridor_hits((x, y), (-ry, rx), self._obstacle_points(),
                                       1.2, self.avoid_cfg.half_width):
                # algo bloquea el avance de la vuelta: se detiene y espera a que se libere
                blocked_t = blocked_t or time.monotonic()
                if time.monotonic() - blocked_t > 25.0:
                    self._stop()
                    raise MissionError('Obstaculo bloquea la vuelta al arbol')
                self._cmd(0.0, 0.0, self._vz(), 0.0)
                self._fb(gh, ctx['idx'], ctx['total'], t.id, 'AVOID', 0.0, r, ctx['prog'])
                time.sleep(DT)
                continue
            blocked_t = 0.0
            vx = v_t * (-ry) + 1.0 * er * rx           # tangencial (antihorario) + correccion radial
            vy = v_t * rx + 1.0 * er * ry
            yaw_t = math.atan2(t.y - y, t.x - x)       # siempre mirando al arbol
            wz = clamp(1.5 * wrap(yaw_t - yaw) + v_t / R, -1.0, 1.0)
            self._cmd(vx, vy, self._vz(), wz)
            self._fb(gh, ctx['idx'], ctx['total'], t.id, 'ORBIT', v_t, r, ctx['prog'])
            time.sleep(DT)
        self._stop()
        return views

    # ---------------- accion ----------------
    def _execute(self, gh):
        g = gh.request
        cruise = g.cruise_speed if g.cruise_speed > 0 else 1.2
        inspect = g.inspect_speed if g.inspect_speed > 0 else 0.4
        R = g.orbit_radius if g.orbit_radius > 0 else 1.6
        hover = g.hover_time if g.hover_time > 0 else 2.0
        res = InspectOrchard.Result()
        t_start = time.monotonic()
        done = with_fruit = 0
        self.avoided = 0
        try:
            if not self._wait_pose(10.0):
                raise MissionError('No llega /gt_pose (esta el dron en Gazebo?)')
            self._takeoff(gh)
            home = (self.pose[0], self.pose[1])
            visits, ret = planner.build_mission(self.trees, R, home, max_trees=g.max_trees)
            total = len(visits)
            self.get_logger().info(
                f'Mision: {total} arboles, crucero {cruise} m/s, cerca {inspect} m/s, radio {R} m')
            for i, v in enumerate(visits, 1):
                tr = v.tree
                ctx = {'idx': i, 'total': total, 'tree': tr, 'slow': inspect}
                t_tree = time.monotonic()
                self.get_logger().info(f'[{i}/{total}] {tr.id}  ({tr.x:.1f}, {tr.y:.1f})')
                # TRANSIT: rapido, frena al acercarse al arbol objetivo
                for wp in v.path[:-1]:
                    self._fly_to(
                        gh, wp, 0.3,
                        lambda d, x, y, tr=tr: min(
                            cruise, max(0.25, 0.9 * d),
                            planner.speed_near_tree(math.hypot(x - tr.x, y - tr.y),
                                                    cruise, inspect, R)),
                        ctx, 'TRANSIT')
                # APPROACH: tramo radial lento, ya mirando al arbol
                self._fly_to(gh, v.path[-1], 0.1,
                             lambda d, x, y: min(inspect, max(0.15, 0.8 * d)),
                             ctx, 'APPROACH', face=(tr.x, tr.y))
                self._stop()
                views = self._orbit(gh, ctx, R, inspect, hover)
                fruit = any(n >= self.fruit_thr for n in views)
                done += 1
                with_fruit += int(fruit)
                rep = TreeReport()
                rep.header.stamp = self.get_clock().now().to_msg()
                rep.header.frame_id = 'world'
                rep.tree_id = tr.id
                rep.position.x, rep.position.y = tr.x, tr.y
                rep.fruit_detected = fruit
                rep.fruit_pixels = [int(n) for n in views]
                rep.inspection_time = float(time.monotonic() - t_tree)
                self.pub_report.publish(rep)
                self.get_logger().info(
                    f'  [{tr.id}] fruto={"SI" if fruit else "NO"} vistas={views}')
            for wp in ret:
                self._fb(gh, total, total, '', 'RETURN', force=True)
                self._fly_to(gh, wp, 0.3,
                             lambda d, x, y: min(cruise, max(0.25, 0.9 * d)),
                             {'idx': total, 'total': total, 'tree': visits[-1].tree, 'slow': inspect}, 'RETURN')
            self._fb(gh, total, total, '', 'LANDING', force=True)
            self._land()
            res.success = True
            res.summary = (f'{done} arboles inspeccionados, {with_fruit} con fruto detectado, '
                           f'{self.avoided} obstaculos esquivados.')
            gh.succeed()
        except MissionCancelled:
            self._land()
            res.success, res.summary = False, f'Cancelada tras {done} arboles.'
            gh.canceled()
        except MissionError as e:
            self.get_logger().error(str(e))
            if self.pose is not None and self.state == 1:
                self._land()
            res.success, res.summary = False, f'Error: {e}'
            gh.abort()
        res.trees_inspected, res.trees_with_fruit = done, with_fruit
        res.obstacles_avoided = self.avoided
        res.total_time = float(time.monotonic() - t_start)
        self.get_logger().info(res.summary)
        return res


def main(args=None):
    rclpy.init(args=args)
    node = OrchardInspector()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
