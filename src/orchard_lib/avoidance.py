"""Logica de evitacion y reanudacion de ruta (Python puro, sin ROS).

SegmentNavigator.step() reemplaza al "volar hasta el waypoint": avanza hacia el
waypoint y, si hay un obstaculo no mapeado en el pasillo de vuelo, ejecuta un
Detour de esquive lateral (a altitud constante: solo se comanda XY):

   BRAKE -> SIDESTEP -> PASS -> RETURN -> (reanuda el vuelo al waypoint)

 - BRAKE:    se detiene y elige el lado libre (el opuesto al obstaculo / con mas
             distancia a arboles y otros obstaculos).
 - SIDESTEP: desplazamiento lateral de `offset` m respecto a la ruta original.
 - PASS:     avanza en paralelo a la ruta hasta superar el obstaculo + margen.
 - RETURN:   regresa lateralmente a la linea original de la ruta.
"""
import math
from dataclasses import dataclass

BRAKE, SIDESTEP, PASS, RETURN, DONE, FAILED = 'BRAKE', 'SIDESTEP', 'PASS', 'RETURN', 'DONE', 'FAILED'


@dataclass
class AvoidConfig:
    warn_distance: float = 3.0      # m: se frena a slow_speed si hay obstaculo adelante
    critical_distance: float = 1.5  # m: se inicia el esquive
    half_width: float = 0.7         # m: semiancho del pasillo de vuelo (dron + margen)
    offset: float = 1.0             # m: desplazamiento lateral minimo del esquive
    detour_speed: float = 0.5       # m/s durante el esquive
    slow_speed: float = 0.5         # m/s con obstaculo en zona de aviso
    brake_time: float = 0.6         # s detenido antes de esquivar
    pass_margin: float = 0.9        # m que se avanza despues del ultimo punto visto
    tree_clear: float = 1.6         # m minimos entre la ruta de esquive y un tronco


def _unit(dx, dy):
    d = math.hypot(dx, dy)
    return (dx / d, dy / d) if d > 1e-9 else (0.0, 0.0)


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def corridor_hits(pos, direction, points, max_dist, half_width):
    """Distancias a lo largo de `direction` de los puntos dentro del pasillo de vuelo."""
    ux, uy = direction
    nx, ny = -uy, ux
    out = []
    for px, py in points:
        dx, dy = px - pos[0], py - pos[1]
        s, l = dx * ux + dy * uy, dx * nx + dy * ny
        if 0.0 < s < max_dist and abs(l) < half_width:
            out.append(s)
    return out


class Detour:

    def __init__(self, pos, goal, obstacle, points, trees, cfg):
        self.cfg = cfg
        self.a = pos
        self.u = _unit(goal[0] - pos[0], goal[1] - pos[1])
        self.n = (-self.u[1], self.u[0])
        self.o0 = obstacle
        self.trees = trees
        self.state = BRAKE
        self.t = 0.0
        self.s_max = self._s(obstacle)
        self.l_target = 0.0
        self.sign = 1.0
        self.points_at_brake = list(points)

    # coordenadas a lo largo (s) y lateral (l) de la ruta original
    def _s(self, p):
        return (p[0] - self.a[0]) * self.u[0] + (p[1] - self.a[1]) * self.u[1]

    def _l(self, p):
        return (p[0] - self.a[0]) * self.n[0] + (p[1] - self.a[1]) * self.n[1]

    def _near_obstacle(self, points, r=2.0):
        return [p for p in points if math.dist(p, self.o0) < r]

    def _choose_side(self, points):
        obs = self._near_obstacle(points)
        ls = [self._l(p) for p in obs] or [0.0]
        mean_l = sum(ls) / len(ls)
        if abs(mean_l) > 0.15:
            sign = -1.0 if mean_l > 0 else 1.0          # lado opuesto al grueso del obstaculo
        else:
            def clearance(sg):
                m = 1e9
                s0 = self._s(self.o0)
                for k in range(-4, 17):                  # a lo largo de la ruta de esquive
                    q = (self.a[0] + self.u[0] * (s0 + 0.25 * k) + self.n[0] * sg * self.cfg.offset,
                         self.a[1] + self.u[1] * (s0 + 0.25 * k) + self.n[1] * sg * self.cfg.offset)
                    for t in self.trees:
                        m = min(m, math.dist(q, t))
                return m
            sign = 1.0 if clearance(1.0) >= clearance(-1.0) else -1.0   # empate: izquierda
        ext = max([sign * l for l in ls] + [0.0])        # cuanto se extiende el obstaculo hacia ese lado
        self.sign = sign
        self.l_target = sign * clamp(max(self.cfg.offset, ext + self.cfg.half_width), 0.0, 2.2)

    def update(self, pos, points, dt):
        """Devuelve (vx, vy, state) en marco world."""
        cfg = self.cfg
        s, l = self._s(pos), self._l(pos)
        near = self._near_obstacle(points)
        if near:
            self.s_max = max(self.s_max, max(self._s(p) for p in near))
        if self.state == BRAKE:
            self.t += dt
            if self.t >= cfg.brake_time:
                self._choose_side(self.points_at_brake + points)
                self.state = SIDESTEP
            return 0.0, 0.0, self.state
        if self.state == SIDESTEP:
            err = self.l_target - l
            if abs(err) < 0.15:
                self.state = PASS
            v = clamp(1.2 * err, -cfg.detour_speed, cfg.detour_speed)
            return self.n[0] * v, self.n[1] * v, self.state
        if self.state == PASS:
            if s >= self.s_max + cfg.pass_margin:
                ahead = corridor_hits(pos, self.u, points, 1.5, cfg.half_width)
                if not ahead:
                    self.state = RETURN
                    return 0.0, 0.0, self.state
            elif corridor_hits(pos, self.u, points, 1.0, cfg.half_width * 0.8):
                self.state = FAILED                       # otro obstaculo bloquea tambien el desvio
                return 0.0, 0.0, self.state
            vl = clamp(1.2 * (self.l_target - l), -0.4, 0.4)
            return (self.u[0] * cfg.detour_speed + self.n[0] * vl,
                    self.u[1] * cfg.detour_speed + self.n[1] * vl, self.state)
        if self.state == RETURN:
            err = -l
            if abs(err) < 0.15:
                self.state = DONE
                return 0.0, 0.0, self.state
            v = clamp(1.0 * err, -0.5, 0.5)
            return (self.n[0] * v + self.u[0] * 0.2, self.n[1] * v + self.u[1] * 0.2, self.state)
        return 0.0, 0.0, self.state


class SegmentNavigator:
    """Vuelo hacia un waypoint con evitacion de obstaculos y reanudacion."""

    def __init__(self, wp, tol, speed_fn, trees, cfg=None):
        self.wp, self.tol, self.speed_fn = wp, tol, speed_fn
        self.trees = list(trees)
        self.cfg = cfg or AvoidConfig()
        self.detour = None
        self.avoided = 0
        self.done = False
        self.failed = False

    def step(self, pos, points, dt):
        """Devuelve dict(vx, vy, state, speed). state: FLY, o fase del Detour."""
        cfg = self.cfg
        if self.detour is not None:
            vx, vy, st = self.detour.update(pos, points, dt)
            if st == DONE:
                self.detour = None
                self.avoided += 1
            elif st == FAILED:
                self.failed = True
                self.detour = None
                return {'vx': 0.0, 'vy': 0.0, 'state': FAILED, 'speed': 0.0}
            else:
                return {'vx': vx, 'vy': vy, 'state': st, 'speed': math.hypot(vx, vy)}
        dx, dy = self.wp[0] - pos[0], self.wp[1] - pos[1]
        d = math.hypot(dx, dy)
        if d < self.tol:
            self.done = True
            return {'vx': 0.0, 'vy': 0.0, 'state': 'FLY', 'speed': 0.0}
        u = _unit(dx, dy)
        v = self.speed_fn(d, pos[0], pos[1])
        hits = corridor_hits(pos, u, points, min(cfg.warn_distance, d), cfg.half_width)
        if hits:
            s_obs = min(hits)
            if s_obs < cfg.critical_distance:
                near = min((p for p in points
                            if 0 < (p[0] - pos[0]) * u[0] + (p[1] - pos[1]) * u[1] < cfg.critical_distance + 0.5),
                           key=lambda p: math.dist(p, pos), default=None)
                obstacle = near if near is not None else (pos[0] + u[0] * s_obs, pos[1] + u[1] * s_obs)
                self.detour = Detour(pos, self.wp, obstacle, points, self.trees, cfg)
                return {'vx': 0.0, 'vy': 0.0, 'state': BRAKE, 'speed': 0.0}
            v = min(v, cfg.slow_speed)
        return {'vx': v * u[0], 'vy': v * u[1], 'state': 'FLY', 'speed': v}
