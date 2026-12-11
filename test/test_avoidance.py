"""Simulacion cinematica (sin ROS) de deteccion + esquive:  python3 -m pytest test/

Un dron puntual con respuesta de primer orden, un LiDAR simulado (360 rayos contra
arboles circulares y una caja) y la misma cadena que usa el robot:
perception.process_scan -> avoidance.SegmentNavigator.
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from orchard_lib import avoidance, perception, planner  # noqa: E402

TREES = [(t.x, t.y) for t in planner.load_trees(
    os.path.join(os.path.dirname(__file__), '..', 'config', 'orchard_trees.yaml'))]
CROWN_AT_LASER = 0.57        # radio de la copa a la altura del LiDAR (1 m)
N = 360
ANG = -math.pi + 2 * math.pi * np.arange(N) / N


def ray_circle(o, d, c, r):
    fx, fy = o[0] - c[0], o[1] - c[1]
    b = fx * d[0] + fy * d[1]
    disc = b * b - (fx * fx + fy * fy - r * r)
    if disc < 0:
        return math.inf
    t = -b - math.sqrt(disc)
    return t if t > 0 else math.inf


def ray_box(o, d, cx, cy, hx, hy):
    tmin, tmax = 0.0, math.inf
    for oo, dd, c, h in ((o[0], d[0], cx, hx), (o[1], d[1], cy, hy)):
        if abs(dd) < 1e-12:
            if abs(oo - c) > h:
                return math.inf
        else:
            t1, t2 = (c - h - oo) / dd, (c + h - oo) / dd
            tmin, tmax = max(tmin, min(t1, t2)), min(tmax, max(t1, t2))
    return tmin if tmin <= tmax and tmin > 0 else math.inf


def lidar(pos, yaw, boxes, circles=()):
    out = []
    for a in ANG:
        d = (math.cos(yaw + a), math.sin(yaw + a))
        r = min([ray_circle(pos, d, t, CROWN_AT_LASER) for t in TREES]
                + [ray_circle(pos, d, (c[0], c[1]), c[2]) for c in circles]
                + [ray_box(pos, d, *b) for b in boxes])
        out.append(r if 0.35 <= r <= 10.0 else math.inf)
    return out


def box_dist(p, b):
    cx, cy, hx, hy = b
    return math.hypot(max(abs(p[0] - cx) - hx, 0), max(abs(p[1] - cy) - hy, 0))


def fly(start, wp, boxes, speed=1.2, t_max=90.0, circles=()):
    pos, vel, dt, yaw = list(start), [0.0, 0.0], 0.05, 0.0
    nav = avoidance.SegmentNavigator(
        wp, 0.3, lambda d, x, y: min(speed, max(0.25, 0.9 * d)), TREES)
    pts, states, track, t, tick = [], set(), [], 0.0, 0
    min_box = min_tree = 1e9
    while t < t_max and not nav.done:
        if tick % 2 == 0:                         # LiDAR a 10 Hz
            res = perception.process_scan(lidar(pos, yaw, boxes, circles), -math.pi, 2 * math.pi / N,
                                          0.35, 10.0, (pos[0], pos[1], yaw), TREES)
            pts = res['points']
        cmd = nav.step(tuple(pos), pts, dt)
        if nav.failed:
            break
        states.add(cmd['state'])
        vel[0] += (cmd['vx'] - vel[0]) * dt / 0.4         # respuesta de primer orden
        vel[1] += (cmd['vy'] - vel[1]) * dt / 0.4
        pos[0] += vel[0] * dt
        pos[1] += vel[1] * dt
        track.append(tuple(pos))
        min_box = min([min_box] + [box_dist(pos, b) for b in boxes])
        min_tree = min([min_tree] + [math.dist(pos, tr) for tr in TREES])
        t += dt
        tick += 1
    return nav, states, track, min_box, min_tree, t


def test_no_obstacle_no_detour():
    nav, states, _, _, _, t = fly((7.0, 0.0), (11.0, 0.0), [])
    assert nav.done and nav.avoided == 0 and states == {'FLY'}


def test_trees_alone_do_not_trigger():
    # el dron pasa a 2.5 m de los arboles: son "mapeados", no deben generar alerta
    res = perception.process_scan(lidar((9.0, 0.0), 0.0, []), -math.pi, 2 * math.pi / N,
                                  0.35, 10.0, (9.0, 0.0, 0.0), TREES)
    assert res['state'] == perception.CLEAR and res['points'] == []


def test_invalid_rays_filtered():
    r = [math.inf, float('nan'), 0.1, 5.0]
    res = perception.process_scan(r, 0.0, 0.1, 0.35, 10.0, (0, 0, 0), [])
    assert res['valid_rays'] == 1 and res['invalid_rays'] == 3


def test_box_in_corridor_is_avoided_and_route_resumed():
    box = (9.0, 0.0, 0.25, 0.25)
    nav, states, track, min_box, min_tree, t = fly((7.0, 0.0), (11.0, 0.0), [box])
    assert nav.done and not nav.failed, 'no llego al waypoint'
    assert nav.avoided == 1
    assert {'BRAKE', 'SIDESTEP', 'PASS', 'RETURN'} <= states
    assert min_box > 0.6, min_box                      # nunca roza la caja
    assert min_tree > 1.6, min_tree                    # ni las copas
    assert max(abs(p[1]) for p in track) < 1.8         # desvio lateral acotado
    assert abs(track[-1][1]) < 0.4 and math.dist(track[-1], (11.0, 0.0)) < 0.35


def test_second_corridor_obstacle():
    box = (17.0, 5.0, 0.25, 0.25)
    nav, states, track, min_box, min_tree, t = fly((19.0, 5.0), (15.0, 5.0), [box])
    assert nav.done and nav.avoided == 1 and min_box > 0.6 and min_tree > 1.6


def test_full_mission_legs_with_all_obstacles():
    """Recorre TODOS los tramos del planificador con las 3 obstaculos del mundo."""
    boxes = [(9.0, 0.0, 0.25, 0.25), (17.0, 5.0, 0.25, 0.25)]
    circles = [(21.0, 0.0, 0.3)]
    trees = planner.load_trees(os.path.join(os.path.dirname(__file__), '..', 'config',
                                            'orchard_trees.yaml'))
    visits, ret = planner.build_mission(trees, 1.6)
    pos, avoided = (0.0, 0.0), 0
    legs = [wp for v in visits for wp in v.path] + ret
    for wp in legs:
        if math.dist(pos, wp) < 0.05:
            continue
        nav, states, track, min_box, min_tree, t = fly(pos, wp, boxes, circles=circles)
        assert nav.done and not nav.failed, (pos, wp)
        avoided += nav.avoided
        for c in circles:
            assert min(math.dist(p, c[:2]) for p in track) > 0.3 + 0.35
        assert min_box > 0.55
        pos = wp
    assert avoided == 3, avoided          # los 3 obstaculos, ni uno mas
