"""Pruebas del planificador y del detector (sin ROS):  python3 -m pytest test/"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from orchard_lib import planner, vision  # noqa: E402

TREES = planner.load_trees(os.path.join(os.path.dirname(__file__), '..', 'config',
                                        'orchard_trees.yaml'))
R = 1.6


def _polyline(points, step=0.05):
    out = []
    for a, b in zip(points[:-1], points[1:]):
        n = max(1, int(math.dist(a, b) / step))
        out += [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n + 1)]
    return out


def test_all_trees_visited_once():
    visits, _ = planner.build_mission(TREES, R)
    assert sorted(v.tree.id for v in visits) == sorted(t.id for t in TREES)


def test_path_keeps_clear_of_crowns():
    visits, ret = planner.build_mission(TREES, R)
    pos = (0.0, 0.0)
    pts = []
    for v in visits:
        pts += _polyline([pos] + v.path)
        pos = v.path[-1]
        # la vuelta completa al arbol: circunferencia de radio R
        pts += [(v.tree.x + R * math.cos(a), v.tree.y + R * math.sin(a))
                for a in np.linspace(0, 2 * math.pi, 100)]
    pts += _polyline([pos] + ret)
    crown = 0.95
    worst = min(math.dist(p, (t.x, t.y)) for p in pts for t in TREES)
    assert worst >= R - 1e-6, worst          # nunca mas cerca que el radio de la vuelta
    assert worst - crown >= 0.6


def test_ends_at_home():
    _, ret = planner.build_mission(TREES, R, home=(0.0, 0.0))
    assert ret[-1] == (0.0, 0.0)


def test_speed_ramp():
    s = [planner.speed_near_tree(d, 1.2, 0.4, R) for d in (1.6, 2.6, 4.0, 5.1, 9.0)]
    assert s[0] == s[1] == 0.4 and s[-1] == s[-2] == 1.2 and s == sorted(s)


def test_fruit_detector():
    h, w = 360, 640
    img = np.zeros((h, w, 3), np.uint8)
    img[...] = (30, 120, 30)                       # hojas verdes
    img[100:140, 300:330] = (217, 140, 26)         # mazorca naranja (en el centro)
    img[200:260, 320:340] = (77, 46, 20)           # tronco cafe
    n = vision.count_fruit_pixels(h, w, w * 3, 'rgb8', img.tobytes())
    assert 1100 <= n <= 1300, n
    img[:] = (30, 120, 30)
    assert vision.count_fruit_pixels(h, w, w * 3, 'rgb8', img.tobytes()) == 0
