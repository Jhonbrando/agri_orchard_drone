"""Planificacion de la inspeccion del huerto (Python puro, sin ROS).

Estrategia: el huerto son hileras de arboles; entre hileras hay "pasillos" (lanes)
libres. El dron se mueve SOLO por los pasillos y por los segmentos radiales
pasillo -> punto de entrada del arbol, asi nunca cruza una copa. En el punto de
entrada (a `radius` del tronco) empieza la vuelta completa al arbol.
"""
import math
from dataclasses import dataclass, field
from typing import List, Tuple

import yaml

Point = Tuple[float, float]


@dataclass
class Tree:
    id: str
    x: float
    y: float


@dataclass
class Visit:
    tree: Tree
    entry: Point                 # punto de la circunferencia donde empieza la vuelta
    lane_y: float                # pasillo desde el que se aproxima
    path: List[Point] = field(default_factory=list)   # waypoints hasta `entry` (inclusive)


def load_trees(path: str) -> List[Tree]:
    with open(path) as f:
        data = yaml.safe_load(f)
    return [Tree(str(t['id']), float(t['x']), float(t['y'])) for t in data['trees']]


def _dedupe(points: List[Point], eps: float = 0.05) -> List[Point]:
    out: List[Point] = []
    for p in points:
        if not out or math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) > eps:
            out.append(p)
    return out


def lane_ys_for(trees: List[Tree]) -> Tuple[List[float], List[float]]:
    """Devuelve (ys de las hileras, ys de los pasillos entre hileras)."""
    rows = sorted({round(t.y, 3) for t in trees})
    if len(rows) == 1:
        return rows, [rows[0] - 2.5]
    return rows, [(a + b) / 2.0 for a, b in zip(rows[:-1], rows[1:])]


def build_mission(trees: List[Tree], radius: float, home: Point = (0.0, 0.0),
                  margin: float = 1.5, max_trees: int = 0):
    """Devuelve (visitas ordenadas, waypoints de regreso a casa)."""
    rows, lanes = lane_ys_for(trees)
    nl = len(lanes)
    lane_of_row = {r: min(i, nl - 1) for i, r in enumerate(rows)}
    x_min = min(t.x for t in trees) - radius - margin
    x_max = max(t.x for t in trees) + radius + margin

    ordered: List[Tuple[int, Tree]] = []
    for k in range(nl):
        group = [t for t in trees if lane_of_row[round(t.y, 3)] == k]
        group.sort(key=lambda t: (t.x, t.y), reverse=(k % 2 == 1))
        ordered += [(k, t) for t in group]
    if max_trees > 0:
        ordered = ordered[:max_trees]

    visits: List[Visit] = []
    prev: Point = home
    prev_lane = None
    for k, t in ordered:
        lane_y = lanes[k]
        side = 1.0 if lane_y > t.y else -1.0
        entry = (t.x, t.y + side * radius)
        wps: List[Point] = []
        if prev_lane is not None and k != prev_lane:
            # cambio de pasillo: se rodea el huerto por fuera
            x_turn = x_max if (prev_lane % 2 == 0) else x_min
            wps += [(prev[0], lanes[prev_lane]), (x_turn, lanes[prev_lane]), (x_turn, lane_y)]
        else:
            wps += [(prev[0], lane_y)]
        wps += [(t.x, lane_y), entry]
        visits.append(Visit(t, entry, lane_y, _dedupe(wps)))
        prev, prev_lane = entry, k

    ret: List[Point] = []
    if visits:
        k = prev_lane
        x_turn = x_max if (k % 2 == 0) else x_min
        ret = _dedupe([(prev[0], lanes[k]), (x_turn, lanes[k]), (x_turn, home[1]), home])
    return visits, ret


def speed_near_tree(dist_to_tree: float, cruise: float, inspect: float,
                    radius: float) -> float:
    """Tope de velocidad segun la distancia al arbol objetivo: rampa lineal de
    `cruise` (lejos) a `inspect` (cerca)."""
    near, far = radius + 1.0, radius + 3.5
    frac = min(1.0, max(0.0, (dist_to_tree - near) / (far - near)))
    return inspect + (cruise - inspect) * frac
