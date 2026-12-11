"""Procesamiento del LiDAR 2D para detectar obstaculos NO mapeados (Python + numpy, sin ROS).

Pasos de process_scan():
  1. descartar rayos invalidos (inf / nan / fuera de [range_min, range_max]);
  2. pasar los rayos validos al marco world con la pose del dron;
  3. descartar los puntos que pertenecen a un arbol conocido (estan en el YAML);
  4. lo que queda son obstaculos NO mapeados; se calcula la distancia minima en el
     cono frontal del dron y se clasifica en CLEAR / WARNING / CRITICAL.
"""
import math

import numpy as np

CLEAR, WARNING, CRITICAL = 0, 1, 2


def process_scan(ranges, angle_min, angle_inc, range_min, range_max, pose, trees,
                 tree_clearance=1.25, front_half_angle=math.radians(30.0),
                 warn_distance=3.0, critical_distance=1.5, max_points=60):
    """pose = (x, y, yaw) del dron en world; trees = [(x, y), ...]. Devuelve un dict."""
    r = np.asarray(ranges, dtype=np.float64)
    valid = np.isfinite(r) & (r >= range_min) & (r <= range_max - 1e-3)
    n_valid = int(valid.sum())
    n_invalid = int(r.size - n_valid)

    ang = angle_min + angle_inc * np.arange(r.size)
    rv, av = r[valid], ang[valid]
    x, y, yaw = pose
    px = x + rv * np.cos(yaw + av)
    py = y + rv * np.sin(yaw + av)

    keep = np.ones(rv.size, dtype=bool)
    for tx, ty in trees:                       # puntos de arboles conocidos -> "mapeados"
        keep &= np.hypot(px - tx, py - ty) > tree_clearance
    rv, av, px, py = rv[keep], av[keep], px[keep], py[keep]

    out = {'valid_rays': n_valid, 'invalid_rays': n_invalid,
           'front_distance': math.inf, 'nearest_distance': math.inf,
           'nearest_bearing': 0.0, 'points': [], 'state': CLEAR}
    if rv.size == 0:
        return out

    i = int(np.argmin(rv))
    out['nearest_distance'] = float(rv[i])
    out['nearest_bearing'] = float(av[i])
    front = np.abs((av + math.pi) % (2 * math.pi) - math.pi) <= front_half_angle
    if front.any():
        out['front_distance'] = float(rv[front].min())
    step = max(1, rv.size // max_points)
    out['points'] = [(float(a), float(b)) for a, b in zip(px[::step], py[::step])]
    d = out['front_distance']
    out['state'] = CRITICAL if d < critical_distance else (WARNING if d < warn_distance else CLEAR)
    return out
