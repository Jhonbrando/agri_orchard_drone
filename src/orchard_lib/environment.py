"""Sensor ambiental simulado del huerto de cacao (Python puro, sin ROS) - US-05.

Dada una posicion (x, y, z) del huerto (x en [0, 26], y en [-4, 9]) devuelve
temperatura, humedad, NDVI y estado de la zona con variacion espacial SUAVE:

* temperatura: base 28.5 C + gradiente lineal en (x, y) + ruido gaussiano.
* humedad: inversa a la temperatura (76 % a 28.5 C), recortada a 65-88 %.
* NDVI: alto (~0.78-0.88) cerca de las hileras de cacao (y = -2.5, 2.5, 7.5),
  bajo (~0.35-0.50) en los pasillos libres (y = 0, 5), con una anomalia de
  estres hidrico (NDVI ~0.52) centrada en el arbol (15.0, 2.5).
* zone_status: OPTIMO (ndvi >= 0.70), ESTRES_HIDRICO (0.50 <= ndvi < 0.70),
  SUELO_DESNUDO (ndvi < 0.50).

Sin `rng` la funcion es determinista (util para pruebas); con `rng`
(numpy.random.Generator) se agrega ruido gaussiano pequeno.
La altura z se acepta por completitud pero no modifica los valores.
"""
import math
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np

X_RANGE = (0.0, 26.0)
Y_RANGE = (-4.0, 9.0)
ROW_YS = (-2.5, 2.5, 7.5)          # hileras de cacao
LANE_YS = (0.0, 5.0)               # pasillos libres
STRESS_CENTER = (15.0, 2.5)        # arbol con estres hidrico simulado
STRESS_NDVI = 0.52
STRESS_SIGMA = 1.8                 # m

T_BASE = 28.5
H_BASE = 76.0
H_SLOPE = 2.2                      # % por cada grado C por encima de T_BASE

NDVI_OPTIMO = 0.70
NDVI_ESTRES = 0.50


@dataclass
class EnvSample:
    temperature: float
    humidity: float
    ndvi: float
    zone_status: str


def zone_status(ndvi: float) -> str:
    if ndvi >= NDVI_OPTIMO:
        return 'OPTIMO'
    if ndvi >= NDVI_ESTRES:
        return 'ESTRES_HIDRICO'
    return 'SUELO_DESNUDO'


def _row_distance(y: float) -> float:
    return min(abs(y - ry) for ry in ROW_YS)


def temperature(x: float, y: float, rng: Optional[np.random.Generator] = None) -> float:
    t = T_BASE + 0.06 * (x - 13.0) + 0.12 * (y - 2.5)
    if rng is not None:
        t += float(rng.normal(0.0, 0.15))
    return t


def humidity(temp: float, rng: Optional[np.random.Generator] = None) -> float:
    h = H_BASE - H_SLOPE * (temp - T_BASE)
    if rng is not None:
        h += float(rng.normal(0.0, 0.5))
    return float(min(88.0, max(65.0, h)))


def ndvi(x: float, y: float, rng: Optional[np.random.Generator] = None) -> float:
    # 1 sobre una hilera, ~0 en los pasillos (campana suave de ancho ~1.1 m)
    w_row = math.exp(-(_row_distance(y) / 1.1) ** 2)
    row_val = 0.83 + 0.04 * math.sin(0.35 * x + 0.8 * y)        # 0.79 - 0.87
    lane_val = 0.425 + 0.06 * math.sin(0.25 * x - 0.5 * y)      # 0.365 - 0.485
    v = lane_val + (row_val - lane_val) * w_row
    # anomalia de estres hidrico: baja el NDVI hacia 0.52 alrededor del arbol
    r2 = (x - STRESS_CENTER[0]) ** 2 + (y - STRESS_CENTER[1]) ** 2
    w_str = math.exp(-r2 / (2.0 * STRESS_SIGMA ** 2))
    v -= w_str * max(0.0, v - STRESS_NDVI)
    if rng is not None:
        v += float(rng.normal(0.0, 0.005))
    return float(min(1.0, max(0.0, v)))


def sample(x: float, y: float, z: float = 0.0,
           rng: Optional[np.random.Generator] = None) -> EnvSample:
    """Valores ambientales en (x, y, z)."""
    t = temperature(x, y, rng)
    h = humidity(t, rng)
    n = ndvi(x, y, rng)
    return EnvSample(t, h, n, zone_status(n))


def position_in_orchard(x: float, y: float, margin: float = 0.0) -> bool:
    return (X_RANGE[0] - margin <= x <= X_RANGE[1] + margin
            and Y_RANGE[0] - margin <= y <= Y_RANGE[1] + margin)


def grid(nx: int = 53, ny: int = 27) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Malla (X, Y, NDVI) determinista para visualizar el mapa completo."""
    xs = np.linspace(*X_RANGE, nx)
    ys = np.linspace(*Y_RANGE, ny)
    xx, yy = np.meshgrid(xs, ys)
    nd = np.vectorize(lambda a, b: ndvi(a, b))(xx, yy)
    return xx, yy, nd
