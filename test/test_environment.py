"""Pruebas del sensor ambiental simulado (sin ROS):  python3 -m pytest test/"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from orchard_lib import environment as env  # noqa: E402

XS = np.linspace(env.X_RANGE[0], env.X_RANGE[1], 27)
YS = np.linspace(env.Y_RANGE[0], env.Y_RANGE[1], 27)


def test_ranges_over_whole_orchard_with_noise():
    rng = np.random.default_rng(1)
    for x in XS:
        for y in YS:
            s = env.sample(float(x), float(y), 1.0, rng)
            assert 20.0 <= s.temperature <= 38.0
            assert 65.0 <= s.humidity <= 88.0
            assert 0.0 <= s.ndvi <= 1.0
            assert s.zone_status in ('OPTIMO', 'ESTRES_HIDRICO', 'SUELO_DESNUDO')


def test_humidity_decreases_with_temperature():
    assert env.humidity(32.0) < env.humidity(28.5) < env.humidity(25.0)
    assert abs(env.humidity(28.5) - 76.0) < 1e-9


def test_ndvi_higher_on_rows_than_in_lanes():
    # se evita la zona de estres para comparar hileras sanas contra pasillos
    xs = [x for x in XS if abs(x - 15.0) > 4.0]
    rows = [env.ndvi(x, y) for x in xs for y in env.ROW_YS]
    lanes = [env.ndvi(x, y) for x in xs for y in env.LANE_YS]
    assert min(rows) >= 0.75 and max(rows) <= 0.90
    assert 0.30 <= min(lanes) and max(lanes) <= 0.52
    assert min(rows) > max(lanes)


def test_water_stress_at_anomaly_tree():
    s = env.sample(15.0, 2.5, 1.0)
    assert abs(s.ndvi - 0.52) < 0.02
    assert s.zone_status == 'ESTRES_HIDRICO'
    # en la vuelta de inspeccion (radio 1.6 m) ningun punto es OPTIMO y la mayoria
    # marca estres (los que caen sobre el pasillo siguen siendo suelo desnudo)
    rng = np.random.default_rng(3)
    ring = [env.sample(15.0 + 1.6 * np.cos(a), 2.5 + 1.6 * np.sin(a), 1.0, rng).zone_status
            for a in np.linspace(0, 2 * np.pi, 12, endpoint=False)]
    assert 'OPTIMO' not in ring
    assert ring.count('ESTRES_HIDRICO') >= 8


def test_other_trees_are_optimal():
    for x in (3.0, 7.0, 11.0, 19.0, 23.0):
        for y in env.ROW_YS:
            assert env.sample(x, y).zone_status == 'OPTIMO'
    assert env.sample(15.0, -2.5).zone_status == 'OPTIMO'
    assert env.sample(15.0, 7.5).zone_status == 'OPTIMO'


def test_lanes_are_bare_soil_and_status_thresholds():
    assert env.sample(9.0, 0.0).zone_status == 'SUELO_DESNUDO'
    assert env.zone_status(0.70) == 'OPTIMO'
    assert env.zone_status(0.699) == 'ESTRES_HIDRICO'
    assert env.zone_status(0.50) == 'ESTRES_HIDRICO'
    assert env.zone_status(0.499) == 'SUELO_DESNUDO'


def test_spatial_smoothness_and_determinism():
    for y in (-3.0, 0.0, 2.5, 6.0):
        vals = [env.ndvi(x, y) for x in np.arange(0.0, 26.0, 0.1)]
        assert max(abs(a - b) for a, b in zip(vals, vals[1:])) < 0.05
    assert env.sample(5.0, 1.0) == env.sample(5.0, 1.0)
