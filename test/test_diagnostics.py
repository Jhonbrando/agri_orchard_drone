"""Pruebas del diagnostico de la mision (sin ROS):  python3 -m pytest test/"""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from orchard_lib import diagnostics_logic as d  # noqa: E402


# ------------------------------------------------------------------ progreso
def test_progress_zero_partial_full():
    assert d.mission_progress(0, 18) == 0.0
    assert d.mission_progress(9, 18) == pytest.approx(50.0)
    assert d.mission_progress(18, 18) == pytest.approx(100.0)


def test_progress_clamped_and_no_trees():
    assert d.mission_progress(25, 18) == 100.0
    assert d.mission_progress(-3, 18) == 0.0
    assert d.mission_progress(5, 0) == 0.0


# ------------------------------------------------------------------ bateria
def test_battery_drains_in_flight():
    assert d.update_battery(100.0, 10.0, d.PATROLLING, 0.05) == pytest.approx(99.5)
    assert d.update_battery(100.0, 10.0, d.TAKEOFF, 0.05) == pytest.approx(99.25)
    assert d.update_battery(100.0, 10.0, d.AVOIDING_OBSTACLE, 0.05) == pytest.approx(99.35)


def test_battery_no_drain_on_ground():
    assert d.update_battery(80.0, 100.0, d.IDLE, 1.0) == 80.0
    assert d.update_battery(80.0, 100.0, d.COMPLETED, 1.0) == 80.0
    m = d.DiagnosticsModel(battery_drain_rate=1.0)
    for _ in range(10):
        s = m.update(1.0, 0.0, 0)
    assert s.battery_percentage == 100.0 and s.flight_state == d.IDLE


def test_battery_never_negative():
    assert d.update_battery(1.0, 100.0, d.PATROLLING, 5.0) == 0.0
    m = d.DiagnosticsModel(battery_drain_rate=50.0, initial_battery=10.0)
    for _ in range(5):
        s = m.update(1.0, 1.0, 0)
    assert s.battery_percentage == 0.0


def test_threshold_is_strict():
    assert d.is_low_battery(15.01, 15.0) is False
    assert d.is_low_battery(15.0, 15.0) is False
    assert d.is_low_battery(14.99, 15.0) is True


def test_alert_on_third_update_and_crosses_once():
    m = d.DiagnosticsModel(battery_drain_rate=1.0, initial_battery=16.0)
    snaps = [m.update(0.5, 1.0, 0) for _ in range(6)]
    assert [s.battery_percentage for s in snaps[:3]] == pytest.approx([15.5, 15.0, 14.5])
    assert [s.low_battery_alert for s in snaps] == [False, False, True, True, True, True]
    assert [s.crossed_threshold for s in snaps].count(True) == 1
    assert snaps[2].crossed_threshold is True
    assert snaps[2].flight_state == d.LOW_BATTERY_ALERT


def test_critical_crossed_once():
    m = d.DiagnosticsModel(battery_drain_rate=1.0, initial_battery=6.0)
    snaps = [m.update(1.0, 1.0, 0) for _ in range(4)]       # 5, 4, 3, 2
    assert [s.crossed_critical for s in snaps] == [True, False, False, False]


def test_drain_rate_can_change_on_the_fly():
    m = d.DiagnosticsModel(battery_drain_rate=0.05)
    m.update(1.0, 1.0, 0)
    s = m.update(1.0, 1.0, 0, battery_drain_rate=5.0)
    assert s.battery_percentage == pytest.approx(100.0 - 0.05 - 5.0)


# ------------------------------------------------------------ estado de vuelo
def test_flight_state_sequence():
    m = d.DiagnosticsModel(total_trees=18)
    steps = [
        (0.0, 0, 'CLEAR', d.IDLE),
        (0.5, 0, 'CLEAR', d.TAKEOFF),
        (1.0, 0, 'CLEAR', d.PATROLLING),
        (1.0, 3, 'WARNING', d.PATROLLING),
        (1.0, 3, 'CRITICAL', d.AVOIDING_OBSTACLE),
        (1.0, 4, 'CLEAR', d.PATROLLING),
    ]
    for alt, trees, level, expected in steps:
        assert m.update(0.5, alt, trees, level).flight_state == expected


def test_flight_state_priorities():
    # bateria baja gana a obstaculo y a patrulla
    assert d.decide_flight_state(1.0, 2, 18, 'CRITICAL', True) == d.LOW_BATTERY_ALERT
    # completada (en tierra) gana a bateria baja
    assert d.decide_flight_state(0.05, 18, 18, 'CRITICAL', True) == d.COMPLETED
    # terminada pero aun en el aire: sigue patrullando (regreso)
    assert d.decide_flight_state(1.0, 18, 18, 'CLEAR', False) == d.PATROLLING
    # limites de altitud
    assert d.decide_flight_state(0.8, 0, 18, 'CLEAR', False) == d.PATROLLING
    assert d.decide_flight_state(0.1, 0, 18, 'CLEAR', False) == d.IDLE


def test_full_mission():
    m = d.DiagnosticsModel(total_trees=18, battery_drain_rate=0.05)
    m.update(0.5, 0.0, 0)
    for i in range(1, 19):
        s = m.update(0.5, 1.0, i)
        assert s.trees_inspected == i
    assert s.mission_progress == pytest.approx(100.0)
    s = m.update(0.5, 0.0, 18)
    assert s.flight_state == d.COMPLETED
    assert s.mission_progress == 100.0
    assert not s.low_battery_alert
    assert 'completada' in s.status_message
    # mas reportes que arboles no pasan de 18
    assert m.update(0.5, 0.0, 25).trees_inspected == 18
