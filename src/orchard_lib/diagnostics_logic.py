"""Diagnostico y estado de la mision (Python puro, sin ROS) - US-06.

* mission_progress: trees_inspected / total_trees en %, acotado a [0, 100].
* bateria simulada: baja `drain_rate` % por segundo multiplicado por un factor
  que depende del estado de vuelo (DRAIN_FACTOR); en tierra no se descarga.
* alerta de bateria baja: battery < threshold (estrictamente menor).
* estado de vuelo, por prioridad:
  COMPLETED > LOW_BATTERY_ALERT > AVOIDING_OBSTACLE > PATROLLING > TAKEOFF > IDLE.

DiagnosticsModel acumula el estado entre ciclos y marca `crossed_threshold`
(y `crossed_critical`) solo en el ciclo en que se cruza el umbral, para que el
nodo ROS registre cada aviso una sola vez.
"""
from dataclasses import dataclass
from typing import Optional

IDLE = 'IDLE'
TAKEOFF = 'TAKEOFF'
PATROLLING = 'PATROLLING'
AVOIDING_OBSTACLE = 'AVOIDING_OBSTACLE'
LOW_BATTERY_ALERT = 'LOW_BATTERY_ALERT'
COMPLETED = 'COMPLETED'

LOW_BATTERY_THRESHOLD = 15.0       # %
CRITICAL_BATTERY = 5.0             # %
FLIGHT_ALTITUDE = 0.8              # m; a partir de aqui se considera patrullando
GROUND_ALTITUDE = 0.1              # m; por debajo el dron esta en tierra

DRAIN_FACTOR = {
    IDLE: 0.0,
    TAKEOFF: 1.5,
    PATROLLING: 1.0,
    AVOIDING_OBSTACLE: 1.3,
    LOW_BATTERY_ALERT: 1.0,
    COMPLETED: 0.0,
}


def mission_progress(trees_inspected: int, total_trees: int) -> float:
    if total_trees <= 0:
        return 0.0
    return max(0.0, min(100.0, 100.0 * trees_inspected / total_trees))


def is_low_battery(battery: float, threshold: float = LOW_BATTERY_THRESHOLD) -> bool:
    return battery < threshold


def update_battery(battery: float, dt: float, state: str, drain_rate: float) -> float:
    """drain_rate en % por segundo; nunca devuelve un valor negativo."""
    return max(0.0, battery - drain_rate * DRAIN_FACTOR.get(state, 1.0) * max(0.0, dt))


def decide_flight_state(altitude: float, trees_inspected: int, total_trees: int,
                        obstacle_level: str, low_battery: bool) -> str:
    finished = total_trees > 0 and trees_inspected >= total_trees
    if finished and altitude <= GROUND_ALTITUDE:
        return COMPLETED
    if low_battery:
        return LOW_BATTERY_ALERT
    if obstacle_level == 'CRITICAL':
        return AVOIDING_OBSTACLE
    if altitude >= FLIGHT_ALTITUDE:
        return PATROLLING
    if altitude > GROUND_ALTITUDE:
        return TAKEOFF
    return IDLE


def build_status_message(state: str, progress: float, trees_inspected: int,
                         total_trees: int, battery: float) -> str:
    base = f'{trees_inspected}/{total_trees} arboles ({progress:.1f}%), bateria {battery:.1f}%'
    if state == LOW_BATTERY_ALERT:
        if battery <= CRITICAL_BATTERY:
            return f'BATERIA CRITICA: aterrizar ya. {base}'
        return f'Bateria baja: regresar a base. {base}'
    if state == COMPLETED:
        return f'Mision completada. {base}'
    if state == AVOIDING_OBSTACLE:
        return f'Esquivando obstaculo. {base}'
    if state == PATROLLING:
        return f'Patrullando. {base}'
    if state == TAKEOFF:
        return f'Despegando. {base}'
    return f'En tierra. {base}'


@dataclass
class Snapshot:
    flight_state: str
    mission_progress: float
    trees_inspected: int
    total_trees: int
    battery_percentage: float
    low_battery_alert: bool
    status_message: str
    crossed_threshold: bool = False     # True solo en el ciclo que baja de `threshold`
    crossed_critical: bool = False      # True solo en el ciclo que llega a <= CRITICAL_BATTERY


class DiagnosticsModel:

    def __init__(self, total_trees: int = 18, battery_drain_rate: float = 0.05,
                 initial_battery: float = 100.0, threshold: float = LOW_BATTERY_THRESHOLD):
        self.total_trees = int(total_trees)
        self.battery_drain_rate = float(battery_drain_rate)
        self.battery = float(initial_battery)
        self.threshold = float(threshold)
        self._was_low = is_low_battery(self.battery, self.threshold)
        self._was_critical = self.battery <= CRITICAL_BATTERY

    def update(self, dt: float, altitude: float, trees_inspected: int,
               obstacle_level: str = 'CLEAR',
               battery_drain_rate: Optional[float] = None) -> Snapshot:
        if battery_drain_rate is not None:
            self.battery_drain_rate = float(battery_drain_rate)
        trees = max(0, min(int(trees_inspected), self.total_trees))
        # la descarga depende del movimiento real (sin la alerta), asi en tierra no baja
        motion = decide_flight_state(altitude, trees, self.total_trees, obstacle_level, False)
        self.battery = update_battery(self.battery, dt, motion, self.battery_drain_rate)

        low = is_low_battery(self.battery, self.threshold)
        critical = self.battery <= CRITICAL_BATTERY
        crossed = low and not self._was_low
        crossed_crit = critical and not self._was_critical
        self._was_low, self._was_critical = low, critical

        state = decide_flight_state(altitude, trees, self.total_trees, obstacle_level, low)
        progress = mission_progress(trees, self.total_trees)
        return Snapshot(
            flight_state=state,
            mission_progress=progress,
            trees_inspected=trees,
            total_trees=self.total_trees,
            battery_percentage=self.battery,
            low_battery_alert=low,
            status_message=build_status_message(state, progress, trees, self.total_trees,
                                                self.battery),
            crossed_threshold=crossed,
            crossed_critical=crossed_crit)
