#!/usr/bin/env python3
"""US-05: mapa de salud del cultivo (trayectoria del dron coloreada por NDVI).

Escucha /env_data durante el vuelo, guarda cada muestra en un CSV y, al pulsar
Ctrl+C, genera `env_health_map.png` con la trayectoria coloreada por NDVI y los
18 arboles de config/orchard_trees.yaml.

  ros2 run agri_orchard_drone plot_env_map                      # escucha en vivo
  ros2 run agri_orchard_drone plot_env_map --ros-args -p csv_in:=env_log.csv  # solo grafica un CSV
Parametros: output (env_health_map.png), csv_out (env_log.csv), csv_in ('').
"""
import csv
import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node

from agri_orchard_drone.msg import EnvironmentalData
from orchard_lib import planner

FIELDS = ['t', 'x', 'y', 'z', 'temperature', 'humidity', 'ndvi', 'zone_status']


def read_csv(path):
    rows = []
    with open(path, newline='') as f:
        for r in csv.DictReader(f):
            rows.append({k: (r[k] if k == 'zone_status' else float(r[k])) for k in FIELDS})
    return rows


def write_csv(path, rows):
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows)


def make_plot(rows, trees, out_png):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(11, 5.5))
    ax.scatter([t.x for t in trees], [t.y for t in trees], s=260, marker='o',
               facecolors='none', edgecolors='forestgreen', linewidths=1.6, label='Arboles (18)')
    if rows:
        xs = [r['x'] for r in rows]
        ys = [r['y'] for r in rows]
        nd = [r['ndvi'] for r in rows]
        ax.plot(xs, ys, color='lightgray', lw=0.8, zorder=1)
        sc = ax.scatter(xs, ys, c=nd, cmap='RdYlGn', vmin=0.3, vmax=0.9, s=22, zorder=3)
        fig.colorbar(sc, ax=ax, label='NDVI')
    else:
        ax.text(0.5, 0.5, 'Sin datos en /env_data', transform=ax.transAxes, ha='center')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_title('Mapa de salud del cultivo: trayectoria del dron coloreada por NDVI')
    ax.set_aspect('equal')
    ax.grid(alpha=0.3)
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.12))
    fig.tight_layout()
    fig.savefig(out_png, dpi=150)
    plt.close(fig)


def _trees():
    cfg = os.path.join(get_package_share_directory('agri_orchard_drone'),
                       'config', 'orchard_trees.yaml')
    return planner.load_trees(cfg)


class PlotNode(Node):
    def __init__(self):
        super().__init__('plot_env_map')
        self.declare_parameter('output', 'env_health_map.png')
        self.declare_parameter('csv_out', 'env_log.csv')
        self.declare_parameter('csv_in', '')
        self.rows = []
        self.create_subscription(EnvironmentalData, '/env_data', self._on_data, 50)
        self.get_logger().info('Registrando /env_data; Ctrl+C para generar el mapa')

    def _on_data(self, m: EnvironmentalData):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.rows.append({'t': t, 'x': m.position.x, 'y': m.position.y, 'z': m.position.z,
                          'temperature': m.temperature, 'humidity': m.humidity,
                          'ndvi': m.ndvi, 'zone_status': m.zone_status})


def main():
    rclpy.init()
    node = PlotNode()
    out = node.get_parameter('output').value
    csv_in = node.get_parameter('csv_in').value
    if csv_in:
        rows = read_csv(csv_in)
    else:
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        rows = node.rows
        write_csv(node.get_parameter('csv_out').value, rows)
    make_plot(rows, _trees(), out)
    print(f'{len(rows)} muestras -> {out}')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
