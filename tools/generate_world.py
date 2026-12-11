#!/usr/bin/env python3
"""Genera los mundos del huerto de cacao y config/orchard_trees.yaml.

Disposicion: 3 hileras x 6 arboles = 18, separados 4 m en la hilera y 5 m entre
hileras (y = -2.5, 2.5, 7.5; x = 3, 7, ..., 23). Entre hileras quedan dos
pasillos (y=0 e y=5) por donde el dron transita; el servidor de inspeccion lee
el YAML con las posiciones y da una vuelta de radio 1.6 m a cada arbol.
El mundo es AUTOSUFICIENTE: sol, suelo y arboles estan definidos dentro del archivo
(sin model://sun ni model://...). Las mallas se referencian como
file://@MODELS_DIR@/cacao_tree/meshes/*.stl y el launch sustituye @MODELS_DIR@
por la ruta real de instalacion antes de abrir Gazebo.
Ademas se colocan OBSTACULOS NO MAPEADOS en los pasillos (cajas y un barril) para la
Tarea 2/3. NO estan en el YAML de arboles: el detector debe encontrarlos con el LiDAR.
Se generan dos mundos: con obstaculos (orchard_trees.world.in) y sin ellos
(orchard_trees_clear.world.in).
Uso: python3 tools/generate_world.py worlds config/orchard_trees.yaml
"""
import os
import re
import sys
import random

ROWS_Y = [-2.5, 2.5, 7.5]
COLS_X = [3.0 + 4.0 * k for k in range(6)]   # 3, 7, 11, 15, 19, 23
random.seed(7)


_HERE = os.path.dirname(os.path.abspath(__file__))
_SDF = open(os.path.join(_HERE, '..', 'models', 'cacao_tree', 'model.sdf')).read()
_LINK = re.search(r'<link name="link">.*?</link>', _SDF, re.S).group(0)
_LINK = _LINK.replace('model://cacao_tree/meshes/', 'file://@MODELS_DIR@/cacao_tree/meshes/')


def tree(name, x, y):
    yaw = random.uniform(0, 6.283)           # giro aleatorio para que no se vean clonados
    return ('    <model name="%s">\n      <static>true</static>\n'
            '      <pose>%s %s 0 0 0 %.3f</pose>\n      %s\n    </model>'
            % (name, x, y, yaw, _LINK))


def soil_bed(name, y):
    length = COLS_X[-1] - COLS_X[0] + 3.0
    cx = (COLS_X[0] + COLS_X[-1]) / 2.0
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{cx} {y} 0.01 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><box><size>{length} 1.0 0.02</size></box></geometry>
          <material><ambient>0.4 0.28 0.15 1</ambient><diffuse>0.4 0.28 0.15 1</diffuse></material>
        </visual>
      </link>
    </model>"""


out = ['<?xml version="1.0" ?>', '<sdf version="1.6">', '  <world name="orchard_world">',
       '''    <light name="sun" type="directional">
      <cast_shadows>1</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>''',
       """    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
        </collision>
        <visual name="visual">
          <cast_shadows>false</cast_shadows>
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material><script>
            <uri>file://media/materials/scripts/gazebo.material</uri>
            <name>Gazebo/Green</name>
          </script></material>
        </visual>
      </link>
    </model>""",
       '    <gravity>0 0 -9.8</gravity>',
       '    <physics type="ode"><max_step_size>0.001</max_step_size><real_time_factor>1</real_time_factor></physics>',
       '    <gui><camera name="user_camera"><pose>-8 -9 9 0 0.6 0.9</pose></camera></gui>']
OBSTACLES = [  # (nombre, forma, x, y, tamano)   pasillos y=0 e y=5
    ('obstaculo_caja_1', 'box', 9.0, 0.0, (0.5, 0.5, 1.6)),
    ('obstaculo_barril', 'cyl', 21.0, 0.0, (0.3, 1.6)),
    ('obstaculo_caja_2', 'box', 17.0, 5.0, (0.5, 0.5, 1.6)),
]


def obstacle(name, shape, x, y, size):
    if shape == 'box':
        geom = '<box><size>%s %s %s</size></box>' % size
        h = size[2]
    else:
        geom = '<cylinder><radius>%s</radius><length>%s</length></cylinder>' % size
        h = size[1]
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {h / 2} 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry>{geom}</geometry></collision>
        <visual name="visual">
          <geometry>{geom}</geometry>
          <material><ambient>0.9 0.25 0.05 1</ambient><diffuse>0.95 0.3 0.05 1</diffuse></material>
        </visual>
      </link>
    </model>"""


body = []
for r, y in enumerate(ROWS_Y):
    body.append(soil_bed(f"bed_{r}", y))
    for c, x in enumerate(COLS_X):
        body.append(tree(f"cacao_{r}_{c}", x, y))
obst = [obstacle(*o) for o in OBSTACLES]
world_dir, yaml_path = sys.argv[1], sys.argv[2]
for fname, extra in (('orchard_trees.world.in', obst), ('orchard_trees_clear.world.in', [])):
    with open(os.path.join(world_dir, fname), 'w') as f:
        f.write("\n".join(out + body + extra + ['  </world>', '</sdf>']) + "\n")
with open(yaml_path, 'w') as f:
    f.write("# Generado por tools/generate_world.py\n"
            "# trees: arboles MAPEADOS (los usa el planificador y el detector para ignorarlos)\n"
            "trees:\n")
    for r, y in enumerate(ROWS_Y):
        for c, x in enumerate(COLS_X):
            f.write(f"  - {{id: cacao_{r}_{c}, x: {x}, y: {y}}}\n")
    f.write("# unmapped_obstacles: solo documentacion/pruebas; el robot NO los lee\n"
            "unmapped_obstacles:\n")
    for n, sh, x, y, sz in OBSTACLES:
        f.write(f"  - {{id: {n}, shape: {sh}, x: {x}, y: {y}}}\n")
