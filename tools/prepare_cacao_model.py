#!/usr/bin/env python3
"""Convierte kakao3D.stl (ImageToStl) en el modelo Gazebo 'cacao_tree'.

La malla original tiene unidades arbitrarias (miles) y un solo color. Aqui:
  - se separa en componentes: tronco/ramas, frutos (mazorcas) y hojas,
  - se escala a metros (altura objetivo) y se coloca la base en z=0, eje en (0,0),
  - se exportan 3 STL (para colorear cada parte en el SDF) y model.sdf/model.config.

Uso:  python3 tools/prepare_cacao_model.py kakao3D.stl models/cacao_tree \
          --height 2.5 --leaf-keep 0.6
Requiere: pip install trimesh numpy
"""
import argparse
import os

import numpy as np
import trimesh

ap = argparse.ArgumentParser()
ap.add_argument('stl')
ap.add_argument('outdir')
ap.add_argument('--height', type=float, default=2.5, help='altura total en metros')
ap.add_argument('--leaf-keep', type=float, default=0.6,
                help='fraccion de hojas que se conserva (1.0 = todas; menos = mas liviano)')
ap.add_argument('--seed', type=int, default=1)
a = ap.parse_args()

m = trimesh.load(a.stl)
m.merge_vertices()
comps = m.split(only_watertight=False)

wood_all = [c for c in comps if len(c.faces) >= 100]
leaves = [c for c in comps if len(c.faces) < 100]
# el componente mas alto y grande es tronco+ramas; los otros 4 (2156 caras) son frutos
trunk = max(wood_all, key=lambda c: c.extents[2])
pods = [c for c in wood_all if c is not trunk]

# base en z=0 y eje del tronco en (0,0)
zmin = trunk.bounds[0][2]
base = trunk.vertices[trunk.vertices[:, 2] < zmin + 0.02 * trunk.extents[2]]
cx, cy = base[:, 0].mean(), base[:, 1].mean()
height_units = max(c.bounds[1][2] for c in comps) - zmin
s = a.height / height_units


def fix(meshes):
    mm = trimesh.util.concatenate(meshes)
    mm.apply_translation([-cx, -cy, -zmin])
    mm.apply_scale(s)
    return mm


rng = np.random.default_rng(a.seed)
keep = [c for c in leaves if rng.random() < a.leaf_keep]
parts = {'trunk': fix([trunk]), 'pods': fix(pods), 'leaves': fix(keep)}

mesh_dir = os.path.join(a.outdir, 'meshes')
os.makedirs(mesh_dir, exist_ok=True)
for name, mesh in parts.items():
    mesh.export(os.path.join(mesh_dir, f'{name}.stl'))
    print(f'{name:7s} caras={len(mesh.faces):6d} extents(m)={mesh.extents.round(2)}')

# colision simplificada: cilindro (tronco) + esfera (copa)
lv = parts['leaves'].vertices
crown_c = lv.mean(axis=0)
crown_r = float(np.percentile(np.hypot(lv[:, 0] - crown_c[0], lv[:, 1] - crown_c[1]), 95))
crown_z_low = float(np.percentile(lv[:, 2], 2))
trunk_h = max(0.6, crown_z_low + 0.2)
print(f'copa: centro z={crown_c[2]:.2f} radio~{crown_r:.2f}  tronco colision h={trunk_h:.2f}')


def visual(name, color):
    return f"""      <visual name="{name}">
        <geometry><mesh><uri>model://cacao_tree/meshes/{name}.stl</uri></mesh></geometry>
        <material>
          <ambient>{color}</ambient><diffuse>{color}</diffuse><specular>0.05 0.05 0.05 1</specular>
        </material>
      </visual>"""


sdf = f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="cacao_tree">
    <static>true</static>
    <link name="link">
{visual('trunk', '0.30 0.18 0.08 1')}
{visual('pods', '0.85 0.55 0.10 1')}
{visual('leaves', '0.12 0.45 0.12 1')}
      <collision name="trunk_col">
        <pose>0 0 {trunk_h/2:.3f} 0 0 0</pose>
        <geometry><cylinder><radius>0.12</radius><length>{trunk_h:.3f}</length></cylinder></geometry>
      </collision>
      <collision name="crown_col">
        <pose>{crown_c[0]:.3f} {crown_c[1]:.3f} {crown_c[2]:.3f} 0 0 0</pose>
        <geometry><sphere><radius>{crown_r:.3f}</radius></sphere></geometry>
      </collision>
    </link>
  </model>
</sdf>
"""
open(os.path.join(a.outdir, 'model.sdf'), 'w').write(sdf)
open(os.path.join(a.outdir, 'model.config'), 'w').write("""<?xml version="1.0"?>
<model>
  <name>cacao_tree</name>
  <version>1.0</version>
  <sdf version="1.6">model.sdf</sdf>
  <author><name>jhonbrando</name><email>jhonbrando96@gmail.com</email></author>
  <description>Arbol de cacao (malla kakao3D.stl de ImageToStl) escalado a metros, con tronco, frutos y hojas coloreados.</description>
</model>
""")
