# agri_orchard_drone

Un solo paquete ROS 2 Humble (`ament_cmake`) con **todo** lo necesario para correr el dron SJTU con
LiDAR en un huerto de cacao: modelo (URDF/XACRO), plugin de Gazebo, mundo, interfaces (accion y
mensajes), nodos de deteccion/esquive/inspeccion, launch y RViz. Misma estructura que vimos en clase.

```
agri_orchard_drone/
├── CMakeLists.txt  package.xml  README.md
├── action/    InspectOrchard.action              (interfaz de la accion)
├── msg/       TreeReport.msg  ObstacleAlert.msg  (mensajes propios)
├── config/    drone.yaml (ganancias, namespace)  orchard_trees.yaml (mapa de arboles)
├── include/agri_orchard_drone/   cabeceras del plugin del dron (C++)
├── src/
│   ├── plugin_drone*.cpp  pid_controller.cpp     plugin de Gazebo (libplugin_drone.so)
│   └── orchard_lib/                              libreria Python: planner, perception,
│                                                 avoidance, vision, drone_utils
├── scripts/   nodos ejecutables (Python): obstacle_detector, orchard_inspector_server,
│              inspect_client, spawn_drone, teleop, teleop_joystick, ...
├── urdf/      sjtu_drone.urdf.xacro              (dron + sensores, incl. LiDAR /scan)
├── meshes/    quadrotor_4.stl/.dae               (malla del dron)
├── models/    cacao_tree/ (model.sdf + mallas del cacao)
├── worlds/    orchard_trees.world.in  orchard_trees_clear.world.in  playground.world
├── launch/    orchard_world.launch.py  orchard_mission.launch.py  drone_teleop.launch.py
├── rviz/      drone_sensors.rviz
├── test/      pruebas sin ROS (pytest)
└── tools/     check_sensors.sh  diagnose.sh  generate_world.py  prepare_cacao_model.py
```

## Compilar (workspace NUEVO, sin el sjtu_drone antiguo)
```bash
mkdir -p ~/agri_ws/src && cp -r agri_orchard_drone ~/agri_ws/src/
cd ~/agri_ws
colcon build --symlink-install
source install/setup.bash
bash src/agri_orchard_drone/tools/diagnose.sh
```
Si en tu workspace antiguo existen `sjtu_drone_*`, `agri_orchard_msgs` o un `agri_orchard_drone` previo,
no los mezcles: este paquete los reemplaza.

## Ejecutar
| Quiero… | Comando |
|---|---|
| Llamar al dron al huerto | `ros2 launch agri_orchard_drone orchard_world.launch.py` |
| …con RViz2 (TF, `/scan`, cámara) | `... orchard_world.launch.py rviz:=true` |
| …sin obstáculos / sin GUI | `... obstacles:=false` / `use_gui:=false` |
| Volar a mano | `ros2 run agri_orchard_drone teleop` (con el mundo abierto) |
| Misión completa | T1: `ros2 launch agri_orchard_drone orchard_mission.launch.py rviz:=true` · T2: `ros2 run agri_orchard_drone inspect_client` |
| Prueba con 2 árboles | `ros2 run agri_orchard_drone inspect_client --ros-args -p max_trees:=2` |
| Verificar sensores (Tarea 1) | con el mundo abierto: `bash src/agri_orchard_drone/tools/check_sensors.sh` |

Si quedó Gazebo abierto: `killall -9 gzserver gzclient`.

## Qué modificar
* **LiDAR** (frecuencia, rayos, rango): `urdf/sjtu_drone.urdf.xacro`, bloque `laser_*`.
* **Árboles / obstáculos**: `tools/generate_world.py`, luego (desde la carpeta del paquete)
  `python3 tools/generate_world.py worlds config/orchard_trees.yaml`.
* **Distancias de seguridad**: `-p warn_distance:=3.0 -p critical_distance:=1.5` (detector y servidor),
  `avoid_offset` (desvío lateral), `avoid_enabled:=false` para desactivar el esquive.
* **Velocidades / radio de la vuelta**: parámetros del cliente (`cruise_speed`, `inspect_speed`,
  `orbit_radius`, `hover_time`).

## Pruebas sin ROS (rutas, detector y esquive)
```bash
python3 -m pytest src/agri_orchard_drone/test
```

## US-05: datos ambientales georreferenciados

```bash
ros2 launch agri_orchard_drone orchard_mission.launch.py rviz:=true      # incluye env_sensor (enable_env_sensor:=false lo apaga)
ros2 topic echo /env_data                                                 # EnvironmentalData a 2 Hz (publish_rate)
ros2 run agri_orchard_drone plot_env_map                                  # durante el vuelo; Ctrl+C genera env_health_map.png y env_log.csv
```
Logica pura: `src/orchard_lib/environment.py` (pruebas: `test/test_environment.py`).
