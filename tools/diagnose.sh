#!/usr/bin/env bash
# Diagnostico de instalacion (tras colcon build + source install/setup.bash):
#   bash src/agri_orchard_drone/tools/diagnose.sh
ok(){ echo "  [OK] $1"; }; bad(){ echo "  [FALLA] $1"; }
echo "== Paquetes =="
for p in agri_orchard_drone gazebo_ros rviz2 xacro; do
  ros2 pkg prefix $p >/dev/null 2>&1 && ok $p || bad "$p no encontrado (colcon build / source install/setup.bash)"
done
echo "== Interfaces (accion / mensajes) =="
for i in action/InspectOrchard msg/TreeReport msg/ObstacleAlert msg/EnvironmentalData; do
  ros2 interface show agri_orchard_drone/$i >/dev/null 2>&1 && ok $i || bad "$i no existe: recompila el paquete"
done
echo "== Ejecutables =="
for e in orchard_inspector_server obstacle_detector inspect_client spawn_drone teleop env_sensor_node plot_env_map; do
  ros2 pkg executables agri_orchard_drone 2>/dev/null | grep -q " $e\$" && ok $e || bad "falta $e"
done
echo "== Plugin del dron (libplugin_drone.so) =="
P=$(ros2 pkg prefix agri_orchard_drone 2>/dev/null)
[ -e "$P/lib/libplugin_drone.so" ] && ok "$P/lib/libplugin_drone.so" || bad "libplugin_drone.so no compilado"
echo "== Archivos instalados =="
S=$P/share/agri_orchard_drone
for f in urdf/sjtu_drone.urdf.xacro config/drone.yaml config/orchard_trees.yaml rviz/drone_sensors.rviz \
         worlds/orchard_trees.world.in worlds/orchard_trees_clear.world.in meshes/quadrotor_4.stl \
         models/cacao_tree/meshes/trunk.stl models/cacao_tree/meshes/leaves.stl models/cacao_tree/meshes/pods.stl; do
  [ -e "$S/$f" ] && ok $f || bad "$f no instalado"
done
grep -q "libgazebo_ros_ray_sensor.so" "$S/urdf/sjtu_drone.urdf.xacro" 2>/dev/null && ok "LiDAR (ray) en el XACRO" || bad "el XACRO no tiene el LiDAR"
echo "== Gazebo ocupado? =="
pgrep -a gzserver >/dev/null && echo "  [AVISO] hay un gzserver abierto: killall -9 gzserver gzclient" || ok "sin procesos gzserver"
