#!/usr/bin/env bash
# Tarea 1 - verificacion de sensores. Con la simulacion corriendo:
#   ros2 launch agri_orchard_drone orchard_world.launch.py
# ejecutar:  bash tools/check_sensors.sh
source /opt/ros/humble/setup.bash 2>/dev/null
echo "== 1) Topicos de percepcion =="
ros2 topic list | grep -E "^/scan|/simple_drone/(front|bottom|sonar|imu|gt_pose|odom)" || echo "  [FALLA] no hay topicos de sensores"
echo; echo "== 2) Tipo y publicadores de /scan =="
ros2 topic info /scan
echo; echo "== 3) Frecuencia de /scan (8 s; esperado ~10 Hz) =="
timeout 8 ros2 topic hz /scan
echo; echo "== 4) Cabecera de un mensaje de /scan (frame_id = simple_drone/laser_link) =="
timeout 5 ros2 topic echo /scan --once --field header
echo; echo "== 5) Parametros del escaneo (angulos, rango) =="
timeout 5 ros2 topic echo /scan --once --field angle_min
timeout 5 ros2 topic echo /scan --once --field range_max
echo; echo "== 6) TF: world -> laser_link (debe imprimir una transformacion) =="
timeout 4 ros2 run tf2_ros tf2_echo world simple_drone/laser_link 2>&1 | head -12
echo; echo "== 7) Frecuencia de la camara frontal (5 s) =="
timeout 5 ros2 topic hz /simple_drone/front/image_raw
