#!/usr/bin/env bash
# Provoca cada condición de parada de emergencia (consigna 3.2) en pleno vuelo, en la simulación
# con 2 drones, y verifica que todos aterricen y que el motivo quede registrado.
#   bash scripts/test_emergencies.sh [carpeta_de_salida]
set -m
cd "$(dirname "${BASH_SOURCE[0]}")/.." && source entorno.sh
output="${1:-/tmp/emergencias}"
mkdir -p "$output"

# nombre | estado en el que se provoca | comando que la provoca
cases=(
  "pose_perdida|IR_A_LA_VENTANA|ros2 param set /fake_mocap drop_pose cf1"
  "pared|CRUZAR|ros2 param set /virtual_scene hoop_x 0.6"
  "entorno|IR_A_LA_VENTANA|ros2 param set /safety geofence_max '[2.0, -0.6, 2.0]'"
  "distancia|IR_AL_OBJETIVO|ros2 param set /safety min_distance 0.3"
  "operador|HOVER_OBJETIVO|ros2 service call /safety/abort std_srvs/srv/Trigger"
)

for case_ in "${cases[@]}"; do
  IFS='|' read -r name state command <<< "$case_"
  log="$output/$name.log"
  ros2 launch hoop_mission sim.launch.py rviz:=false autostart:=true drones:=cf1,cf2 > "$log" 2>&1 &
  launcher=$!
  deadline=$((SECONDS + 150))
  until grep -q "\[estado\] $state" "$log" || [ $SECONDS -gt $deadline ]; do sleep 0.5; done
  sleep 1
  eval "$command" > /dev/null 2>&1
  sleep 12  # aterrizaje
  ros2 topic echo --once /vrpn_mocap/cf1/pose geometry_msgs/msg/PoseStamped 2>/dev/null \
    | grep -A3 "position:" | grep "z:" > "$output/$name.z1" &
  ros2 topic echo --once /vrpn_mocap/cf2/pose geometry_msgs/msg/PoseStamped 2>/dev/null \
    | grep -A3 "position:" | grep "z:" > "$output/$name.z2" &
  sleep 5
  kill -INT $launcher; wait $launcher 2>/dev/null
  reason=$(grep -o "PARADA DE EMERGENCIA: .*" "$log" | head -1 | sed 's/\x1b\[[0-9;]*m//g')
  manager_stops=$(grep -c "\[estado\] EMERGENCIA" "$log")
  landings=$(grep -cE "\] land\(" "$log")
  echo "== $name (provocada en $state)"
  echo "   ${reason:-SIN EMERGENCIA}"
  echo "   mission_manager se detuvo: $([ "$manager_stops" -gt 0 ] && echo sí || echo NO)," \
       "órdenes de land: $landings, z final cf1 $(awk '{print $2}' "$output/$name.z1")," \
       "cf2 $(awk '{print $2}' "$output/$name.z2")"
done
