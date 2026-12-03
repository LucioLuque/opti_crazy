#!/usr/bin/env bash
# Provoca cada condición de parada de emergencia (consigna 3.2) en pleno vuelo, en la simulación
# con 2 drones, y verifica que todos aterricen y que el motivo quede registrado.
#   bash scripts/probar_emergencias.sh [carpeta_de_salida]
set -m
cd "$(dirname "${BASH_SOURCE[0]}")/.." && source entorno.sh
salida="${1:-/tmp/emergencias}"
mkdir -p "$salida"

# nombre | estado en el que se provoca | comando que la provoca
casos=(
  "pose_perdida|IR_A_A|ros2 param set /fake_mocap drop_pose cf1"
  "pared|CRUZAR|ros2 param set /escenario hoop_x 0.6"
  "entorno|IR_A_A|ros2 param set /safety geofence_max '[2.0, -0.6, 2.0]'"
  "distancia|IR_AL_DESTINO|ros2 param set /safety min_distance 0.3"
  "operador|HOVER_OBJETIVO|ros2 service call /seguridad/abortar std_srvs/srv/Trigger"
)

for caso in "${casos[@]}"; do
  IFS='|' read -r nombre estado comando <<< "$caso"
  log="$salida/$nombre.log"
  ros2 launch mision_aro sim.launch.py rviz:=false autostart:=true drones:=cf1,cf2 > "$log" 2>&1 &
  lanzador=$!
  fin=$((SECONDS + 150))
  until grep -q "\[estado\] $estado" "$log" || [ $SECONDS -gt $fin ]; do sleep 0.5; done
  sleep 1
  eval "$comando" > /dev/null 2>&1
  sleep 12  # aterrizaje
  ros2 topic echo --once /mocap/cf1/pose geometry_msgs/msg/PoseStamped 2>/dev/null \
    | grep -A3 "position:" | grep "z:" > "$salida/$nombre.z1" &
  ros2 topic echo --once /mocap/cf2/pose geometry_msgs/msg/PoseStamped 2>/dev/null \
    | grep -A3 "position:" | grep "z:" > "$salida/$nombre.z2" &
  sleep 5
  kill -INT $lanzador; wait $lanzador 2>/dev/null
  motivo=$(grep -o "PARADA DE EMERGENCIA: .*" "$log" | head -1 | sed 's/\x1b\[[0-9;]*m//g')
  manager=$(grep -c "Dejo de mandar comandos" "$log")
  aterrizajes=$(grep -cE "\] land\(" "$log")
  echo "== $nombre (provocada en $estado)"
  echo "   ${motivo:-SIN EMERGENCIA}"
  echo "   mission_manager se detuvo: $([ "$manager" -gt 0 ] && echo sí || echo NO)," \
       "órdenes de land: $aterrizajes, z final cf1 $(awk '{print $2}' "$salida/$nombre.z1")," \
       "cf2 $(awk '{print $2}' "$salida/$nombre.z2")"
done
