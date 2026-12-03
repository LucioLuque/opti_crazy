#!/usr/bin/env bash
# Corre una misión completa en la simulación (sin RViz), la graba y la pasa por el validador.
#   bash scripts/correr_sim.sh <carpeta_de_salida> [argumentos del launch, ej. drones:=cf1 follower_mode:=go_to]
# Termina cuando la misión llega a FIN o a una parada de emergencia (o a los TIEMPO_MAX s, por
# defecto 400; con backend:=np usar más, porque corre a ~10 % del tiempo real).

# set -m: con control de trabajos, los procesos en segundo plano no ignoran Ctrl+C (SIGINT).
set -m
cd "$(dirname "${BASH_SOURCE[0]}")/.." && source entorno.sh
salida="$1"; shift
rm -rf "$salida"
ros2 launch mision_aro sim.launch.py rviz:=false autostart:=true "$@" > "$salida.log" 2>&1 &
lanzador=$!
# --use-sim-time: el bag queda con el reloj simulado (con backend:=np el sim es más lento que el real).
ros2 bag record --use-sim-time -o "$salida" /mocap/cf1/pose /mocap/cf2/pose /mocap/cf3/pose /ventana/pose \
    /mision/estado /mision/emergencia /escenario/objetivo /cf1/cmd_full_state /cf2/cmd_full_state \
    /cf3/cmd_full_state > /dev/null 2>&1 &
grabador=$!
fin=$((SECONDS + ${TIEMPO_MAX:-400}))
while [ $SECONDS -lt $fin ]; do
  if grep -qE "\[estado\] (FIN|EMERGENCIA)" "$salida.log"; then sleep 2; break; fi
  sleep 1
done
kill -INT $grabador; sleep 2
kill -INT $lanzador; wait $lanzador 2>/dev/null
grep -E "\[estado\]|EMERGENCIA|ERROR|Traceback" "$salida.log" | sed 's/^\[[^]]*\] //' | cut -c1-160
echo
ros2 run mision_aro validar_requisitos "$salida" ${VALIDAR_ARGS:-}
