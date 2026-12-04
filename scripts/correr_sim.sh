#!/usr/bin/env bash
# Corre una misión completa en la simulación (RViz desactivado por defecto), la graba y la valida.
#   bash scripts/correr_sim.sh <carpeta_de_salida> [argumentos del launch, ej. drones:=cf1 follower_mode:=go_to]
# Termina cuando la misión llega a FIN o a una parada de emergencia (o a los TIEMPO_MAX s, por
# defecto 400; con backend:=np usar más, porque corre a ~10 % del tiempo real).

# set -m: con control de trabajos, los procesos en segundo plano no ignoran Ctrl+C (SIGINT).
set -m
if [[ -z ${1:-} ]]; then
    echo "Uso: bash scripts/correr_sim.sh <carpeta_de_salida> [argumentos del launch]" >&2
    exit 2
fi
cd "$(dirname "${BASH_SOURCE[0]}")/.." && source entorno.sh || exit 1
salida="$1"; shift
mkdir -p -- "$(dirname -- "$salida")" && rm -rf -- "$salida" || exit 1

detener() {
    kill -INT "$1" 2>/dev/null || true
    wait -f "$1" 2>/dev/null
}

limpiar() {
    if [[ -n $grabador ]]; then detener "$grabador"; fi
    if [[ -n $lanzador ]]; then detener "$lanzador"; fi
}

grabador= lanzador=
trap limpiar EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

ros2 launch mision_aro sim.launch.py rviz:=false autostart:=true "$@" </dev/null > "$salida.log" 2>&1 &
lanzador=$!
# --use-sim-time: el bag queda con el reloj simulado (con backend:=np el sim es más lento que el real).
ros2 bag record --use-sim-time -o "$salida" /mocap/cf1/pose /mocap/cf2/pose /mocap/cf3/pose /ventana/pose \
    /mision/estado /mision/emergencia /escenario/objetivo /cf1/cmd_full_state /cf2/cmd_full_state \
    /cf3/cmd_full_state </dev/null > "$salida.bag.log" 2>&1 &
grabador=$!
fin=$((SECONDS + ${TIEMPO_MAX:-400}))
while (( SECONDS < fin )) && kill -0 "$lanzador" "$grabador" 2>/dev/null; do
  if grep -qE "\[estado\] (FIN|EMERGENCIA)" "$salida.log"; then sleep 2; break; fi
  sleep 1
done
estado_grabador=0
detener "$grabador" || estado_grabador=$?
grabador=
detener "$lanzador"
lanzador=
grep -E "\[estado\]|EMERGENCIA|ERROR|Traceback" "$salida.log" | sed 's/^\[[^]]*\] //' | cut -c1-160
echo
if (( estado_grabador != 0 )) || [[ ! -s $salida/metadata.yaml ]]; then
    echo "No se pudo finalizar la grabación. Revisá $salida.bag.log" >&2
    tail -n 20 -- "$salida.bag.log" >&2
    exit 1
fi
ros2 run mision_aro validar_requisitos "$salida" ${VALIDAR_ARGS:-}
