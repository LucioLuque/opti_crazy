#!/usr/bin/env bash
# Corre una misión completa en la simulación (RViz desactivado por defecto), la graba y la valida.
#   bash scripts/run_sim.sh <carpeta_de_salida> [argumentos del launch, ej. drones:=cf1 follower_mode:=go_to]
# Termina cuando la misión llega a FIN o a una parada de emergencia (o a los MAX_TIME s, por
# defecto 400; con backend:=np usar más, porque corre a ~10 % del tiempo real).
# Argumentos extra para el validador: VALIDATE_ARGS="--tol 0.05" bash scripts/run_sim.sh ...

# set -m: con control de trabajos, los procesos en segundo plano no ignoran Ctrl+C (SIGINT).
set -m
if [[ -z ${1:-} ]]; then
    echo "Uso: bash scripts/run_sim.sh <carpeta_de_salida> [argumentos del launch]" >&2
    exit 2
fi
cd "$(dirname "${BASH_SOURCE[0]}")/.." && source entorno.sh || exit 1
output="$1"; shift
mkdir -p -- "$(dirname -- "$output")" && rm -rf -- "$output" || exit 1

stop() {
    kill -INT "$1" 2>/dev/null || true
    wait -f "$1" 2>/dev/null
}

cleanup() {
    if [[ -n $recorder ]]; then stop "$recorder"; fi
    if [[ -n $launcher ]]; then stop "$launcher"; fi
}

recorder= launcher=
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

ros2 launch hoop_mission sim.launch.py rviz:=false autostart:=true "$@" </dev/null > "$output.log" 2>&1 &
launcher=$!
# --use-sim-time: el bag queda con el reloj simulado (con backend:=np el sim es más lento que el real).
ros2 bag record --use-sim-time -o "$output" /vrpn_mocap/cf1/pose /vrpn_mocap/cf2/pose /vrpn_mocap/cf3/pose /vrpn_mocap/ventana1/pose \
    /mission/state /mission/active_drones /mission/emergency /virtual_scene/goal /cf1/cmd_full_state /cf2/cmd_full_state \
    /cf3/cmd_full_state </dev/null > "$output.bag.log" 2>&1 &
recorder=$!
deadline=$((SECONDS + ${MAX_TIME:-400}))
while (( SECONDS < deadline )) && kill -0 "$launcher" "$recorder" 2>/dev/null; do
  if grep -qE "\[estado\] (FIN|EMERGENCIA)" "$output.log"; then sleep 2; break; fi
  sleep 1
done
recorder_status=0
stop "$recorder" || recorder_status=$?
recorder=
stop "$launcher"
launcher=
grep -E "\[estado\]|EMERGENCIA|ERROR|Traceback" "$output.log" | sed 's/^\[[^]]*\] //' | cut -c1-160
echo
if (( recorder_status != 0 )) || [[ ! -s $output/metadata.yaml ]]; then
    echo "No se pudo finalizar la grabación. Revisá $output.bag.log" >&2
    tail -n 20 -- "$output.bag.log" >&2
    exit 1
fi
ros2 run hoop_mission validate_requirements "$output" ${VALIDATE_ARGS:-}
