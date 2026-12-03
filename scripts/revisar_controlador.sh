#!/usr/bin/env bash
# Lee el controlador y las ganancias del Mellinger de los drones del laboratorio (a través del
# crazyflie_server de crazyswarm2) y los compara con los del firmware que usa nuestra simulación.
#
#   bash scripts/revisar_controlador.sh [nodo_servidor] [drones]
#   bash scripts/revisar_controlador.sh /crazyflie_server cf1,cf2,cf3
#
# Hay que estar conectado a la red del lab y con su ROS_DOMAIN_ID (por ejemplo, 66).
# crazyswarm2 expone los parámetros del firmware como parámetros de ROS del servidor, con el
# nombre <dron>.params.<grupo>.<nombre>. Si alguno no aparece, puede ser que el servidor no los
# haya leído al conectarse (query_all_values_on_connect: false): en ese caso, leerlos con cfclient
# (pestaña Parameters, grupos "stabilizer" y "ctrlMel").
cd "$(dirname "${BASH_SOURCE[0]}")/.." && source entorno.sh > /dev/null
servidor="${1:-/crazyflie_server}"
IFS=',' read -r -a drones <<< "${2:-cf1,cf2,cf3}"

# Valores del firmware 535ae54 (src/modules/src/controller/controller_mellinger.c y
# platform_defaults.h). stabilizer.controller: 1 = PID, 2 = Mellinger, 0 = automático.
declare -A ref=(
  [stabilizer.controller]=2
  [ctrlMel.kp_xy]=0.4 [ctrlMel.kd_xy]=0.2 [ctrlMel.ki_xy]=0.05 [ctrlMel.i_range_xy]=2.0
  [ctrlMel.kp_z]=1.25 [ctrlMel.kd_z]=0.4 [ctrlMel.ki_z]=0.05 [ctrlMel.i_range_z]=0.4
  [ctrlMel.mass]=0.029 [ctrlMel.massThrust]=132000
  [ctrlMel.kR_xy]=70000 [ctrlMel.kR_z]=60000 [ctrlMel.kw_xy]=20000 [ctrlMel.kw_z]=12000
  [ctrlMel.ki_m_xy]=0.0 [ctrlMel.ki_m_z]=500 [ctrlMel.kd_omega_rp]=200
  [ctrlMel.i_range_m_xy]=1.0 [ctrlMel.i_range_m_z]=1500
)

echo "Leyendo parámetros de $servidor (ROS_DOMAIN_ID=$ROS_DOMAIN_ID)..."
if [ -n "${VOLCADO:-}" ]; then
  volcado=$(cat "$VOLCADO")  # para probar el script con un archivo
else
  volcado=$(ros2 param dump "$servidor" 2>/dev/null) || { echo "No se pudo leer $servidor"; exit 1; }
fi

for d in "${drones[@]}"; do
  echo
  echo "== $d"
  for nombre in $(printf '%s\n' "${!ref[@]}" | sort); do
    grupo="${nombre%%.*}"; param="${nombre#*.}"
    # En el yaml del dump: <dron>: params: <grupo>: <param>: valor (anidado). Se busca la línea
    # del parámetro dentro del bloque del dron y del grupo.
    valor=$(printf '%s\n' "$volcado" | awk -v d="$d" -v g="$grupo" -v p="$param" '
      { match($0, /^ */); sangria = RLENGTH }
      nivel >= 1 && sangria <= sangria_d {nivel = 0}   # terminó ese bloque: seguir buscando
      $1 == d":" {nivel = 1; sangria_d = sangria; next}
      nivel == 1 && $1 == "params:" {nivel = 2; next}
      nivel == 2 && $1 == g":" {nivel = 3; next}
      nivel == 3 && $1 == p":" {print $2; exit}')
    if [ -z "$valor" ]; then
      printf '   %-24s %-12s (no aparece)\n' "$nombre" "-"
    elif awk -v a="$valor" -v b="${ref[$nombre]}" 'BEGIN {exit !((a - b) ^ 2 < 1e-12)}'; then
      printf '   %-24s %-12s igual\n' "$nombre" "$valor"
    else
      printf '   %-24s %-12s DISTINTO (en la simulación: %s)\n' "$nombre" "$valor" "${ref[$nombre]}"
    fi
  done
done
