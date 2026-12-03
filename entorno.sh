# Usar con: source entorno.sh  (desde cualquier carpeta)
# Prepara ROS 2 Humble, el firmware compilado (para el simulador) y el workspace del proyecto.
# Las dependencias las deja setup.sh adentro del proyecto (deps/ y ros2_ws/src/crazyswarm2).
_aqui="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash

if [ -d "$_aqui/deps/crazyflie-firmware/build" ]; then
  export PYTHONPATH="$_aqui/deps/crazyflie-firmware/build:$PYTHONPATH"
else
  echo "entorno.sh: falta el firmware compilado: correr ./setup.sh" >&2
fi

[ -f "$_aqui/ros2_ws/install/setup.bash" ] && source "$_aqui/ros2_ws/install/setup.bash"
unset _aqui
# Dominio propio para no mezclarse con otros. En el laboratorio se usa el 66.
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-31}
