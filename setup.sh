#!/usr/bin/env bash
# Deja el proyecto listo para usar en una computadora nueva.
#
# Requisitos: Ubuntu 22.04 con ROS 2 Humble (ros-humble-desktop) instalado.
#
#   ./setup.sh            # baja crazyswarm2 y el firmware de GitHub (versiones fijas)
#   ./setup.sh --sin-apt  # no instala paquetes del sistema (si ya están)
#
# Queda todo adentro del proyecto:
#   deps/crazyflie-firmware    firmware del Crazyflie, compilado como módulo de Python (simulador)
#   ros2_ws/src/crazyswarm2    crazyswarm2
#   ros2_ws/install            workspace compilado
# Se puede volver a correr: lo que ya está hecho se saltea.
set -eo pipefail

CRAZYSWARM2_URL="https://github.com/IMRCLab/crazyswarm2"
CRAZYSWARM2_COMMIT="f1e09954f56cd08e7d9aff5e13dc9a68795914a3"
FIRMWARE_URL="https://github.com/bitcraze/crazyflie-firmware.git"
FIRMWARE_COMMIT="535ae54ce622a4160e2f89595fad05c344a5d655"

RAIZ="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$RAIZ/ros2_ws"
FW="$RAIZ/deps/crazyflie-firmware"
CS2="$WS/src/crazyswarm2"

CON_APT=1
for arg in "$@"; do
  case "$arg" in
    --sin-apt) CON_APT=0 ;;
    *) echo "Opción desconocida: $arg"; exit 1 ;;
  esac
done

paso() { printf '\n\033[1;34m==> %s\033[0m\n' "$*"; }
error() { printf '\033[1;31mERROR: %s\033[0m\n' "$*" >&2; exit 1; }

# ---------------------------------------------------------------- 0. chequeos
paso "Chequeando el entorno"
. /etc/os-release
[ "$VERSION_ID" = "22.04" ] || error "hace falta Ubuntu 22.04 (hay $VERSION_ID)"
[ -f /opt/ros/humble/setup.bash ] || error "ROS 2 Humble no está instalado en /opt/ros/humble"
[ "$(command -v python3)" = "/usr/bin/python3" ] || \
  error "python3 no es /usr/bin/python3 (¿conda activo?): correr 'conda deactivate' y reintentar"

# ---------------------------------------------------------------- 1. apt y pip
if [ $CON_APT = 1 ]; then
  paso "Instalando paquetes del sistema (pide sudo)"
  sudo apt update
  # shellcheck disable=SC2046
  sudo apt install -y $(grep -vE '^\s*(#|$)' "$RAIZ/requirements-apt.txt")
fi
paso "Instalando dependencias de Python"
pip3 install --user -r "$RAIZ/requirements.txt"

# ---------------------------------------------------------------- 2. repos externos
traer() {  # url carpeta commit
  local url="$1" dir="$2" commit="$3"
  if [ -d "$dir/.git" ]; then
    echo "$(basename "$dir") ya está"
  else
    echo "Bajando $(basename "$dir")"
    git clone "$url" "$dir"
  fi
  local actual
  actual="$(git -C "$dir" rev-parse HEAD)"
  if [ "$actual" != "$commit" ]; then
    git -C "$dir" fetch --all --quiet
    git -C "$dir" checkout --quiet "$commit"
  fi
  git -C "$dir" submodule update --init --recursive
}

paso "crazyswarm2 ($CRAZYSWARM2_COMMIT)"
traer "$CRAZYSWARM2_URL" "$CS2" "$CRAZYSWARM2_COMMIT"
paso "crazyflie-firmware ($FIRMWARE_COMMIT)"
traer "$FIRMWARE_URL" "$FW" "$FIRMWARE_COMMIT"

# ---------------------------------------------------------------- 3. cffirmware
# El simulador usa el firmware compilado como módulo de Python. Su setup.py necesita
# setuptools >= 62.4 (Ubuntu 22.04 trae 59.6): se compila en un entorno virtual aparte y el
# resultado (.so) se usa desde el Python del sistema.
if PYTHONPATH="$FW/build:$PYTHONPATH" python3 -c "import cffirmware" 2>/dev/null; then
  paso "cffirmware ya está compilado"
else
  paso "Compilando cffirmware (tarda unos minutos)"
  python3 -m venv "$RAIZ/deps/.venv-build"
  (
    . "$RAIZ/deps/.venv-build/bin/activate"
    pip install --quiet --upgrade pip "setuptools>=65" wheel
    cd "$FW"
    make cf2_defconfig
    make bindings_python
  )
  PYTHONPATH="$FW/build:$PYTHONPATH" python3 -c "import cffirmware" \
    || error "cffirmware no se pudo importar después de compilar"
fi

# ---------------------------------------------------------------- 4. workspace
paso "Compilando el workspace"
(
  set +u
  . /opt/ros/humble/setup.bash
  export PYTHONPATH="$FW/build:$PYTHONPATH"
  cd "$WS"
  colcon build --symlink-install
)

paso "Listo"
cat <<EOF

Para usarlo, en cada terminal:
  cd $RAIZ && source entorno.sh

Probar la simulación (abre RViz y la misión arranca sola):
  ros2 launch hoop_mission sim.launch.py drones:=cf1 autostart:=true
EOF
