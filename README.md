# Navegación autónoma y vuelo en formación de Crazyflies

TP de Robótica Avanzada: 1, 2 o 3 Crazyflies despegan, cruzan una pared virtual por una ventana,
van a un objetivo, vuelven por la ventana y aterrizan donde despegaron. Con 2 y 3 drones viajan
en formación y cruzan la ventana en fila. Paquete de ROS 2: `hoop_mission`.

## Instalación

Requisitos: Ubuntu 22.04 con ROS 2 Humble (`ros-humble-desktop`). Sin conda activo.

```bash
git clone <este repo> opti_crazy
cd opti_crazy
./setup.sh
```

`setup.sh` instala los paquetes del sistema (pide `sudo`) y las dependencias de Python, baja
crazyswarm2 y el firmware del Crazyflie en versiones fijas, compila el firmware como módulo de
Python (lo usa el simulador) y compila el workspace. Se puede volver a correr sin problema.

`requirements-apt.txt` lista los paquetes del sistema, incluido `git`, que el script instala con
`apt`. El script usa `pip` para instalar las dependencias de Python de `requirements.txt`.

En cada terminal nueva:

```bash
cd opti_crazy && source entorno.sh
```

## Simulación

```bash
ros2 launch hoop_mission sim.launch.py drones:=cf1                 # nivel 1
ros2 launch hoop_mission sim.launch.py drones:=cf1,cf2             # nivel 2
ros2 launch hoop_mission sim.launch.py drones:=cf1,cf2,cf3         # nivel 3
```

Los tres niveles seguidos (nivel 1 con cf1, después cf2 y cf3 para repartir
la batería, después los tres; entre nivel y nivel hay una pausa en la que se puede mover la ventana y el siguiente
nivel se planifica de nuevo):

```bash
ros2 launch hoop_mission sim.launch.py drones:=cf1,cf2,cf3 levels:=auto autostart:=true
```

Abre RViz con el entorno, la pared, la ventana, el objetivo, los drones y el recorrido
planeado. La misión arranca con:

```bash
ros2 service call /mission/start std_srvs/srv/Trigger
```

o sola, agregando `autostart:=true` al launch. Otros argumentos:

| Argumento | Valores | Qué hace |
|---|---|---|
| `follower_mode` | `full_state` (por defecto), `go_to` | Cómo se mandan los tramos: setpoints de estado completo a 25 Hz o un `go_to` por tramo |
| `backend` | `fast` (por defecto), `np` | `fast`: el dron sigue el setpoint sin error, a tiempo real. `np`: con física, con el Mellinger y la masa de los drones del lab (más lento que el tiempo real) |
| `levels` | vacío (por defecto), `auto`, o `cf1;cf2,cf3;cf1,cf2,cf3` | Secuencia de niveles. `auto`: cada nivel suma un dron y usa los que menos volaron (con 3: `cf1`, `cf2,cf3`, los tres) |
| `level_pause` | segundos (2 por defecto) | Pausa entre niveles |
| `wait_start_between_levels` | `true`, `false` | Si es `true`, cada nivel espera `/mission/start` |
| `formation_spin_deg` | grados (vacío = lo del yaml, 0 por defecto) | Cuánto gira la formación sobre su centro en cada viaje (`IR_A_LA_VENTANA`, `IR_AL_OBJETIVO`, `VOLVER_A_LOS_PADS`). Con `120` el triángulo termina con la misma forma. Si ese giro deja a los drones en un orden inseguro, gira una vuelta de simetría más (240, 360). Solo con `follower_mode:=full_state`. También en `lab.launch.py` |
| `initial_yaw` | grados: uno para todos (`180`) o uno por dron (`180,0,90`) | Solo en el sim: hacia dónde miran los drones apoyados. En el lab pueden quedar en cualquier ángulo y el takeoff los gira a yaw 0 mientras suben |
| `realism` | `none` (por defecto), `lab`, `hard` | Agrega imperfecciones de la realidad: ruido, retraso y cortes del OptiTrack, radio con retraso, pérdidas y cortes, y un dron que no sigue perfecto |
| `offset_correction` | `true`, `false` (vacío = lo del yaml: apagada en el sim, activada en el lab) | Corrige el corrimiento de cada dron con la pose: lo mide con el dron quieto después de despegar y se lo suma a los setpoints (`offset.py`). También en `lab.launch.py` |
| `rviz` | `true` (por defecto), `false` | |

### Ventana y objetivo

- **Manual** (por defecto): en RViz, con la herramienta *Interact*, se arrastran la
  ventana y el objetivo. También en vuelo: si la
  ventana se mueve, la misión se replanifica (nunca durante el cruce).
- **Al azar:** `scene:=random` sortea la ventana y el objetivo (solo en lugares con un plan
  válido) y los vuelve a sortear entre niveles. `seed:=N` repite el mismo sorteo.
  `move_hoop:=10` además corre la ventana sobre la pared cada 10 s durante el vuelo.

El resto de los parámetros están en `ros2_ws/src/hoop_mission/config/sim.yaml`.

### Robustez

`realism:=lab` simula lo que se espera del laboratorio (sacado de bags reales): ruido de 1 mm y
cortes cortos del OptiTrack, radio con 15-45 ms de retraso, 2 % de pérdidas y cortes de 0,3 s,
y un dron que llega con atraso, se mueve unos centímetros y termina el despegue corrido 4-7 cm
(lo corrige solo, despacio, como en el lab). `realism:=hard` es bastante peor
(cortes de radio de 0,7 s). El dron simulado imita al firmware real cuando dejan de llegar
setpoints: a los 0,5 s se nivela y sigue de largo, a los 2 s corta motores. Con imperfecciones,
validar con más tolerancia: `VALIDATE_ARGS="--tol 0.05" ./scripts/run_sim.sh ...`.

### Probar y validar

```bash
./scripts/run_sim.sh /tmp/corrida drones:=cf1,cf2,cf3     # corre, graba y valida los requisitos
./scripts/run_sim.sh /tmp/muestra drones:=cf1,cf2,cf3 levels:=auto   # los 3 niveles, validados por separado
./scripts/test_emergencies.sh                              # provoca cada parada de emergencia
ros2 run hoop_mission validate_requirements <bag>                 # valida un bag de la simulación
ros2 run hoop_mission validate_requirements <bag> --hoop-radius 0.2286 --tol 0.05   # un bag del vuelo real
```

Tests del planificador:

```bash
cd ros2_ws/src/hoop_mission && python3 -m pytest -q -p no:anyio test/
```

## Nodos

| Nodo | Qué hace |
|---|---|
| `mission_manager` | Planifica la misión (generador de trayectorias) y la ejecuta (seguidor) |
| `safety` | Parada de emergencia: pared, fuera del entorno, pose perdida, distancia entre drones, caída y desvío del setpoint. Aterriza a todos y muestra el motivo |
| `viz` | Markers para RViz |
| `fake_mocap` | Solo simulación: publica las poses de los drones como el OptiTrack del lab (`/vrpn_mocap/{name}/pose`) |
| `virtual_scene` | La ventana y el objetivo virtuales (manual en RViz o al azar). En simulación siempre; en el lab, con `virtual_hoop` / `virtual_goal` |
| `radio` | Solo simulación con `realism`: radio con retraso, pérdidas y cortes |
| `preflight` | Chequeo previo al vuelo (herramienta nuestra, no la pide la consigna) |
| `sim_server` | Solo simulación: servidor simulado de crazyswarm2 |

### Arquitectura (nodos, tópicos y servicios)

![Arquitectura del sistema](docs/arquitectura.svg)

### Máquina de estados de la misión

![Máquina de estados de la misión](docs/maquina_estados.svg)

## Vuelo real

En cada terminal que hable con el lab (también la del `/mission/start`):

```bash
cd opti_crazy && source entorno.sh
export ROS_DOMAIN_ID=66
export FASTRTPS_DEFAULT_PROFILES_FILE=<ruta>/fastdds_lab_local.xml   # perfil del lab con la IP propia
```

```bash
ros2 launch hoop_mission lab.launch.py drones:=cf1                          # nivel 1
ros2 launch hoop_mission lab.launch.py drones:=cf1,cf2,cf3 levels:=auto     # los 3 niveles
ros2 launch hoop_mission lab.launch.py drones:=cf3 virtual_goal:=true   # ventana real, objetivo arrastrable en RViz
ros2 launch hoop_mission lab.launch.py drones:=cf3 virtual_hoop:=true    # ventana virtual, objetivo fijo en `goal`
ros2 launch hoop_mission lab.launch.py drones:=cf3 virtual_hoop:=true virtual_goal:=true   # los dos virtuales
```

Levanta solo `mission_manager`, `safety`, `viz` y RViz: las poses y los drones los da el
framework del laboratorio. Los nombres de tópicos y servicios, la ventana y el objetivo están en
`ros2_ws/src/hoop_mission/config/lab.yaml` (o en otro archivo, con `params:=`). Antes de despegar,
la misión arma cada dron del nivel (`/{name}/arm`). Con varios niveles alcanza un solo
`/mission/start`: al aterrizar un nivel espera `level_pause` (2 s) y arranca solo el siguiente
(`wait_start_between_levels:=true` para que cada nivel espere su `/mission/start`).

Resultado en el lab: la corrida de la presentación (12/12, bag
`bags/2026-12-12_13-10-37_presentacion.zip`) completó los 3 niveles sin emergencias, con todos los
cruces a menos de 4,4 cm del centro de la ventana. Lo que el validador marca fuera de la consigna
es la formación (0,240–0,322 m en el nivel 3) y el aterrizaje del nivel 3 (6,5 cm del ORIGEN, con
5 cm de tolerancia). El informe completo está en `resultados/validacion_lab_presentacion.txt`.

`lab.yaml` tiene los ajustes que salieron de los vuelos: lado del triángulo de 0,29 m (con 3
drones el triángulo se achica unos cm en vuelo), 3 s quietos después de despegar y 2,5 s con la
formación armada antes de viajar, y la corrección del corrimiento activada
(`offset_correction:=false` la apaga). Con la misión en LISTO, ENTRE_NIVELES o FIN, levantar un
dron con la mano no dispara la parada de emergencia.

Antes de despegar, con la misión ya lanzada, el chequeo previo (`preflight`) revisa que lleguen las poses y la
ventana, que estén los servicios, que el gate de cada dron esté abierto, que corran los nodos y
que el plan esté listo. Usa los mismos parámetros que la misión (se los pide al
`mission_manager`), así que no hace falta pasarle nada:

```bash
ros2 run hoop_mission preflight
```

Las poses entran como `geometry_msgs/PoseStamped`: una por dron (`pose_topic`,
`/vrpn_mocap/{name}/pose`) y otra para la ventana (`hoop_topic`, `/vrpn_mocap/ventana1/pose`).
Los comandos van a los servicios `/{name}/arm`, `takeoff`, `land`, `go_to` y
`notify_setpoints_stop`, y al tópico `/{name}/cmd_full_state`. La simulación usa los mismos
nombres; por eso `sim.launch.py` no arranca si la terminal está conectada al lab
(`ROS_DOMAIN_ID=66` o con el perfil de Fast DDS). Para simular en una compu conectada a la red
del lab, en cada terminal de la simulación (también la del `/mission/start`):

```bash
unset FASTRTPS_DEFAULT_PROFILES_FILE; export ROS_DOMAIN_ID=31 ROS_LOCALHOST_ONLY=1
```
