# Navegación autónoma y vuelo en formación de Crazyflies

TP de Robótica Avanzada: 1, 2 o 3 Crazyflies despegan, cruzan una pared virtual por una ventana,
van a un objetivo, vuelven por la ventana y aterrizan donde despegaron. Con 2 y 3 drones viajan
en formación y cruzan la ventana en fila. Paquete de ROS 2: `mision_aro`.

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
ros2 launch mision_aro sim.launch.py drones:=cf1                 # nivel 1
ros2 launch mision_aro sim.launch.py drones:=cf1,cf2             # nivel 2
ros2 launch mision_aro sim.launch.py drones:=cf1,cf2,cf3         # nivel 3
```

Los tres niveles seguidos, como en la muestra (nivel 1 con cf1, después cf1 y cf2, después
los tres; entre nivel y nivel hay una pausa en la que se puede mover la ventana y el siguiente
nivel se planifica de nuevo):

```bash
ros2 launch mision_aro sim.launch.py drones:=cf1,cf2,cf3 levels:=auto autostart:=true
```

Abre RViz con el entorno, la pared, la ventana, el objetivo, los drones y el recorrido
planeado. La misión arranca con:

```bash
ros2 service call /mision/start std_srvs/srv/Trigger
```

o sola, agregando `autostart:=true` al launch. Otros argumentos:

| Argumento | Valores | Qué hace |
|---|---|---|
| `follower_mode` | `full_state` (por defecto), `go_to` | Cómo se mandan los tramos: setpoints de estado completo a 25 Hz o un `go_to` por tramo |
| `backend` | `rapido` (por defecto), `np` | `rapido`: el dron sigue el setpoint sin error, a tiempo real. `np`: con física (más lento que el tiempo real) |
| `controller` | `mellinger`, `pid` | Controlador del firmware simulado (solo importa con `backend:=np`) |
| `z_bias` | metros | Corrección que se suma a todas las alturas mandadas |
| `levels` | vacío (por defecto), `auto`, o `cf1;cf1,cf2;cf1,cf2,cf3` | Secuencia de niveles. `auto`: el primer dron, después los dos primeros, etc. |
| `level_pause` | segundos (5 por defecto) | Pausa entre niveles |
| `wait_start_between_levels` | `true`, `false` | Si es `true`, cada nivel espera `/mision/start` |
| `realismo` | `ninguno` (por defecto), `lab`, `duro` | Agrega imperfecciones de la realidad: ruido, retraso y cortes del OptiTrack, radio con retraso, pérdidas y cortes, y un dron que no sigue perfecto |
| `rviz` | `true`, `false` | |

### Ventana y objetivo

- **Manual** (por defecto): en RViz, con la herramienta *Interact* (tecla `i`), se arrastran la
  ventana (flechas para moverla, anillo para girarla) y el objetivo. También en vuelo: si la
  ventana se mueve, la misión se replanifica (nunca durante el cruce).
- **Al azar:** `escenario:=random` sortea la ventana y el objetivo (solo en lugares con un plan
  válido) y los vuelve a sortear entre niveles. `seed:=N` repite el mismo sorteo.
  `mover_ventana:=10` además corre la ventana sobre la pared cada 10 s durante el vuelo.

El resto de los parámetros están en `ros2_ws/src/mision_aro/config/sim.yaml`.

### Robustez

`realismo:=lab` simula lo que se espera del laboratorio (sacado de un bag real): ruido de 1 mm y
cortes cortos del OptiTrack, radio con 15-45 ms de retraso, 2 % de pérdidas y cortes de 0,3 s,
y un dron que llega con atraso y se mueve unos centímetros. `realismo:=duro` es bastante peor
(cortes de radio de 0,7 s). El dron simulado imita al firmware real cuando dejan de llegar
setpoints: a los 0,5 s se nivela y sigue de largo, a los 2 s corta motores. Con imperfecciones,
validar con más tolerancia: `VALIDAR_ARGS="--tol 0.05" ./scripts/correr_sim.sh ...`.

### Probar y validar

```bash
./scripts/correr_sim.sh /tmp/corrida drones:=cf1,cf2,cf3     # corre, graba y valida los requisitos
./scripts/correr_sim.sh /tmp/muestra drones:=cf1,cf2,cf3 levels:=auto   # los 3 niveles, validados por separado
./scripts/probar_emergencias.sh                              # provoca cada parada de emergencia
ros2 run mision_aro validar_requisitos <bag>         # valida un bag (también del vuelo real)
```

Tests del planificador:

```bash
cd ros2_ws/src/mision_aro && python3 -m pytest -q -p no:anyio test/
```

## Nodos

| Nodo | Qué hace |
|---|---|
| `mission_manager` | Planifica la misión (generador de trayectorias) y la ejecuta (seguidor) |
| `safety` | Parada de emergencia: pared, fuera del entorno, pose perdida, distancia entre drones, caída y desvío del setpoint. Aterriza a todos y muestra el motivo |
| `viz` | Markers para RViz |
| `fake_mocap` | Solo simulación: publica las poses de los drones como lo haría el OptiTrack |
| `escenario` | Solo simulación: la ventana y el objetivo (manual en RViz o al azar) |
| `radio` | Solo simulación con `realismo`: radio con retraso, pérdidas y cortes |
| `chequeo` | Chequeo previo al vuelo |
| `sim_server` | Solo simulación: servidor simulado de crazyswarm2 |

La arquitectura (nodos, tópicos y servicios) está en `docs/arquitectura.svg` y la máquina de
estados en `docs/maquina_estados.svg`.

## Vuelo real

```bash
ros2 launch mision_aro lab.launch.py drones:=cf1                          # nivel 1
ros2 launch mision_aro lab.launch.py drones:=cf1,cf2,cf3 levels:=auto     # los 3 niveles
```

Levanta solo `mission_manager`, `safety`, `viz` y RViz: las poses y los drones los da el
framework del laboratorio. Los nombres de tópicos y servicios, la ventana y el objetivo se
completan en `ros2_ws/src/mision_aro/config/lab.yaml` (o en otro archivo, con `params:=`).
Entre niveles espera `/mision/start` (`wait_start_between_levels:=false` para que siga solo).

Antes de despegar, el chequeo previo revisa que lleguen las poses y la ventana, que estén los
servicios, que corran los nodos y que haya un plan válido:

```bash
ros2 run mision_aro chequeo --ros-args --params-file ros2_ws/src/mision_aro/config/lab.yaml
```

Para leer el controlador y las ganancias de los drones: `bash scripts/revisar_controlador.sh`.

Las poses entran como `geometry_msgs/PoseStamped`: una por dron (`pose_topic`, por defecto
`/mocap/{name}/pose`) y otra para la ventana (`hoop_topic`, `/ventana/pose`). Los comandos van a
los servicios `/{name}/takeoff`, `land`, `go_to` y `notify_setpoints_stop`, y al tópico
`/{name}/cmd_full_state`. Todos esos nombres son parámetros, para mapearlos al framework del
laboratorio.
