# Bags

Grabaciones del laboratorio, comprimidas. Nombre: `AAAA-MM-DD_lugar_contenido.zip`.

| Archivo | Contenido |
|---|---|
| `2026-11-18_lab_despegue-hover_cf1-cf3.zip` | cf1 y cf3 despegan a 1 m, hover ~60 s y aterrizan; cf2 no despegó (falló el chequeo del motor M2). Tópicos del stack del lab: `/poses` (OptiTrack, 120 Hz), `/tf`, `/cfX/odom`, `/cfX/status`, etc. Grabado con ROS 2 Jazzy: en Humble se abre el `.mcap` directo |
| `2026-12-04_lab_mision-cf3_ventana-virtual.zip` | Misión completa con cf3 (nivel 1), ventana y objetivo virtuales (`/escenario/ventana`, `/escenario/objetivo`). Replanifica dos veces: se movió el objetivo antes de cruzar y la ventana antes de volver. Error de seguimiento medio 2,2 cm; cruce a 0,8 cm del centro |
| `2026-12-04_lab_mision-cf3_ventana-real.zip` | Misión completa con cf3, ventana real del OptiTrack (`/vrpn_mocap/ventana1/pose`, una rueda) y objetivo virtual. Error medio 3,0 cm; cruce a 2,0 cm del centro. A los 14,3 s el dron se corre 19 cm en +y: el pad estaba en y = -1,69, fuera del volumen de ±1,5 m del lab, y `tp_bridge` registró "OUTSIDE the flight volume" |

Para analizar uno: descomprimir y `ros2 run hoop_mission validate_requirements <carpeta>` (si es una
corrida de la misión), o abrir el `.mcap` con `rosbag2_py`. Para los del 04/12:

    ros2 run hoop_mission validate_requirements <carpeta> --hoop-radius 0.2286 --tol 0.05 \
        --hoop-topic /escenario/ventana

(`/escenario/ventana` y `/escenario/objetivo` son los nombres que tenían ese día; ahora son
`/virtual_scene/hoop` y `/virtual_scene/goal`. El validador lee el objetivo viejo solo.)

(con la ventana real, sin `--hoop-topic`: por defecto es `/vrpn_mocap/ventana1/pose`). Los
drones se detectan solos: los que despegaron.
