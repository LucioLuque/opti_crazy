# Bags

Grabaciones del laboratorio, comprimidas. Nombre: `AAAA-MM-DD_lugar_contenido.zip`.

| Archivo | Contenido |
|---|---|
| `2026-11-18_lab_despegue-hover_cf1-cf3.zip` | cf1 y cf3 despegan a 1 m, hover ~60 s y aterrizan; cf2 no despegó (falló el chequeo del motor M2). Tópicos del stack del lab: `/poses` (OptiTrack, 120 Hz), `/tf`, `/cfX/odom`, `/cfX/status`, etc. Grabado con ROS 2 Jazzy: en Humble se abre el `.mcap` directo |

Para analizar uno: descomprimir y `ros2 run mision_aro validar_requisitos <carpeta>` (si es una
corrida de la misión), o abrir el `.mcap` con `rosbag2_py`.
