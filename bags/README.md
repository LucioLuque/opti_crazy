# Bags

Grabaciones del laboratorio, comprimidas. Nombre: `AAAA-MM-DD_lugar_contenido.zip`; desde el 07/12,
el mismo nombre que el video de esa corrida (`videos/`).

| Archivo | Contenido |
|---|---|
| `2026-12-04_lab_mision-cf3_ventana-virtual.zip` | Misión completa con cf3 (nivel 1), ventana y objetivo virtuales (`/escenario/ventana`, `/escenario/objetivo`). Replanifica dos veces: se movió el objetivo antes de cruzar y la ventana antes de volver. Error de seguimiento medio 2,2 cm; cruce a 0,8 cm del centro |
| `2026-12-04_lab_mision-cf3_ventana-real.zip` | Misión completa con cf3, ventana real del OptiTrack (`/vrpn_mocap/ventana1/pose`, una rueda) y objetivo virtual. Error medio 3,0 cm; cruce a 2,0 cm del centro. A los 14,3 s el dron se corre 19 cm en +y: el pad estaba en y = -1,69, fuera del volumen de ±1,5 m del lab.|
| `2026-12-07_no_armo_plan.zip` | Misión de 3 niveles (cf1; cf1,cf2; los tres). Niveles 1 y 2 completos; el 3 no arrancó: el plan quedó inválido (un dron afuera del ENTORNO al cruzar) |
| `2026-12-07_falso_contacto_cf2.zip` | Misión de 3 niveles. Niveles 1 y 2 completos; en el despegue del 3, cf2 no subió (falso contacto) y saltó la emergencia por estar a 0,5 m de su setpoint |
| `2026-12-07_mision_exitosa.zip` | **Misión completa de 3 niveles** (cf1; cf1,cf2; los tres), sin emergencias. Despegue con 8–13 cm de error (el giro de yaw, corregido el 08/12); formación 0,206–0,315 m |
| `2026-12-10_17-39-41_nivel_1_exito_CF1_aterriza_mal.zip` | Nivel 1 (cf1) completo; al aterrizar cortó motores a 0,55 m y cayó (último setpoint después del `notify_setpoints_stop`, arreglado el 10/12) |
| `2026-12-10_17-59-28_nivel_1_2_aterrizan_mal.zip` | Niveles 1 (cf1) y 2 (cf2,cf3) completos, aterrizando mal igual que el anterior; en el 3 ninguno se pudo armar (los tres habían quedado bloqueados) |
| `2026-12-10_18-16-47_completa_CF2_aterriza_mal.zip` | **Misión completa de 3 niveles** (cf1; cf2,cf3; los tres), con el arreglo de los aterrizajes. cf2 rebotó al aterrizar (arreglado con `notify_remain_valid_ms`). `s_form` 0,275, persianas abiertas: formación mínima 0,156 m |
| `2026-12-10_18-43-21_nivel_2_3_girando_se_tocan_falla.zip` | Formación girando 120°. Nivel con cf2,cf3 completo; con los tres, emergencia: cf1 y cf2 a 0,149 m (el triángulo se achica) |
| `2026-12-10_19-02-14_nivel_3_gira_exito.zip` | Los tres girando 120°, `s_form` 0,29, persianas cerradas: completa, sin emergencias; formación 0,204–0,299 m |
| `2026-12-10_19-05-35_todos_los_niveles_dist_029_exito.zip` | Misión completa de 3 niveles sin giro, `s_form` 0,29, persianas cerradas. 6 aterrizajes suaves; formación fuera de 0,25–0,30 el 22 % del tiempo. 24 s después del FIN, drones levantados a mano (no es vuelo) |
| `2026-12-11_11-04-37_corrida_E.zip` | Misión completa de 3 niveles sin giro, `s_form` 0,29, persianas cerradas, esperas de 3 s (despegue) y 2,5 s (formación quieta). 6 aterrizajes suaves; formación fuera de 0,25–0,30 el 8 % del tiempo; despegue 4,6 / 7,0 / 7,1 cm |
| `2026-12-11_13-06-18_corrida_G.zip` | Igual que la E, con la corrección del corrimiento (`offset_correction`). Despegue 1,4 / 1,9 / 2,5 cm (resuelto); aterrizaje hasta 9,7 cm; formación fuera de rango el 33 % del tiempo |
| `2026-12-12_13-10-37_presentacion.zip` | **Corrida de la presentación**: misión completa de 3 niveles (cf1; cf2,cf3; los tres), igual que la G. Sin emergencias, 6 aterrizajes suaves. Despegue hasta 4,3 cm, aterrizaje hasta 6,5 cm (nivel 3), cruces a menos de 4,4 cm del centro, formación 0,240–0,322 m. Antes del nivel 3, ~38 s en PLAN_INVALIDO hasta que se acomodaron los drones en los pads (`resultados/validacion_lab_presentacion.txt`) |
| `2026-12-12_13-18-15_prueba_safety.zip` | Prueba de la seguridad pedida por un docente: misión de los tres; en ARMAR_FILA empujan a cf3 con la mano hacia cf1, a 0,15 m salta la PARADA DE EMERGENCIA y aterrizan los tres. Ya en el piso, cf1 queda bloqueado (`M1/M2 blocked`, `Locked, reboot required`) |

Para analizar uno: descomprimir y `ros2 run hoop_mission validate_requirements <carpeta>` (si es una
corrida de la misión), o abrir el `.mcap` con `rosbag2_py`. Para los del 04/12:

    ros2 run hoop_mission validate_requirements <carpeta> --hoop-radius 0.2286 --tol 0.05 \
        --hoop-topic /escenario/ventana

(`/escenario/ventana` y `/escenario/objetivo` son los nombres que tenían ese día; ahora son
`/virtual_scene/hoop` y `/virtual_scene/goal`. El validador lee el objetivo viejo solo.)

(con la ventana real, sin `--hoop-topic`: por defecto es `/vrpn_mocap/ventana1/pose`). Los
drones se detectan solos: los que despegaron.
