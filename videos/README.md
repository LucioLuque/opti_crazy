# Videos de los vuelos

Montajes de cada corrida en el laboratorio: la cámara de arriba, el celular y la vista del bag
(OptiTrack, estados de la misión, distancias entre drones), todo sincronizado al tiempo del bag.
Están en `montajes/`, con un número adelante que es el orden cronológico de los experimentos.

Para cada corrida: su montaje, su bag, qué pasó, qué salió mal, cómo se arregló y en qué corrida
se probó el arreglo. Los bags están en `bags/` (zip) con el mismo nombre que la corrida. Lo de
"qué pasó" sale del bag (estados de la misión, `/rosout`, poses y `/cfX/status`).

---

## 04/12: misión con cf3 (nivel 1)

### Ventana real

| | |
|---|---|
| Montaje | `montajes/1_2026-12-04_ventana-real_montaje.mp4` (57 s) |
| Bag | `bags/2026-12-04_lab_mision-cf3_ventana-real.zip` |

- **Qué pasó:** misión completa con cf3 y la rueda real del OptiTrack. Cruce a 2 cm del centro,
  error de seguimiento medio 3 cm.
- **Qué salió mal:** a los 14,3 s el dron se corrió solo 19 cm. El pad estaba en y = −1,69,
  afuera del volumen de ±1,5 m del `tp_bridge` del lab, que lo empujó para adentro ("OUTSIDE the
  flight volume").
- **Arreglo:** se desestimo el volumen del `tp_bridge` (08/12), y el ENTORNO
  se arma desde los pads (`geofence_from_pads`, commit `2100c77`).
- **Probado en:** desde el 07/12 el ENTORNO se arma desde los pads y no se volvió a ver el
  empujón en los bags.

### Ventana virtual

Sin montaje. Bag `bags/2026-12-04_lab_mision-cf3_ventana-virtual.zip`: misión completa con ventana y
objetivo virtuales; replanificó dos veces en vuelo (objetivo movido antes de cruzar y ventana
antes de volver). Error medio 2,2 cm, cruce a 0,8 cm del centro.

---

## 07/12: misión de 3 niveles (cf1; cf1,cf2; los tres)

### El nivel 3 no armó plan

| | |
|---|---|
| Montaje | `montajes/2_2026-12-07_plan-invalido-nivel3_montaje.mp4` (3,5 min) |
| Bag | `bags/2026-12-07_no_armo_plan.zip` |

- **Qué pasó:** niveles 1 (cf1) y 2 (cf1, cf2) completos, con aterrizajes suaves. En el nivel 3
  la misión quedó en PLAN_INVALIDO y no despegó.
- **Qué salió mal:** el plan del nivel 3 dejaba a cf2 fuera del ENTORNO al hacer la fila para
  cruzar, en (−1,93; −0,37; 1,14). El ENTORNO estaba mal ubicado respecto de dónde estaban los
  drones.
- **Arreglo:** el ENTORNO de 4 × 4 × 2 m se arma desde los pads: sobre el eje que cruza la
  ventana, el borde queda 0,3 m detrás del pad más alejado (`geofence_from_pads`,
  `geofence_behind_pads`). Commit `2100c77` del 07/12.
- **Probado en:** `falso_contacto_cf2` (el nivel 3 ya armó plan y despegó) y `mision_exitosa`.

### Falso contacto de cf2

| | |
|---|---|
| Montaje | `montajes/3_2026-12-07_falso-contacto-cf2_montaje.mp4` (3 min) |
| Bag | `bags/2026-12-07_falso_contacto_cf2.zip` |

- **Qué pasó:** niveles 1 y 2 completos. Al aterrizar el nivel 2, cf2 cayó de golpe (bajó a
  1,75 m/s, cuando un aterrizaje normal baja a 0,37) y rebotó. Desde ese momento dejó de responder
  por radio. En el nivel 3 no contestó ni al `arm` ni al `takeoff`, se quedó en el piso, y a los
  0,5 s saltó la emergencia ("cf2 a 0,50 m de su setpoint").
- **Qué salió mal:** ese día pensamos que fue un falso contacto de la batería, y que por eso se
  apagó. Mirando el bag con lo que se vio el 10/12, la caída puede ser la misma falla de aterrizaje que
  apareció el 10/12: el `land` de cf2 llegó 0,26 s después del `notify_setpoints_stop`, pero el
  último setpoint valía solo 100 ms, así que el firmware cortó los motores antes de que llegara el
  `land`. Es probable que el golpe de la caída moviera la batería y el dron se apagara
- **Arreglo:** el 10/12 (ver `17-59-28` y `18-16-47`): `land_notify_delay` (0,3 s entre el último
  setpoint y el notify) y `notify_remain_valid_ms` (el último setpoint vale 1 s). Sin commit
  todavía.
- **Probado en:** `19-05-35` del 10/12 (6 aterrizajes suaves).

### Misión exitosa

| | |
|---|---|
| Montaje | `montajes/4_2026-12-07_mision-exitosa_montaje.mp4` (4 min) |
| Bag | `bags/2026-12-07_mision_exitosa.zip` |

- **Qué pasó:** misión completa de 3 niveles, sin emergencias. 6 aterrizajes suaves (esta vez el
  `notify` tardó en salir y el aterrizaje no falló, de casualidad). Cruce a menos de 2,6 cm del
  centro.
- **Qué salió mal:**
  - Despegue con 7,8 / 13,5 / 11,1 cm de error por nivel. Los drones apoyados mirando para otro
    lado giraban 180° al subir y después otra vez, balanceándose.
  - Formación entre 0,206 y 0,315 m, fuera del 0,25–0,30 una parte del tiempo.
- **Arreglo:** desde el 08/12 se vuela todo el tiempo con yaw 0, el mismo que deja el `takeoff`
  (`flight_yaw_deg`). Para la formación, `FORMACION_QUIETA` (1 s quietos antes del primer viaje).
  Sin commit todavía.
- **Probado en:** 10/12. El despegue bajó a 5–7 cm (`19-05-35`); la formación se siguió saliendo
  (ver 10/12).

---

## 10/12: misión de 3 niveles (cf1; cf2,cf3; los tres)



### 17-39-41: nivel 1 bien, cf1 aterriza mal

| | |
|---|---|
| Montaje | `montajes/5_2026-12-10_17-39-41_nivel_1_exito_CF1_aterriza_mal_montaje.mp4` (80 s) |
| Bag | `bags/2026-12-10_17-39-41_nivel_1_exito_CF1_aterriza_mal.zip` (la corrida arrancó 17:49) |

- **Qué pasó:** nivel 1 completo con cf1.
- **Qué salió mal:** al aterrizar, cf1 se quedó ~2 s quieto a 0,55 m, cortó motores y cayó
  (`SUP: free falling!` → `SUP: Locked, reboot required`). El último setpoint del streaming le
  llegaba al dron después del `notify_setpoints_stop` (4 ms de diferencia): el firmware le
  devolvía la prioridad al streaming, ignoraba el `land` y a los 2 s sin setpoints cortaba
  motores.
- **Arreglo:** el de `17-59-28` (es la misma falla).

### 17-59-28: niveles 1 y 2 bien, aterrizan mal, el 3 no arranca

| | |
|---|---|
| Montaje | `montajes/6_2026-12-10_17-59-28_nivel_1_2_aterrizan_mal_montaje.mp4` (3,9 min) |
| Bag | `bags/2026-12-10_17-59-28_nivel_1_2_aterrizan_mal.zip` |

- **Qué pasó:** niveles 1 (cf1) y 2 (cf2, cf3) completos.
- **Qué salió mal:** los tres aterrizajes cortaron motores en el aire, igual que en `17-39-41`, y
  los tres drones quedaron bloqueados (supervisor 576). En el nivel 3 el firmware rechazó el `arm`
  y el `takeoff` de los tres, y saltó la emergencia ("cf1 a 0,50 m de su setpoint").
- **Arreglo:**
  - `land_notify_delay` (0,3 s): la misión deja de mandar setpoints, espera y recién ahí manda el
    notify y el `land`. La seguridad hace lo mismo.
  - Después de armar, la misión revisa en `/cfX/status` que cada dron "pueda volar". Si uno está
    bloqueado no despega, dice `NO DESPEGA` y vuelve a LISTO. Un dron bloqueado se destraba
    apagándolo y prendiéndolo.
- **Probado en:** `18-16-47`. cf1 y cf3 aterrizaron suave; cf2 no (siguiente).

### 18-16-47: misión completa, cf2 aterriza mal

| | |
|---|---|
| Montaje | `montajes/7_2026-12-10_18-16-47_completa_CF2_aterriza_mal_montaje.mp4` (5,3 min) |
| Bag | `bags/2026-12-10_18-16-47_completa_CF2_aterriza_mal.zip` |

- **Qué pasó:** misión completa de 3 niveles. `s_form` 0,275, persianas abiertas.
- **Qué salió mal:**
  - El `land` de cf2 llegó 0,3 s después del notify (la respuesta del servicio tardó). Con el último
    setpoint valiendo solo 100 ms, el firmware cortó motores: cayó de 0,56 a ~0,1 m, el `land` lo
    levantó (rebotó hasta 0,36 y 0,64 m) y recién ahí aterrizó. Es lo mismo que le pasó a cf2 el
    07/12 en `falso_contacto_cf2`.
  - Formación: el triángulo se achica (cada dron se corre hacia el centro); mínimo 0,156 m, fuera
    de 0,25–0,30 el 36 % del tiempo.
- **Arreglo:** `notify_remain_valid_ms` 1000: el último setpoint sigue valiendo 1 s después del
  notify, y el dron espera quieto hasta que llegue el `land`. La formación, en `18-43-21`.
- **Probado en:** `18-43-21` (cf2 y cf3 aterrizaron suave), `19-02-14` y `19-05-35` (todos los
  aterrizajes suaves).

### 18-43-21: formación girando, se tocan

| | |
|---|---|
| Montaje | `montajes/8_2026-12-10_18-43-21_nivel_2_3_girando_se_tocan_falla_montaje.mp4` (2,9 min) |
| Bag | `bags/2026-12-10_18-43-21_nivel_2_3_girando_se_tocan_falla.zip` |

- **Qué pasó:** formación girando 120° en cada viaje. El nivel con cf2 y cf3 salió completo (la
  línea gira igual de bien que sin giro).
- **Qué salió mal:** con los tres, a los 5 s del viaje al objetivo, emergencia: cf1 y cf2 a
  0,149 m. El triángulo se achica (los tres drones se corren 3–4 cm hacia el centro, cf1 hasta
  10 cm), y con giro es peor. Persianas abiertas: más saltos del OptiTrack.
- **Arreglo:** `s_form: 0.29` en `lab.yaml` (el triángulo se arma un poco más grande para que, al
  achicarse, quede dentro del rango) y **persianas cerradas**.
- **Probado en:** `19-02-14` (con giro) y `19-05-35` (sin giro).

### 19-02-14: los tres girando, éxito

| | |
|---|---|
| Montaje | `montajes/9_2026-12-10_19-02-14_nivel_3_gira_exito_montaje.mp4` (1,9 min) |
| Bag | `bags/2026-12-10_19-02-14_nivel_3_gira_exito.zip` |

- **Qué pasó:** los tres girando 120°, `s_form` 0,29, persianas cerradas. Completa, sin
  emergencias, aterrizajes suaves. Con las persianas cerradas el OptiTrack no tuvo ni un salto.
- **Qué salió mal:** el triángulo se sigue achicando: 0,204–0,299 m, el 74 % del tiempo por debajo
  de 0,25.
- **Arreglo:** el de `19-05-35`, más adelante, si hace falta, corregir con la pose (lazo cerrado).
- **Probado en:** pendiente.

### 19-05-35: los tres niveles, la mejor

| | |
|---|---|
| Montaje | `montajes/10_2026-12-10_19-05-35_todos_los_niveles_dist_029_exito_montaje.mp4` (4,9 min) |
| Bag | `bags/2026-12-10_19-05-35_todos_los_niveles_dist_029_exito.zip` |

- **Qué pasó:** misión completa de 3 niveles sin giro, `s_form` 0,29, persianas cerradas. Los 6
  aterrizajes suaves. La mejor formación: fuera de 0,25–0,30 el 22 % del tiempo, mínimo 0,230 m.
- **Qué salió mal:**
  - Despegue con 5–7 cm de error: cada dron termina el `takeoff` corrido y lo corrige despacio.
  - El primer viaje en formación arranca con el triángulo achicado (0,217 m).
  - Aterrizaje del nivel 3 a 8,3 cm del ORIGEN.
  - 24 s después del FIN saltó una emergencia falsa: eran los drones levantados con la mano, y el
    validador contaba ese rato como vuelo.
- **Arreglo:** `takeoff_settle_time` 3 s (antes 1 s) y `formation_settle_time` 2,5 s (antes 1 s) en
  `lab.yaml`. La seguridad y el validador ignoran lo que pasa con la misión en LISTO,
  ENTRE_NIVELES o FIN. Sin commit todavía.
- **Probado en:** `11-04-37` (corrida E del 11/12).

---

## 11/12: misión de 3 niveles (cf1; cf2,cf3; los tres)

Antes de la corrida E hubo un intento sin video (bag borrado): cf1 se cayó durante el cruce del
nivel 1. Su batería marcaba 4,06 V apoyada pero 2,9–3,1 V en vuelo (una sana queda en ~3,7 V), y
además tenía mal enlace de radio. Es la batería, no el programa: separarla.

### 11-04-37: corrida E, esperas más largas

| | |
|---|---|
| Montaje | `montajes/11_2026-12-11_11-04-37_corrida_E_montaje.mp4` (5 min) |
| Bag | `bags/2026-12-11_11-04-37_corrida_E.zip` |

- **Qué pasó:** misión completa de 3 niveles sin giro, `s_form` 0,29, persianas cerradas, con
  `takeoff_settle_time` 3 s y `formation_settle_time` 2,5 s (arreglo de `19-05-35`). Los 6
  aterrizajes suaves, sin saltos del OptiTrack.
- **Qué mejoró:** la formación. Fuera de 0,25–0,30 el 8 % del tiempo (en `19-05-35`, 22 %);
  nivel 2 entre 0,258 y 0,301 m, nivel 3 entre 0,245 y 0,307 m, promedio 0,28 m.
- **Qué salió mal:** el despegue casi no mejoró (4,6 / 7,0 / 7,1 cm): en los 3 s de espera el
  error baja solo 1–2 cm, así que no es un atraso sino un corrimiento casi fijo de cada dron.
  Aterrizaje 3,9 / 6,7 / 7,8 cm.
- **Arreglo:** corrección del corrimiento con la pose del OptiTrack (`offset_correction`,
  `offset.py`): en el ESTABILIZAR del despegue se mide cuánto está corrido cada dron y se le
  mueve el setpoint. Sin commit todavía.
- **Probado en:** `13-06-18` (corrida G).

### 13-06-18: corrida G, con la corrección del corrimiento

| | |
|---|---|
| Montaje | `montajes/12_2026-12-11_13-06-18_corrida_G_montaje.mp4` (5,1 min) |
| Bag | `bags/2026-12-11_13-06-18_corrida_G.zip` |

- **Qué pasó:** igual que la E, con la corrección activada. Misión completa, 6 aterrizajes
  suaves, sin saltos del OptiTrack. Corrigió 5 veces (corrimientos de 2,5 a 4,8 cm).
- **Qué mejoró:** el despegue, resuelto: 1,4 / 1,9 / 2,5 cm (todos dentro de los 5 cm).
- **Qué salió mal:**
  - Formación fuera de rango el 33 % del tiempo (nivel 2: 0,228–0,314 m; nivel 3: 0,229–0,326 m;
    promedio 0,28 m igual que en la E). No es la corrección: pasados 30 s del despegue ya casi
    no actúa y la diferencia con la E sigue igual. En esta corrida cf1 osciló más que en la E;
    entre corridas iguales hay mucha variación.
  - Aterrizaje 1,4 / 9,7 / 8,6 cm: cada dron se corre 2–7 cm **mientras baja** con el `land`
    (pasa también en la E). cf3 siempre hacia +x.
- **Arreglo:** ninguno todavía. Queda preguntar al docente cuánto error se acepta en el
  aterrizaje y en la formación.
- **Probado en:** pendiente.

---

## 12/12: presentación (cf1; cf2,cf3; los tres)

Hubo tres corridas. La primera (`13-06-54`) salió mal en el nivel 2: un dron tocaba el cable con
la hélice. Ese bag se borró.

### 13-10-37: la corrida de la presentación

| | |
|---|---|
| Montaje | `montajes/13_2026-12-12_13-10-37_presentacion_montaje.mp4` (5,6 min; sin celular todavía, se actualiza cuando llegue) |
| Bag | `bags/2026-12-12_13-10-37_presentacion.zip` |

- **Qué pasó:** misión completa de 3 niveles sin giro, igual que la G (`s_form` 0,29, esperas de
  3 y 2,5 s, corrección del corrimiento). Sin emergencias, 6 aterrizajes suaves. Corrigió el
  corrimiento 4 veces (cf1 y cf3, de 3,2 a 5,2 cm). Cruces a menos de 4,4 cm del centro.
- **Qué salió mal:**
  - Antes del nivel 3, la misión quedó ~38 s en PLAN_INVALIDO (179,8–202,6 s del bag): al armar la
    formación, cf1 (y después cf3) quedaba fuera del ENTORNO, en x ≈ 1,05. Se acomodaron los
    drones en los pads hasta que el plan dio válido, y el nivel 3 arrancó a los 217,6 s.
  - Formación: nivel 2 entre 0,253 y 0,310 m, nivel 3 entre 0,240 y 0,322 m (promedio 0,28 m;
    cada par fuera de 0,25–0,30 el 10–11 % del tiempo).
  - Aterrizaje del nivel 3 a 6,5 cm del ORIGEN (niveles 1 y 2: 2,6 y 3,8 cm). Despegue hasta 4,3 cm.
- **Validador:** `resultados/validacion_lab_presentacion.txt`.

### 13-18-15: prueba de la seguridad

| | |
|---|---|
| Montaje | pendiente (la cámara de arriba no la grabó; depende del celular) |
| Bag | `bags/2026-12-12_13-18-15_prueba_safety.zip` |

- **Qué pasó:** un docente quiso probar la seguridad. Misión de los tres; a los 32 s del bag, en
  ARMAR_FILA, empujaron a cf3 con la mano hacia cf1. A los 33,3 s estaban a 0,15 m y saltó la
  PARADA DE EMERGENCIA ("cf1 y cf3 a 0.15 m"): la misión dejó de mandar comandos y la seguridad
  aterrizó a los tres (de 1,14 m al piso en ~2,5 s).
- **Qué salió mal:** ya en el piso (37,9 s), cf1 marcó `M1/M2 blocked or not responding` y
  `Locked, reboot required`: quedó apoyado a ~10 cm de cf3. Se destraba apagándolo y prendiéndolo.
