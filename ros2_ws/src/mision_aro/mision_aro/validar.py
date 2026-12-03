"""Valida una corrida contra los requisitos de la consigna, a partir de un rosbag.

    ros2 run mision_aro validar_requisitos <carpeta_del_bag> [--goal X Y Z] [--hoop-radius R] ...

El bag tiene que tener la pose de cada CF (`--pose-topic`, por defecto /mocap/{name}/pose), la
VENTANA (`--hoop-topic`), /mision/estado y /mision/emergencia. Por ejemplo:
    ros2 bag record -o corrida /mocap/cf1/pose /mocap/cf2/pose /mocap/cf3/pose \\
        /ventana/pose /mision/estado /mision/emergencia

Revisa (entre paréntesis, la sección de la consigna):
  - que no salga del ENTORNO (2.3.1) y la altura mínima de 0,5 m en vuelo (3.3.1);
  - el despegue a 0,5 m sobre el ORIGEN (3.1.1), los 2 s en el OBJETIVO (3.1.3), la vuelta a
    0,5 m sobre el ORIGEN (3.1.4) y el aterrizaje en el ORIGEN (3.1.5);
  - la PARED: distancia ΔP/2 + D_P fuera de la VENTANA y que se cruce solo por ella (2.3);
  - la formación: entre 0,25 y 0,30 m mientras se viaja en formación (4.2.1);
  - que nadie vuele debajo de otro (4.2.3) ni a menos de 0,15 m de otro (3.2.4);
  - que no haya habido parada de emergencia y que la misión haya terminado.
Sale con código 1 si falla algún requisito.
"""
import argparse
import glob
import itertools
import math
import os
import re
import sys

import numpy as np

from mision_aro.comun import nombre_estado
from mision_aro.planificador import Parametros, debajo_de_otro

EN_FORMACION = ('IR_A_A', 'IR_AL_DESTINO', 'HOVER_OBJETIVO')
EN_TIERRA = ('ESPERANDO_DATOS', 'PLAN_INVALIDO', 'LISTO', 'FIN', 'ENTRE_NIVELES', '')


def leer_bag(carpeta, topicos):
    """Devuelve {tópico: [(t, mensaje)]} usando el tiempo de grabación."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    storage = 'mcap' if glob.glob(os.path.join(carpeta, '*.mcap')) else 'sqlite3'
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=carpeta, storage_id=storage),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    tipos = {t.name: t.type for t in r.get_all_topics_and_types()}
    clases = {n: get_message(tipos[n]) for n in topicos if n in tipos}
    datos = {n: [] for n in topicos}
    while r.has_next():
        n, raw, t = r.read_next()
        if n in clases:
            datos[n].append((t * 1e-9, deserialize_message(raw, clases[n])))
    return datos, tipos


class Reporte:

    def __init__(self):
        self.filas = []

    def chequear(self, nombre, ok, detalle):
        self.filas.append((nombre, bool(ok), detalle))

    def imprimir(self):
        ancho = max(len(f[0]) for f in self.filas)
        for nombre, ok, detalle in self.filas:
            print(f'  [{"OK" if ok else "FALLA"}] {nombre.ljust(ancho)}  {detalle}')
        fallas = sum(1 for f in self.filas if not f[1])
        print()
        print('Todos los requisitos se cumplen.' if not fallas else
              f'{fallas} requisito(s) NO se cumplen.')
        return fallas


def interpolar(muestras, tiempos):
    """muestras: [(t, xyz)] -> posiciones en `tiempos` (interpolación lineal)."""
    t = np.array([m[0] for m in muestras])
    xyz = np.array([m[1] for m in muestras])
    return np.stack([np.interp(tiempos, t, xyz[:, k]) for k in range(3)], axis=1)


def main(argv=None):
    prm = Parametros()
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('bag')
    ap.add_argument('--drones', default='', help='por defecto, los que aparecen en el bag')
    ap.add_argument('--pose-topic', default='/mocap/{name}/pose')
    ap.add_argument('--hoop-topic', default='/ventana/pose')
    ap.add_argument('--hoop-normal-axis', default='x')
    ap.add_argument('--hoop-radius', type=float, default=0.3)
    ap.add_argument('--goal', type=float, nargs=3, default=[0.0, 1.5, 1.0])
    ap.add_argument('--goal-topic', default='/escenario/objetivo',
                    help='si está en el bag, el OBJETIVO se toma de ahí (si no, --goal)')
    ap.add_argument('--goal-reference', default=prm.goal_reference)
    ap.add_argument('--geofence-min', type=float, nargs=3, default=list(prm.geofence_min))
    ap.add_argument('--geofence-max', type=float, nargs=3, default=list(prm.geofence_max))
    ap.add_argument('--flight-height', type=float, default=prm.flight_height)
    ap.add_argument('--z-min', type=float, default=prm.z_min_vuelo)
    ap.add_argument('--t-goal', type=float, default=prm.t_goal)
    ap.add_argument('--wall-thickness', type=float, default=prm.wall_thickness)
    ap.add_argument('--wall-distance', type=float, default=prm.wall_distance)
    ap.add_argument('--r-dron', type=float, default=prm.r_dron)
    ap.add_argument('--form-min', type=float, default=prm.form_dist_min)
    ap.add_argument('--form-max', type=float, default=prm.form_dist_max)
    ap.add_argument('--min-distance', type=float, default=0.15)
    ap.add_argument('--downwash-radius', type=float, default=prm.downwash_radius)
    ap.add_argument('--cmd-topic', default='/{name}/cmd_full_state')
    ap.add_argument('--tol', type=float, default=0.02,
                    help='tolerancia de posición [m] (subirla con drones reales)')
    a = ap.parse_args(argv)

    # Drones: los que tengan tópico de pose en el bag.
    _, tipos = leer_bag(a.bag, [])
    if a.drones:
        drones = [d.strip() for d in a.drones.split(',')]
    else:
        prefijo, sufijo = a.pose_topic.split('{name}')
        drones = sorted(n[len(prefijo):len(n) - len(sufijo)] for n in tipos
                        if n.startswith(prefijo) and n.endswith(sufijo))
    topicos = {d: a.pose_topic.format(name=d) for d in drones}
    datos, _ = leer_bag(a.bag, list(topicos.values()) +
                        [a.hoop_topic, '/mision/estado', '/mision/emergencia', a.goal_topic])
    print(f'Bag: {a.bag}')
    print(f'Drones: {", ".join(drones)}')
    if not drones or any(not datos[topicos[d]] for d in drones):
        print('Faltan poses de los drones en el bag.')
        return 1

    pos = {d: [(t, np.array([m.pose.position.x, m.pose.position.y, m.pose.position.z]))
               for t, m in datos[topicos[d]]] for d in drones}
    estados = [(t, m.data) for t, m in datos['/mision/estado']]
    emergencias = [(t, m.data) for t, m in datos['/mision/emergencia']]

    # Secuencia de niveles: cada nivel se valida por separado, con sus drones y su tramo.
    niveles = []  # (número, total, drones, t_inicio)
    for t0, texto in estados:
        m = re.search(r'\[nivel (\d+)/(\d+): ([^\]]+)\]', texto)
        if m and (not niveles or niveles[-1][0] != int(m.group(1))):
            niveles.append((int(m.group(1)), int(m.group(2)), m.group(3).split(','), t0))
    if not niveles:
        return validar_corrida(a, drones, pos, estados, emergencias, datos)
    fallas = 0
    for idx, (num, total, activos, t0) in enumerate(niveles):
        t1 = niveles[idx + 1][3] if idx + 1 < len(niveles) else math.inf
        print()
        print(f'=== Nivel {num}/{total}: {", ".join(activos)} ===')
        tramo = lambda xs: [x for x in xs if t0 <= x[0] < t1]  # noqa: E731
        fallas += validar_corrida(a, activos, {d: tramo(pos[d]) for d in activos},
                                  tramo(estados), tramo(emergencias), datos)
    return 1 if fallas else 0


def validar_corrida(a, drones, pos, estados, emergencias, datos):
    """Revisa una misión (un nivel): devuelve 1 si falla algún requisito."""
    from mision_aro.geometria import normal_del_aro
    estados = [(t, nombre_estado(texto)) for t, texto in estados]
    emergencias = [texto for _, texto in emergencias]

    # Línea de tiempo común (la del primer dron) y estado en cada instante.
    t = np.array([x[0] for x in pos[drones[0]]])
    xyz = {d: interpolar(pos[d], t) for d in drones}
    est = np.array([''] * len(t), dtype=object)
    for (t0, nombre), (t1, _) in zip(estados, estados[1:] + [(math.inf, '')]):
        est[(t >= t0) & (t < t1)] = nombre

    def intervalo(nombre, cual=0):
        ts = [(t0, t1) for (t0, n), (t1, _) in zip(estados, estados[1:] + [(t[-1], '')])
              if n == nombre]
        return ts[cual] if len(ts) > cual else None

    rep = Reporte()
    origen = {d: xyz[d][0] for d in drones}
    lo, hi = np.array(a.geofence_min), np.array(a.geofence_max)
    lo[2] -= a.tol  # apoyado en el piso, el mocap puede dar z apenas negativo
    vuelo = ~np.isin(est, EN_TIERRA)

    # --- misión completa y emergencias
    nombres = [n for _, n in estados]
    completa = 'FIN' in nombres or 'ENTRE_NIVELES' in nombres
    rep.chequear('Misión completa', completa,
                 'terminó' if completa else f'último estado: {nombres[-1:]}')
    rep.chequear('Sin parada de emergencia', not emergencias,
                 'ninguna' if not emergencias else '; '.join(emergencias))

    # --- ENTORNO y altura mínima
    fuera = [(d, xyz[d][k]) for d in drones for k in range(len(t))
             if np.any(xyz[d][k] < lo - 1e-9) or np.any(xyz[d][k] > hi + 1e-9)]
    rep.chequear('Dentro del ENTORNO', not fuera,
                 'siempre' if not fuera else f'{fuera[0][0]} en {np.round(fuera[0][1], 2)}')
    crucero = vuelo & ~np.isin(est, ('DESPEGAR', 'ATERRIZAR'))
    if intervalo('ESTABILIZAR'):  # mientras termina de subir, todavía es parte del despegue
        t0, t1 = intervalo('ESTABILIZAR')
        crucero &= ~((t >= t0) & (t < t1))
    zmin = min(float(xyz[d][crucero, 2].min()) for d in drones) if crucero.any() else math.nan
    rep.chequear(f'Altura mínima {a.z_min} m en vuelo', zmin >= a.z_min - a.tol,
                 f'mínima {zmin:.3f} m (fuera del despegue y el aterrizaje)')

    # --- etapas de la misión
    # "Alcanzar 0,5 m antes de avanzar": se mide justo antes de que empiece a moverse
    # (al final de ESTABILIZAR, o del despegue si no hay ese paso).
    it = intervalo('ESTABILIZAR') or intervalo('DESPEGAR')
    if it:
        k = np.searchsorted(t, it[1]) - 1
        err = max(abs(xyz[d][k, 2] - (origen[d][2] + a.flight_height)) +
                  np.linalg.norm(xyz[d][k, :2] - origen[d][:2]) for d in drones)
        rep.chequear(f'Despegue a {a.flight_height} m sobre el ORIGEN', err <= a.tol,
                     f'error máximo al terminar el despegue: {err:.3f} m')
    # OBJETIVO: el último publicado antes del HOVER (si está en el bag), si no --goal.
    goal = np.array(a.goal, dtype=float)
    it = intervalo('HOVER_OBJETIVO')
    if it and datos.get(a.goal_topic):
        previos = [m for tg, m in datos[a.goal_topic] if tg <= it[0]]
        if previos:
            gp = previos[-1].pose.position
            goal = np.array([gp.x, gp.y, gp.z])
    if it:
        m = (t >= it[0]) & (t < it[1])
        dur = it[1] - it[0]
        centro = np.mean([xyz[d][m] for d in drones], axis=0)
        ref = centro
        if a.goal_reference == 'leader':
            ref = np.min([np.linalg.norm(xyz[d][m] - goal, axis=1) for d in drones], axis=0)
            err = float(np.max(ref))
        else:
            err = float(np.max(np.linalg.norm(centro - goal, axis=1)))
        quieto = max(float(np.max(np.linalg.norm(xyz[d][m] - xyz[d][m].mean(axis=0), axis=1)))
                     for d in drones)
        rep.chequear(f'{a.t_goal} s en el OBJETIVO', dur >= a.t_goal - 0.05 and err <= a.tol and
                     quieto <= a.tol, f'{dur:.2f} s, a {err:.3f} m del OBJETIVO, '
                                      f'se movió {quieto:.3f} m')
    else:
        rep.chequear(f'{a.t_goal} s en el OBJETIVO', False, 'no hubo HOVER_OBJETIVO')
    it = intervalo('ATERRIZAR')
    if it:
        k = np.searchsorted(t, it[0])
        err = max(np.linalg.norm(xyz[d][k] - (origen[d] + [0, 0, a.flight_height]))
                  for d in drones)
        rep.chequear(f'Vuelta a {a.flight_height} m sobre el ORIGEN', err <= a.tol,
                     f'error máximo al empezar el aterrizaje: {err:.3f} m')
    err = max(np.linalg.norm(xyz[d][-1] - origen[d]) for d in drones)
    rep.chequear('Aterrizaje en el ORIGEN', err <= a.tol, f'error máximo: {err:.3f} m')

    # --- PARED y VENTANA
    # La VENTANA en cada instante (se puede mover entre niveles y, con E4, en vuelo).
    ventanas = [(tv, m) for tv, m in datos[a.hoop_topic] if tv <= t[-1]]
    if ventanas:
        tv = np.array([x[0] for x in ventanas])
        cs = np.array([[m.pose.position.x, m.pose.position.y, m.pose.position.z]
                       for _, m in ventanas])
        ns = np.array([normal_del_aro((m.pose.orientation.x, m.pose.orientation.y,
                                       m.pose.orientation.z, m.pose.orientation.w),
                                      a.hoop_normal_axis) for _, m in ventanas])
        k_v = np.clip(np.searchsorted(tv, t, side='right') - 1, 0, len(tv) - 1)
        c_t, n_t = cs[k_v], ns[k_v]
        # Entre dos muestras, ¿se movió la pared? (si se movió, un cambio de lado no es un cruce)
        pared_quieta = np.concatenate([np.linalg.norm(np.diff(c_t, axis=0), axis=1) < 1e-4, [True]])
        despeje = a.wall_thickness / 2 + a.wall_distance
        r_util = a.hoop_radius - a.r_dron
        peor_pared, peor_ventana, malos = math.inf, 0.0, []
        for d in drones:
            rel = xyz[d] - c_t
            dist = np.einsum('ij,ij->i', rel, n_t)
            radial = np.linalg.norm(rel - dist[:, None] * n_t, axis=1)
            cerca = np.abs(dist) < despeje
            dentro = radial <= r_util
            if np.any(cerca & ~dentro & vuelo):
                k = int(np.argmax(cerca & ~dentro & vuelo))
                malos.append(f'{d} a {abs(dist[k]):.2f} m de la PARED fuera de la VENTANA')
            afuera = vuelo & ~dentro
            if afuera.any():
                peor_pared = min(peor_pared, float(np.min(np.abs(dist[afuera]))))
            cambios = np.where((np.diff(np.sign(dist)) != 0) & pared_quieta[:-1])[0]
            for k in cambios:
                peor_ventana = max(peor_ventana, float(radial[k]))
                if radial[k] > r_util:
                    malos.append(f'{d} cruzó la PARED a {radial[k]:.2f} m del centro')
        movida = float(np.max(np.linalg.norm(cs - cs[0], axis=1))) if len(cs) else 0.0
        rep.chequear(f'Distancia a la PARED fuera de la VENTANA ({despeje:.2f} m)',
                     peor_pared >= despeje - a.tol and not any('PARED fuera' in x for x in malos),
                     f'mínima {peor_pared:.3f} m' +
                     (f' (la VENTANA se movió hasta {movida:.2f} m)' if movida > 0.01 else ''))
        rep.chequear('Cruce solo por la VENTANA', not any('cruzó' in x for x in malos),
                     f'máxima distancia al centro al cruzar: {peor_ventana:.3f} m '
                     f'(radio útil {r_util:.2f} m)')
    else:
        rep.chequear('PARED y VENTANA', False, f'no hay {a.hoop_topic} en el bag')

    # --- formación y distancias entre CF
    if len(drones) > 1:
        pares = list(itertools.combinations(drones, 2))
        dist = {p: np.linalg.norm(xyz[p[0]] - xyz[p[1]], axis=1) for p in pares}
        m = np.isin(est, EN_FORMACION)
        if m.any():
            dmin = min(float(dist[p][m].min()) for p in pares)
            dmax = max(float(dist[p][m].max()) for p in pares)
            rep.chequear(f'Formación entre {a.form_min} y {a.form_max} m',
                         dmin >= a.form_min - a.tol and dmax <= a.form_max + a.tol,
                         f'{dmin:.3f}-{dmax:.3f} m durante {", ".join(EN_FORMACION)}')
        dglobal = min(float(dist[p][vuelo].min()) for p in pares) if vuelo.any() else math.inf
        rep.chequear(f'Nunca a menos de {a.min_distance} m entre CF', dglobal >= a.min_distance,
                     f'mínima {dglobal:.3f} m')
        debajo = None
        for k in range(len(t) - 1):
            if vuelo[k]:
                ini = {d: xyz[d][k] for d in drones}
                fin = {d: xyz[d][k + 1] for d in drones}
                debajo = debajo_de_otro(ini, fin, a.downwash_radius, muestras=2)
                if debajo:
                    break
        rep.chequear('Nadie vuela debajo de otro', not debajo,
                     'nunca' if not debajo else f'{debajo[0]} debajo de {debajo[1]}')

    print()
    fallas = rep.imprimir()
    seguimiento(a, drones, xyz, t, est)
    return 1 if fallas else 0


def seguimiento(a, drones, xyz, t, est):
    """Informativo: distancia entre la pose real y el setpoint de cmd_full_state."""
    topicos = {d: a.cmd_topic.format(name=d) for d in drones}
    datos, _ = leer_bag(a.bag, list(topicos.values()))
    if not any(datos[x] for x in topicos.values()):
        return
    print()
    print('Error de seguimiento (pose real - setpoint de cmd_full_state), informativo:')
    for d in drones:
        sp = [(ts, np.array([m.pose.position.x, m.pose.position.y, m.pose.position.z]))
              for ts, m in datos[topicos[d]]]
        if len(sp) < 2:
            continue
        ts = np.array([x[0] for x in sp])
        sps = np.array([x[1] for x in sp])
        # Solo mientras llegan setpoints (sin huecos de más de 0,2 s).
        k = np.clip(np.searchsorted(ts, t), 1, len(ts) - 1)
        activo = (t >= ts[0]) & (t <= ts[-1]) & (np.minimum(np.abs(t - ts[k - 1]),
                                                             np.abs(ts[k] - t)) < 0.2)
        ref = np.stack([np.interp(t, ts, sps[:, j]) for j in range(3)], axis=1)
        err = np.linalg.norm(xyz[d] - ref, axis=1)
        if not activo.any():
            continue
        e = err[activo]
        cruce = activo & (est == 'CRUZAR')
        txt = f'  {d}: medio {e.mean() * 100:.1f} cm, RMS {np.sqrt((e ** 2).mean()) * 100:.1f} cm, '
        txt += f'máximo {e.max() * 100:.1f} cm'
        if cruce.any():
            txt += f'; durante CRUZAR máximo {err[cruce].max() * 100:.1f} cm'
        print(txt)


if __name__ == '__main__':
    sys.exit(main())
