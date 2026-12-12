"""Valida una corrida contra los requisitos de la consigna, a partir de un rosbag.

    ros2 run hoop_mission validate_requirements <carpeta_del_bag> [--goal X Y Z] [--hoop-radius R] ...

El bag tiene que tener la pose de cada CF (`--pose-topic`, por defecto /vrpn_mocap/{name}/pose), la
VENTANA (`--hoop-topic`), /mission/state y /mission/emergency. Por ejemplo:
    ros2 bag record -o corrida /vrpn_mocap/cf1/pose /vrpn_mocap/cf2/pose /vrpn_mocap/cf3/pose \\
        /vrpn_mocap/ventana1/pose /mission/state /mission/active_drones /mission/emergency
Los bags de antes del 06/12 tienen /mision/estado, /mision/activos, /mision/emergencia y
/escenario/objetivo (nombres viejos): también se leen.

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
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from hoop_mission.geometry import hoop_normal
from hoop_mission.planner import Params, below_another
from hoop_mission.shared import (ACTIVE_DRONES_TOPIC, FORMATION_STATES, GEOFENCE_TOPIC,
                                 OLD_FORMATION_STATES,
                                 STATE_TOPIC, hoop_topic_variants, state_name)

EMERGENCY_TOPIC = '/mission/emergency'
# Nombres de esos tópicos en los bags de antes del 06/12.
OLD_STATE_TOPIC = '/mision/estado'
OLD_ACTIVE_DRONES_TOPIC = '/mision/activos'
OLD_EMERGENCY_TOPIC = '/mision/emergencia'
OLD_GOAL_TOPIC = '/escenario/objetivo'

# Estados de la misión en los que nadie vuela.
# Estados que cierran un nivel y cuánto se sigue mirando después de ellos [s].
LEVEL_END = ('FIN', 'ENTRE_NIVELES')
LEVEL_END_MARGIN = 1.0
GROUNDED_STATES = ('ESPERANDO_DATOS', 'PLAN_INVALIDO', 'LISTO', 'ARMAR_MOTORES', 'ARMAR', 'FIN', 'ENTRE_NIVELES', '')


# ------------------------------------------------------------------ utilidades

def read_bag(folder, topics):
    """Devuelve ({tópico: [(t, mensaje)]}, {tópico: tipo}) usando el tiempo de grabación."""
    storage = 'mcap' if glob.glob(os.path.join(folder, '*.mcap')) else 'sqlite3'
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=folder, storage_id=storage),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    classes = {name: get_message(types[name]) for name in topics if name in types}
    data = {name: [] for name in topics}
    while reader.has_next():
        name, raw, t = reader.read_next()
        if name in classes:
            data[name].append((t * 1e-9, deserialize_message(raw, classes[name])))
    return data, types


def interpolate(samples, times):
    """samples: [(t, xyz)] -> posiciones en `times` (interpolación lineal)."""
    t = np.array([s[0] for s in samples])
    xyz = np.array([s[1] for s in samples])
    return np.stack([np.interp(times, t, xyz[:, k]) for k in range(3)], axis=1)


class Report:
    """La tabla de resultados: una fila por requisito."""

    def __init__(self):
        self.rows = []

    def check(self, name, ok, detail):
        self.rows.append((name, bool(ok), detail))

    def print(self):
        """Imprime la tabla y devuelve cuántos requisitos fallaron."""
        width = max(len(row[0]) for row in self.rows)
        for name, ok, detail in self.rows:
            print(f'  [{"OK" if ok else "FALLA"}] {name.ljust(width)}  {detail}')
        failures = sum(1 for row in self.rows if not row[1])
        print()
        print('Todos los requisitos se cumplen.' if not failures else
              f'{failures} requisito(s) NO se cumplen.')
        return failures


# ------------------------------------------------------------------ entrada

def parse_args(argv):
    params = Params()
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('bag')
    ap.add_argument('--drones', default='', help='por defecto, los que aparecen en el bag')
    ap.add_argument('--pose-topic', default='/vrpn_mocap/{name}/pose')
    ap.add_argument('--hoop-topic', default='/vrpn_mocap/ventana1/pose')
    ap.add_argument('--poses-array-topic', default='/poses',
                    help='respaldo: si en el bag faltan las poses de un dron o la VENTANA, '
                         'se toman de este NamedPoseArray (vacío = sin respaldo)')
    ap.add_argument('--hoop-normal-axis', default='x')
    ap.add_argument('--hoop-radius', type=float, default=0.3)
    ap.add_argument('--goal', type=float, nargs=3, default=[0.0, 1.5, 1.0])
    ap.add_argument('--goal-topic', default='/virtual_scene/goal',
                    help='si está en el bag, el OBJETIVO se toma de ahí (si no, --goal)')
    ap.add_argument('--goal-reference', default=params.goal_reference)
    ap.add_argument('--geofence-min', type=float, nargs=3, default=list(params.geofence_min))
    ap.add_argument('--geofence-max', type=float, nargs=3, default=list(params.geofence_max))
    ap.add_argument('--flight-height', type=float, default=params.flight_height)
    ap.add_argument('--z-min', type=float, default=params.min_flight_z)
    ap.add_argument('--t-goal', type=float, default=params.t_goal)
    ap.add_argument('--wall-thickness', type=float, default=params.wall_thickness)
    ap.add_argument('--wall-distance', type=float, default=params.wall_distance)
    ap.add_argument('--drone-radius', type=float, default=params.drone_radius)
    ap.add_argument('--form-min', type=float, default=params.form_dist_min)
    ap.add_argument('--form-max', type=float, default=params.form_dist_max)
    ap.add_argument('--min-distance', type=float, default=0.15)
    ap.add_argument('--downwash-radius', type=float, default=params.downwash_radius)
    ap.add_argument('--cmd-topic', default='/{name}/cmd_full_state')
    ap.add_argument('--tol', type=float, default=0.02,
                    help='tolerancia de posición [m] (subirla con drones reales)')
    return ap.parse_args(argv)


def find_drones(args, types):
    """Los drones que la misión dice que vuelan (ACTIVE_DRONES_TOPIC, lo publica el
    mission_manager). No alcanza con buscar cf1, cf2 y cf3: en el lab el OptiTrack ve a los tres
    aunque vuele uno. Si el bag no lo tiene, los que tengan pose en el bag (sin la VENTANA)."""
    if args.drones:
        return [d.strip() for d in args.drones.split(',')]
    active, _ = read_bag(args.bag, [ACTIVE_DRONES_TOPIC, OLD_ACTIVE_DRONES_TOPIC])
    drones = []
    for _, m in active[ACTIVE_DRONES_TOPIC] or active[OLD_ACTIVE_DRONES_TOPIC]:
        drones += [d for d in m.data.split(',') if d and d not in drones]
    if not drones:
        prefix, suffix = args.pose_topic.split('{name}')
        drones = sorted(n[len(prefix):len(n) - len(suffix)] for n in types
                        if n.startswith(prefix) and n.endswith(suffix) and n != args.hoop_topic)
    return drones


def use_poses_array(args, types, drones, pose_topics, data):
    """Completa con `--poses-array-topic` (/poses) las poses que faltan en el bag.

    Un NamedPose tiene `.pose` como un PoseStamped, así que se usa tal cual.
    """
    missing = [d for d in drones if not data[pose_topics[d]]]
    hoop_topics = hoop_topic_variants(args.hoop_topic)
    hoop_name = hoop_topics[0].split('/')[-2].lower() if len(hoop_topics) > 1 else None
    need_hoop = not data[args.hoop_topic] and hoop_name
    if not args.poses_array_topic or args.poses_array_topic not in types or \
            not (missing or need_hoop):
        return
    array, _ = read_bag(args.bag, [args.poses_array_topic])
    by_name = {}
    for t, msg in array[args.poses_array_topic]:
        for named in msg.poses:
            by_name.setdefault(named.name.lower(), []).append((t, named))
    used = []
    for d in missing:
        if by_name.get(d.lower()):
            data[pose_topics[d]] = by_name[d.lower()]
            used.append(d)
    if need_hoop and by_name.get(hoop_name):
        data[args.hoop_topic] = by_name[hoop_name]
        used.append('VENTANA')
    if used:
        print(f'Tomado de {args.poses_array_topic}: {", ".join(used)}')


def split_levels(states):
    """[(número, total, drones, t_inicio)] según el texto del estado ('[nivel 2/3: cf1,cf2]')."""
    levels = []
    for t0, text in states:
        m = re.search(r'\[nivel (\d+)/(\d+): ([^\]]+)\]', text)
        if m and (not levels or levels[-1][0] != int(m.group(1))):
            levels.append((int(m.group(1)), int(m.group(2)), m.group(3).split(','), t0))
    return levels


def main(argv=None):
    args = parse_args(argv)
    _, types = read_bag(args.bag, [])
    # La VENTANA con cualquiera de sus nombres (ventana1 / Ventana1): la primera que esté en el bag.
    args.hoop_topic = next((t for t in hoop_topic_variants(args.hoop_topic) if t in types),
                           args.hoop_topic)
    drones = find_drones(args, types)
    pose_topics = {d: args.pose_topic.format(name=d) for d in drones}
    data, _ = read_bag(args.bag, list(pose_topics.values()) +
                       [args.hoop_topic, STATE_TOPIC, OLD_STATE_TOPIC, EMERGENCY_TOPIC,
                        OLD_EMERGENCY_TOPIC, args.goal_topic, OLD_GOAL_TOPIC, GEOFENCE_TOPIC])
    if data[GEOFENCE_TOPIC]:  # la misión armó el ENTORNO desde los pads: se valida contra ese
        box = list(data[GEOFENCE_TOPIC][-1][1].data)
        args.geofence_min, args.geofence_max = box[:3], box[3:6]
        print(f'ENTORNO de la misión ({GEOFENCE_TOPIC}): {box[:3]} a {box[3:6]}')
    print(f'Bag: {args.bag}')
    print(f'Drones: {", ".join(drones)}')
    use_poses_array(args, types, drones, pose_topics, data)
    if not drones or any(not data[pose_topics[d]] for d in drones):
        print('Faltan poses de los drones en el bag.')
        return 1

    poses = {d: [(t, np.array([m.pose.position.x, m.pose.position.y, m.pose.position.z]))
                 for t, m in data[pose_topics[d]]] for d in drones}
    states = [(t, m.data) for t, m in data[STATE_TOPIC] or data[OLD_STATE_TOPIC]]
    emergencies = [(t, m.data) for t, m in data[EMERGENCY_TOPIC] or data[OLD_EMERGENCY_TOPIC]]

    # Secuencia de niveles: cada nivel se valida por separado, con sus drones y su tramo.
    levels = split_levels(states)
    if not levels:
        return Run(args, drones, poses, states, emergencies, data).validate()
    failures = 0
    for idx, (number, total, active, t0) in enumerate(levels):
        t1 = levels[idx + 1][3] if idx + 1 < len(levels) else math.inf
        # El nivel termina un poco después de su FIN o ENTRE_NIVELES: lo que sigue es gente
        # moviendo drones con la mano (10/12: levantados a 1,2 m después del FIN).
        t_end = next((t for t, text in states if t0 <= t < t1 and state_name(text) in LEVEL_END),
                     None)
        if t_end is not None:
            t1 = min(t1, t_end + LEVEL_END_MARGIN)

        def in_level(items, t0=t0, t1=t1):
            return [x for x in items if t0 <= x[0] < t1]
        print()
        print(f'=== Nivel {number}/{total}: {", ".join(active)} ===')
        failures += Run(args, active, {d: in_level(poses[d]) for d in active},
                        in_level(states), in_level(emergencies), data).validate()
    return 1 if failures else 0


# ------------------------------------------------------------------ una corrida (un nivel)

class Run:
    """Los datos de una misión (un nivel) puestos en una línea de tiempo común, y los chequeos."""

    def __init__(self, args, drones, poses, states, emergencies, data):
        self.args, self.drones, self.data = args, drones, data
        self.states = [(t, state_name(text)) for t, text in states]
        self.emergencies = [text for _, text in emergencies]
        # Línea de tiempo común (la del primer dron) y estado en cada instante.
        self.t = np.array([x[0] for x in poses[drones[0]]])
        self.xyz = {d: interpolate(poses[d], self.t) for d in drones}
        self.state_at = np.array([''] * len(self.t), dtype=object)
        for (t0, name), (t1, _) in zip(self.states, self.states[1:] + [(math.inf, '')]):
            self.state_at[(self.t >= t0) & (self.t < t1)] = name
        self.origins = {d: self.xyz[d][0] for d in drones}
        self.flying = ~np.isin(self.state_at, GROUNDED_STATES)
        self.report = Report()

    def interval(self, name, which=0):
        """(inicio, fin) de la vez número `which` que la misión estuvo en el estado `name`."""
        intervals = [(t0, t1) for (t0, n), (t1, _) in
                     zip(self.states, self.states[1:] + [(self.t[-1], '')]) if n == name]
        return intervals[which] if len(intervals) > which else None

    def validate(self):
        """Revisa todo: devuelve 1 si falla algún requisito."""
        self.check_end_and_emergency()
        self.check_environment_and_height()
        self.check_stages()
        self.check_wall_and_hoop()
        if len(self.drones) > 1:
            self.check_formation_and_distances()
        print()
        failures = self.report.print()
        self.print_tracking_error()
        return 1 if failures else 0

    # ------------------------------------------------------------ chequeos

    def check_end_and_emergency(self):
        names = [n for _, n in self.states]
        complete = 'FIN' in names or 'ENTRE_NIVELES' in names
        self.report.check('Misión completa', complete,
                          'terminó' if complete else f'último estado: {names[-1:]}')
        self.report.check('Sin parada de emergencia', not self.emergencies,
                          'ninguna' if not self.emergencies else '; '.join(self.emergencies))

    def check_environment_and_height(self):
        a, t, xyz = self.args, self.t, self.xyz
        low, high = np.array(a.geofence_min), np.array(a.geofence_max)
        low[2] -= a.tol  # apoyado en el piso, el mocap puede dar z apenas negativo
        outside = [(d, xyz[d][k]) for d in self.drones for k in range(len(t))
                   if np.any(xyz[d][k] < low - 1e-9) or np.any(xyz[d][k] > high + 1e-9)]
        self.report.check('Dentro del ENTORNO', not outside,
                          'siempre' if not outside else
                          f'{outside[0][0]} en {np.round(outside[0][1], 2)}')
        cruise = self.flying & ~np.isin(self.state_at, ('DESPEGAR', 'ATERRIZAR'))
        if self.interval('ESTABILIZAR'):  # mientras termina de subir, todavía es despegue
            t0, t1 = self.interval('ESTABILIZAR')
            cruise &= ~((t >= t0) & (t < t1))
        z_min = min(float(xyz[d][cruise, 2].min()) for d in self.drones) if cruise.any() \
            else math.nan
        self.report.check(f'Altura mínima {a.z_min} m en vuelo', z_min >= a.z_min - a.tol,
                          f'mínima {z_min:.3f} m (fuera del despegue y el aterrizaje)')

    def check_stages(self):
        """Despegue, 2 s en el OBJETIVO, vuelta y aterrizaje."""
        a, t, xyz, origins = self.args, self.t, self.xyz, self.origins
        # "Alcanzar 0,5 m antes de avanzar": se mide justo antes de que empiece a moverse
        # (al final de ESTABILIZAR, o del despegue si no hay ese paso).
        it = self.interval('ESTABILIZAR') or self.interval('DESPEGAR')
        if it:
            k = np.searchsorted(t, it[1]) - 1
            err = max(abs(xyz[d][k, 2] - (origins[d][2] + a.flight_height)) +
                      np.linalg.norm(xyz[d][k, :2] - origins[d][:2]) for d in self.drones)
            self.report.check(f'Despegue a {a.flight_height} m sobre el ORIGEN', err <= a.tol,
                              f'error máximo al terminar el despegue: {err:.3f} m')
        self._check_goal_hover()
        it = self.interval('ATERRIZAR')
        if it:
            k = np.searchsorted(t, it[0])
            err = max(np.linalg.norm(xyz[d][k] - (origins[d] + [0, 0, a.flight_height]))
                      for d in self.drones)
            self.report.check(f'Vuelta a {a.flight_height} m sobre el ORIGEN', err <= a.tol,
                              f'error máximo al empezar el aterrizaje: {err:.3f} m')
        err = max(np.linalg.norm(xyz[d][-1] - origins[d]) for d in self.drones)
        self.report.check('Aterrizaje en el ORIGEN', err <= a.tol, f'error máximo: {err:.3f} m')

    def _check_goal_hover(self):
        """Los 2 s en el OBJETIVO: que duren, cerca del OBJETIVO y quietos."""
        a, t, xyz = self.args, self.t, self.xyz
        it = self.interval('HOVER_OBJETIVO')
        if not it:
            self.report.check(f'{a.t_goal} s en el OBJETIVO', False, 'no hubo HOVER_OBJETIVO')
            return
        # OBJETIVO: el último publicado antes del HOVER (si está en el bag), si no --goal.
        goal = np.array(a.goal, dtype=float)
        goals = self.data.get(a.goal_topic) or self.data.get(OLD_GOAL_TOPIC)
        if goals:
            before = [m for tg, m in goals if tg <= it[0]]
            if before:
                gp = before[-1].pose.position
                goal = np.array([gp.x, gp.y, gp.z])
        m = (t >= it[0]) & (t < it[1])
        duration = it[1] - it[0]
        center = np.mean([xyz[d][m] for d in self.drones], axis=0)
        if a.goal_reference == 'leader':
            closest = np.min([np.linalg.norm(xyz[d][m] - goal, axis=1) for d in self.drones],
                             axis=0)
            err = float(np.max(closest))
        else:
            err = float(np.max(np.linalg.norm(center - goal, axis=1)))
        moved = max(float(np.max(np.linalg.norm(xyz[d][m] - xyz[d][m].mean(axis=0), axis=1)))
                    for d in self.drones)
        self.report.check(f'{a.t_goal} s en el OBJETIVO',
                          duration >= a.t_goal - 0.05 and err <= a.tol and moved <= a.tol,
                          f'{duration:.2f} s, a {err:.3f} m del OBJETIVO, se movió {moved:.3f} m')

    def check_wall_and_hoop(self):
        """Distancia a la PARED fuera de la VENTANA y que solo se cruce por la VENTANA."""
        a, t, xyz = self.args, self.t, self.xyz
        # La VENTANA en cada instante (se puede mover entre niveles y en vuelo).
        hoops = [(th, m) for th, m in self.data[a.hoop_topic] if th <= t[-1]]
        if not hoops:
            self.report.check('PARED y VENTANA', False, f'no hay {a.hoop_topic} en el bag')
            return
        t_hoop = np.array([x[0] for x in hoops])
        centers = np.array([[m.pose.position.x, m.pose.position.y, m.pose.position.z]
                            for _, m in hoops])
        normals = np.array([hoop_normal((m.pose.orientation.x, m.pose.orientation.y,
                                         m.pose.orientation.z, m.pose.orientation.w),
                                        a.hoop_normal_axis) for _, m in hoops])
        k_hoop = np.clip(np.searchsorted(t_hoop, t, side='right') - 1, 0, len(t_hoop) - 1)
        c_t, n_t = centers[k_hoop], normals[k_hoop]
        # Entre dos muestras, ¿se movió la pared? (si se movió, un cambio de lado no es un cruce)
        wall_still = np.concatenate([np.linalg.norm(np.diff(c_t, axis=0), axis=1) < 1e-4, [True]])
        clearance = a.wall_thickness / 2 + a.wall_distance
        usable_radius = a.hoop_radius - a.drone_radius
        closest_wall, widest_crossing, bad = math.inf, 0.0, []
        for d in self.drones:
            rel = xyz[d] - c_t
            dist = np.einsum('ij,ij->i', rel, n_t)
            radial = np.linalg.norm(rel - dist[:, None] * n_t, axis=1)
            near = np.abs(dist) < clearance
            inside = radial <= usable_radius
            if np.any(near & ~inside & self.flying):
                k = int(np.argmax(near & ~inside & self.flying))
                bad.append(f'{d} a {abs(dist[k]):.2f} m de la PARED fuera de la VENTANA')
            out_of_hoop = self.flying & ~inside
            if out_of_hoop.any():
                closest_wall = min(closest_wall, float(np.min(np.abs(dist[out_of_hoop]))))
            side_changes = np.where((np.diff(np.sign(dist)) != 0) & wall_still[:-1])[0]
            for k in side_changes:
                widest_crossing = max(widest_crossing, float(radial[k]))
                if radial[k] > usable_radius:
                    bad.append(f'{d} cruzó la PARED a {radial[k]:.2f} m del centro')
        moved = float(np.max(np.linalg.norm(centers - centers[0], axis=1))) if len(centers) \
            else 0.0
        self.report.check(f'Distancia a la PARED fuera de la VENTANA ({clearance:.2f} m)',
                          closest_wall >= clearance - a.tol and
                          not any('PARED fuera' in x for x in bad),
                          f'mínima {closest_wall:.3f} m' +
                          (f' (la VENTANA se movió hasta {moved:.2f} m)' if moved > 0.01 else ''))
        self.report.check('Cruce solo por la VENTANA', not any('cruzó' in x for x in bad),
                          f'máxima distancia al centro al cruzar: {widest_crossing:.3f} m '
                          f'(radio útil {usable_radius:.2f} m)')

    def check_formation_and_distances(self):
        """Formación entre 0,25 y 0,30 m, nunca a menos de 0,15 m, nadie debajo de otro."""
        a, xyz = self.args, self.xyz
        pairs = list(itertools.combinations(self.drones, 2))
        dist = {p: np.linalg.norm(xyz[p[0]] - xyz[p[1]], axis=1) for p in pairs}
        m = np.isin(self.state_at, FORMATION_STATES + OLD_FORMATION_STATES)
        if m.any():
            names = [n for n in FORMATION_STATES + OLD_FORMATION_STATES
                     if np.isin(self.state_at, [n]).any()]
            d_min = min(float(dist[p][m].min()) for p in pairs)
            d_max = max(float(dist[p][m].max()) for p in pairs)
            # Sin --tol: la tolerancia es para el error al llegar a un punto; el rango de la
            # formación es el de la consigna.
            self.report.check(f'Formación entre {a.form_min} y {a.form_max} m',
                              d_min >= a.form_min - 1e-3 and d_max <= a.form_max + 1e-3,
                              f'{d_min:.3f}-{d_max:.3f} m durante {", ".join(names)}')
        overall_min = min(float(dist[p][self.flying].min()) for p in pairs) \
            if self.flying.any() else math.inf
        self.report.check(f'Nunca a menos de {a.min_distance} m entre CF',
                          overall_min >= a.min_distance, f'mínima {overall_min:.3f} m')
        below = None
        for k in range(len(self.t) - 1):
            if self.flying[k]:
                begin = {d: xyz[d][k] for d in self.drones}
                end = {d: xyz[d][k + 1] for d in self.drones}
                below = below_another(begin, end, a.downwash_radius, samples=2)
                if below:
                    break
        self.report.check('Nadie vuela debajo de otro', not below,
                          'nunca' if not below else f'{below[0]} debajo de {below[1]}')

    # ------------------------------------------------------------ informativo

    def print_tracking_error(self):
        """Informativo: distancia entre la pose real y el setpoint de cmd_full_state."""
        a, t = self.args, self.t
        cmd_topics = {d: a.cmd_topic.format(name=d) for d in self.drones}
        data, _ = read_bag(a.bag, list(cmd_topics.values()))
        if not any(data[x] for x in cmd_topics.values()):
            return
        print()
        print('Error de seguimiento (pose real - setpoint de cmd_full_state), informativo:')
        for d in self.drones:
            setpoints = [(ts, np.array([m.pose.position.x, m.pose.position.y, m.pose.position.z]))
                         for ts, m in data[cmd_topics[d]]]
            if len(setpoints) < 2:
                continue
            ts = np.array([x[0] for x in setpoints])
            sps = np.array([x[1] for x in setpoints])
            # Solo mientras llegan setpoints (sin huecos de más de 0,2 s).
            k = np.clip(np.searchsorted(ts, t), 1, len(ts) - 1)
            active = (t >= ts[0]) & (t <= ts[-1]) & (np.minimum(np.abs(t - ts[k - 1]),
                                                                np.abs(ts[k] - t)) < 0.2)
            reference = np.stack([np.interp(t, ts, sps[:, j]) for j in range(3)], axis=1)
            err = np.linalg.norm(self.xyz[d] - reference, axis=1)
            if not active.any():
                continue
            e = err[active]
            crossing = active & (self.state_at == 'CRUZAR')
            text = (f'  {d}: medio {e.mean() * 100:.1f} cm, '
                    f'RMS {np.sqrt((e ** 2).mean()) * 100:.1f} cm, máximo {e.max() * 100:.1f} cm')
            if crossing.any():
                text += f'; durante CRUZAR máximo {err[crossing].max() * 100:.1f} cm'
            print(text)


if __name__ == '__main__':
    sys.exit(main())
