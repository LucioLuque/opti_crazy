"""Planifica la misión y la ejecuta: el "seguidor de trayectorias".

Antes de despegar:
  - espera a tener la pose de todos los drones y la de la VENTANA;
  - planifica con el ORIGEN de cada dron (donde está en el piso) y publica el plan en RViz;
  - mientras no arranque, replanifica si algo cambia (por ejemplo, si se mueve la VENTANA).
Arranca con `ros2 service call /mission/start std_srvs/srv/Trigger` (o solo, con autostart).

VENTANA y OBJETIVO que cambian en vuelo, si `replan` está activo:
  - al terminar cada paso, si la VENTANA se movió (más de `hoop_move_tol` o `hoop_yaw_tol_deg`)
    y todavía hay que cruzarla, o si cambió el OBJETIVO y todavía no se llegó, se replanifica
    desde donde están (Planner.replan);
  - antes de cruzar (ESPERAR_ARO_QUIETO) se espera a que la VENTANA esté quieta
    `hoop_still_time` segundos; si quedó en otro lugar, se replanifica; durante el cruce no se
    toca nada;
  - si no hay plan seguro, los drones esperan quietos en el aire (ESPERANDO_PLAN) y se vuelve
    a intentar cada `replan_retry` segundos (si la VENTANA vuelve, se sigue con el plan viejo).

Secuencia de niveles: con `levels` (por ejemplo ['cf1', 'cf2,cf3',
'cf1,cf2,cf3']) se hacen los niveles uno detrás del otro: cuando aterrizan los de un nivel se
espera `level_pause` segundos (ahí pueden mover la VENTANA), se vuelve a planificar con lo que
haya en ese momento y arranca el siguiente nivel, solo o con /mission/start
(`wait_start_between_levels`). Los drones que no vuelan en un nivel quedan apoyados.
Cada paso del plan se ejecuta así:
  - ARMAR_MOTORES (si `arm_before_takeoff`, activado por defecto): antes de despegar se arma cada dron
    del nivel con el servicio `arm` y se espera `arm_delay` segundos. En el lab hace falta; en la
    simulación el servicio lo ofrece sim_server y no hace nada.
  - DESPEGAR y ATERRIZAR: con los comandos de alto nivel `takeoff` y `land`.
  - Tramos y esperas, según `follower_mode`:
      full_state: se muestrea el tramo (posición, velocidad y aceleración del polinomio de
                  grado 7) a `stream_rate` Hz y se manda con cmd_full_state. Es el modo principal.
      go_to:      una orden go_to por tramo; el dron calcula la curva solo. Respaldo por si la
                  radio del lab no aguanta el streaming.
El camino no se corrige según la pose (lazo abierto), salvo el corrimiento fijo de cada dron si
`offset_correction` está activo (ver offset.py): se mide con los drones quietos y se suma a los
setpoints. La pose la vigila el nodo de seguridad; si publica una emergencia, este nodo deja de
mandar comandos en el acto.
"""
import math
from collections import deque

import numpy as np
import rclpy
import rclpy.duration
from rclpy.executors import ExternalShutdownException
from builtin_interfaces.msg import Duration
from crazyflie_interfaces.msg import FullState, Status
from crazyflie_interfaces.srv import Arm, GoTo, Land, NotifySetpointsStop, Takeoff
from geometry_msgs.msg import Point, PointStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import MarkerArray

from hoop_mission import shared, viz_markers
from hoop_mission.offset import OffsetCorrection
from hoop_mission.geometry import yaw_quaternion
from hoop_mission.planner import (WAIT_HOOP, GOTO, HOVER, LAND, TAKEOFF, Step, Plan,
                                  InvalidPlan, Planner, sample_step)


def duration_msg(seconds):
    """Segundos (float) -> builtin_interfaces/Duration, para los servicios de los drones."""
    sec = int(seconds)
    return Duration(sec=sec, nanosec=int((seconds - sec) * 1e9))


def seconds_since(node, t):
    return (node.get_clock().now() - t).nanoseconds * 1e-9


class MissionManager(Node):

    def __init__(self):
        super().__init__('mission_manager')
        shared.declare_mission_parameters(self)
        shared.declare_planner_parameters(self)
        self.declare_parameter('follower_mode', 'full_state')  # full_state | go_to
        self.declare_parameter('stream_rate', 25.0)            # [Hz]
        self.declare_parameter('step_slack', 0.5)              # margen tras takeoff/land/go_to [s]
        self.declare_parameter('pose_max_age', 0.5)            # pose vieja: no se planifica [s]
        # Cero de cada dron (dónde está apoyado): el promedio de pad_window segundos de poses, con
        # al menos pad_min_samples y quieto (desvío estándar menor que pad_max_std).
        self.declare_parameter('pad_window', 1.0)              # [s]
        self.declare_parameter('pad_min_samples', 20)
        self.declare_parameter('pad_max_std', 0.01)            # [m]
        self.declare_parameter('autostart', False)
        self.declare_parameter('autostart_delay', 3.0)         # [s] con el plan listo
        self.declare_parameter('levels', [''])                 # drones de cada nivel, ej. 'cf1,cf2'
        self.declare_parameter('level_pause', 5.0)             # [s] entre un nivel y el siguiente
        self.declare_parameter('wait_start_between_levels', False)
        self.declare_parameter('replan', True)                 # replanificar en vuelo
        self.declare_parameter('hoop_move_tol', 0.03)          # [m] la VENTANA "se movió"
        self.declare_parameter('hoop_yaw_tol_deg', 3.0)        # [°]
        self.declare_parameter('hoop_still_time', 1.0)         # [s] quieta antes de cruzar
        self.declare_parameter('replan_retry', 0.5)            # [s] reintento sin plan válido
        # Armar los drones del nivel antes de despegar (servicio /{name}/arm del lab).
        self.declare_parameter('arm_before_takeoff', True)
        self.declare_parameter('arm_delay', 1.0)               # [s] entre arm y takeoff
        # Yaw con el que vuelan todos [°]. El takeoff y el land del crazyswarm2 llevan el yaw a 0;
        # con otro valor, el dron gira al empezar los setpoints y otra vez al aterrizar.
        self.declare_parameter('flight_yaw_deg', 0.0)
        # Pausa entre el último setpoint y el notify_setpoints_stop del aterrizaje [s]. Si un
        # setpoint llega al dron después del notify, el firmware le vuelve a dar prioridad al
        # streaming, ignora el land y a los 2 s corta motores: el dron cae y queda bloqueado
        # ("free falling", "Locked, reboot required"; lab, 10/12).
        self.declare_parameter('land_notify_delay', 0.3)
        # Cuánto sigue valiendo el último setpoint después del notify [ms]: el dron se queda
        # quieto ahí hasta que llega el land. Con 100 ms, si el land tardaba más (cf2, 10/12: 0,3 s
        # por la radio), el firmware cortaba motores, el dron caía y el land lo levantaba de nuevo.
        self.declare_parameter('notify_remain_valid_ms', 1000)
        # Después de armar, cada dron tiene que decir "puede volar" en su /{name}/status antes del
        # takeoff. Si uno está bloqueado (p. ej. después de una caída) o el chequeo de motores
        # falló, no se despega: se avisa y se vuelve a LISTO. Si no llega el status, no se mira.
        self.declare_parameter('status_topic', '/{name}/status')
        self.declare_parameter('ready_timeout', 3.0)  # [s] máximo esperando el "puede volar"
        # Corrección del corrimiento fijo de cada dron con la pose (offset.py; solo full_state).
        self.declare_parameter('offset_correction', False)
        self.declare_parameter('offset_settle', 0.5)     # [s] desde que empieza el paso quieto
        self.declare_parameter('offset_window', 1.0)     # [s] promedio de la medición
        self.declare_parameter('offset_gain', 0.7)       # fracción del error que se corrige
        self.declare_parameter('offset_max', 0.06)       # [m] tope de la corrección
        self.declare_parameter('offset_ramp', 0.5)       # [s] en cuánto se aplica el cambio
        self.declare_parameter('offset_min_error', 0.015)  # [m] por debajo no se corrige
        self.declare_parameter('offset_decay', 10.0)     # [s] se apaga sola (integrador del dron)
        self.declare_parameter('offset_steps', ['ESTABILIZAR'])  # pasos quietos donde se mide

        # --- Niveles
        self.drones = list(shared.param_value(self, 'drones'))
        self.levels = [[d.strip() for d in level.split(',') if d.strip()]
                       for level in self.get_parameter('levels').value if level.strip()]
        if not self.levels:
            self.levels = [list(self.drones)]  # una sola misión con todos
        for level in self.levels:
            missing = set(level) - set(self.drones)
            if missing:
                raise ValueError(f'levels: {sorted(missing)} no están en drones {self.drones}')
        self.level = 0
        self.active_drones = self.levels[0]  # los drones que vuelan en el nivel actual

        # --- Estado de la misión
        self.state = ''              # nombre del estado (ESPERANDO_DATOS, LISTO, CRUZAR...)
        self._state_text = None      # el texto completo publicado (con el detalle)
        self.executing = False       # True desde /mission/start hasta el fin del nivel
        self._level_end_time = None
        self._ready_since = None     # desde cuándo está LISTO (para autostart)

        # --- Entradas
        self.poses = {}              # dron -> (PoseStamped, instante de llegada)
        self.pose_history = {}       # dron -> deque de (instante [s], posición), último pad_window
        self.pad_zero = {}           # dron -> cero medido (posición apoyado)
        self.hoop_pose = None
        self.hoop_history = []       # [(instante, centro, normal)] de los últimos segundos

        # --- Plan
        self.plan = None
        self.origins = None          # dron -> posición en el piso al planificar
        self.invalid_reasons = []    # motivos si el plan es inválido
        self._plan_inputs = None     # datos con los que se hizo el último plan (antes de volar)
        self.plan_hoop = None        # VENTANA con la que se hizo el plan actual
        self.plan_goal = None        # OBJETIVO con el que se hizo el plan actual
        self.goal_hover_done = False  # ya se cumplieron los 2 s en el OBJETIVO
        self._still_wait_logged = False

        # --- Ejecución
        self.mode = None             # follower_mode con el que se arrancó
        self.slack = 0.0
        self.step_index = -1         # paso actual (-1: todavía no empezó, por ejemplo en ARMAR_MOTORES)
        self.step_starts = []        # posición de cada dron al empezar cada paso
        self.step_start_time = None
        self._arm_end_time = None
        self._land_timer = None
        self.supervisor = {}         # dron -> (supervisor_info, instante) del último /status
        self.offsets = OffsetCorrection(
            self.drones, *(float(self.get_parameter(f'offset_{name}').value)
                           for name in ('settle', 'window', 'gain', 'max', 'ramp', 'min_error',
                                        'decay')),
            steps=list(self.get_parameter('offset_steps').value))
        for d in self.drones:
            self.create_subscription(Status, shared.topic(self, 'status_topic', d),
                                     lambda m, d=d: self._on_status(d, m), 10)

        self.mocap = shared.MocapInput(self, self.drones, on_drone=self._on_pose,
                                       on_hoop=lambda m, _source: self._on_hoop(m))
        self.create_subscription(String, shared.param_value(self, 'emergency_topic'),
                                 self._on_emergency, shared.QOS_LATCHED)

        self.pub_state = self.create_publisher(String, shared.STATE_TOPIC, shared.QOS_LATCHED)
        self.pub_geofence = self.create_publisher(Float64MultiArray, shared.GEOFENCE_TOPIC,
                                                  shared.QOS_LATCHED)
        self._geofence = None
        self.pub_pad_zero = {d: self.create_publisher(PointStamped,
                                                      shared.PAD_ZERO_TOPIC.format(name=d),
                                                      shared.QOS_LATCHED)
                             for d in self.drones}
        # Qué drones vuelan en el nivel actual (para safety: los demás están apoyados).
        self.pub_active_drones = self.create_publisher(String, shared.ACTIVE_DRONES_TOPIC,
                                                       shared.QOS_LATCHED)
        self.pub_plan = self.create_publisher(MarkerArray, '/mission/plan_markers',
                                              shared.QOS_LATCHED)
        self.pub_full_state = {
            d: self.create_publisher(FullState, shared.topic(self, 'cmd_full_state_topic', d), 10)
            for d in self.drones}
        prefix = {d: shared.topic(self, 'srv_prefix', d) for d in self.drones}
        self.drone_clients = {d: {'arm': self.create_client(Arm, prefix[d] + '/arm'),
                            'takeoff': self.create_client(Takeoff, prefix[d] + '/takeoff'),
                            'land': self.create_client(Land, prefix[d] + '/land'),
                            'go_to': self.create_client(GoTo, prefix[d] + '/go_to'),
                            'notify': self.create_client(NotifySetpointsStop,
                                                         prefix[d] + '/notify_setpoints_stop')}
                        for d in self.drones}
        self.goal = shared.Goal(self)
        self.create_service(Trigger, '/mission/start', self._on_start)

        self.create_timer(1.0 / self.get_parameter('stream_rate').value, self._tick)
        self.pub_active_drones.publish(String(data=','.join(self.active_drones)))
        self._set_state('ESPERANDO_DATOS')

    # ------------------------------------------------------------ entradas

    def _on_pose(self, drone, msg):
        now = self.get_clock().now()
        self.poses[drone] = (msg, now)
        t = now.nanoseconds * 1e-9
        history = self.pose_history.setdefault(drone, deque())
        history.append((t, shared.pose_to_np(msg.pose)))
        window = self.get_parameter('pad_window').value
        while history and history[0][0] < t - window:
            history.popleft()

    def _on_hoop(self, msg):
        self.hoop_pose = msg.pose
        now = self.get_clock().now()
        hoop = shared.hoop_from_pose(self, msg.pose)
        self.hoop_history.append((now, hoop.center, hoop.normal))
        while self.hoop_history and (now - self.hoop_history[0][0]).nanoseconds * 1e-9 > 5.0:
            self.hoop_history.pop(0)

    def _on_emergency(self, msg):
        if self.state != 'EMERGENCIA':
            self.get_logger().error(f'EMERGENCIA: {msg.data}. Deja de mandar comandos.')
            self._set_state('EMERGENCIA')

    def _on_start(self, request, response):
        if self.state != 'LISTO':
            response.success, response.message = False, f'no está LISTO (estado {self.state})'
            return response
        if not self._services_ready():
            response.success, response.message = False, 'faltan servicios de los drones'
            return response
        self._start_mission()
        response.success, response.message = True, 'misión en marcha'
        return response

    def _set_state(self, name, detail=''):
        """Cambia el estado y lo publica (texto: 'NOMBRE: detalle [nivel k/n: drones]')."""
        text = name + (f': {detail}' if detail else '')
        if len(self.levels) > 1:
            text += f' [nivel {self.level + 1}/{len(self.levels)}: {",".join(self.active_drones)}]'
        # Se compara el texto completo (con el detalle): `self.state` guarda solo el nombre.
        if text != self._state_text:
            self.state, self._state_text = name, text
            self.pub_state.publish(String(data=text))
            self.get_logger().info(f'[estado] {text}')

    # ------------------------------------------------------------ el ciclo (stream_rate Hz)

    def _tick(self):
        if self.state in ('EMERGENCIA', 'FIN'):
            return
        if self.state == 'ENTRE_NIVELES' and not self._tick_between_levels():
            return
        if self.executing:
            self._tick_flying()
        else:
            self._tick_on_ground()

    def _tick_between_levels(self):
        """Espera la pausa y pasa al siguiente nivel. Devuelve True cuando ya pasó."""
        if seconds_since(self, self._level_end_time) < self.get_parameter('level_pause').value:
            return False
        # Siguiente nivel: se planifica de nuevo con lo que haya ahora (la VENTANA se pudo haber
        # movido durante la pausa).
        self.level += 1
        self.active_drones = self.levels[self.level]
        self.pub_active_drones.publish(String(data=','.join(self.active_drones)))
        self.plan, self._plan_inputs = None, None
        self._set_state('ESPERANDO_DATOS')
        return True

    def _tick_on_ground(self):
        """Planifica (si cambió algo) y, con autostart o entre niveles, arranca solo."""
        self._plan_if_changed()
        if self.level == 0:
            start_alone = self.get_parameter('autostart').value
        else:
            start_alone = not self.get_parameter('wait_start_between_levels').value
        if self.state == 'LISTO' and start_alone and self._services_ready() and \
                seconds_since(self, self._ready_since) >= \
                self.get_parameter('autostart_delay').value:
            self._start_mission()

    def _tick_flying(self):
        """Manda los setpoints del paso actual y, cuando termina, pasa al siguiente."""
        if self.step_index < 0:  # ARMAR_MOTORES: todavía no empezó el primer paso
            now = self.get_clock().now()
            if now < self._arm_end_time:
                return
            waited = (now - self._arm_end_time).nanoseconds * 1e-9
            problems, unknown = self._not_ready_to_fly()
            if (problems or unknown) and waited < self.get_parameter('ready_timeout').value:
                return  # el status llega ~1 vez por segundo: se espera uno nuevo
            if problems:
                self._abort_start(problems)
                return
            self._advance()
            return
        step = self.plan.steps[self.step_index]
        t = seconds_since(self, self.step_start_time)
        if self.mode == 'full_state' and step.kind in (GOTO, HOVER, WAIT_HOOP):
            if self.get_parameter('offset_correction').value:
                self._measure_offsets(step, t)
            self._send_full_state(step, t)
        if step.kind == WAIT_HOOP:
            self._wait_for_hoop()
            return
        # Los comandos de alto nivel los ejecuta el dron: se espera un margen extra.
        high_level = step.kind in (TAKEOFF, LAND) or (step.kind == GOTO and self.mode == 'go_to')
        if t >= step.duration + (self.slack if high_level else 0.0):
            self._next_step()

    # ------------------------------------------------------------ antes de despegar

    def _poses_fresh(self):
        now = self.get_clock().now()
        max_age = self.get_parameter('pose_max_age').value
        return all(d in self.poses and (now - self.poses[d][1]).nanoseconds * 1e-9 <= max_age
                   for d in self.active_drones)

    def _plan_if_changed(self):
        if self.hoop_pose is None or not self._poses_fresh():
            self._set_state('ESPERANDO_DATOS')
            return
        if self.goal.is_missing():
            self._set_state('ESPERANDO_DATOS', f'falta el OBJETIVO ({self.goal.topic_name})')
            return
        origins = {d: shared.pose_to_np(self.poses[d][0].pose) for d in self.active_drones}
        if any(v[2] > shared.GROUND_Z_MAX for v in origins.values()):  # apoyados para planificar
            self._set_state('ESPERANDO_DATOS', 'algún dron no está en el piso')
            return
        origins, waiting = self._measure_pad_zero()
        if waiting:
            self._set_state('ESPERANDO_DATOS', waiting)
            return
        hoop = shared.hoop_from_pose(self, self.hoop_pose)
        self._update_geofence(origins, hoop)
        params = shared.read_planner_parameters(self)
        goal = self.goal.current()
        # Se replanifica solo si algo cambió más que la tolerancia: con el ruido del OptiTrack
        # las posiciones cambian un poco en cada lectura, y replanificar por eso no deja
        # que el plan quede estable (ni que arranque con autostart).
        inputs = (origins, hoop, np.asarray(goal, dtype=float), params)
        if self._plan_inputs is not None and self._similar_inputs(self._plan_inputs, inputs):
            return
        self._plan_inputs = inputs
        try:
            self.plan = Planner(params).plan_mission(origins, hoop, goal)
            self.origins, self.invalid_reasons = origins, []
            self.plan_hoop, self.plan_goal = hoop, np.array(goal, dtype=float)
            self._ready_since = self.get_clock().now()
            self._set_state('LISTO', f'{len(self.plan.steps)} pasos, {self.plan.duration:.0f} s')
        except InvalidPlan as e:
            self.plan, self.origins, self.invalid_reasons = None, origins, e.reasons
            self._set_state('PLAN_INVALIDO', ' | '.join(e.reasons[:3]))
        self._publish_plan(hoop)

    def _update_geofence(self, origins, hoop):
        """Con geofence_from_pads, arma el ENTORNO desde los pads de los drones y lo publica."""
        if not shared.param_value(self, 'geofence_from_pads'):
            return
        if self._geofence is None:  # el del yaml: de ahí salen los ejes que no se mueven
            self._geofence = (list(self.get_parameter('geofence_min').value),
                              list(self.get_parameter('geofence_max').value))
        # Todos los drones (también los que no vuelan en este nivel): así la caja es la misma
        # en los tres niveles.
        pads = [self.pad_zero[d] if d in self.pad_zero else
                origins[d] if d in origins else shared.pose_to_np(self.poses[d][0].pose)
                for d in self.drones if d in self.pad_zero or d in origins or d in self.poses]
        low, high = shared.geofence_from_pads(
            pads, hoop, float(shared.param_value(self, 'geofence_behind_pads')),
            [float(v) for v in shared.param_value(self, 'geofence_size')], *self._geofence)
        current = (list(self.get_parameter('geofence_min').value) +
                   list(self.get_parameter('geofence_max').value))
        # Con el ruido del OptiTrack la caja cambia décimas de milímetro en cada ciclo: se
        # actualiza solo si se movió más de 2 cm.
        if np.max(np.abs(np.array(current) - np.array(low + high))) < 0.02:
            return
        self.set_parameters([Parameter('geofence_min', value=low),
                             Parameter('geofence_max', value=high)])
        self.pub_geofence.publish(Float64MultiArray(data=low + high))
        self.get_logger().info(f'[entorno] x [{low[0]:.2f}, {high[0]:.2f}], '
                               f'y [{low[1]:.2f}, {high[1]:.2f}], z [{low[2]:.2f}, {high[2]:.2f}]')

    def _measure_pad_zero(self):
        """El cero de cada dron activo: promedio de sus poses del último pad_window.

        Devuelve ({dron: cero}, None), o (None, motivo) si todavía no se puede medir. Cada cero
        nuevo se publica en PAD_ZERO_TOPIC y se anota en el log.
        """
        min_samples = self.get_parameter('pad_min_samples').value
        max_std = self.get_parameter('pad_max_std').value
        zeros = {}
        for d in self.active_drones:
            samples = np.array([p for _, p in self.pose_history.get(d, ())])
            if len(samples) < min_samples:
                return None, f'midiendo el cero de {d}'
            spread = float(np.linalg.norm(samples.std(axis=0)))
            if spread > max_std:
                return None, (f'{d} se está moviendo ({spread * 100:.1f} cm): '
                              'espero para medir su cero')
            zeros[d] = samples.mean(axis=0)
        tol = self.get_parameter('hoop_move_tol').value
        for d, zero in zeros.items():
            if d in self.pad_zero and np.linalg.norm(self.pad_zero[d] - zero) <= tol:
                zeros[d] = self.pad_zero[d]  # el mismo de antes: no cambia con el ruido
                continue
            self.pad_zero[d] = zero
            msg = PointStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = shared.param_value(self, 'world_frame')
            msg.point = Point(x=float(zero[0]), y=float(zero[1]), z=float(zero[2]))
            self.pub_pad_zero[d].publish(msg)
            self.get_logger().info(f'[cero] {d}: ({zero[0]:.3f}, {zero[1]:.3f}, {zero[2]:.3f})')
        return zeros, None

    def _similar_inputs(self, a, b):
        """¿Mismos datos de planificación, salvo diferencias menores que la tolerancia?"""
        tol = self.get_parameter('hoop_move_tol').value
        tol_angle = np.radians(self.get_parameter('hoop_yaw_tol_deg').value)
        (origins1, hoop1, goal1, params1), (origins2, hoop2, goal2, params2) = a, b
        return (params1 == params2 and set(origins1) == set(origins2) and
                all(np.linalg.norm(origins1[d] - origins2[d]) <= tol for d in origins1) and
                np.linalg.norm(hoop1.center - hoop2.center) <= tol and
                np.arccos(np.clip(np.dot(hoop1.normal, hoop2.normal), -1, 1)) <= tol_angle and
                abs(hoop1.radius - hoop2.radius) < 1e-6 and np.linalg.norm(goal1 - goal2) <= tol)

    def _publish_plan(self, hoop, start=None):
        """Recorrido planeado de cada dron y, arriba de la VENTANA, 'Plan OK' o los motivos."""
        frame, stamp = shared.param_value(self, 'world_frame'), self.get_clock().now().to_msg()
        start = start if start is not None else (self.origins or {})
        markers = viz_markers.planned_paths(frame, stamp, self.drones, start, self.plan)
        above = hoop.center + np.array([0, 0, hoop.radius + 0.45])  # arriba del nombre de la VENTANA
        if self.plan is not None and not self.invalid_reasons:
            markers.append(viz_markers.text_marker(
                frame, stamp, 'plan_estado', above,
                f'Plan OK: {len(self.plan.steps)} pasos, {self.plan.duration:.0f} s',
                (0.3, 0.95, 0.3)))
        else:
            markers.append(viz_markers.text_marker(
                frame, stamp, 'plan_estado', above,
                'Plan inválido:\n' + '\n'.join(self.invalid_reasons[:3]), (1.0, 0.25, 0.25)))
        self.pub_plan.publish(MarkerArray(markers=markers))

    def _services_ready(self):
        mode = self.get_parameter('follower_mode').value
        required = ['takeoff', 'land'] + (['go_to'] if mode == 'go_to' else ['notify'])
        if self.get_parameter('arm_before_takeoff').value:
            required.append('arm')
        return all(self.drone_clients[d][s].service_is_ready()
                   for d in self.active_drones for s in required)

    # ------------------------------------------------------------ arranque

    def _start_mission(self):
        mode = self.get_parameter('follower_mode').value
        if mode not in ('full_state', 'go_to'):
            self.get_logger().error(f'follower_mode desconocido: {mode}')
            return
        if mode == 'go_to' and any(abs(s.rotation) > 1e-9 for s in self.plan.steps):
            # Un go_to va en línea recta: la formación no giraría y los drones se cruzarían.
            self.get_logger().error('La formación que gira (formation_spin_deg) necesita '
                                    'follower_mode:=full_state')
            return
        self.mode = mode
        self.slack = float(self.get_parameter('step_slack').value)
        self.offsets.reset()
        self._set_step_starts(self.plan, self.origins)
        self.step_index = -1
        self.executing = True
        self.goal_hover_done = False
        self.get_logger().info(f'Arranca la misión (seguidor en modo {mode}, '
                               f'drones {",".join(self.active_drones)})')
        if self.get_parameter('arm_before_takeoff').value:
            # Se arma cada dron del nivel y se espera arm_delay antes del takeoff (en _tick_flying).
            for d in self.active_drones:
                self._call(d, 'arm', Arm.Request(arm=True))
            wait = float(self.get_parameter('arm_delay').value)
            self._arm_end_time = self.get_clock().now() + rclpy.duration.Duration(seconds=wait)
            self._set_state('ARMAR_MOTORES', f'{",".join(self.active_drones)}, {wait:.1f} s')
            return
        self._advance()

    def _on_status(self, drone, msg):
        self.supervisor[drone] = (int(msg.supervisor_info), self.get_clock().now())

    def _not_ready_to_fly(self):
        """Drones del nivel que no pueden volar según su último /status, posterior al arm.

        Devuelve (problemas, sin_dato): textos de los que no pueden volar, y los drones cuyo
        status todavía no llegó después del arm (en simulación no llega nunca).
        Bits de supervisor_info: 8 = puede volar, 64 = bloqueado.
        """
        problems, unknown = [], []
        for d in self.active_drones:
            info = self.supervisor.get(d)
            if info is None or info[1] < self._arm_end_time:
                unknown.append(d)
                continue
            bits = info[0]
            if bits & 64:
                problems.append(f'{d} bloqueado (supervisor {bits}): hay que reiniciarlo')
            elif not bits & 8:
                problems.append(f'{d} no quedó listo para volar (supervisor {bits}): revisar '
                                f'motores y hélices en el log del lab')
        return problems, unknown

    def _abort_start(self, problems):
        """No despega: desarma, avisa por qué y vuelve a LISTO (se puede reintentar)."""
        for d in self.active_drones:
            self._call(d, 'arm', Arm.Request(arm=False))
        self.executing = False
        self.step_index = -1
        for text in problems:
            self.get_logger().error(f'NO DESPEGA: {text}')
        self._set_state('LISTO', 'no despegó: ' + '; '.join(problems))

    def _set_step_starts(self, plan, start):
        """Posición de cada dron al empezar cada paso (según el plan)."""
        self.step_starts, position = [], dict(start)
        for step in plan.steps:
            self.step_starts.append(position)
            position = step.targets

    # ------------------------------------------------------------ pasos del plan

    def _next_step(self):
        """Terminó el paso actual: antes de seguir, ver si hay que replanificar."""
        if self.step_index >= 0 and self.plan.steps[self.step_index].name == 'HOVER_OBJETIVO':
            self.goal_hover_done = True
        if self.step_index >= 0 and self.get_parameter('replan').value:
            finished = self.plan.steps[self.step_index]
            following = self.plan.steps[self.step_index + 1] \
                if self.step_index + 1 < len(self.plan.steps) else None
            if following is not None and following.name not in ('CRUZAR', 'ATERRIZAR') and \
                    finished.kind != WAIT_HOOP:
                reason = self._change_since_plan(check_hoop=self._crossing_ahead(),
                                                 check_goal=not self.goal_hover_done)
                if reason and self._replan(reason):
                    return
        self._advance()

    def _advance(self):
        """Empieza el paso siguiente (o termina el nivel / la misión)."""
        self.step_index += 1
        if self.step_index >= len(self.plan.steps):
            self.executing = False
            if self.level + 1 < len(self.levels):
                self._level_end_time = self.get_clock().now()
                self._set_state('ENTRE_NIVELES', f'nivel {self.level + 1} completo, '
                                f'sigue el nivel {self.level + 2}')
            else:
                self._set_state('FIN', 'misión completa')
            return
        step = self.plan.steps[self.step_index]
        self.step_start_time = self.get_clock().now()
        self._set_state(step.name, f'paso {self.step_index + 1}/{len(self.plan.steps)}, '
                                     f'{step.phase}, {step.duration:.1f} s')
        if step.kind == TAKEOFF:
            self._send_takeoff(step)
        elif step.kind == LAND:
            self._send_land(step)
        elif step.kind == GOTO and self.mode == 'go_to':
            self._send_go_to(step)
        # En full_state, los tramos y las esperas se mandan en _tick_flying.

    # ------------------------------------------------------------ comandos a los drones

    def _send_takeoff(self, step):
        for d in self.active_drones:
            self._call(d, 'takeoff', Takeoff.Request(height=float(step.targets[d][2]),
                                                     duration=duration_msg(step.duration)))

    def _send_land(self, step):
        requests = {d: Land.Request(height=float(step.targets[d][2]),
                                    duration=duration_msg(step.duration))
                    for d in self.active_drones}
        if self.mode != 'full_state':
            for d, request in requests.items():
                self._call(d, 'land', request)
            return
        # En ATERRIZAR ya no se mandan setpoints. Se espera land_notify_delay para que no quede
        # ninguno en camino al dron; después se le avisa que no vienen más (así el comando de
        # alto nivel toma el control) y recién ahí, land.
        self._cancel_land_timer()

        def notify_and_land():
            self._cancel_land_timer()
            stop = NotifySetpointsStop.Request(
                remain_valid_millisecs=int(self.get_parameter('notify_remain_valid_ms').value))
            for d, request in requests.items():
                self._call(d, 'notify', stop, then=('land', request))
        self._land_timer = self.create_timer(
            float(self.get_parameter('land_notify_delay').value), notify_and_land)

    def _cancel_land_timer(self):
        if self._land_timer is not None:
            self._land_timer.cancel()
            self.destroy_timer(self._land_timer)
            self._land_timer = None

    def _send_go_to(self, step):
        for d in self.active_drones:
            g = step.targets[d]
            self._call(d, 'go_to', GoTo.Request(
                goal=Point(x=float(g[0]), y=float(g[1]), z=float(g[2])),
                yaw=self._flight_yaw(), duration=duration_msg(step.duration)))

    def _flight_yaw(self):
        """Yaw de todo el vuelo [rad]: el mismo en que deja al dron el takeoff."""
        return math.radians(self.get_parameter('flight_yaw_deg').value)

    def _call(self, drone, service, request, then=None):
        """Llama a un servicio del dron; con `then` = (servicio, pedido), al terminar llama a otro."""
        future = self.drone_clients[drone][service].call_async(request)
        if then is not None:
            next_service, next_request = then
            future.add_done_callback(lambda _f: self._call(drone, next_service, next_request))

    def _measure_offsets(self, step, t):
        """Mide el corrimiento de cada dron en los pasos quietos (offset.py) y lo anota en el log."""
        poses = {d: shared.pose_to_np(self.poses[d][0].pose)
                 for d in self.active_drones if d in self.poses}
        now = self.get_clock().now().nanoseconds * 1e-9
        result = self.offsets.update((id(self.plan), self.step_index), step, t, now, poses)
        for d, (error, offset) in result.items():
            self.get_logger().info(
                f'[corrimiento] {d} en {step.name}: error ' +
                ' '.join(f'{x * 100:+.1f}' for x in error) + ' cm, corrección ' +
                ' '.join(f'{x * 100:+.1f}' for x in offset) + ' cm')

    def _send_full_state(self, step, t):
        """Setpoint de cada dron en el instante t del paso: posición, velocidad y aceleración."""
        stamp = self.get_clock().now().to_msg()
        now = self.get_clock().now().nanoseconds * 1e-9
        correct = self.get_parameter('offset_correction').value
        frame = shared.param_value(self, 'world_frame')
        moving = (sample_step(self.step_starts[self.step_index], step, t)
                  if step.kind == GOTO else {})
        for d in self.active_drones:
            if step.kind == GOTO:
                pos, vel, acc = moving[d]  # recto, o girando si la formación gira
            else:  # HOVER, WAIT_HOOP: quieto en el lugar
                pos, vel, acc = np.asarray(step.targets[d]), np.zeros(3), np.zeros(3)
            if correct:
                pos = pos + self.offsets.value(d, now)
            msg = FullState()
            msg.header.stamp, msg.header.frame_id = stamp, frame
            msg.pose.position = Point(x=float(pos[0]), y=float(pos[1]), z=float(pos[2]))
            o = msg.pose.orientation
            o.x, o.y, o.z, o.w = yaw_quaternion(self._flight_yaw())
            msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = (float(x) for x in vel)
            msg.acc.x, msg.acc.y, msg.acc.z = (float(x) for x in acc)
            self.pub_full_state[d].publish(msg)

    # ------------------------------------------------------------ VENTANA y OBJETIVO en vuelo

    def _change_since_plan(self, check_hoop=True, check_goal=True):
        """Qué cambió respecto del plan (texto), o None."""
        if self.hoop_pose is not None and check_hoop and self.plan_hoop is not None:
            hoop = shared.hoop_from_pose(self, self.hoop_pose)
            moved = float(np.linalg.norm(hoop.center - self.plan_hoop.center))
            angle = np.degrees(np.arccos(np.clip(np.dot(hoop.normal, self.plan_hoop.normal),
                                                 -1, 1)))
            if moved > self.get_parameter('hoop_move_tol').value or \
                    angle > self.get_parameter('hoop_yaw_tol_deg').value:
                return f'la VENTANA se movió {moved * 100:.0f} cm / {angle:.0f}°'
        if check_goal and self.plan_goal is not None:
            moved = float(np.linalg.norm(self.goal.current() - self.plan_goal))
            if moved > self.get_parameter('hoop_move_tol').value:
                return f'el OBJETIVO cambió {moved * 100:.0f} cm'
        return None

    def _hoop_is_still(self):
        """¿La VENTANA estuvo quieta (menos de hoop_move_tol / 2) los últimos hoop_still_time s?"""
        if not self.hoop_history:
            return False
        now, window = self.get_clock().now(), self.get_parameter('hoop_still_time').value
        recent = [(c, n) for t, c, n in self.hoop_history
                  if (now - t).nanoseconds * 1e-9 <= window]
        if (now - self.hoop_history[0][0]).nanoseconds * 1e-9 < window or not recent:
            return False
        last_center = recent[-1][0]
        return all(np.linalg.norm(c - last_center) <= self.get_parameter('hoop_move_tol').value / 2
                   for c, _ in recent)

    def _crossing_ahead(self):
        """¿Queda algún cruce en lo que falta del plan?"""
        return any(step.name == 'CRUZAR' for step in self.plan.steps[self.step_index + 1:])

    def _wait_for_hoop(self):
        """ESPERAR_ARO_QUIETO: se cruza recién con la VENTANA quieta y donde dice el plan."""
        if not self.get_parameter('replan').value:
            self._next_step()
            return
        if not self._hoop_is_still():
            if not self._still_wait_logged:
                self.get_logger().info('Esperando que la VENTANA se quede quieta para cruzar')
                self._still_wait_logged = True
            return
        self._still_wait_logged = False
        reason = self._change_since_plan(check_goal=not self.goal_hover_done)
        if reason:
            self._replan(reason)
        else:
            self._next_step()

    def _replan(self, reason):
        """Plan nuevo desde el final del paso actual. Devuelve True si arrancó uno."""
        current = dict(self.plan.steps[self.step_index].targets)
        hoop = shared.hoop_from_pose(self, self.hoop_pose)
        goal = self.goal.current()
        try:
            plan = Planner(shared.read_planner_parameters(self)).replan(
                current, self.origins, hoop, goal, self.goal_hover_done)
        except InvalidPlan as e:
            self.get_logger().warn(f'{reason}: no hay plan seguro ({" | ".join(e.reasons[:2])}). '
                                   'Espero quietos y reintento.')
            rest = self.plan.steps[self.step_index + 1:]
            wait = Step('ESPERANDO_PLAN', HOVER, current,
                        float(self.get_parameter('replan_retry').value), 'espera')
            self._load_plan(Plan([wait] + rest), current)
            self.invalid_reasons = e.reasons
            self._publish_plan(hoop, start=current)
            return True
        self.get_logger().info(f'{reason}: REPLANIFICADO ({len(plan.steps)} pasos, '
                               f'{plan.duration:.0f} s)')
        self.plan_hoop, self.plan_goal = hoop, np.array(goal, dtype=float)
        self.invalid_reasons = []
        self._load_plan(plan, current)
        self._publish_plan(hoop, start=current)
        return True

    def _load_plan(self, plan, current):
        """Reemplaza el plan en vuelo y arranca su primer paso."""
        self.plan = plan
        self._set_step_starts(plan, current)
        self.step_index = -1
        self._advance()


def main():
    rclpy.init()
    node = MissionManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as e:
        # Al cerrar con Ctrl+C, rclpy a veces falla tomando un mensaje que llegó justo
        # durante el apagado. Si no se está apagando, el error es real.
        if rclpy.ok() and 'Unable to convert call argument' not in str(e):
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
