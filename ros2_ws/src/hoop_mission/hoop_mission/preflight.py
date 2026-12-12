"""Pre flight: revisa que todo esté conectado antes de lanzar en el lab.

Con la misión ya lanzada (lab.launch.py o sim.launch.py), en otra terminal:

    ros2 run hoop_mission preflight

Copia los parámetros del mission_manager que está corriendo (drones, tópicos, ventana,
objetivo, modo del seguidor...), así revisa exactamente lo mismo que va a usar la misión, con
los argumentos que se le hayan pasado al launch. Si el mission_manager no está, usa los del
archivo que se le pase (`--ros-args --params-file <yaml>`) o los de por defecto, y lo avisa.

Revisa:
  - que llegue la pose de cada dron (todos los de la misión: la seguridad los vigila a todos),
    a qué frecuencia, que estén apoyados y dentro del ENTORNO;
  - que cada dron esté sobre el cero que midió la misión (`/mission/pad_zero/{name}`, a menos
    de `pad_margin`). La misión lo mide sola antes de despegar (promedio de 1 s apoyado) y lo
    vuelve a medir si mueven el dron.
    Sin ese tópico (simulación), solo se revisa que esté apoyado (z < 0,2 m);
  - que llegue la VENTANA y que su normal sea horizontal (si no, `hoop_normal_axis` está mal);
  - que estén los servicios que va a usar la misión (takeoff, land, y según la configuración
    notify_setpoints_stop, go_to y arm);
  - en el lab, que el gate de cada dron deje pasar los setpoints. Según la doc del lab, con
    `enabled: false` (lo normal) la compuerta está desactivada y reenvía todo; con `enabled: true`
    los descarta si `/{name}/cmd_mute` está en true (el dron despega pero no recibe el camino y la
    seguridad corta enseguida);
  - que corran mission_manager y safety (por sus servicios: `ros2 node list` no anda contra los
    nodos del lab, que son de otra versión de ROS) y que el plan esté listo.
Sale con código 1 si algo falla. [AVISO] no impide volar: es para mirarlo.
"""
import sys
import time

import numpy as np
import rclpy
from crazyflie_interfaces.srv import Arm, GoTo, Land, NotifySetpointsStop, Takeoff
from geometry_msgs.msg import PointStamped
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from hoop_mission import shared
from hoop_mission.geometry import AXES, rotate
from hoop_mission.planner import Params, InvalidPlan, Planner

# Estados de la misión en los que nadie vuela.
GROUNDED_STATES = ('', 'ESPERANDO_DATOS', 'LISTO', 'ARMAR_MOTORES', 'PLAN_INVALIDO', 'ENTRE_NIVELES', 'FIN')
# Parámetros de la misión que no están en shared ni en Params.
FOLLOWER_PARAMETERS = {'follower_mode': 'full_state', 'arm_before_takeoff': True}


def python_value(v):
    """ParameterValue -> valor de Python (None si el parámetro no existe)."""
    return {ParameterType.PARAMETER_BOOL: v.bool_value,
            ParameterType.PARAMETER_INTEGER: v.integer_value,
            ParameterType.PARAMETER_DOUBLE: v.double_value,
            ParameterType.PARAMETER_STRING: v.string_value,
            ParameterType.PARAMETER_BOOL_ARRAY: list(v.bool_array_value),
            ParameterType.PARAMETER_INTEGER_ARRAY: list(v.integer_array_value),
            ParameterType.PARAMETER_DOUBLE_ARRAY: list(v.double_array_value),
            ParameterType.PARAMETER_STRING_ARRAY: list(v.string_array_value)}.get(v.type)


class Preflight(Node):

    def __init__(self):
        super().__init__('preflight')
        shared.declare_mission_parameters(self)
        shared.declare_planner_parameters(self)
        shared.follow_mission_geofence(self)  # el ENTORNO que arma la misión desde los pads
        for name, value in FOLLOWER_PARAMETERS.items():
            self.declare_parameter(name, value)
        self.declare_parameter('listen_duration', 4.0)  # cuánto se escucha [s]
        self.declare_parameter('pose_rate_min', 50.0)  # frecuencia mínima aceptable [Hz]
        self.declare_parameter('mission_node', '/mission_manager')
        self.declare_parameter('gate_node', '/cmd_gate_{name}')  # vacío = no revisar el gate
        # Con el gate activado, true descarta los setpoints.
        self.declare_parameter('mute_topic', '/{name}/cmd_mute')
        # Cero de cada dron, el que midió la misión antes de despegar. Vacío = no revisarlo.
        # (El del lab es /{name}/pad_z0: lo calcula su nodo una sola vez y no se actualiza.)
        self.declare_parameter('pad_topic', shared.PAD_ZERO_TOPIC)
        self.declare_parameter('pad_margin', 0.05)     # [m] distancia aceptable al cero
        self.params_from_mission = self._copy_mission_parameters()

        self.drones = list(shared.param_value(self, 'drones'))
        self.arrival_times = {d: [] for d in self.drones}  # tiempos de llegada de la pose de cada dron
        self.poses = {}
        self.hoop_poses = []
        self.mission_state = None
        self.active_drones = None
        self.pad_zeros = {}  # dron -> cero que midió la misión (np.array), si llegó
        if self.get_parameter('pad_topic').value:
            for d in self.drones:
                # La misión lo publica cuando lo mide y lo guarda (reliable + transient local).
                self.create_subscription(
                    PointStamped, shared.topic(self, 'pad_topic', d),
                    lambda m, d=d: self.pad_zeros.__setitem__(
                        d, np.array([m.point.x, m.point.y, m.point.z])), shared.QOS_LATCHED)
        self.mocap = shared.MocapInput(
            self, self.drones, on_drone=self._pose,
            on_hoop=lambda m, source: self.hoop_poses.append((time.monotonic(), m.pose, source)))
        self.create_subscription(String, shared.STATE_TOPIC,
                                 lambda m: setattr(self, 'mission_state', m.data), shared.QOS_LATCHED)
        self.create_subscription(
            String, shared.ACTIVE_DRONES_TOPIC,
            lambda m: setattr(self, 'active_drones', [x for x in m.data.split(',') if x] or None),
            shared.QOS_LATCHED)
        self.goal = shared.Goal(self)

        # Los clientes.
        prefix = {d: shared.topic(self, 'srv_prefix', d) for d in self.drones}
        self.drone_services = {d: {n: (f'{prefix[d]}/{n}', self.create_client(t, f'{prefix[d]}/{n}'))
                              for n, t in (('takeoff', Takeoff), ('land', Land),
                                           ('notify_setpoints_stop', NotifySetpointsStop),
                                           ('go_to', GoTo), ('arm', Arm))}
                          for d in self.drones}

        gate = self.get_parameter('gate_node').value
        self.gates = {d: (gate.format(name=d), self.create_client(
            GetParameters, gate.format(name=d) + '/get_parameters'))
            for d in self.drones} if gate else {}
        self.mutes = {}  # dron -> último valor de cmd_mute
        if gate:
            for d in self.drones:
                self.create_subscription(
                    Bool, self.get_parameter('mute_topic').value.format(name=d),
                    lambda m, d=d: self.mutes.__setitem__(d, m.data), shared.QOS_LATCHED)

        self.mission_nodes = {'mission_manager': self.create_client(Trigger, '/mission/start'),
                      'safety': self.create_client(Trigger, '/safety/abort')}

    def _copy_mission_parameters(self):
        """Trae del mission_manager los parámetros con los que está corriendo."""
        node = self.get_parameter('mission_node').value  # Nodo para pedirle los parametros.
        cli = self.create_client(GetParameters, f'{node}/get_parameters')  # Cliente para pedirle los parametros.
        if not cli.wait_for_service(timeout_sec=3.0):  # Espera a que el servicio esté listo, si no lo está, devuelve False.
            return False

        names = (list(shared.MISSION_PARAMETERS) + [f.name for f in Params.__dataclass_fields__.values()] + list(FOLLOWER_PARAMETERS))
        future = cli.call_async(GetParameters.Request(names=names))  # pedido
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        if future.result() is None:
            return False

        for name, v in zip(names, future.result().values):
            value = python_value(v)
            if value is None:
                continue
            try:
                self.set_parameters([Parameter(name, value=value)])
            except Exception as e:  # tipo distinto, se queda con el propio, y se avisa
                self.get_logger().warn(f'no se pudo copiar {name}={value!r}: {e}')
        return True

    def _pose(self, d, m):
        self.arrival_times[d].append(time.monotonic())
        self.poses[d] = m.pose

    def read_gate(self, d):
        """El parámetro `enabled` del gate (True/False); None si no hay gate (simulación)."""
        name, cli = self.gates[d]
        if not cli.service_is_ready():
            return None
        future = cli.call_async(GetParameters.Request(names=['enabled']))
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        r = future.result()
        if r is None or not r.values:
            return None
        return python_value(r.values[0])


class Report:
    """La tabla de resultados: una fila por cosa revisada."""

    def __init__(self):
        self.rows = []

    def add(self, ok, what, detail):
        """ok: True = OK, False = FALLA, None = AVISO (no impide volar, es para mirarlo)."""
        ok = None if ok is None else bool(ok)
        self.rows.append(('OK' if ok is True else 'AVISO' if ok is None else 'FALLA', what, detail))

    def print(self):
        """Imprime la tabla y devuelve cuántas FALLA hubo."""
        width = max(len(row[1]) for row in self.rows)
        print()
        for status, what, detail in self.rows:
            print(f'  [{status:5s}] {what.ljust(width)}  {detail}')
        failures = sum(1 for row in self.rows if row[0] == 'FALLA')
        print()
        print('Todo listo para volar.' if not failures else f'{failures} cosa(s) para resolver.')
        return failures


def listen(node):
    """Deja llegar poses, VENTANA, OBJETIVO y estado, y que se encuentren los servicios."""
    duration = float(node.get_parameter('listen_duration').value)
    print(f'Escuchando {duration:.0f} s...')
    t0 = time.monotonic()
    while time.monotonic() - t0 < duration:
        rclpy.spin_once(node, timeout_sec=0.05)


def inside(point, geofence):
    low, high = geofence
    return bool(np.all(point >= low) and np.all(point <= high))


def check_drones(node, report, geofence, grounded):
    """Pose de cada dron (frecuencia), apoyado en su pad o en el piso, y dentro del ENTORNO."""
    min_rate = node.get_parameter('pose_rate_min').value
    for d in node.drones:
        topic = shared.topic(node, 'pose_topic', d)
        times = node.arrival_times[d]
        if len(times) < 2:
            backup = f' ni por {node.mocap.array_topic}' if node.mocap.array_topic else ''
            report.add(False, f'pose de {d}', f'no llega nada por {topic}{backup}')
            continue
        if d not in node.mocap.last_direct:  # llegó solo por el respaldo
            topic = f'{node.mocap.array_topic} ({topic} no publica)'
        rate = (len(times) - 1) / (times[-1] - times[0])
        max_gap = max(np.diff(times))
        position = shared.pose_to_np(node.poses[d])
        report.add(rate >= min_rate, f'pose de {d}',
                   f'{rate:.0f} Hz por {topic}, hueco máximo {max_gap * 1000:.0f} ms')
        if grounded:
            check_on_ground(node, report, d, position)
        report.add(inside(position, geofence), f'{d} dentro del ENTORNO',
                   f'en {np.round(position, 2).tolist()}')


def check_on_ground(node, report, d, position):
    """Con el cero de la misión: ¿está apoyado donde se midió? Sin él: ¿está en el piso?"""
    pad_topic = shared.topic(node, 'pad_topic', d) if node.get_parameter('pad_topic').value else ''
    if d not in node.pad_zeros:
        report.add(position[2] < shared.GROUND_Z_MAX, f'{d} en el piso',
                   f'z = {position[2]:.3f} m' +
                   (f' (la misión todavía no midió el cero: no llega {pad_topic})'
                    if pad_topic else ''))
        return
    # Si no está sobre el cero, lo están moviendo o está levantado: la misión lo vuelve a medir
    # cuando quede quieto en el piso.
    dist = float(np.linalg.norm(position - node.pad_zeros[d]))
    margin = node.get_parameter('pad_margin').value
    where = f'a {dist * 100:.1f} cm de su cero ({pad_topic})'
    if position[2] >= shared.GROUND_Z_MAX:  # levantado: la misión no planifica así
        report.add(False, f'{d} en su pad', f'no está apoyado (z = {position[2]:.2f} m), {where}')
    else:
        report.add(dist <= margin or None, f'{d} en su pad',
                   where + ('' if dist <= margin else ': lo movieron; esperar a que la misión '
                                                         'mida el cero de nuevo'))


def check_hoop(node, report, geofence):
    """VENTANA: llega, normal horizontal, dentro del ENTORNO y quieta. Devuelve el Hoop (o None)."""
    if not node.hoop_poses:
        topics = shared.hoop_topic_variants(shared.param_value(node, 'hoop_topic'))
        report.add(False, 'VENTANA', 'no llega nada por ' + ' ni por '.join(topics))
        return None
    _, pose, topic = node.hoop_poses[-1]
    q = (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
    normal_3d = rotate(q, AXES[shared.param_value(node, 'hoop_normal_axis')])
    hoop = shared.hoop_from_pose(node, pose)
    center = hoop.center
    report.add(True, 'VENTANA', f'{topic}: centro {np.round(center, 2).tolist()}, '
                                f'radio {hoop.radius} m')
    tilted = abs(normal_3d[2]) > 0.3  # más de ~17°: seguramente hoop_normal_axis está mal
    report.add(None if tilted else True, 'normal de la VENTANA horizontal',
               f'componente vertical {normal_3d[2]:.2f}' +
               (': ¿hoop_normal_axis es el eje correcto?' if tilted else ''))
    report.add(inside(center, geofence) or None, 'VENTANA dentro del ENTORNO',
               f'en {np.round(center, 2).tolist()}')
    moved = max(np.linalg.norm(shared.pose_to_np(p) - center) for _, p, _ in node.hoop_poses)
    report.add(moved < 0.02 or None, 'VENTANA quieta', f'se movió {moved * 100:.1f} cm')
    return hoop


def check_goal(node, report):
    """OBJETIVO: si tiene que llegar por tópico, que haya llegado."""
    if node.goal.is_missing():
        report.add(False, 'OBJETIVO', f'no llega nada por {node.goal.topic_name}')
        return
    goal = np.round(node.goal.current(), 2).tolist()
    source = f'por {node.goal.topic_name}' if node.goal.topic_name else '(parámetro goal, fijo)'
    report.add(True, 'OBJETIVO', f'{goal} {source}')


def check_services(node, report):
    """Los servicios de cada dron que va a usar la misión, y (en el lab) que el gate deje pasar."""
    mode = node.get_parameter('follower_mode').value
    required = ['takeoff', 'land'] + (['go_to'] if mode == 'go_to' else ['notify_setpoints_stop'])
    if node.get_parameter('arm_before_takeoff').value:
        required.append('arm')
    for d in node.drones:
        missing = [s for s in required if not node.drone_services[d][s][1].service_is_ready()]
        report.add(not missing, f'servicios de {d}', ', '.join(required) if not missing else
                   'faltan ' + ', '.join(node.drone_services[d][s][0] for s in missing))
        if node.gates and mode == 'full_state':
            enabled = node.read_gate(d)
            mute = node.mutes.get(d)
            if enabled is None:
                report.add(None, f'gate de {d}',
                           f'no hay {node.gates[d][0]} (en simulación no existe)')
            elif not enabled:
                report.add(True, f'gate de {d}', 'desactivado: reenvía todos los comandos')
            elif mute is None:
                report.add(None, f'gate de {d}', 'activado y no llegó cmd_mute: si está en true, '
                           'descarta los setpoints')
            else:
                report.add(not mute, f'gate de {d}', 'activado, sin silenciar' if not mute else
                           'activado y SILENCIADO (cmd_mute = true): descarta los setpoints; '
                           'pedirle al lab que lo libere (si no, la seguridad corta al despegar)')


def check_mission(node, report, params, hoop):
    """Que corran mission_manager y safety, y el plan: el de la misión, o uno hecho acá si no está."""
    for name, client in node.mission_nodes.items():
        running = client.service_is_ready()
        report.add(running, f'nodo {name}', 'corriendo' if running
                   else 'no está (¿se lanzó lab.launch.py / sim.launch.py?)')
    if node.mission_state is not None:
        state = shared.state_name(node.mission_state)
        if state == 'LISTO':
            report.add(True, 'plan de la misión', node.mission_state)
        elif state == 'PLAN_INVALIDO':
            report.add(False, 'plan de la misión', node.mission_state)
        else:
            report.add(None, 'estado de la misión', node.mission_state)
        return
    if hoop is None:
        return
    # Sin mission_manager: se planifica acá, con los drones del nivel actual.
    active = [d for d in (node.active_drones or node.drones) if d in node.poses]
    if not active:
        return
    origins = {d: shared.pose_to_np(node.poses[d]) for d in active}
    try:
        plan = Planner(params).plan_mission(origins, hoop, node.goal.current())
        report.add(True, 'plan', f'{len(plan.steps)} pasos, {plan.duration:.0f} s')
    except InvalidPlan as e:
        report.add(False, 'plan', ' | '.join(e.reasons[:3]))


def main():
    rclpy.init()
    node = Preflight()
    report = Report()
    if node.params_from_mission:
        print(f'Parámetros copiados de {node.get_parameter("mission_node").value} '
              '(los mismos que usa la misión).')
    else:
        print('No se encontro el mission_manager: uso los parámetros del archivo o los de por '
              'defecto. Mejor lanzar primero la misión.')
        report.add(None, 'parámetros', 'no son los de la misión (no está corriendo el '
                                       'mission_manager)')
    listen(node)

    params = shared.read_planner_parameters(node)
    geofence = (np.array(params.geofence_min), np.array(params.geofence_max))
    # "En el piso" se revisa solo si la misión no está volando.
    grounded = shared.state_name(node.mission_state or '') in GROUNDED_STATES

    check_drones(node, report, geofence, grounded)
    hoop = check_hoop(node, report, geofence)
    check_goal(node, report)
    check_services(node, report)
    check_mission(node, report, params, hoop)

    failures = report.print()
    node.destroy_node()
    rclpy.try_shutdown()
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
