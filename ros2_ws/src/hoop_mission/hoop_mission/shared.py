"""Parámetros y utilidades que comparten los nodos de la misión.

La pose de cada CF llega en un tópico PoseStamped, T_v (la
VENTANA) tambien y los nombres se mapean el día del vuelo. Por eso los
nombres son formatos: '{name}' se reemplaza por el nombre del dron.

Todos los nodos leen estos parámetros del mismo yaml (sección '/**'), así no se repiten.
"""
import math
import re
import time
from dataclasses import fields

import numpy as np
from geometry_msgs.msg import PoseStamped
from motion_capture_tracking_interfaces.msg import NamedPoseArray
from rclpy.parameter import Parameter
from std_msgs.msg import Float64MultiArray
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from hoop_mission.geometry import hoop_normal
from hoop_mission.planner import Hoop, Params

# Altura máxima [m] a la que un dron cuenta como apoyado. Apoyado, el OptiTrack da 4,7-7,5 cm
# (la altura del marcador); en vuelo está a 0,5 m o más.
GROUND_Z_MAX = 0.2

# Estados en los que los drones vuelan en formación (consigna 4.2: entre 0,25 y 0,30 m).
FORMATION_STATES = ('IR_A_LA_VENTANA', 'IR_AL_OBJETIVO', 'VOLVER_A_LOS_PADS', 'HOVER_OBJETIVO')
# Nombres anteriores al 08/12, para validar los bags viejos.
OLD_FORMATION_STATES = ('IR_A_A', 'IR_AL_DESTINO')

# Tópicos que publica el mission_manager.
STATE_TOPIC = '/mission/state'                  # estado de la misión (texto)
ACTIVE_DRONES_TOPIC = '/mission/active_drones'  # drones del nivel actual, ej. 'cf1,cf2'
PAD_ZERO_TOPIC = '/mission/pad_zero/{name}'      # cero de cada dron, medido antes de despegar
GEOFENCE_TOPIC = '/mission/geofence'             # ENTORNO: [xmin, ymin, zmin, xmax, ymax, zmax]

QOS_LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
# Para las poses best effort, como el mocap real.
QOS_POSES = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)

MISSION_PARAMETERS = {
    'drones': ['cf1', 'cf2', 'cf3'],
    'world_frame': 'world',
    # Por defecto, los nombres del OptiTrack del laboratorio (la simulación usa los mismos).
    'pose_topic': '/vrpn_mocap/{name}/pose',  # PoseStamped de cada CF
    'hoop_topic': '/vrpn_mocap/ventana1/pose',  # PoseStamped de T_v
    # Respaldo: todas las poses juntas, por nombre (NamedPoseArray, el /poses del lab). Se usan
    # para un dron o la VENTANA cuando su PoseStamped no llega hace más de poses_fallback_timeout.
    # Vacío = sin respaldo.
    'poses_array_topic': '/poses',
    'poses_fallback_timeout': 0.5,            # [s]
    # ENTORNO armado desde los pads: sobre el eje que cruza la VENTANA, el borde del lado de los
    # drones queda geofence_behind_pads detrás del pad más alejado y la caja mide geofence_size;
    # en los otros ejes se usan geofence_min/geofence_max. Lo arma la misión y lo publica en
    # GEOFENCE_TOPIC; la seguridad, RViz y el preflight usan ese.
    'geofence_from_pads': False,
    'geofence_behind_pads': 0.3,              # [m]
    'geofence_size': [4.0, 4.0, 2.0],         # [m]
    'hoop_normal_axis': 'x',                  # eje de R_v que es la normal a la PARED
    'hoop_radius': 0.3,                       # r_v [m]
    'goal': [0.0, 1.5, 1.0],                  # OBJETIVO [m]
    'goal_topic': '',                         # si no está vacío, el OBJETIVO llega por acá (PoseStamped)
    'srv_prefix': '/{name}',                  # servicios takeoff, land, go_to, notify_setpoints_stop
    'cmd_full_state_topic': '/{name}/cmd_full_state',
    'emergency_topic': '/mission/emergency',
}


def declare_mission_parameters(node, names=None):
    for name, value in MISSION_PARAMETERS.items():
        if names is None or name in names:
            if not node.has_parameter(name):
                node.declare_parameter(name, value)


def param_value(node, name):
    return node.get_parameter(name).value


def topic(node, parameter, drone):
    return param_value(node, parameter).format(name=drone)


def hoop_topic_variants(hoop_topic):
    """El tópico de la VENTANA y el mismo con la inicial del cuerpo rígido en la otra caja.

    En el lab el cuerpo rígido apareció como `ventana1` y como `Ventana1` (cambia si lo vuelven a
    crear en Motive). Solo para tópicos del estilo /<algo>/<nombre>/pose.
    """
    parts = hoop_topic.split('/')
    if len(parts) < 4 or parts[-1] != 'pose' or not parts[-2][:1].isalpha():
        return [hoop_topic]
    name = parts[-2]
    parts[-2] = name[0].swapcase() + name[1:]
    return [hoop_topic, '/'.join(parts)]


def geofence_from_pads(pads, hoop, behind, size, low, high):
    """ENTORNO (low, high) alineado con los pads sobre el eje que cruza la VENTANA.

    pads: posiciones de los drones apoyados. low/high: el ENTORNO configurado (para los otros
    ejes). Devuelve (low, high) nuevos como listas.
    """
    low, high = [float(v) for v in low], [float(v) for v in high]
    axis = int(np.argmax(np.abs(np.asarray(hoop.normal, dtype=float)[:2])))
    values = [float(p[axis]) for p in pads]
    if np.mean(values) >= float(hoop.center[axis]):  # los pads están del lado + de la VENTANA
        high[axis] = max(values) + behind
        low[axis] = high[axis] - size[axis]
    else:
        low[axis] = min(values) - behind
        high[axis] = low[axis] + size[axis]
    return low, high


def follow_mission_geofence(node):
    """Usa el ENTORNO que publica la misión (si lo arma desde los pads) en vez del del yaml."""
    def on_geofence(msg):
        v = [float(x) for x in msg.data]
        node.set_parameters([Parameter('geofence_min', value=v[:3]),
                             Parameter('geofence_max', value=v[3:6])])
    node.create_subscription(Float64MultiArray, GEOFENCE_TOPIC, on_geofence, QOS_LATCHED)


class MocapInput:
    """Poses de los drones y de la VENTANA, con respaldo en `poses_array_topic`.

    Escucha el PoseStamped de cada dron (`pose_topic`) y de la VENTANA (`hoop_topic`, con
    cualquiera de sus nombres). Si uno de ellos no llega hace más de `poses_fallback_timeout`,
    usa el de `poses_array_topic` (NamedPoseArray, todas las poses juntas por nombre), como si
    hubiera llegado por su tópico. En el lab, /vrpn_mocap dejó de publicarse y /poses siguió.

    on_drone(dron, PoseStamped) y on_hoop(PoseStamped, de_dónde_llegó).
    """

    HOOP = object()  # clave de la VENTANA en last_direct

    def __init__(self, node, drones, on_drone=None, on_hoop=None):
        declare_mission_parameters(node, ['world_frame', 'pose_topic', 'hoop_topic',
                                          'poses_array_topic', 'poses_fallback_timeout'])
        self.node, self.on_drone, self.on_hoop = node, on_drone, on_hoop
        self.drones = list(drones)
        self.last_direct = {}  # dron o HOOP -> instante del último mensaje por su propio tópico
        self.warned = set()
        if on_drone:
            for d in self.drones:
                node.create_subscription(PoseStamped, topic(node, 'pose_topic', d),
                                         lambda m, d=d: self._direct(d, on_drone, d, m), QOS_POSES)
        hoop_topics = hoop_topic_variants(param_value(node, 'hoop_topic'))
        # Nombre del cuerpo rígido de la VENTANA en el respaldo (solo si el tópico es del OptiTrack:
        # con la ventana virtual no se toma nada de ahí).
        self.hoop_name = hoop_topics[0].split('/')[-2].lower() if len(hoop_topics) > 1 else None
        if on_hoop:
            for t in hoop_topics:
                node.create_subscription(PoseStamped, t,
                                         lambda m, t=t: self._direct(self.HOOP, on_hoop, m, t),
                                         QOS_POSES)
        self.array_topic = param_value(node, 'poses_array_topic')
        if self.array_topic:
            node.create_subscription(NamedPoseArray, self.array_topic, self._on_array, QOS_POSES)

    def _direct(self, key, callback, *args):
        self.last_direct[key] = time.monotonic()
        callback(*args)

    def _on_array(self, msg):
        now = time.monotonic()
        timeout = float(param_value(self.node, 'poses_fallback_timeout'))
        for named in msg.poses:
            if self.on_drone and named.name in self.drones:
                key = named.name
            elif self.on_hoop and self.hoop_name and named.name.lower() == self.hoop_name:
                key = self.HOOP
            else:
                continue
            if now - self.last_direct.get(key, -math.inf) <= timeout:
                continue  # llega por su propio tópico: el respaldo no hace falta
            pose = PoseStamped()
            pose.header.stamp = msg.header.stamp
            pose.header.frame_id = param_value(self.node, 'world_frame')
            pose.pose = named.pose
            if named.name not in self.warned:
                self.warned.add(named.name)
                self.node.get_logger().warn(f'{named.name}: no llega por su tópico, uso '
                                            f'{self.array_topic}')
            if key is self.HOOP:
                self.on_hoop(pose, f'{self.array_topic} ({named.name})')
            else:
                self.on_drone(key, pose)


def declare_planner_parameters(node):
    """Un parámetro de ROS por cada campo de `Params` (el planificador), con el mismo nombre
    y el mismo valor por defecto: así se cambian desde el yaml o con `ros2 param set`."""
    default = Params()
    for f in fields(Params):
        value = getattr(default, f.name)
        if isinstance(value, tuple):
            value = [float(x) for x in value]
        node.declare_parameter(f.name, value)


def read_planner_parameters(node):
    """Arma un `Params` con los valores actuales de los parámetros del nodo."""
    values = {}
    for f in fields(Params):
        v = node.get_parameter(f.name).value
        if isinstance(getattr(Params, f.name, None), tuple) or isinstance(v, list):
            v = tuple(float(x) for x in v)
        values[f.name] = v
    return Params(**values)


def pose_to_np(pose):
    return np.array([pose.position.x, pose.position.y, pose.position.z])


def hoop_from_pose(node, pose):
    q = (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
    n = hoop_normal(q, param_value(node, 'hoop_normal_axis'))
    return Hoop(pose_to_np(pose), n, float(param_value(node, 'hoop_radius')))


def state_name(texto):
    """'CRUZAR: paso 4/11 ... [nivel 1/3: cf1]' -> 'CRUZAR' (el nombre del estado)."""
    m = re.match(r'[A-Z_]+', texto or '')
    return m.group(0) if m else ''


class Goal:
    """El OBJETIVO: el parámetro `goal`, o lo último que llegó por `goal_topic` si está configurado.

    Por tópico vale cualquier PoseStamped (se usa solo la posición), mandado en cualquier momento:
    antes de arrancar se replanifica con el último que llegó, y en vuelo, hasta llegar al OBJETIVO.
    Se escucha best effort y sin guardar el último mensaje, que es compatible con cualquier
    publicador (con QOS_LATCHED, un publicador común no llega: "incompatible QoS").
    """

    def __init__(self, node):
        self.node = node
        self.from_topic = None
        self.topic_name = param_value(node, 'goal_topic')
        if self.topic_name:
            node.create_subscription(
                PoseStamped, self.topic_name,
                lambda m: setattr(self, 'from_topic', pose_to_np(m.pose)), QOS_POSES)

    def is_missing(self):
        """True si el OBJETIVO tiene que llegar por tópico y todavía no llegó."""
        return bool(self.topic_name) and self.from_topic is None

    def current(self):
        if self.from_topic is not None:
            return self.from_topic
        return np.array(param_value(self.node, 'goal'), dtype=float)
