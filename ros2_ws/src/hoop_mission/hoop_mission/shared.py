"""Parámetros y utilidades que comparten los nodos de la misión.

La pose de cada CF llega en un tópico PoseStamped, T_v (la
VENTANA) tambien y los nombres se mapean el día del vuelo. Por eso los
nombres son formatos: '{name}' se reemplaza por el nombre del dron.

Todos los nodos leen estos parámetros del mismo yaml (sección '/**'), así no se repiten.
"""
import math
import re
from dataclasses import fields

import numpy as np
from geometry_msgs.msg import PoseStamped
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from hoop_mission.geometry import hoop_normal
from hoop_mission.planner import Hoop, Params

# Altura máxima [m] a la que un dron cuenta como apoyado. Apoyado, el OptiTrack da 4,7-7,5 cm
# (la altura del marcador); en vuelo está a 0,5 m o más.
GROUND_Z_MAX = 0.2

# Estados en los que los drones vuelan en formación (consigna 4.2: entre 0,25 y 0,30 m).
FORMATION_STATES = ('IR_A_A', 'IR_AL_DESTINO', 'HOVER_OBJETIVO')

# Tópicos que publica el mission_manager.
STATE_TOPIC = '/mission/state'                  # estado de la misión (texto)
ACTIVE_DRONES_TOPIC = '/mission/active_drones'  # drones del nivel actual, ej. 'cf1,cf2'

QOS_LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
# Para las poses best effort, como el mocap real.
QOS_POSES = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)

MISSION_PARAMETERS = {
    'drones': ['cf1', 'cf2', 'cf3'],
    'world_frame': 'world',
    # Por defecto, los nombres del OptiTrack del laboratorio (la simulación usa los mismos).
    'pose_topic': '/vrpn_mocap/{name}/pose',  # PoseStamped de cada CF
    'hoop_topic': '/vrpn_mocap/ventana1/pose',  # PoseStamped de T_v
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

def yaw_from_pose(pose):
    q = pose.orientation
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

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
