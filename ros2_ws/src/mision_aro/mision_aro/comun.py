"""Parámetros y utilidades que comparten los nodos de la misión.

La consigna (5.2) dice que la pose de cada CF llega en un tópico PoseStamped, que T_v (la
VENTANA) llega en otro PoseStamped y que los nombres se mapean el día del vuelo. Por eso los
nombres son formatos: '{name}' se reemplaza por el nombre del dron.

Todos los nodos leen estos parámetros del mismo yaml (sección '/**'), así no se repiten.
"""
import math
import re

import numpy as np
from geometry_msgs.msg import PoseStamped
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from mision_aro.geometria import normal_del_aro
from mision_aro.planificador import Aro

QOS_LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
# Para las poses: best effort, como el mocap real (un suscriptor reliable no recibiría nada).
QOS_POSES = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)

PARAMETROS_MISION = {
    'drones': ['cf1', 'cf2', 'cf3'],
    'world_frame': 'world',
    'pose_topic': '/mocap/{name}/pose',      # PoseStamped de cada CF
    'hoop_topic': '/ventana/pose',            # PoseStamped de T_v
    'hoop_normal_axis': 'x',                  # eje de R_v que es la normal a la PARED
    'hoop_radius': 0.3,                       # r_v [m]
    'goal': [0.0, 1.5, 1.0],                  # OBJETIVO [m]
    'goal_topic': '',                         # si no está vacío, el OBJETIVO llega por acá (PoseStamped)
    'srv_prefix': '/{name}',                  # servicios takeoff, land, go_to, notify_setpoints_stop
    'cmd_full_state_topic': '/{name}/cmd_full_state',
    'emergency_topic': '/mision/emergencia',
}


def declarar(nodo, nombres=None):
    for nombre, valor in PARAMETROS_MISION.items():
        if nombres is None or nombre in nombres:
            if not nodo.has_parameter(nombre):
                nodo.declare_parameter(nombre, valor)


def p(nodo, nombre):
    return nodo.get_parameter(nombre).value


def topico(nodo, parametro, dron):
    return p(nodo, parametro).format(name=dron)


def pose_a_np(pose):
    return np.array([pose.position.x, pose.position.y, pose.position.z])


def yaw_de_pose(pose):
    q = pose.orientation
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def aro_desde_pose(nodo, pose):
    q = (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
    n = normal_del_aro(q, p(nodo, 'hoop_normal_axis'))
    return Aro(pose_a_np(pose), n, float(p(nodo, 'hoop_radius')))


def nombre_estado(texto):
    """'CRUZAR: paso 4/11 ... [nivel 1/3: cf1]' -> 'CRUZAR' (el nombre del estado)."""
    m = re.match(r'[A-Z_]+', texto or '')
    return m.group(0) if m else ''


class Objetivo:
    """El OBJETIVO: el parámetro `goal`, o lo último que llegó por `goal_topic` si está configurado."""

    def __init__(self, nodo):
        self.nodo = nodo
        self.desde_topico = None
        t = p(nodo, 'goal_topic')
        if t:
            nodo.create_subscription(
                PoseStamped, t, lambda m: setattr(self, 'desde_topico', pose_a_np(m.pose)),
                QOS_LATCHED)

    def actual(self):
        if self.desde_topico is not None:
            return self.desde_topico
        return np.array(p(self.nodo, 'goal'), dtype=float)
