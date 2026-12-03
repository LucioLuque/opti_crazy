"""Cuentas geométricas del aro, sin ROS.

El aro se supone vertical, como una ventana en una pared. De su pose solo importan el centro y
hacia dónde mira (el yaw): con eso queda definida la normal de la ventana y el plano de la pared.
"""
import math

import numpy as np

EJES = {'x': np.array([1.0, 0.0, 0.0]), 'y': np.array([0.0, 1.0, 0.0])}


def rotar(q, v):
    """Rota el vector v con el cuaternión q = (x, y, z, w)."""
    x, y, z, w = q
    u = np.array([x, y, z])
    v = np.asarray(v, dtype=float)
    return 2.0 * np.dot(u, v) * u + (w * w - np.dot(u, u)) * v + 2.0 * w * np.cross(u, v)


def normal_del_aro(q, eje='x'):
    """Normal horizontal y unitaria de la ventana.

    `eje` es el eje del rigid body que atraviesa el aro. Como el aro es vertical, se descarta la
    componente z (así una inclinación chica del rigid body no cambia nada).
    """
    n = rotar(q, EJES[eje])
    n[2] = 0.0
    largo = np.linalg.norm(n)
    if largo < 1e-6:
        raise ValueError('el eje elegido del aro apunta para arriba: revisar hoop_normal_axis')
    return n / largo


def yaw_de_normal(n):
    return math.atan2(n[1], n[0])


def cuaternion_yaw(yaw):
    """Cuaternión (x, y, z, w) de un giro yaw alrededor de z."""
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def lado_de_la_pared(p, centro, n):
    """+1 o -1 según de qué lado del plano del aro está p (0 si está justo en el plano)."""
    d = float(np.dot(np.asarray(p, dtype=float) - np.asarray(centro, dtype=float), n))
    return 0 if abs(d) < 1e-9 else (1 if d > 0 else -1)
