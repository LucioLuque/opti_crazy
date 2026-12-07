"""Cuentas geométricas del aro, sin ROS.

El aro se supone vertical, como una ventana en una pared. De su pose solo importan el centro y
hacia dónde mira (el yaw): con eso queda definida la normal de la ventana y el plano de la pared.
"""
import math

import numpy as np

AXES = {'x': np.array([1.0, 0.0, 0.0]), 'y': np.array([0.0, 1.0, 0.0]),
        'z': np.array([0.0, 0.0, 1.0])}


def rotate(q, v):
    """Rota el vector v con el cuaternión q = (x, y, z, w)."""
    x, y, z, w = q
    u = np.array([x, y, z])
    v = np.asarray(v, dtype=float)
    return 2.0 * np.dot(u, v) * u + (w * w - np.dot(u, u)) * v + 2.0 * w * np.cross(u, v)


def hoop_normal(q, axis='x'):
    """Normal horizontal y unitaria de la ventana.

    `axis` es el eje del rigid body que atraviesa el aro. Como el aro es vertical, se descarta la
    componente z (así una inclinación chica del rigid body no cambia nada).
    """
    n = rotate(q, AXES[axis])
    n[2] = 0.0
    length = np.linalg.norm(n)
    if length < 1e-6:
        raise ValueError('el eje elegido del aro apunta para arriba: revisar hoop_normal_axis')
    return n / length


def normal_yaw(n):
    return math.atan2(n[1], n[0])


def yaw_quaternion(yaw):
    """Cuaternión (x, y, z, w) de un giro yaw alrededor de z."""
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def wall_side(p, center, n):
    """+1 o -1 según de qué lado del plano del aro está p (0 si está justo en el plano)."""
    d = float(np.dot(np.asarray(p, dtype=float) - np.asarray(center, dtype=float), n))
    return 0 if abs(d) < 1e-9 else (1 if d > 0 else -1)
