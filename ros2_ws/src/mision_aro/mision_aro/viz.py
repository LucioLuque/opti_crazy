"""Dibuja en RViz el ENTORNO y lo que pasa en la misión.

  - ENTORNO (caja gris), PARED con su espesor y un hueco alrededor de la VENTANA (círculo rojo
    con la normal), OBJETIVO (esfera naranja) y los drones (modelo 3D del Crazyflie) en la
    pose que llega por sus tópicos.
  - Estado de la misión (/mision/estado) y, si hay una parada de emergencia, el motivo en rojo.
El recorrido planeado lo publica el mission_manager en /mision/plan_markers.
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from mision_aro import comun, ros_params
from mision_aro.geometria import cuaternion_yaw, yaw_de_normal
from mision_aro.marcadores import COLORES_DRONES, color, marker, punto, texto

MALLA_CRAZYFLIE = 'package://crazyflie_description/urdf/cf2_assembly_with_props.dae'


class Viz(Node):

    def __init__(self):
        super().__init__('viz')
        comun.declarar(self)
        ros_params.declarar(self)  # ENTORNO y espesor de la PARED
        self.declare_parameter('wall_width', 4.0)
        self.declare_parameter('wall_height', 2.0)

        self.drones = {}
        self.aro_pose = None
        self.estado = ''
        self.emergencia = ''
        for d in comun.p(self, 'drones'):
            self.create_subscription(PoseStamped, comun.topico(self, 'pose_topic', d),
                                     lambda m, d=d: self.drones.__setitem__(d, m.pose),
                                     comun.QOS_POSES)
        self.create_subscription(PoseStamped, comun.p(self, 'hoop_topic'),
                                 lambda m: setattr(self, 'aro_pose', m.pose), comun.QOS_POSES)
        self.create_subscription(String, '/mision/estado',
                                 lambda m: setattr(self, 'estado', m.data), comun.QOS_LATCHED)
        self.create_subscription(String, comun.p(self, 'emergency_topic'),
                                 lambda m: setattr(self, 'emergencia', m.data), comun.QOS_LATCHED)
        self.objetivo = comun.Objetivo(self)
        self.pub = self.create_publisher(MarkerArray, 'mision/markers', 10)
        self.create_timer(0.1, self.dibujar)

    def dibujar(self):
        frame, stamp = comun.p(self, 'world_frame'), self.get_clock().now().to_msg()
        prm = ros_params.leer(self)
        ms = self._entorno(frame, stamp, prm)
        if self.aro_pose is not None:
            ms += self._aro_y_pared(frame, stamp, prm)

        g = self.objetivo.actual()
        m = marker(frame, stamp, 'objetivo', Marker.SPHERE)
        m.pose.position = punto(g)
        m.scale.x = m.scale.y = m.scale.z = 0.12
        m.color = color(0.9, 0.6, 0.1)
        ms.append(m)
        ms.append(texto(frame, stamp, 'objetivo_txt', np.array(g) + [0, 0, 0.15], 'OBJETIVO',
                        (0.9, 0.6, 0.1), 0.08))

        for i, (nombre, pose) in enumerate(sorted(self.drones.items())):
            m = marker(frame, stamp, 'drones', Marker.MESH_RESOURCE, i)
            m.mesh_resource = MALLA_CRAZYFLIE
            m.mesh_use_embedded_materials = True
            m.pose = pose
            m.scale.x = m.scale.y = m.scale.z = 1.0
            ms.append(m)
            ms.append(texto(frame, stamp, f'nombre_{nombre}', comun.pose_a_np(pose) + [0, 0, 0.1],
                            nombre, COLORES_DRONES[i % len(COLORES_DRONES)], 0.08))

        lo, hi = np.array(prm.geofence_min), np.array(prm.geofence_max)
        arriba = np.array([(lo[0] + hi[0]) / 2, lo[1], hi[2] + 0.25])
        ms.append(texto(frame, stamp, 'estado', arriba, self.estado or 'sin mission_manager',
                        (0.85, 0.85, 0.85), 0.12))
        if self.emergencia:
            ms.append(texto(frame, stamp, 'emergencia', arriba + [0, 0, 0.25],
                            f'PARADA DE EMERGENCIA: {self.emergencia}', (1.0, 0.15, 0.15), 0.14))
        self.pub.publish(MarkerArray(markers=ms))

    def _entorno(self, frame, stamp, prm):
        lo, hi = np.array(prm.geofence_min), np.array(prm.geofence_max)
        esquinas = [np.array([x, y, z]) for x in (lo[0], hi[0]) for y in (lo[1], hi[1])
                    for z in (lo[2], hi[2])]
        m = marker(frame, stamp, 'entorno', Marker.LINE_LIST)
        m.scale.x = 0.01
        m.color = color(0.6, 0.6, 0.6, 0.8)
        for i, a in enumerate(esquinas):
            for b in esquinas[i + 1:]:
                if np.count_nonzero(a != b) == 1:  # las 12 aristas de la caja
                    m.points += [punto(a), punto(b)]
        return [m]

    def _aro_y_pared(self, frame, stamp, prm):
        aro = comun.aro_desde_pose(self, self.aro_pose)
        c, n, r = aro.centro, aro.normal, aro.radio
        u = np.array([-n[1], n[0], 0.0])  # horizontal, dentro del plano de la pared

        ventana = marker(frame, stamp, 'ventana', Marker.LINE_STRIP)
        ventana.scale.x = 0.03
        ventana.color = color(0.9, 0.1, 0.1)
        for k in range(65):
            a = 2 * math.pi * k / 64
            ventana.points.append(punto(c + r * (math.cos(a) * u + math.sin(a) * np.array([0, 0, 1.0]))))
        normal = marker(frame, stamp, 'ventana', Marker.ARROW, 1)
        normal.points = [punto(c), punto(c + 0.4 * n)]
        normal.scale.x, normal.scale.y, normal.scale.z = 0.02, 0.04, 0.06
        normal.color = color(0.9, 0.1, 0.1, 0.8)

        # PARED: cuatro paneles (con su espesor) alrededor de un hueco cuadrado de lado 2r.
        ancho = self.get_parameter('wall_width').value
        alto = self.get_parameter('wall_height').value
        qx, qy, qz, qw = cuaternion_yaw(yaw_de_normal(n))
        lado = ancho / 2 - r
        paneles = [(-(r + lado / 2), alto / 2, lado, alto),
                   (+(r + lado / 2), alto / 2, lado, alto),
                   (0.0, (c[2] - r) / 2, 2 * r, max(c[2] - r, 0.0)),
                   (0.0, (c[2] + r + alto) / 2, 2 * r, max(alto - c[2] - r, 0.0))]
        ms = [ventana, normal]
        for i, (du, zc, su, sz) in enumerate(paneles):
            if su <= 0 or sz <= 0:
                continue
            m = marker(frame, stamp, 'pared', Marker.CUBE, i)
            centro = c + du * u
            m.pose.position.x, m.pose.position.y, m.pose.position.z = centro[0], centro[1], zc
            o = m.pose.orientation
            o.x, o.y, o.z, o.w = qx, qy, qz, qw
            # El cubo se orienta con x sobre la normal: espesor en x, ancho en y.
            m.scale.x, m.scale.y, m.scale.z = max(prm.wall_thickness, 0.01), su, sz
            m.color = color(0.7, 0.7, 0.75, 0.25)
            ms.append(m)
        return ms


def main():
    rclpy.init()
    nodo = Viz()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as e:
        # Al cerrar con Ctrl+C, rclpy a veces falla tomando un mensaje que llegó justo
        # durante el apagado. Si no se está apagando, el error es real.
        if rclpy.ok() and 'Unable to convert call argument' not in str(e):
            raise
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
