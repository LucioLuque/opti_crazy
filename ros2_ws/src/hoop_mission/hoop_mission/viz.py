"""Dibuja en RViz el ENTORNO y lo que pasa en la misión.

  - ENTORNO (caja gris), PARED con su espesor y un hueco alrededor de la VENTANA (círculo rojo
    con la normal), OBJETIVO (esfera naranja) y los drones (modelo 3D del Crazyflie) en la
    pose que llega por sus tópicos.
  - Estado de la misión (/mission/state) y, si hay una parada de emergencia, el motivo en rojo.
  - Con dos o más drones en el aire: una línea entre cada par con la distancia. En formación es
    verde si está entre form_dist_min y form_dist_max (0,25-0,30 m) y roja si se sale; fuera de
    la formación (despegue, fila, cruce...) es gris, porque ahí el rango no aplica.
El recorrido planeado lo publica el mission_manager en /mission/plan_markers.
"""
import itertools
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from hoop_mission import shared
from hoop_mission.geometry import normal_yaw, yaw_quaternion
from hoop_mission.viz_markers import (DRONE_COLORS, color, coordinates, marker, point,
                                      text_marker)

AIRBORNE_Z = 0.15  # [m] por encima, el dron está volando
PAD_DIAMETER = 0.12  # [m] disco del pad de cada dron
PAD_BELOW = 0.03     # [m] el disco va debajo del cero (que es el centro del dron apoyado)
CRAZYFLIE_MESH = 'package://crazyflie_description/urdf/cf2_assembly_with_props.dae'


class Viz(Node):

    def __init__(self):
        super().__init__('viz')
        shared.declare_mission_parameters(self)
        shared.declare_planner_parameters(self)  # ENTORNO y espesor de la PARED
        shared.follow_mission_geofence(self)  # el ENTORNO que arma la misión desde los pads
        self.declare_parameter('wall_width', 4.0)
        self.declare_parameter('wall_height', 2.0)

        self.drone_poses = {}      # dron -> última Pose
        self.hoop_pose = None
        self.mission_state = ''
        self.active_drones = None  # drones del nivel actual (None: todos)
        self.emergency = ''
        self.pad_zeros = {}        # dron -> cero que midió la misión (dónde despega)
        self.mocap = shared.MocapInput(
            self, shared.param_value(self, 'drones'),
            on_drone=lambda d, m: self.drone_poses.__setitem__(d, m.pose),
            on_hoop=lambda m, _source: setattr(self, 'hoop_pose', m.pose))
        self.create_subscription(String, shared.STATE_TOPIC,
                                 lambda m: setattr(self, 'mission_state', m.data),
                                 shared.QOS_LATCHED)
        self.create_subscription(
            String, shared.ACTIVE_DRONES_TOPIC,
            lambda m: setattr(self, 'active_drones', [x for x in m.data.split(',') if x] or None),
            shared.QOS_LATCHED)
        self.create_subscription(String, shared.param_value(self, 'emergency_topic'),
                                 lambda m: setattr(self, 'emergency', m.data), shared.QOS_LATCHED)
        for d in shared.param_value(self, 'drones'):
            self.create_subscription(
                PointStamped, shared.PAD_ZERO_TOPIC.format(name=d),
                lambda m, d=d: self.pad_zeros.__setitem__(d, np.array([m.point.x, m.point.y,
                                                                       m.point.z])),
                shared.QOS_LATCHED)
        self.goal = shared.Goal(self)
        self.pub_markers = self.create_publisher(MarkerArray, '/mission/markers', 10)
        self.create_timer(0.1, self.draw)

    def draw(self):
        """10 veces por segundo: arma todos los markers y los publica juntos."""
        frame, stamp = shared.param_value(self, 'world_frame'), self.get_clock().now().to_msg()
        params = shared.read_planner_parameters(self)
        markers = self._environment(frame, stamp, params)
        if self.hoop_pose is not None:
            markers += self._hoop_and_wall(frame, stamp, params)
        markers += self._goal(frame, stamp)
        markers += self._pads(frame, stamp)
        markers += self._drones(frame, stamp)
        markers += self._distances(frame, stamp, params)
        markers += self._status(frame, stamp, params)
        self.pub_markers.publish(MarkerArray(markers=markers))

    # ------------------------------------------------------------ cada cosa

    def _environment(self, frame, stamp, params):
        """El ENTORNO: las 12 aristas de la caja, en gris."""
        low, high = np.array(params.geofence_min), np.array(params.geofence_max)
        corners = [np.array([x, y, z]) for x in (low[0], high[0]) for y in (low[1], high[1])
                   for z in (low[2], high[2])]
        m = marker(frame, stamp, 'entorno', Marker.LINE_LIST)
        m.scale.x = 0.01
        m.color = color(0.6, 0.6, 0.6, 0.8)
        for i, a in enumerate(corners):
            for b in corners[i + 1:]:
                if np.count_nonzero(a != b) == 1:  # las 12 aristas de la caja
                    m.points += [point(a), point(b)]
        return [m]

    def _hoop_and_wall(self, frame, stamp, params):
        """VENTANA (círculo, nombre y normal) y PARED (cuatro paneles alrededor del hueco)."""
        hoop = shared.hoop_from_pose(self, self.hoop_pose)
        c, n, r = hoop.center, hoop.normal, hoop.radius
        u = np.array([-n[1], n[0], 0.0])  # horizontal, dentro del plano de la pared

        window = marker(frame, stamp, 'ventana', Marker.LINE_STRIP)
        window.scale.x = 0.03
        window.color = color(0.9, 0.1, 0.1)
        for k in range(65):
            a = 2 * math.pi * k / 64
            window.points.append(point(c + r * (math.cos(a) * u +
                                                math.sin(a) * np.array([0, 0, 1.0]))))
        label = text_marker(frame, stamp, 'ventana_txt', c + [0, 0, r + 0.25],
                            f'VENTANA {coordinates(c)}', (0.9, 0.1, 0.1), 0.08)
        arrow = marker(frame, stamp, 'ventana', Marker.ARROW, 1)
        arrow.points = [point(c), point(c + 0.4 * n)]
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.02, 0.04, 0.06
        arrow.color = color(0.9, 0.1, 0.1, 0.8)

        # PARED: cuatro paneles (con su espesor) alrededor de un hueco cuadrado de lado 2r.
        width = self.get_parameter('wall_width').value
        height = self.get_parameter('wall_height').value
        qx, qy, qz, qw = yaw_quaternion(normal_yaw(n))
        side = width / 2 - r
        panels = [(-(r + side / 2), height / 2, side, height),       # izquierda
                  (+(r + side / 2), height / 2, side, height),       # derecha
                  (0.0, (c[2] - r) / 2, 2 * r, max(c[2] - r, 0.0)),  # abajo del hueco
                  (0.0, (c[2] + r + height) / 2, 2 * r, max(height - c[2] - r, 0.0))]  # arriba
        markers = [window, arrow, label]
        for i, (offset, z_center, panel_width, panel_height) in enumerate(panels):
            if panel_width <= 0 or panel_height <= 0:
                continue
            m = marker(frame, stamp, 'pared', Marker.CUBE, i)
            center = c + offset * u
            m.pose.position.x, m.pose.position.y, m.pose.position.z = center[0], center[1], z_center
            o = m.pose.orientation
            o.x, o.y, o.z, o.w = qx, qy, qz, qw
            # El cubo se orienta con x sobre la normal: espesor en x, ancho en y.
            m.scale.x = max(params.wall_thickness, 0.01)
            m.scale.y, m.scale.z = panel_width, panel_height
            m.color = color(0.7, 0.7, 0.75, 0.25)
            markers.append(m)
        return markers

    def _goal(self, frame, stamp):
        """El OBJETIVO: esfera naranja y su nombre con la posición."""
        g = self.goal.current()
        m = marker(frame, stamp, 'objetivo', Marker.SPHERE)
        m.pose.position = point(g)
        m.scale.x = m.scale.y = m.scale.z = 0.12
        m.color = color(0.9, 0.6, 0.1)
        # El texto, arriba de la esfera: lejos de las flechas para arrastrarlo.
        label = text_marker(frame, stamp, 'objetivo_txt', np.array(g) + [0, 0, 0.35],
                            f'OBJETIVO {coordinates(g)}', (0.9, 0.6, 0.1), 0.08)
        return [m, label]

    def _pads(self, frame, stamp):
        """El pad de cada dron: un disco de su color en el cero que midió la misión, apenas
        debajo del dron apoyado, y su nombre al lado."""
        markers = []
        drones = list(shared.param_value(self, 'drones'))
        for d, zero in sorted(self.pad_zeros.items()):
            i = drones.index(d) if d in drones else 0
            rgb = DRONE_COLORS[i % len(DRONE_COLORS)]
            disc = marker(frame, stamp, 'pads', Marker.CYLINDER, i)
            disc.pose.position = point(zero - [0, 0, PAD_BELOW])
            disc.scale.x = disc.scale.y = PAD_DIAMETER
            disc.scale.z = 0.005
            disc.color = color(*rgb, 0.45)
            label = text_marker(frame, stamp, f'pad_txt_{d}',
                                zero + [PAD_DIAMETER, 0, -PAD_BELOW], f'pad {d}', rgb, 0.05)
            markers += [disc, label]
        return markers

    def _drones(self, frame, stamp):
        """Cada dron con el modelo 3D del Crazyflie en su pose real, y su nombre en su color."""
        markers = []
        for i, (name, pose) in enumerate(sorted(self.drone_poses.items())):
            m = marker(frame, stamp, 'drones', Marker.MESH_RESOURCE, i)
            m.mesh_resource = CRAZYFLIE_MESH
            m.mesh_use_embedded_materials = True
            m.pose = pose
            m.scale.x = m.scale.y = m.scale.z = 1.0
            markers.append(m)
            markers.append(text_marker(frame, stamp, f'nombre_{name}',
                                       shared.pose_to_np(pose) + [0, 0, 0.1], name,
                                       DRONE_COLORS[i % len(DRONE_COLORS)], 0.08))
        return markers

    def _distances(self, frame, stamp, params):
        """Línea y distancia entre cada par de drones en el aire (verde/rojo en formación)."""
        airborne = {d: shared.pose_to_np(p) for d, p in self.drone_poses.items()
                    if (self.active_drones is None or d in self.active_drones)
                    and p.position.z > AIRBORNE_Z}
        in_formation = shared.state_name(self.mission_state) in shared.FORMATION_STATES
        markers = []
        # Duran 0,3 s: si un dron aterriza o deja de verse, su línea desaparece sola.
        lifetime = Duration(sec=0, nanosec=300_000_000)
        for i, (a, b) in enumerate(itertools.combinations(sorted(airborne), 2)):
            pa, pb = airborne[a], airborne[b]
            dist = float(np.linalg.norm(pa - pb))
            if not in_formation:
                rgb = (0.6, 0.6, 0.6)
            elif params.form_dist_min <= dist <= params.form_dist_max:
                rgb = (0.2, 0.85, 0.3)
            else:
                rgb = (1.0, 0.2, 0.2)
            line = marker(frame, stamp, 'distancias', Marker.LINE_LIST, i)
            line.scale.x = 0.006
            line.color = color(*rgb, 0.9)
            line.points = [point(pa), point(pb)]
            line.lifetime = lifetime
            label = text_marker(frame, stamp, 'distancias_txt', (pa + pb) / 2 + [0, 0, 0.05],
                                f'{dist:.3f} m'.replace('.', ','), rgb, 0.06)
            label.id, label.lifetime = i, lifetime
            markers += [line, label]
        return markers

    def _status(self, frame, stamp, params):
        """Arriba de la caja: el estado de la misión y, si hubo, la emergencia en rojo."""
        low, high = np.array(params.geofence_min), np.array(params.geofence_max)
        above = np.array([(low[0] + high[0]) / 2, low[1], high[2] + 0.25])
        markers = [text_marker(frame, stamp, 'estado', above,
                               self.mission_state or 'sin mission_manager', (0.85, 0.85, 0.85),
                               0.12)]
        if self.emergency:
            markers.append(text_marker(frame, stamp, 'emergencia', above + [0, 0, 0.25],
                                       f'PARADA DE EMERGENCIA: {self.emergency}',
                                       (1.0, 0.15, 0.15), 0.14))
        return markers


def main():
    rclpy.init()
    node = Viz()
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
