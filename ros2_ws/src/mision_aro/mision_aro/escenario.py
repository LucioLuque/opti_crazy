"""Escenario de la simulación: la VENTANA y el OBJETIVO.

Publica la pose de la VENTANA (`hoop_topic`, como el OptiTrack del lab) y el OBJETIVO
(`goal_topic`). Dos modos (`mode`):

  manual:  en RViz aparecen dos marcadores interactivos. La VENTANA se arrastra con las flechas
           (x, y, z) y se gira con el anillo (yaw); el OBJETIVO, con sus flechas. También se
           pueden cambiar los parámetros: ros2 param set /escenario hoop_x 0.5
  random:  la VENTANA y el OBJETIVO se ubican al azar (dentro de rangos razonables y solo en
           lugares donde el planificador encuentra un plan válido). Se vuelven a sortear entre
           niveles (`random_between_levels`). Con `random_move_period` > 0, además la VENTANA
           se corre sola durante el vuelo cada tantos segundos, sobre la línea de la pared,
           pero nunca mientras los drones esperan para cruzar o cruzan (para probar la replanificación).
`seed` fija la secuencia de sorteos (para repetir una prueba).
"""
import math
import random

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Pose, PoseStamped
from rcl_interfaces.msg import SetParametersResult
from interactive_markers import InteractiveMarkerServer
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, Marker

from mision_aro import comun, ros_params
from mision_aro.geometria import cuaternion_yaw, normal_del_aro
from mision_aro.planificador import Aro, PlanInvalido, Planificador

QUIETOS = ('ESPERAR_ARO_QUIETO', 'CRUZAR')  # durante estos estados la VENTANA no se mueve sola


class Escenario(Node):

    def __init__(self):
        super().__init__('escenario')
        comun.declarar(self)
        ros_params.declarar(self)
        self.declare_parameter('mode', 'manual')         # manual | random
        self.declare_parameter('seed', 0)                # 0 = distinto cada vez
        self.declare_parameter('rate', 50.0)             # publicación de la VENTANA [Hz]
        self.declare_parameter('hoop_x', 0.0)
        self.declare_parameter('hoop_y', 0.0)
        self.declare_parameter('hoop_z', 1.0)
        self.declare_parameter('hoop_yaw_deg', 90.0)
        self.declare_parameter('goal_x', 0.0)
        self.declare_parameter('goal_y', 1.5)
        self.declare_parameter('goal_z', 1.0)
        # Rangos del sorteo [min, max]
        self.declare_parameter('random_hoop_x', [-1.3, 1.3])
        self.declare_parameter('random_hoop_y', [-0.3, 0.3])
        self.declare_parameter('random_hoop_z', [0.8, 1.3])
        self.declare_parameter('random_hoop_yaw_deg', [80.0, 100.0])
        self.declare_parameter('random_goal_x', [-1.2, 1.2])
        self.declare_parameter('random_goal_y', [1.1, 1.6])
        self.declare_parameter('random_goal_z', [0.6, 1.4])
        self.declare_parameter('random_between_levels', True)
        self.declare_parameter('random_move_period', 0.0)     # [s], 0 = no se mueve en vuelo
        self.declare_parameter('random_move_amplitude', 0.4)  # [m] corrimiento sobre la pared
        # Solo el OBJETIVO: la VENTANA es la real (OptiTrack) y no se publica ni se dibuja acá.
        # El OBJETIVO arranca en el parámetro `goal`.
        self.declare_parameter('solo_objetivo', False)
        self.solo_objetivo = self.get_parameter('solo_objetivo').value
        if self.solo_objetivo:
            g = [float(v) for v in comun.p(self, 'goal')]
            self.set_parameters([Parameter('goal_x', value=g[0]), Parameter('goal_y', value=g[1]),
                                 Parameter('goal_z', value=g[2])])

        semilla = self.get_parameter('seed').value
        self.rng = random.Random(semilla if semilla else None)
        self.pads = {}
        self.estado = ''
        self.sorteado = False
        self.ultimo_movimiento = None

        self.pub_aro = None if self.solo_objetivo else self.create_publisher(
            PoseStamped, comun.p(self, 'hoop_topic'), comun.QOS_POSES)
        self.pub_obj = None
        if comun.p(self, 'goal_topic'):
            self.pub_obj = self.create_publisher(PoseStamped, comun.p(self, 'goal_topic'),
                                                 comun.QOS_LATCHED)
        for d in comun.p(self, 'drones'):
            self.create_subscription(PoseStamped, comun.topico(self, 'pose_topic', d),
                                     lambda m, d=d: self._pose(d, m), comun.QOS_POSES)
        self.create_subscription(String, '/mision/estado', self._estado, comun.QOS_LATCHED)

        self.server = InteractiveMarkerServer(self, 'escenario')
        self._crear_marcadores()
        self.add_on_set_parameters_callback(self._params_cambiaron)
        self._ultimo_objetivo = None
        self.create_timer(1.0 / self.get_parameter('rate').value, self._publicar)
        self.create_timer(0.5, self._random)
        self.create_timer(0.1, self._actualizar_marcadores_una_vez)
        self.get_logger().info(f'Escenario en modo {self.get_parameter("mode").value}')

    # ------------------------------------------------------------ entradas

    def _pose(self, d, m):
        q = comun.pose_a_np(m.pose)
        if q[2] < 0.2:
            self.pads[d] = q

    def _estado(self, m):
        anterior, self.estado = self.estado, comun.nombre_estado(m.data)
        if self.estado == 'ENTRE_NIVELES' and anterior != 'ENTRE_NIVELES' and \
                self.get_parameter('mode').value == 'random' and \
                self.get_parameter('random_between_levels').value:
            self._sortear()

    # ------------------------------------------------------------ publicación

    def _valores(self):
        g = self.get_parameter
        return ([g('hoop_x').value, g('hoop_y').value, g('hoop_z').value],
                g('hoop_yaw_deg').value, [g('goal_x').value, g('goal_y').value, g('goal_z').value])

    def _publicar(self):
        centro, yaw, objetivo = self._valores()
        stamp = self.get_clock().now().to_msg()
        msg = PoseStamped()
        msg.header.stamp, msg.header.frame_id = stamp, comun.p(self, 'world_frame')
        msg.pose.position = Point(x=float(centro[0]), y=float(centro[1]), z=float(centro[2]))
        o = msg.pose.orientation
        o.x, o.y, o.z, o.w = cuaternion_yaw(math.radians(yaw))
        if self.pub_aro is not None:
            self.pub_aro.publish(msg)
        if self.pub_obj is not None and objetivo != self._ultimo_objetivo:
            g = PoseStamped()
            g.header.stamp, g.header.frame_id = stamp, comun.p(self, 'world_frame')
            g.pose.position = Point(x=float(objetivo[0]), y=float(objetivo[1]),
                                    z=float(objetivo[2]))
            g.pose.orientation.w = 1.0
            self.pub_obj.publish(g)
            self._ultimo_objetivo = list(objetivo)

    # ------------------------------------------------------------ marcadores interactivos

    def _crear_marcadores(self):
        centro, yaw, objetivo = self._valores()
        frame = comun.p(self, 'world_frame')

        ventana = InteractiveMarker()
        ventana.header.frame_id, ventana.name = frame, 'ventana'
        ventana.description = 'VENTANA (arrastrar / girar)'
        ventana.scale = 0.8
        disco = Marker(type=Marker.CYLINDER)
        r = float(comun.p(self, 'hoop_radius'))
        # Disco en el plano de la ventana: el cilindro tiene el eje en z; se lo acuesta sobre x.
        disco.scale.x = disco.scale.y = 2 * r
        disco.scale.z = 0.02
        disco.pose.orientation.y = math.sin(math.pi / 4)
        disco.pose.orientation.w = math.cos(math.pi / 4)
        disco.color.r, disco.color.g, disco.color.b, disco.color.a = 0.9, 0.2, 0.2, 0.3
        ventana.controls.append(InteractiveMarkerControl(always_visible=True, markers=[disco]))
        for eje, (x, y, z), modo in (('mover_x', (1.0, 0.0, 0.0), InteractiveMarkerControl.MOVE_AXIS),
                                     ('mover_y', (0.0, 0.0, 1.0), InteractiveMarkerControl.MOVE_AXIS),
                                     ('mover_z', (0.0, 1.0, 0.0), InteractiveMarkerControl.MOVE_AXIS),
                                     ('girar', (0.0, 1.0, 0.0), InteractiveMarkerControl.ROTATE_AXIS)):
            c = InteractiveMarkerControl(name=eje, interaction_mode=modo)
            # Orientación del control: el eje del control es su x (cuaternión que lleva x a (x,y,z)).
            c.orientation.w, c.orientation.x, c.orientation.y, c.orientation.z = 1.0, x, y, z
            c.orientation_mode = InteractiveMarkerControl.FIXED
            ventana.controls.append(c)
        self._poner_pose(ventana.pose, centro, yaw)
        if not self.solo_objetivo:
            self.server.insert(ventana, feedback_callback=self._mueven_ventana)

        obj = InteractiveMarker()
        obj.header.frame_id, obj.name = frame, 'objetivo'
        obj.description = 'OBJETIVO'
        obj.scale = 0.4
        esfera = Marker(type=Marker.SPHERE)
        esfera.scale.x = esfera.scale.y = esfera.scale.z = 0.14
        esfera.color.r, esfera.color.g, esfera.color.b, esfera.color.a = 0.9, 0.6, 0.1, 0.6
        obj.controls.append(InteractiveMarkerControl(always_visible=True, markers=[esfera]))
        for eje, (x, y, z) in (('mover_x', (1.0, 0.0, 0.0)), ('mover_y', (0.0, 0.0, 1.0)),
                               ('mover_z', (0.0, 1.0, 0.0))):
            c = InteractiveMarkerControl(name=eje, interaction_mode=InteractiveMarkerControl.MOVE_AXIS)
            c.orientation.w, c.orientation.x, c.orientation.y, c.orientation.z = 1.0, x, y, z
            c.orientation_mode = InteractiveMarkerControl.FIXED
            obj.controls.append(c)
        obj.pose.position = Point(x=float(objetivo[0]), y=float(objetivo[1]), z=float(objetivo[2]))
        obj.pose.orientation.w = 1.0
        self.server.insert(obj, feedback_callback=self._mueven_objetivo)
        self.server.applyChanges()

    @staticmethod
    def _poner_pose(pose, centro, yaw):
        pose.position = Point(x=float(centro[0]), y=float(centro[1]), z=float(centro[2]))
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = \
            cuaternion_yaw(math.radians(yaw))

    def _mueven_ventana(self, fb):
        p, q = fb.pose.position, fb.pose.orientation
        yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))
        self._fijar(hoop_x=p.x, hoop_y=p.y, hoop_z=p.z, hoop_yaw_deg=yaw)

    def _mueven_objetivo(self, fb):
        p = fb.pose.position
        self._fijar(goal_x=p.x, goal_y=p.y, goal_z=p.z)

    def _fijar(self, **valores):
        self._desde_marcador = True
        self.set_parameters([Parameter(k, value=float(v)) for k, v in valores.items()])
        self._desde_marcador = False

    def _params_cambiaron(self, params):
        """Si cambian por `ros2 param set` o por el sorteo, se mueven los marcadores."""
        if not getattr(self, '_desde_marcador', False):
            self._pendiente_marcadores = True  # el timer de 10 Hz los mueve
        return SetParametersResult(successful=True)

    def _actualizar_marcadores_una_vez(self):
        if not getattr(self, '_pendiente_marcadores', False):
            return
        self._pendiente_marcadores = False
        centro, yaw, objetivo = self._valores()
        pv = Pose()
        self._poner_pose(pv, centro, yaw)
        if not self.solo_objetivo:
            self.server.setPose('ventana', pv)
        po = Pose()
        po.position = Point(x=float(objetivo[0]), y=float(objetivo[1]), z=float(objetivo[2]))
        po.orientation.w = 1.0
        self.server.setPose('objetivo', po)
        self.server.applyChanges()

    # ------------------------------------------------------------ modo aleatorio

    def _valido(self, centro, yaw, objetivo):
        if not self.pads:
            return True
        n = normal_del_aro(cuaternion_yaw(math.radians(yaw)), 'x')
        aro = Aro(np.array(centro, dtype=float), n, float(comun.p(self, 'hoop_radius')))
        try:
            Planificador(ros_params.leer(self)).planificar_mision(self.pads, aro, objetivo)
            return True
        except PlanInvalido:
            return False

    def _sortear(self):
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        u = lambda n: self.rng.uniform(*g(n))       # noqa: E731
        for _ in range(200):
            centro = [u('random_hoop_x'), u('random_hoop_y'), u('random_hoop_z')]
            yaw = u('random_hoop_yaw_deg')
            objetivo = [u('random_goal_x'), u('random_goal_y'), u('random_goal_z')]
            if self._valido(centro, yaw, objetivo):
                break
        else:
            self.get_logger().warn('no encontré un escenario válido en 200 intentos; uso el último')
        self.set_parameters([
            Parameter('hoop_x', value=centro[0]), Parameter('hoop_y', value=centro[1]),
            Parameter('hoop_z', value=centro[2]), Parameter('hoop_yaw_deg', value=yaw),
            Parameter('goal_x', value=objetivo[0]), Parameter('goal_y', value=objetivo[1]),
            Parameter('goal_z', value=objetivo[2])])
        self.get_logger().info(f'Escenario sorteado: VENTANA {np.round(centro, 2).tolist()}, '
                               f'yaw {yaw:.0f}°; OBJETIVO {np.round(objetivo, 2).tolist()}')

    def _random(self):
        if self.get_parameter('mode').value != 'random':
            return
        if not self.sorteado:
            # Al arrancar: se espera a ver a todos los drones en sus pads para validar.
            if len(self.pads) == len(comun.p(self, 'drones')):
                self._sortear()
                self.sorteado = True
            return
        periodo = self.get_parameter('random_move_period').value
        en_vuelo = self.estado not in ('', 'ESPERANDO_DATOS', 'LISTO', 'PLAN_INVALIDO', 'FIN',
                                       'ENTRE_NIVELES', 'EMERGENCIA')
        if periodo <= 0 or not en_vuelo or self.estado in QUIETOS:
            return
        ahora = self.get_clock().now()
        if self.ultimo_movimiento is not None and \
                (ahora - self.ultimo_movimiento).nanoseconds * 1e-9 < periodo:
            return
        if self.ultimo_movimiento is None:
            self.ultimo_movimiento = ahora
            return
        self.ultimo_movimiento = ahora
        # Corrimiento sobre la línea de la pared (el ángulo no cambia), dentro del rango.
        centro, yaw, objetivo = self._valores()
        n = normal_del_aro(cuaternion_yaw(math.radians(yaw)), 'x')
        u = np.array([-n[1], n[0], 0.0])
        amp = self.get_parameter('random_move_amplitude').value
        lo_x, hi_x = self.get_parameter('random_hoop_x').value
        for _ in range(50):
            nuevo = np.array(centro) + self.rng.uniform(-amp, amp) * u
            if lo_x <= nuevo[0] <= hi_x and self._valido(nuevo, yaw, objetivo):
                break
        else:
            return
        self.set_parameters([Parameter('hoop_x', value=float(nuevo[0])),
                             Parameter('hoop_y', value=float(nuevo[1]))])
        self.get_logger().info(f'VENTANA movida en vuelo a {np.round(nuevo, 2).tolist()} '
                               f'(estado {self.estado})')


def main():
    rclpy.init()
    nodo = Escenario()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as e:
        if rclpy.ok() and 'Unable to convert call argument' not in str(e):
            raise
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
