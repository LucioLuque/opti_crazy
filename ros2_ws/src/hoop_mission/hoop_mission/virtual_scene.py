"""Escena virtual: la VENTANA y el OBJETIVO cuando no son reales.

Publica la pose de la VENTANA (`hoop_topic`, como el OptiTrack del lab) y el OBJETIVO
(`goal_topic`). Dos modos (`mode`):

  manual:  en RViz aparecen dos marcadores interactivos. La VENTANA se arrastra con las flechas
           (x, y, z) y se gira con el anillo (yaw); el OBJETIVO, con sus flechas. También se
           pueden cambiar los parámetros: ros2 param set /virtual_scene hoop_x 0.5
  random:  la VENTANA y el OBJETIVO se ubican al azar (dentro de rangos razonables y solo en
           lugares donde el planificador encuentra un plan válido). Se vuelven a sortear entre
           niveles (`random_between_levels`). Con `random_move_period` > 0, además la VENTANA
           se corre sola durante el vuelo cada tantos segundos, sobre la línea de la pared,
           pero nunca mientras los drones esperan para cruzar o cruzan (para probar la
           replanificación).
`seed` fija la secuencia de sorteos (para repetir una prueba).

En la simulación publica las dos cosas. En el lab (lab.launch.py) se usa en modo manual y solo
con lo que sea virtual: `publish_hoop` y `publish_goal` (virtual_hoop:=true y
virtual_goal:=true).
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

from hoop_mission import shared
from hoop_mission.geometry import hoop_normal, yaw_quaternion
from hoop_mission.planner import Hoop, InvalidPlan, Planner

# Durante estos estados la VENTANA no se mueve sola (esperando para cruzar y cruzando).
STILL_STATES = ('ESPERAR_ARO_QUIETO', 'CRUZAR')
# Estados de la misión en los que nadie vuela: ahí la VENTANA tampoco se mueve sola.
GROUNDED_STATES = ('', 'ESPERANDO_DATOS', 'LISTO', 'ARMAR_MOTORES', 'PLAN_INVALIDO', 'FIN',
                   'ENTRE_NIVELES', 'EMERGENCIA')


def place_pose(pose, center, yaw_deg):
    """Pone en `pose` la posición `center` y un giro horizontal de `yaw_deg` grados."""
    pose.position = Point(x=float(center[0]), y=float(center[1]), z=float(center[2]))
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = \
        yaw_quaternion(math.radians(yaw_deg))


class VirtualScene(Node):

    def __init__(self):
        super().__init__('virtual_scene')
        shared.declare_mission_parameters(self)
        shared.declare_planner_parameters(self)
        shared.follow_mission_geofence(self)  # el ENTORNO que arma la misión desde los pads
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
        # Qué publica este nodo (en la simulación, las dos cosas). En el lab se elige cada una por
        # separado: lo que no se publica acá es lo real (VENTANA del OptiTrack, OBJETIVO fijo).
        self.declare_parameter('publish_hoop', True)
        self.declare_parameter('publish_goal', True)
        # El OBJETIVO arranca en el parámetro `goal` en vez de goal_x/y/z (en el lab).
        self.declare_parameter('goal_from_param', False)
        # Con la VENTANA real (publish_hoop false): al verla por primera vez, el OBJETIVO se pone
        # esta distancia detrás de ella, del lado contrario a los drones y a la altura de su
        # centro. 0 = no (queda donde diga goal / goal_x,y,z).
        self.declare_parameter('goal_behind_hoop', 0.0)  # [m]
        self._goal_placed = False
        self.with_hoop = self.get_parameter('publish_hoop').value
        self.with_goal = self.get_parameter('publish_goal').value
        if self.get_parameter('goal_from_param').value:
            g = [float(v) for v in shared.param_value(self, 'goal')]
            self.set_parameters([Parameter('goal_x', value=g[0]), Parameter('goal_y', value=g[1]),
                                 Parameter('goal_z', value=g[2])])

        seed = self.get_parameter('seed').value
        self.rng = random.Random(seed if seed else None)
        self.origins = {}          # dron -> posición apoyado (para validar los sorteos)
        self.mission_state = ''
        self.drawn = False         # ya se hizo el primer sorteo (modo random)
        self.last_move = None      # última vez que se movió la VENTANA en vuelo (modo random)
        self._last_goal = None
        self._t_goal = None
        self._from_marker = False  # el cambio de parámetros viene de arrastrar en RViz
        self._markers_pending = False

        self.pub_hoop = self.create_publisher(
            PoseStamped, shared.param_value(self, 'hoop_topic'),
            shared.QOS_POSES) if self.with_hoop else None
        self.pub_goal = None
        if self.with_goal and shared.param_value(self, 'goal_topic'):
            self.pub_goal = self.create_publisher(
                PoseStamped, shared.param_value(self, 'goal_topic'), shared.QOS_LATCHED)
        place_goal = (self.with_goal and not self.with_hoop and
                      self.get_parameter('goal_behind_hoop').value > 0)
        self.mocap = shared.MocapInput(
            self, shared.param_value(self, 'drones'), on_drone=self._on_pose,
            on_hoop=(lambda m, _source: self._place_goal_behind(m)) if place_goal else None)
        self.create_subscription(String, shared.STATE_TOPIC, self._on_state, shared.QOS_LATCHED)

        self.server = InteractiveMarkerServer(self, 'virtual_scene')
        self._create_markers()
        self.add_on_set_parameters_callback(self._on_params_changed)
        self.create_timer(1.0 / self.get_parameter('rate').value, self._publish)
        self.create_timer(0.5, self._random_tick)
        self.create_timer(0.1, self._update_markers)
        self.get_logger().info(f'Escena virtual en modo {self.get_parameter("mode").value}')

    # ------------------------------------------------------------ entradas

    def _on_pose(self, drone, msg):
        q = shared.pose_to_np(msg.pose)
        if q[2] < shared.GROUND_Z_MAX:
            self.origins[drone] = q

    def _place_goal_behind(self, msg):
        """Una sola vez: el OBJETIVO detrás de la VENTANA real, del lado contrario a los drones."""
        if self._goal_placed or not self.origins:
            return
        hoop = shared.hoop_from_pose(self, msg.pose)
        center, normal = np.asarray(hoop.center, dtype=float), np.asarray(hoop.normal, dtype=float)
        pads = np.mean(list(self.origins.values()), axis=0)
        side = 1.0 if np.dot(pads - center, normal) >= 0 else -1.0  # lado de los drones
        goal = center - side * float(self.get_parameter('goal_behind_hoop').value) * normal
        goal[2] = max(float(center[2]), float(self.get_parameter('min_flight_z').value))
        self._goal_placed = True
        self.set_parameters([Parameter('goal_x', value=float(goal[0])),
                             Parameter('goal_y', value=float(goal[1])),
                             Parameter('goal_z', value=float(goal[2]))])
        self.get_logger().info(f'OBJETIVO detrás de la VENTANA: {np.round(goal, 2).tolist()} '
                               '(se puede arrastrar en RViz)')

    def _on_state(self, msg):
        previous, self.mission_state = self.mission_state, shared.state_name(msg.data)
        if self.mission_state == 'ENTRE_NIVELES' and previous != 'ENTRE_NIVELES' and \
                self.get_parameter('mode').value == 'random' and \
                self.get_parameter('random_between_levels').value:
            self._draw()

    # ------------------------------------------------------------ publicación

    def _values(self):
        """(centro de la VENTANA, su yaw en grados, OBJETIVO) según los parámetros."""
        g = self.get_parameter
        return ([g('hoop_x').value, g('hoop_y').value, g('hoop_z').value],
                g('hoop_yaw_deg').value, [g('goal_x').value, g('goal_y').value, g('goal_z').value])

    def _publish(self):
        center, yaw, goal = self._values()
        stamp = self.get_clock().now().to_msg()
        frame = shared.param_value(self, 'world_frame')
        if self.pub_hoop is not None:
            msg = PoseStamped()
            msg.header.stamp, msg.header.frame_id = stamp, frame
            place_pose(msg.pose, center, yaw)
            self.pub_hoop.publish(msg)
        # El OBJETIVO se publica cuando cambia y además cada 0,2 s, así lo reciben también los
        # nodos que arrancan después (los suscriptores no guardan el último mensaje).
        now = self.get_clock().now()
        repeat = self._t_goal is None or (now - self._t_goal).nanoseconds > 2e8
        if self.pub_goal is not None and (goal != self._last_goal or repeat):
            self._t_goal = now
            msg = PoseStamped()
            msg.header.stamp, msg.header.frame_id = stamp, frame
            msg.pose.position = Point(x=float(goal[0]), y=float(goal[1]), z=float(goal[2]))
            msg.pose.orientation.w = 1.0
            self.pub_goal.publish(msg)
            self._last_goal = list(goal)

    # ------------------------------------------------------------ marcadores interactivos

    def _create_markers(self):
        center, yaw, goal = self._values()
        frame = shared.param_value(self, 'world_frame')

        hoop = InteractiveMarker()
        hoop.header.frame_id, hoop.name = frame, 'hoop'
        hoop.description = ''  # el nombre y la posición los escribe viz
        hoop.scale = 0.8
        disc = Marker(type=Marker.CYLINDER)
        r = float(shared.param_value(self, 'hoop_radius'))
        # Disco en el plano de la ventana: el cilindro tiene el eje en z; se lo acuesta sobre x.
        disc.scale.x = disc.scale.y = 2 * r
        disc.scale.z = 0.02
        disc.pose.orientation.y = math.sin(math.pi / 4)
        disc.pose.orientation.w = math.cos(math.pi / 4)
        disc.color.r, disc.color.g, disc.color.b, disc.color.a = 0.9, 0.2, 0.2, 0.3
        hoop.controls.append(InteractiveMarkerControl(always_visible=True, markers=[disc]))
        for name, (x, y, z), mode in (
                ('move_x', (1.0, 0.0, 0.0), InteractiveMarkerControl.MOVE_AXIS),
                ('move_y', (0.0, 0.0, 1.0), InteractiveMarkerControl.MOVE_AXIS),
                ('move_z', (0.0, 1.0, 0.0), InteractiveMarkerControl.MOVE_AXIS),
                ('rotate', (0.0, 1.0, 0.0), InteractiveMarkerControl.ROTATE_AXIS)):
            c = InteractiveMarkerControl(name=name, interaction_mode=mode)
            # Orientación del control: el eje del control es su x (cuaternión que lleva x a (x,y,z)).
            c.orientation.w, c.orientation.x, c.orientation.y, c.orientation.z = 1.0, x, y, z
            c.orientation_mode = InteractiveMarkerControl.FIXED
            hoop.controls.append(c)
        place_pose(hoop.pose, center, yaw)
        if self.with_hoop:
            self.server.insert(hoop, feedback_callback=self._on_hoop_dragged)

        goal_marker = InteractiveMarker()
        goal_marker.header.frame_id, goal_marker.name = frame, 'goal'
        goal_marker.description = ''
        goal_marker.scale = 0.4
        sphere = Marker(type=Marker.SPHERE)
        sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.14
        sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = 0.9, 0.6, 0.1, 0.6
        goal_marker.controls.append(InteractiveMarkerControl(always_visible=True, markers=[sphere]))
        for name, (x, y, z) in (('move_x', (1.0, 0.0, 0.0)), ('move_y', (0.0, 0.0, 1.0)),
                                ('move_z', (0.0, 1.0, 0.0))):
            c = InteractiveMarkerControl(name=name,
                                         interaction_mode=InteractiveMarkerControl.MOVE_AXIS)
            c.orientation.w, c.orientation.x, c.orientation.y, c.orientation.z = 1.0, x, y, z
            c.orientation_mode = InteractiveMarkerControl.FIXED
            goal_marker.controls.append(c)
        goal_marker.pose.position = Point(x=float(goal[0]), y=float(goal[1]), z=float(goal[2]))
        goal_marker.pose.orientation.w = 1.0
        if self.with_goal:
            self.server.insert(goal_marker, feedback_callback=self._on_goal_dragged)
        self.server.applyChanges()

    def _on_hoop_dragged(self, feedback):
        p, q = feedback.pose.position, feedback.pose.orientation
        yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))
        self._set_from_marker(hoop_x=p.x, hoop_y=p.y, hoop_z=p.z, hoop_yaw_deg=yaw)

    def _on_goal_dragged(self, feedback):
        p = feedback.pose.position
        self._set_from_marker(goal_x=p.x, goal_y=p.y, goal_z=p.z)

    def _set_from_marker(self, **values):
        self._from_marker = True
        self.set_parameters([Parameter(k, value=float(v)) for k, v in values.items()])
        self._from_marker = False

    def _on_params_changed(self, params):
        """Si cambian por `ros2 param set` o por el sorteo, se mueven los marcadores."""
        if not self._from_marker:
            self._markers_pending = True  # el timer de 10 Hz los mueve
        return SetParametersResult(successful=True)

    def _update_markers(self):
        if not self._markers_pending:
            return
        self._markers_pending = False
        center, yaw, goal = self._values()
        if self.with_hoop:
            hoop_pose = Pose()
            place_pose(hoop_pose, center, yaw)
            self.server.setPose('hoop', hoop_pose)
        if self.with_goal:
            goal_pose = Pose()
            goal_pose.position = Point(x=float(goal[0]), y=float(goal[1]), z=float(goal[2]))
            goal_pose.orientation.w = 1.0
            self.server.setPose('goal', goal_pose)
        self.server.applyChanges()

    # ------------------------------------------------------------ modo random

    def _is_valid(self, center, yaw, goal):
        """¿El planificador encuentra un plan con esta VENTANA y este OBJETIVO?"""
        if not self.origins:
            return True
        n = hoop_normal(yaw_quaternion(math.radians(yaw)), 'x')
        hoop = Hoop(np.array(center, dtype=float), n, float(shared.param_value(self, 'hoop_radius')))
        try:
            Planner(shared.read_planner_parameters(self)).plan_mission(self.origins, hoop, goal)
            return True
        except InvalidPlan:
            return False

    def _draw(self):
        """Sortea la VENTANA y el OBJETIVO (hasta 200 intentos, hasta uno con plan válido)."""
        def uniform(name):
            return self.rng.uniform(*self.get_parameter(name).value)
        for _ in range(200):
            center = [uniform('random_hoop_x'), uniform('random_hoop_y'), uniform('random_hoop_z')]
            yaw = uniform('random_hoop_yaw_deg')
            goal = [uniform('random_goal_x'), uniform('random_goal_y'), uniform('random_goal_z')]
            if self._is_valid(center, yaw, goal):
                break
        else:
            self.get_logger().warn('no encontré una escena válida en 200 intentos; uso la última')
        self.set_parameters([
            Parameter('hoop_x', value=center[0]), Parameter('hoop_y', value=center[1]),
            Parameter('hoop_z', value=center[2]), Parameter('hoop_yaw_deg', value=yaw),
            Parameter('goal_x', value=goal[0]), Parameter('goal_y', value=goal[1]),
            Parameter('goal_z', value=goal[2])])
        self.get_logger().info(f'Escena sorteada: VENTANA {np.round(center, 2).tolist()}, '
                               f'yaw {yaw:.0f}°; OBJETIVO {np.round(goal, 2).tolist()}')

    def _random_tick(self):
        """Cada 0,5 s en modo random: el primer sorteo y, en vuelo, correr la VENTANA."""
        if self.get_parameter('mode').value != 'random':
            return
        if not self.drawn:
            # Al arrancar: se espera a ver a todos los drones apoyados para validar.
            if len(self.origins) == len(shared.param_value(self, 'drones')):
                self._draw()
                self.drawn = True
            return
        period = self.get_parameter('random_move_period').value
        in_flight = self.mission_state not in GROUNDED_STATES
        if period <= 0 or not in_flight or self.mission_state in STILL_STATES:
            return
        now = self.get_clock().now()
        if self.last_move is None:
            self.last_move = now
            return
        if (now - self.last_move).nanoseconds * 1e-9 < period:
            return
        self.last_move = now
        self._move_hoop_along_wall()

    def _move_hoop_along_wall(self):
        """Corre la VENTANA sobre la línea de la pared (el ángulo no cambia), dentro del rango."""
        center, yaw, goal = self._values()
        n = hoop_normal(yaw_quaternion(math.radians(yaw)), 'x')
        along_wall = np.array([-n[1], n[0], 0.0])
        amplitude = self.get_parameter('random_move_amplitude').value
        low_x, high_x = self.get_parameter('random_hoop_x').value
        for _ in range(50):
            new_center = np.array(center) + self.rng.uniform(-amplitude, amplitude) * along_wall
            if low_x <= new_center[0] <= high_x and self._is_valid(new_center, yaw, goal):
                break
        else:
            return
        self.set_parameters([Parameter('hoop_x', value=float(new_center[0])),
                             Parameter('hoop_y', value=float(new_center[1]))])
        self.get_logger().info(f'VENTANA movida en vuelo a {np.round(new_center, 2).tolist()} '
                               f'(estado {self.mission_state})')


def main():
    rclpy.init()
    node = VirtualScene()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as e:
        if rclpy.ok() and 'Unable to convert call argument' not in str(e):
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
