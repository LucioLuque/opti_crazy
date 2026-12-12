"""Parada de emergencia.

Vigila la pose de todos los drones y, ante cualquiera de estas situaciones, aterriza a TODOS
en el lugar y muestra el motivo en pantalla (log en rojo, tópico y texto en RViz):
  1. un CF choca con la PARED: está dentro del espesor de la pared y fuera de la VENTANA;
  2. un CF sale del ENTORNO;
  3. no llega la pose de un CF durante más de `pose_timeout` (0,2 s);
  4. dos CF quedan a menos de `min_distance` (0,15 m).
  5. caída: con la misión en vuelo, un CF baja de `fall_z` fuera del despegue y el aterrizaje;
  6. desvío: un CF queda a más de `max_tracking_error` de su setpoint de cmd_full_state
     durante más de `tracking_time` (el dron no está siguiendo lo que se le manda);
  7. aterrizaje por pedido del operador (`/safety/abort`).

Actúa si algún dron está en el aire o si la misión está en vuelo (según /mission/state: así
se detecta también un dron que se cayó). En el piso, sin misión en vuelo, los problemas solo
se avisan. Una vez disparada, la emergencia queda fija hasta reiniciar el nodo.

Para aterrizar: primero se publica la emergencia (así el mission_manager deja de mandar
setpoints), después notify_setpoints_stop a cada dron y recién después land. No depende del
mission_manager: si ese nodo se cuelga, este igual aterriza a todos.
"""
import itertools
import re

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from builtin_interfaces.msg import Duration
from crazyflie_interfaces.msg import FullState
from crazyflie_interfaces.srv import Land, NotifySetpointsStop
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from hoop_mission import shared

# Estados del mission_manager en los que no se está volando (o se está despegando / aterrizando).
NOT_FLYING_STATES = ('', 'ESPERANDO_DATOS', 'LISTO', 'ARMAR_MOTORES', 'PLAN_INVALIDO', 'FIN',
                     'ENTRE_NIVELES', 'EMERGENCIA', 'DESPEGAR', 'ATERRIZAR')
# Estados con todos los drones apoyados según la misión (antes de arrancar, entre niveles y al
# terminar). Ahí un dron alto es alguien que lo levantó con la mano (10/12: 24 s después del FIN
# saltó la emergencia con cf2 y cf3 a 1,2 m): solo se avisa, no se dispara la emergencia.
GROUND_STATES = ('ESPERANDO_DATOS', 'LISTO', 'ARMAR_MOTORES', 'PLAN_INVALIDO', 'FIN',
                 'ENTRE_NIVELES')


class Safety(Node):

    def __init__(self):
        super().__init__('safety')
        shared.declare_mission_parameters(self)
        shared.declare_planner_parameters(self)  # ENTORNO, espesor de la PARED, drone_radius
        shared.follow_mission_geofence(self)  # el ENTORNO que arma la misión desde los pads
        self.declare_parameter('pose_timeout', 0.2)    # [s]
        self.declare_parameter('min_distance', 0.15)   # [m]
        self.declare_parameter('airborne_z', 0.15)     # por encima de esto, el dron está volando [m]
        self.declare_parameter('floor_tolerance', 0.05)  # cuánto por debajo del piso se acepta [m]
        self.declare_parameter('ground_z', 0.0)        # altura a la que se aterriza [m]
        self.declare_parameter('land_speed', 0.3)      # para la duración del aterrizaje [m/s]
        # Pausa entre el último setpoint del mission_manager y el notify + land [s].
        self.declare_parameter('land_notify_delay', 0.3)
        # Cuánto sigue valiendo el último setpoint después del notify, hasta que llega el land [ms].
        self.declare_parameter('notify_remain_valid_ms', 1000)
        self.declare_parameter('check_rate', 50.0)     # [Hz]
        self.declare_parameter('fall_z', 0.3)          # [m] por debajo, en vuelo, es caída
        self.declare_parameter('max_tracking_error', 0.3)  # [m] distancia al setpoint
        self.declare_parameter('tracking_time', 0.5)   # [s] cuánto tiene que durar el desvío

        self.drones = list(shared.param_value(self, 'drones'))
        self.poses = {}            # dron -> np.array
        self.last_seen = {}        # dron -> instante de la última pose
        self.hoop_pose = None
        self.airborne = False
        self.triggered = None      # el motivo, una vez disparada la emergencia
        self.warned = set()        # motivos ya avisados con los drones en el piso
        self.mission_state = ''
        self.active_drones = None  # drones que vuelan en el nivel actual (None: todos)
        self.setpoints = {}        # dron -> (np.array, instante) del último cmd_full_state
        self.deviation_since = {}  # dron -> desde cuándo está lejos de su setpoint

        self.mocap = shared.MocapInput(self, self.drones, on_drone=self._on_pose,
                                       on_hoop=lambda m, _source: self._on_hoop(m))
        self.create_subscription(
            String, shared.STATE_TOPIC,
            lambda m: setattr(self, 'mission_state', shared.state_name(m.data)),
            shared.QOS_LATCHED)
        self.create_subscription(
            String, shared.ACTIVE_DRONES_TOPIC,
            lambda m: setattr(self, 'active_drones', [x for x in m.data.split(',') if x] or None),
            shared.QOS_LATCHED)
        for d in self.drones:
            self.create_subscription(FullState, shared.topic(self, 'cmd_full_state_topic', d),
                                     lambda m, d=d: self._on_setpoint(d, m), 10)
        self.pub_emergency = self.create_publisher(
            String, shared.param_value(self, 'emergency_topic'), shared.QOS_LATCHED)
        prefix = {d: shared.topic(self, 'srv_prefix', d) for d in self.drones}
        self.cli_land = {d: self.create_client(Land, prefix[d] + '/land') for d in self.drones}
        self.cli_notify = {d: self.create_client(NotifySetpointsStop,
                                                 prefix[d] + '/notify_setpoints_stop')
                           for d in self.drones}
        self.create_service(Trigger, '/safety/abort', self._on_abort)
        self.create_timer(1.0 / self.get_parameter('check_rate').value, self._check)
        self.get_logger().info('Seguridad activa: pared, ENTORNO, pose perdida, distancia '
                               'entre CF, caída y desvío del setpoint')

    # entradas

    def _on_pose(self, drone, msg):
        self.poses[drone] = shared.pose_to_np(msg.pose)
        self.last_seen[drone] = self.get_clock().now()

    def _on_hoop(self, msg):
        self.hoop_pose = msg.pose

    def _on_setpoint(self, drone, msg):
        self.setpoints[drone] = (shared.pose_to_np(msg.pose), self.get_clock().now())

    def _on_abort(self, request, response):
        self._trigger('aterrizaje pedido por el operador')
        response.success, response.message = True, 'aterrizando a todos'
        return response

    def mission_in_flight(self):
        """Estados del mission_manager con los drones volando (sin despegue ni aterrizaje)."""
        return self.mission_state not in NOT_FLYING_STATES

    # chequeos

    def problems(self):
        """Lista de motivos de emergencia con lo que se sabe ahora."""
        params = shared.read_planner_parameters(self)
        now = self.get_clock().now()
        return (self._check_poses_and_environment(params, now) + self._check_wall(params)
                + self._check_fall() + self._check_deviation(now) + self._check_distance())

    def _check_poses_and_environment(self, params, now):
        """Pose perdida y fuera del ENTORNO."""
        reasons = []
        timeout = self.get_parameter('pose_timeout').value
        low, high = np.array(params.geofence_min), np.array(params.geofence_max)
        # Apoyado en el piso, el mocap puede dar z apenas negativo: no es salir del ENTORNO.
        low[2] -= self.get_parameter('floor_tolerance').value
        for d in self.drones:
            if d not in self.last_seen:
                reasons.append(f'{d}: nunca llegó su pose')
                continue
            age = (now - self.last_seen[d]).nanoseconds * 1e-9
            if age > timeout:
                reasons.append(f'{d}: {age:.2f} s sin pose (máximo {timeout} s)')
            q = self.poses[d]
            if np.any(q < low) or np.any(q > high):
                reasons.append(f'{d} fuera del ENTORNO en {np.round(q, 2).tolist()}')
        return reasons

    def _check_wall(self, params):
        """Choque con la PARED: dentro de su espesor y fuera del cilindro de la VENTANA."""
        if self.hoop_pose is None:
            return []
        reasons = []
        hoop = shared.hoop_from_pose(self, self.hoop_pose)
        for d, q in self.poses.items():
            rel = q - hoop.center
            plane_dist = abs(float(np.dot(rel, hoop.normal)))
            radial = float(np.linalg.norm(rel - np.dot(rel, hoop.normal) * hoop.normal))
            if plane_dist < params.wall_thickness / 2 + params.drone_radius and \
                    radial > hoop.radius - params.drone_radius:
                reasons.append(f'{d} chocó la PARED (a {plane_dist:.2f} m del plano, '
                               f'{radial:.2f} m del centro de la VENTANA)')
        return reasons

    def _check_fall(self):
        """Caída: la misión dice que están volando y el dron está casi en el piso."""
        if not self.mission_in_flight() or self.mission_state == 'ESTABILIZAR':
            return []
        reasons = []
        fall_z = self.get_parameter('fall_z').value
        for d, q in self.poses.items():
            if self.active_drones is not None and d not in self.active_drones:
                continue  # está en su lugar: en este nivel no vuela
            if q[2] < fall_z:
                reasons.append(f'{d} se cayó: z = {q[2]:.2f} m en {self.mission_state}')
        return reasons

    def _check_deviation(self, now):
        """Desvío: el dron está lejos del setpoint que se le está mandando, hace un rato."""
        reasons = []
        limit = self.get_parameter('max_tracking_error').value
        for d, (setpoint, t_setpoint) in self.setpoints.items():
            # Sin pose, o sin setpoints recientes (no se está mandando nada): no se mide.
            if d not in self.poses or (now - t_setpoint).nanoseconds * 1e-9 > 0.5:
                self.deviation_since.pop(d, None)
                continue
            error = float(np.linalg.norm(self.poses[d] - setpoint))
            if error <= limit:
                self.deviation_since.pop(d, None)
                continue
            since = self.deviation_since.setdefault(d, now)
            duration = (now - since).nanoseconds * 1e-9
            if duration >= self.get_parameter('tracking_time').value:
                reasons.append(f'{d} a {error:.2f} m de su setpoint durante {duration:.1f} s '
                               f'(máximo {limit} m)')
        return reasons

    def _check_distance(self):
        """Dos CF demasiado cerca."""
        reasons = []
        minimum = self.get_parameter('min_distance').value
        for a, b in itertools.combinations(sorted(self.poses), 2):
            dist = float(np.linalg.norm(self.poses[a] - self.poses[b]))
            if dist < minimum:
                reasons.append(f'{a} y {b} a {dist:.2f} m (mínimo {minimum} m)')
        return reasons

    def _check(self):
        """Se llama `check_rate` veces por segundo: revisa y, si hace falta, dispara."""
        if self.triggered:
            return
        # En el aire = algún dron (según su última pose) está por encima de airborne_z. No queda
        # fijo: después de aterrizar se desarma solo. Si un dron pierde la pose en el aire, su
        # última z sigue alta y la emergencia salta igual. Con la misión en un estado con los
        # drones apoyados (GROUND_STATES) no cuenta la pose: los están moviendo con la mano.
        airborne_z = self.get_parameter('airborne_z').value
        high = any(q[2] > airborne_z for q in self.poses.values())
        self.airborne = self.mission_in_flight() or \
            (high and self.mission_state not in GROUND_STATES)
        reasons = self.problems()
        if not reasons:
            return
        if self.airborne:
            self._trigger(reasons[0] if len(reasons) == 1 else '; '.join(reasons[:3]))
        else:
            for r in reasons:  # en el piso solo se avisa, una vez por motivo
                key = re.sub(r'[-\d.]+', '#', r)  # mismo motivo aunque cambien los números
                if key not in self.warned:
                    self.warned.add(key)
                    self.get_logger().warn(f'(en el piso, no se actúa) {r}')

    # ------------------------------------------------------------ emergencia

    def _trigger(self, reason):
        if self.triggered:
            return
        self.triggered = reason
        self.get_logger().error('=' * 70)
        self.get_logger().error(f'PARADA DE EMERGENCIA: {reason}')
        self.get_logger().error('Aterrizando a todos los CF')
        self.get_logger().error('=' * 70)
        self.pub_emergency.publish(String(data=reason))
        # Un instante para que el mission_manager deje de mandar setpoints y no quede ninguno en
        # camino: si uno llega al dron después del notify, el firmware ignora el land.
        self._land_timer = self.create_timer(
            float(self.get_parameter('land_notify_delay').value), self._land_all)

    def _land_all(self):
        self._land_timer.cancel()
        ground = float(self.get_parameter('ground_z').value)
        speed = float(self.get_parameter('land_speed').value)
        for d in self.drones:
            z = float(self.poses.get(d, np.array([0, 0, 2.0]))[2])
            duration = max(1.5, (z - ground) / speed)
            sec = int(duration)
            request = Land.Request(height=ground,
                                   duration=Duration(sec=sec, nanosec=int((duration - sec) * 1e9)))
            if self.cli_notify[d].service_is_ready():
                future = self.cli_notify[d].call_async(
                    NotifySetpointsStop.Request(
                        remain_valid_millisecs=int(
                            self.get_parameter('notify_remain_valid_ms').value)))
                future.add_done_callback(lambda _f, d=d, request=request:
                                         self.cli_land[d].call_async(request))
            else:
                self.cli_land[d].call_async(request)  # sin notify disponible, land directo


def main():
    rclpy.init()
    node = Safety()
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
