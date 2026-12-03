"""Parada de emergencia (consigna 3.2).

Vigila la pose de todos los drones y, ante cualquiera de estas situaciones, aterriza a TODOS
en el lugar y muestra el motivo en pantalla (log en rojo, tópico y texto en RViz):
  1. un CF choca con la PARED: está dentro del espesor de la pared y fuera de la VENTANA;
  2. un CF sale del ENTORNO;
  3. no llega la pose de un CF durante más de `pose_timeout` (0,2 s);
  4. dos CF quedan a menos de `min_distance` (0,15 m).
Además (la consigna permite agregar mecanismos):
  5. caída: con la misión en vuelo, un CF baja de `fall_z` fuera del despegue y el aterrizaje;
  6. desvío: un CF queda a más de `max_tracking_error` de su setpoint de cmd_full_state
     durante más de `tracking_time` (el dron no está siguiendo lo que se le manda);
  7. aterrizaje por pedido del operador (`/seguridad/abortar`).

Actúa si algún dron está en el aire o si la misión está en vuelo (según /mision/estado: así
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
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from mision_aro import comun, ros_params


class Safety(Node):

    def __init__(self):
        super().__init__('safety')
        comun.declarar(self)
        ros_params.declarar(self)  # ENTORNO (geofence_min/max), espesor de la PARED, r_dron
        self.declare_parameter('pose_timeout', 0.2)    # [s] consigna 3.2.3
        self.declare_parameter('min_distance', 0.15)   # [m] consigna 3.2.4
        self.declare_parameter('airborne_z', 0.15)     # por encima de esto, el dron está volando [m]
        self.declare_parameter('floor_tolerance', 0.05)  # cuánto por debajo del piso se acepta [m]
        self.declare_parameter('ground_z', 0.0)        # altura a la que se aterriza [m]
        self.declare_parameter('land_speed', 0.3)      # para la duración del aterrizaje [m/s]
        self.declare_parameter('check_rate', 50.0)     # [Hz]
        self.declare_parameter('fall_z', 0.3)          # [m] por debajo, en vuelo, es caída
        self.declare_parameter('max_tracking_error', 0.3)  # [m] distancia al setpoint
        self.declare_parameter('tracking_time', 0.5)   # [s] cuánto tiene que durar el desvío

        self.drones = list(comun.p(self, 'drones'))
        self.pose = {}       # dron -> np.array
        self.visto = {}      # dron -> instante de la última pose
        self.aro_pose = None
        self.en_el_aire = False
        self.disparada = None
        self.avisos = set()
        self.estado = ''
        self.activos = None  # drones que vuelan en el nivel actual (None: todos)
        self.setpoint = {}   # dron -> (np.array, instante) del último cmd_full_state
        self.desvio_desde = {}

        for d in self.drones:
            self.create_subscription(PoseStamped, comun.topico(self, 'pose_topic', d),
                                     lambda m, d=d: self._pose(d, m), comun.QOS_POSES)
        self.create_subscription(PoseStamped, comun.p(self, 'hoop_topic'), self._aro,
                                 comun.QOS_POSES)
        self.create_subscription(String, '/mision/estado',
                                 lambda m: setattr(self, 'estado', comun.nombre_estado(m.data)),
                                 comun.QOS_LATCHED)
        self.create_subscription(String, '/mision/activos',
                                 lambda m: setattr(self, 'activos',
                                                   [x for x in m.data.split(',') if x] or None),
                                 comun.QOS_LATCHED)
        for d in self.drones:
            self.create_subscription(FullState, comun.topico(self, 'cmd_full_state_topic', d),
                                     lambda m, d=d: self._setpoint(d, m), 10)
        self.pub = self.create_publisher(String, comun.p(self, 'emergency_topic'),
                                         comun.QOS_LATCHED)
        pre = {d: comun.topico(self, 'srv_prefix', d) for d in self.drones}
        self.cli_land = {d: self.create_client(Land, pre[d] + '/land') for d in self.drones}
        self.cli_notify = {d: self.create_client(NotifySetpointsStop,
                                                 pre[d] + '/notify_setpoints_stop')
                           for d in self.drones}
        self.create_service(Trigger, '/seguridad/abortar', self._abortar)
        self.create_timer(1.0 / self.get_parameter('check_rate').value, self._revisar)
        self.get_logger().info('Seguridad activa: pared, ENTORNO, pose perdida, distancia '
                               'entre CF, caída y desvío del setpoint')

    def _pose(self, dron, msg):
        self.pose[dron] = comun.pose_a_np(msg.pose)
        self.visto[dron] = self.get_clock().now()

    def _aro(self, msg):
        self.aro_pose = msg.pose

    def _setpoint(self, dron, msg):
        self.setpoint[dron] = (comun.pose_a_np(msg.pose), self.get_clock().now())

    def mision_en_vuelo(self):
        """Estados del mission_manager con los drones volando (sin despegue ni aterrizaje)."""
        return self.estado not in ('', 'ESPERANDO_DATOS', 'LISTO', 'PLAN_INVALIDO', 'FIN',
                                   'ENTRE_NIVELES', 'EMERGENCIA', 'DESPEGAR',
                                   'ATERRIZAR')

    def _abortar(self, request, response):
        self._disparar('aterrizaje pedido por el operador')
        response.success, response.message = True, 'aterrizando a todos'
        return response

    # ------------------------------------------------------------ chequeos

    def problemas(self):
        """Lista de motivos de emergencia con lo que se sabe ahora."""
        prm = ros_params.leer(self)
        motivos = []
        ahora = self.get_clock().now()
        timeout = self.get_parameter('pose_timeout').value
        lo, hi = np.array(prm.geofence_min), np.array(prm.geofence_max)
        # Apoyado en el piso, el mocap puede dar z apenas negativo: no es salir del ENTORNO.
        lo[2] -= self.get_parameter('floor_tolerance').value

        for d in self.drones:
            if d not in self.visto:
                motivos.append(f'{d}: nunca llegó su pose')
                continue
            edad = (ahora - self.visto[d]).nanoseconds * 1e-9
            if edad > timeout:
                motivos.append(f'{d}: {edad:.2f} s sin pose (máximo {timeout} s)')
            q = self.pose[d]
            if np.any(q < lo) or np.any(q > hi):
                motivos.append(f'{d} fuera del ENTORNO en {np.round(q, 2).tolist()}')

        if self.aro_pose is not None:
            aro = comun.aro_desde_pose(self, self.aro_pose)
            for d, q in self.pose.items():
                rel = q - aro.centro
                dist_plano = abs(float(np.dot(rel, aro.normal)))
                radial = float(np.linalg.norm(rel - np.dot(rel, aro.normal) * aro.normal))
                # Toca la placa de la pared y no está dentro del cilindro de la VENTANA.
                if dist_plano < prm.wall_thickness / 2 + prm.r_dron and \
                        radial > aro.radio - prm.r_dron:
                    motivos.append(f'{d} chocó la PARED (a {dist_plano:.2f} m del plano, '
                                   f'{radial:.2f} m del centro de la VENTANA)')

        # Caída: la misión dice que están volando y el dron está casi en el piso.
        if self.mision_en_vuelo() and self.estado != 'ESTABILIZAR':
            fall_z = self.get_parameter('fall_z').value
            for d, q in self.pose.items():
                if self.activos is not None and d not in self.activos:
                    continue  # está en su pad: en este nivel no vuela
                if q[2] < fall_z:
                    motivos.append(f'{d} se cayó: z = {q[2]:.2f} m en {self.estado}')

        # Desvío: el dron está lejos del setpoint que se le está mandando, hace un rato.
        lim = self.get_parameter('max_tracking_error').value
        for d, (sp, t_sp) in self.setpoint.items():
            if d not in self.pose or (ahora - t_sp).nanoseconds * 1e-9 > 0.5:
                self.desvio_desde.pop(d, None)
                continue
            err = float(np.linalg.norm(self.pose[d] - sp))
            if err <= lim:
                self.desvio_desde.pop(d, None)
                continue
            desde = self.desvio_desde.setdefault(d, ahora)
            dur = (ahora - desde).nanoseconds * 1e-9
            if dur >= self.get_parameter('tracking_time').value:
                motivos.append(f'{d} a {err:.2f} m de su setpoint durante {dur:.1f} s '
                               f'(máximo {lim} m)')

        minimo = self.get_parameter('min_distance').value
        for a, b in itertools.combinations(sorted(self.pose), 2):
            dist = float(np.linalg.norm(self.pose[a] - self.pose[b]))
            if dist < minimo:
                motivos.append(f'{a} y {b} a {dist:.2f} m (mínimo {minimo} m)')
        return motivos

    def _revisar(self):
        if self.disparada:
            return
        # En el aire = algún dron (según su última pose) está por encima de airborne_z. No queda
        # fijo: después de aterrizar se desarma solo. Si un dron pierde la pose en el aire, su
        # última z sigue alta y la emergencia salta igual.
        z_aire = self.get_parameter('airborne_z').value
        self.en_el_aire = any(q[2] > z_aire for q in self.pose.values()) or \
            self.mision_en_vuelo()
        motivos = self.problemas()
        if not motivos:
            return
        if self.en_el_aire:
            self._disparar(motivos[0] if len(motivos) == 1 else '; '.join(motivos[:3]))
        else:
            for m in motivos:  # en el piso solo se avisa, una vez por motivo
                clave = re.sub(r'[-\d.]+', '#', m)  # mismo motivo aunque cambien los números
                if clave not in self.avisos:
                    self.avisos.add(clave)
                    self.get_logger().warn(f'(en el piso, no se actúa) {m}')

    def _disparar(self, motivo):
        if self.disparada:
            return
        self.disparada = motivo
        self.get_logger().error('=' * 70)
        self.get_logger().error(f'PARADA DE EMERGENCIA: {motivo}')
        self.get_logger().error('Aterrizando a todos los CF')
        self.get_logger().error('=' * 70)
        self.pub.publish(String(data=motivo))
        # Un instante para que el mission_manager deje de mandar setpoints.
        self._timer_land = self.create_timer(0.1, self._aterrizar_todos)

    def _aterrizar_todos(self):
        self._timer_land.cancel()
        suelo = float(self.get_parameter('ground_z').value)
        vel = float(self.get_parameter('land_speed').value)
        for d in self.drones:
            z = float(self.pose.get(d, np.array([0, 0, 2.0]))[2])
            dur = max(1.5, (z - suelo) / vel)
            sec = int(dur)
            pedido = Land.Request(height=suelo, duration=Duration(sec=sec,
                                                                  nanosec=int((dur - sec) * 1e9)))
            if self.cli_notify[d].service_is_ready():
                futuro = self.cli_notify[d].call_async(
                    NotifySetpointsStop.Request(remain_valid_millisecs=100))
                futuro.add_done_callback(lambda _f, d=d, pedido=pedido:
                                         self.cli_land[d].call_async(pedido))
            else:
                self.cli_land[d].call_async(pedido)  # sin notify disponible, land directo


def main():
    rclpy.init()
    nodo = Safety()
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
