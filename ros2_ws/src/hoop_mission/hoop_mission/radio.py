"""Radio imperfecta, para probar robustez en simulación.

Se pone en el medio entre los nodos de la misión y los drones: ofrece los mismos servicios y
tópicos con otro prefijo (`in_prefix`, por defecto /radio/{name}) y los reenvía a los drones
(`out_prefix`, /{name}) con:
  latency, jitter      retraso de cada comando [s] (base + uniforme entre 0 y jitter)
  drop_prob            probabilidad de perder un setpoint de cmd_full_state
  outage_period        cada cuánto se corta la radio, para todos los drones a la vez [s]
  outage_duration      cuánto dura el corte [s]
Los servicios (arm, takeoff, land, go_to, notify_setpoints_stop) se retrasan pero no se pierden
(crazyswarm2 los reintenta). Durante un corte, quedan en espera hasta que vuelve la radio.

Además avisa cuándo el firmware real reaccionaría por falta de setpoints (supervisor.c:
0,5 s -> nivela el dron y deja de controlar la posición; 2 s -> corta los motores). El dron
simulado lo reproduce en sim_server.py.
"""
import random

import rclpy
from crazyflie_interfaces.msg import FullState
from crazyflie_interfaces.srv import Arm, GoTo, Land, NotifySetpointsStop, Takeoff
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from hoop_mission import shared

SERVICES = {'arm': Arm, 'takeoff': Takeoff, 'land': Land, 'go_to': GoTo,
            'notify_setpoints_stop': NotifySetpointsStop}
# Después de estos servicios el dron deja de recibir setpoints a propósito: no es un corte.
STREAM_ENDING_SERVICES = ('notify_setpoints_stop', 'land', 'takeoff')


class Radio(Node):

    def __init__(self):
        super().__init__('radio')
        shared.declare_mission_parameters(self, ['drones'])
        self.declare_parameter('in_prefix', '/radio/{name}')
        self.declare_parameter('out_prefix', '/{name}')
        self.declare_parameter('latency', 0.0)
        self.declare_parameter('jitter', 0.0)
        self.declare_parameter('drop_prob', 0.0)
        self.declare_parameter('outage_period', 0.0)
        self.declare_parameter('outage_duration', 0.0)
        self.declare_parameter('seed', 0)
        seed = self.get_parameter('seed').value
        self.rng = random.Random(seed if seed else None)

        self.pending = []           # (instante de entrega, función) a ejecutar
        self.outage_until = None
        self.next_outage = None
        self.last_setpoint = {}     # dron -> instante del último setpoint entregado
        self.last_delivery = {}     # dron -> instante de entrega del último mensaje en cola
        self.warning_level = {}     # dron -> nivel de aviso ya dado (0, 1, 2)

        self.pub_full_state = {}
        for d in shared.param_value(self, 'drones'):
            mission_side = self.get_parameter('in_prefix').value.format(name=d)
            drone_side = self.get_parameter('out_prefix').value.format(name=d)
            self.pub_full_state[d] = self.create_publisher(
                FullState, f'{drone_side}/cmd_full_state', 10)
            self.create_subscription(FullState, f'{mission_side}/cmd_full_state',
                                     lambda m, d=d: self._on_setpoint(d, m), 10)
            for name, kind in SERVICES.items():
                client = self.create_client(kind, f'{drone_side}/{name}')
                self.create_service(kind, f'{mission_side}/{name}',
                                    lambda req, res, c=client, d=d, n=name:
                                    self._on_service(c, req, res, d, n))
        self.create_timer(0.002, self._dispatch)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------ entradas (lado de la misión)

    def _on_setpoint(self, drone, msg):
        now = self._now()
        if self._in_outage(now):
            return
        if self.rng.random() < self.get_parameter('drop_prob').value:
            return
        self.pending.append((self._delivery_time(drone, now), lambda: self._deliver(drone, msg)))

    def _on_service(self, client, request, response, drone, name):
        # Se contesta enseguida (la misión no espera la respuesta) y se reenvía con retraso.
        def forward():
            if name in STREAM_ENDING_SERVICES:
                self.last_setpoint.pop(drone, None)
            client.call_async(request)
        self.pending.append((self._delivery_time(drone, self._now()), forward))
        return response

    # ------------------------------------------------------------ retraso y cortes

    def _delay(self):
        return self.get_parameter('latency').value + \
            self.rng.uniform(0, self.get_parameter('jitter').value)

    def _delivery_time(self, drone, now):
        """Instante de entrega: con retraso, pero sin adelantarse a lo que ya estaba en cola
        para ese dron (la radio real entrega en orden; si no, un último setpoint podría llegar
        después del land y dejar al dron esperando setpoints)."""
        t = max(now + self._delay(), self.last_delivery.get(drone, 0.0) + 1e-4)
        self.last_delivery[drone] = t
        return t

    def _in_outage(self, now):
        """¿Está cortada la radio ahora? (Decide también cuándo empieza el próximo corte.)"""
        period = self.get_parameter('outage_period').value
        if period <= 0:
            return False
        if self.next_outage is None:
            self.next_outage = now + self.rng.uniform(0.5, 1.5) * period
        if self.outage_until is not None and now >= self.outage_until:
            self.outage_until = None
            self.get_logger().info('radio: vuelve la señal')
        if self.outage_until is None and now >= self.next_outage:
            duration = self.get_parameter('outage_duration').value
            self.outage_until = now + duration
            self.next_outage = now + self.rng.uniform(0.5, 1.5) * period
            self.get_logger().warn(f'radio: corte de {duration:.2f} s')
        return self.outage_until is not None

    # ------------------------------------------------------------ salida (lado de los drones)

    def _deliver(self, drone, msg):
        self.pub_full_state[drone].publish(msg)
        self.last_setpoint[drone] = self._now()
        if self.warning_level.get(drone, 0):
            self.get_logger().info(f'radio: {drone} vuelve a recibir setpoints')
        self.warning_level[drone] = 0

    def _dispatch(self):
        """Cada 2 ms: entrega lo que ya cumplió su retraso (salvo durante un corte)."""
        now = self._now()
        in_outage = self._in_outage(now)
        ready = [p for p in self.pending if p[0] <= now]
        if ready and not in_outage:
            self.pending = [p for p in self.pending if p[0] > now]
            for _, action in sorted(ready, key=lambda p: p[0]):
                action()
        self._warn_like_firmware(now)

    def _warn_like_firmware(self, now):
        """Qué haría el firmware real con un dron que dejó de recibir setpoints."""
        for d, t in self.last_setpoint.items():
            age = now - t
            if age > 3.0:
                continue  # ya no está en modo streaming (aterrizó o pasó a alto nivel)
            if age > 2.0 and self.warning_level.get(d, 0) < 2:
                self.get_logger().error(f'radio: {d} lleva {age:.1f} s sin setpoints: el '
                                        'firmware real CORTARÍA LOS MOTORES')
                self.warning_level[d] = 2
            elif age > 0.5 and self.warning_level.get(d, 0) < 1:
                self.get_logger().warn(f'radio: {d} lleva {age:.1f} s sin setpoints: el '
                                       'firmware real lo nivelaría (sin control de posición)')
                self.warning_level[d] = 1


def main():
    rclpy.init()
    node = Radio()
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
