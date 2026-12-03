"""Radio imperfecta, para probar robustez en simulación.

Se pone en el medio entre los nodos de la misión y los drones: ofrece los mismos servicios y
tópicos con otro prefijo (`in_prefix`, por defecto /radio/{name}) y los reenvía a los drones
(`out_prefix`, /{name}) con:
  latency, jitter      retraso de cada comando [s] (base + uniforme entre 0 y jitter)
  drop_prob            probabilidad de perder un setpoint de cmd_full_state
  outage_period        cada cuánto se corta la radio, para todos los drones a la vez [s]
  outage_duration      cuánto dura el corte [s]
Los servicios (takeoff, land, go_to, notify_setpoints_stop) se retrasan pero no se pierden
(crazyswarm2 los reintenta). Durante un corte, quedan en espera hasta que vuelve la radio.

Además avisa cuándo el firmware real reaccionaría por falta de setpoints (supervisor.c:
0,5 s -> nivela el dron y deja de controlar la posición; 2 s -> corta los motores). El dron
simulado lo reproduce en sim_server.py.
"""
import random

import rclpy
from crazyflie_interfaces.msg import FullState
from crazyflie_interfaces.srv import GoTo, Land, NotifySetpointsStop, Takeoff
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from mision_aro import comun

SERVICIOS = {'takeoff': Takeoff, 'land': Land, 'go_to': GoTo,
             'notify_setpoints_stop': NotifySetpointsStop}


class Radio(Node):

    def __init__(self):
        super().__init__('radio')
        comun.declarar(self, ['drones'])
        self.declare_parameter('in_prefix', '/radio/{name}')
        self.declare_parameter('out_prefix', '/{name}')
        self.declare_parameter('latency', 0.0)
        self.declare_parameter('jitter', 0.0)
        self.declare_parameter('drop_prob', 0.0)
        self.declare_parameter('outage_period', 0.0)
        self.declare_parameter('outage_duration', 0.0)
        self.declare_parameter('seed', 0)
        semilla = self.get_parameter('seed').value
        self.rng = random.Random(semilla if semilla else None)

        self.pendientes = []      # (instante, función) a ejecutar
        self.corte_hasta = None
        self.proximo_corte = None
        self.ultimo_sp = {}       # dron -> instante del último setpoint entregado
        self.ultima_salida = {}   # dron -> instante de salida del último mensaje en cola
        self.aviso = {}           # dron -> nivel de aviso ya dado (0, 1, 2)

        self.pub = {}
        self.cli = {}
        for d in comun.p(self, 'drones'):
            ent = self.get_parameter('in_prefix').value.format(name=d)
            sal = self.get_parameter('out_prefix').value.format(name=d)
            self.pub[d] = self.create_publisher(FullState, f'{sal}/cmd_full_state', 10)
            self.create_subscription(FullState, f'{ent}/cmd_full_state',
                                     lambda m, d=d: self._setpoint(d, m), 10)
            for nombre, tipo in SERVICIOS.items():
                cli = self.create_client(tipo, f'{sal}/{nombre}')
                self.cli[(d, nombre)] = cli
                self.create_service(tipo, f'{ent}/{nombre}',
                                    lambda req, resp, c=cli, d=d, n=nombre:
                                    self._servicio(c, req, resp, d, n))
        self.create_timer(0.002, self._despachar)

    def _ahora(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _retraso(self):
        return self.get_parameter('latency').value + \
            self.rng.uniform(0, self.get_parameter('jitter').value)

    def _cortada(self, ahora):
        periodo = self.get_parameter('outage_period').value
        if periodo <= 0:
            return False
        if self.proximo_corte is None:
            self.proximo_corte = ahora + self.rng.uniform(0.5, 1.5) * periodo
        if self.corte_hasta is not None and ahora >= self.corte_hasta:
            self.corte_hasta = None
            self.get_logger().info('radio: vuelve la señal')
        if self.corte_hasta is None and ahora >= self.proximo_corte:
            dur = self.get_parameter('outage_duration').value
            self.corte_hasta = ahora + dur
            self.proximo_corte = ahora + self.rng.uniform(0.5, 1.5) * periodo
            self.get_logger().warn(f'radio: corte de {dur:.2f} s')
        return self.corte_hasta is not None

    def _setpoint(self, dron, msg):
        ahora = self._ahora()
        if self._cortada(ahora):
            return
        if self.rng.random() < self.get_parameter('drop_prob').value:
            return
        self.pendientes.append((self._salida(dron, ahora), lambda: self._entregar(dron, msg)))

    def _entregar(self, dron, msg):
        self.pub[dron].publish(msg)
        self.ultimo_sp[dron] = self._ahora()
        if self.aviso.get(dron, 0):
            self.get_logger().info(f'radio: {dron} vuelve a recibir setpoints')
        self.aviso[dron] = 0

    def _servicio(self, cliente, pedido, respuesta, dron, nombre):
        # Se contesta enseguida (la misión no espera la respuesta) y se reenvía con retraso.
        def reenviar():
            if nombre in ('notify_setpoints_stop', 'land', 'takeoff'):
                # Deja de recibir setpoints a propósito: no es un corte.
                self.ultimo_sp.pop(dron, None)
            cliente.call_async(pedido)
        self.pendientes.append((self._salida(dron, self._ahora()), reenviar))
        return respuesta

    def _salida(self, dron, ahora):
        """Instante de entrega: con retraso, pero sin adelantarse a lo que ya estaba en cola
        para ese dron (la radio real entrega en orden; si no, un último setpoint podría llegar
        después del land y dejar al dron esperando setpoints)."""
        t = max(ahora + self._retraso(), self.ultima_salida.get(dron, 0.0) + 1e-4)
        self.ultima_salida[dron] = t
        return t

    def _despachar(self):
        ahora = self._ahora()
        cortada = self._cortada(ahora)
        listos = [p for p in self.pendientes if p[0] <= ahora]
        if listos and not cortada:
            self.pendientes = [p for p in self.pendientes if p[0] > ahora]
            for _, accion in sorted(listos, key=lambda p: p[0]):
                accion()
        # Qué haría el firmware real con un dron que dejó de recibir setpoints.
        for d, t in self.ultimo_sp.items():
            edad = ahora - t
            if edad > 3.0:
                continue  # ya no está en modo streaming (aterrizó o pasó a alto nivel)
            if edad > 2.0 and self.aviso.get(d, 0) < 2:
                self.get_logger().error(f'radio: {d} lleva {edad:.1f} s sin setpoints: el '
                                        'firmware real CORTARÍA LOS MOTORES')
                self.aviso[d] = 2
            elif edad > 0.5 and self.aviso.get(d, 0) < 1:
                self.get_logger().warn(f'radio: {d} lleva {edad:.1f} s sin setpoints: el '
                                       'firmware real lo nivelaría (sin control de posición)')
                self.aviso[d] = 1


def main():
    rclpy.init()
    nodo = Radio()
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
