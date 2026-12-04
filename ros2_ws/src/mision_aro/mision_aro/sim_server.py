"""Lanza el simulador de crazyswarm2 con un backend extra, 'rapido'.

Con 3 drones, el backend 'np' (física con numpy a 2 kHz) corre a ~10 % del tiempo real en esta
notebook. 'rapido' hace lo mismo que el backend 'none' de crazyswarm2 (el dron sigue el setpoint
del firmware sin error), pero con el paso configurable (`sim.dt`), así que con `sim.max_dt = dt`
corre a tiempo real. El planner y el high-level commander siguen siendo los del firmware.

No se modifica crazyswarm2: el módulo se registra en sys.modules antes de arrancar el servidor,
y el servidor lo carga por nombre como a cualquier otro backend.

Para probar robustez, parámetros extra del servidor (sección `sim`):
  lag            'rapido': el dron no llega al instante al setpoint, lo sigue con este atraso
                 (primer orden, constante de tiempo en segundos)
  disturbance    'rapido': perturbación aleatoria lenta sobre la posición (desvío típico, m),
                 como corrientes de aire
  watchdog       los dos backends: imitar al firmware real cuando dejan de llegar setpoints de
                 cmd_full_state (supervisor.c): a los 0,5 s el dron se nivela y sigue de largo
                 con la velocidad que traía, a la misma altura; a los 2 s corta motores y cae.
                 El simulador de crazyswarm2 no lo hace (se queda quieto en el último setpoint).
"""
import math
import random
import sys
import types

import numpy as np

from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock

from crazyflie_sim.sim_data_types import State


class BackendRapido:
    """Seguimiento perfecto del setpoint, con paso de integración configurable."""

    def __init__(self, node: Node, names, states):
        self.node = node
        self.names = names
        self.clock_publisher = node.create_publisher(Clock, 'clock', 10)
        self.t = 0.0
        sim = node._ros_parameters.get('sim', {})
        self.dt = float(sim.get('dt', 0.01))
        self.lag = float(sim.get('lag', 0.0))
        self.perturbacion = float(sim.get('disturbance', 0.0))
        self.rng = random.Random(int(sim.get('seed', 0)) or None)
        self.estados = list(states)
        self.offset = [np.zeros(3) for _ in states]
        # Posición que sigue al setpoint con atraso, sin la perturbación (que se suma aparte).
        self.limpio = [np.array(st.pos, dtype=float) for st in states]

    def time(self) -> float:
        return self.t

    def step(self, states_desired, actions):
        self.t += self.dt
        self.clock_publisher.publish(Clock(clock=Time(seconds=self.t).to_msg()))
        # Mientras el dron no recibió ninguna orden, el setpoint del firmware vale exactamente
        # cero (posición y velocidad). Seguirlo lo teletransportaría al origen: en ese caso el
        # dron se queda en su pad. Después del primer takeoff el setpoint ya nunca vuelve a ser
        # cero exacto (al aterrizar queda en el punto de aterrizaje).
        for i, deseado in enumerate(states_desired):
            if not (any(deseado.pos) or any(deseado.vel)):
                continue
            if not self.lag and not self.perturbacion:
                self.estados[i] = deseado
                continue
            # Seguimiento imperfecto: atraso de primer orden + perturbación lenta
            # (Ornstein-Uhlenbeck con constante de tiempo de 2 s), sumada a la posición limpia.
            objetivo = np.array(deseado.pos, dtype=float)
            anterior = np.array(self.estados[i].pos, dtype=float)
            a = min(1.0, self.dt / self.lag) if self.lag else 1.0
            self.limpio[i] = self.limpio[i] + a * (objetivo - self.limpio[i])
            if self.perturbacion and objetivo[2] > 0.15:  # en el piso no hay viento
                tau = 2.0
                ruido = np.array([self.rng.gauss(0, 1) for _ in range(3)])
                self.offset[i] += -self.offset[i] * self.dt / tau + \
                    self.perturbacion * math.sqrt(2 * self.dt / tau) * ruido
            elif objetivo[2] <= 0.15:
                self.offset[i] = np.zeros(3)
            nuevo = self.limpio[i] + self.offset[i] * np.array([1.0, 1.0, 0.3])  # en z, más chica
            nuevo[2] = max(nuevo[2], 0.0)
            vel = (nuevo - anterior) / self.dt
            self.estados[i] = State(pos=nuevo, vel=vel, quat=deseado.quat, omega=deseado.omega)
        return list(self.estados)

    def shutdown(self):
        pass


def _masa_configurable():
    """Permite cambiar la masa del modelo físico 'np' con el parámetro sim.mass.

    crazyswarm2 la tiene fija en 34 g, mientras el Mellinger del firmware supone 29 g. Con esa
    diferencia, el dron simulado vuela unos 5 cm más bajo de lo pedido.
    """
    import crazyflie_sim.backend.np as backend_np
    original = backend_np.Backend.__init__

    def init(self, node, names, states):
        original(self, node, names, states)
        masa = node._ros_parameters.get('sim', {}).get('mass')
        if masa:
            for uav in self.uavs:
                uav.mass = float(masa)
            node.get_logger().info(f'backend np: masa del modelo {float(masa) * 1000:.1f} g')
    backend_np.Backend.__init__ = init


def _watchdog_del_firmware():
    """Imita al supervisor del firmware cuando dejan de llegar setpoints de bajo nivel."""
    from crazyflie_sim import crazyflie_sil as sil
    from crazyflie_sim.crazyflie_sil import CrazyflieSIL
    cmd_original = CrazyflieSIL.cmdFullState
    setpoint_original = CrazyflieSIL.getSetpoint

    def cmd(self, pos, vel, acc, yaw, omega):
        self._t_ultimo_cmd = self.time_func()
        self._wdt_estado = 0
        cmd_original(self, pos, vel, acc, yaw, omega)

    def setpoint(self):
        if not getattr(self, 'watchdog', False) or self.mode != CrazyflieSIL.MODE_LOW_FULLSTATE or \
                not hasattr(self, '_t_ultimo_cmd'):
            return setpoint_original(self)
        ahora = self.time_func()
        edad = ahora - self._t_ultimo_cmd
        sp = self.setpoint
        dt = ahora - getattr(self, '_t_wdt', ahora)
        self._t_wdt = ahora
        if edad > 2.0:
            if self._wdt_estado < 2:
                self._logger.error(f'[{self.name}] {edad:.1f} s sin setpoints: el firmware corta '
                                   'los motores (el dron cae)')
                self._wdt_estado = 2
                self._t_caida = ahora
                self._z_caida = sp.position.z
            t = ahora - self._t_caida
            sp.position.z = max(0.0, self._z_caida - 0.5 * 9.81 * t * t)
            sp.velocity.x = sp.velocity.y = 0.0
            sp.velocity.z = -9.81 * t if sp.position.z > 0 else 0.0
            sp.acceleration.x = sp.acceleration.y = sp.acceleration.z = 0.0
        elif edad > 0.5:
            if self._wdt_estado < 1:
                self._logger.warn(f'[{self.name}] {edad:.1f} s sin setpoints: el firmware nivela '
                                  'el dron y deja de controlar la posición')
                self._wdt_estado = 1
            # Nivelado: sigue de largo con la velocidad horizontal que traía, a la misma altura.
            sp.position.x += sp.velocity.x * dt
            sp.position.y += sp.velocity.y * dt
            sp.velocity.z = 0.0
            sp.acceleration.x = sp.acceleration.y = sp.acceleration.z = 0.0
        # Que un land posterior arranque desde donde quedó el dron, no del último setpoint.
        self.cmdHl_pos = sil.firm.mkvec(sp.position.x, sp.position.y, sp.position.z)
        return setpoint_original(self)

    CrazyflieSIL.cmdFullState = cmd
    CrazyflieSIL.getSetpoint = setpoint

    # Activarlo según el parámetro sim.watchdog, cuando el servidor crea los drones.
    from crazyflie_sim import crazyflie_server
    init_original = crazyflie_server.CrazyflieServer.__init__

    def init(self, *args, **kwargs):
        init_original(self, *args, **kwargs)
        activo = bool(self._ros_parameters.get('sim', {}).get('watchdog', False))
        for cf in self.cfs.values():
            cf.watchdog = activo
            cf._logger = self.get_logger()
        if activo:
            self.get_logger().info('watchdog del firmware activado (cortes de setpoints)')
    crazyflie_server.CrazyflieServer.__init__ = init


def main():
    modulo = types.ModuleType('crazyflie_sim.backend.rapido')
    modulo.Backend = BackendRapido
    sys.modules['crazyflie_sim.backend.rapido'] = modulo
    _masa_configurable()
    _watchdog_del_firmware()

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from crazyflie_sim.crazyflie_server import main as main_servidor
    try:
        main_servidor()
    except (ExternalShutdownException, RuntimeError):
        # Ctrl+C puede cerrar el contexto mientras crazyswarm2 todavía está en spin.
        if rclpy.ok():
            raise


if __name__ == '__main__':
    main()
