"""Lanza el simulador de crazyswarm2 con un backend extra, 'fast'.

Con 3 drones, el backend 'np' (física con numpy a 2 kHz) corre a ~10 % del tiempo real en esta
notebook. 'fast' hace lo mismo que el backend 'none' de crazyswarm2 (el dron sigue el setpoint
del firmware sin error), pero con el paso configurable (`sim.dt`), así que con `sim.max_dt = dt`
corre a tiempo real. El planner y el high-level commander siguen siendo los del firmware.

Además ofrece /{name}/arm, como el servidor real del lab. El simulador de crazyswarm2 no lo
tiene y sus drones vuelan sin armarse, así que acá no hace nada: está para que la misión use el
mismo camino que en el lab (arm antes del takeoff).

No se modifica crazyswarm2: el backend se registra en sys.modules antes de arrancar el servidor
(el servidor lo carga por nombre, como a cualquier otro backend) y lo demás se agrega
reemplazando métodos de sus clases.

Por dron (en crazyflies_sim.yaml, al lado de initial_position):
  initial_yaw_deg  hacia dónde mira el dron apoyado [°]. En el lab los drones pueden quedar
                   apoyados en cualquier ángulo; el takeoff los lleva a yaw 0 mientras suben.
                   Por defecto 0 (mirando a +x).

Parámetros extra del servidor (sección `sim`):
  lag              'fast': el dron no llega al instante al setpoint, lo sigue con este atraso
                   (primer orden, constante de tiempo en segundos)
  disturbance      'fast': perturbación aleatoria lenta sobre la posición (desvío típico, m),
                   como corrientes de aire
  sag              'fast': cada dron vuela un poco más bajo que el setpoint, siempre lo mismo
                   (sorteado al arrancar entre sag/4 y sag, en m). En los bags del lab todos los
                   drones quedaron 0,4-2 cm por debajo en hover
  drift            'fast': corrimiento horizontal de cada dron al despegar (m): un empuje fijo,
                   de tamaño sorteado entre drift/2 y drift y dirección al azar, que el
                   integrador del controlador va compensando despacio (ver drift_tau). En el lab
                   cada dron termina el despegue corrido 4-7 cm y en 3 s lo corrige solo 1-2 cm
                   (10/12 y 11/12). Al apoyarse, el integrador vuelve a cero
  drift_tau        constante de tiempo de ese integrador [s]
  mass             'np': masa del modelo físico [kg]
  controller_mass  ctrlMel.mass del Mellinger simulado [kg] (solo importa con 'np')
  watchdog         los dos backends: imitar al firmware real cuando dejan de llegar setpoints de
                   cmd_full_state (supervisor.c): a los 0,5 s el dron se nivela y sigue de largo
                   con la velocidad que traía, a la misma altura; a los 2 s corta motores y cae.
                   El simulador de crazyswarm2 no lo hace (se queda quieto en el último setpoint).
"""
import math
import random
import sys
import types

import numpy as np
import rclpy
from crazyflie_interfaces.srv import Arm
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock

import crazyflie_sim.backend.np as backend_np
from crazyflie_sim import crazyflie_server
from crazyflie_sim import crazyflie_sil as sil
from crazyflie_sim.crazyflie_sil import CrazyflieSIL
from crazyflie_sim.sim_data_types import State

GROUND_Z = 0.15  # [m] por debajo, el dron está en el piso: ahí no hay perturbación


# ------------------------------------------------------------------ backend 'fast'

class FastBackend:
    """Seguimiento perfecto del setpoint, con paso de integración configurable."""

    def __init__(self, node: Node, names, states):
        self.node = node
        self.names = names
        self.clock_publisher = node.create_publisher(Clock, 'clock', 10)
        self.t = 0.0
        sim = node._ros_parameters.get('sim', {})
        self.dt = float(sim.get('dt', 0.01))
        self.lag = float(sim.get('lag', 0.0))
        self.disturbance = float(sim.get('disturbance', 0.0))
        self.rng = random.Random(int(sim.get('seed', 0)) or None)
        sag = float(sim.get('sag', 0.0))
        self.sag = [self.rng.uniform(sag / 4, sag) if sag else 0.0 for _ in states]
        drift = float(sim.get('drift', 0.0))
        self.drift_tau = float(sim.get('drift_tau', 10.0))
        self.drift = []
        for _ in states:
            size = self.rng.uniform(drift / 2, drift) if drift else 0.0
            angle = self.rng.uniform(0, 2 * math.pi)
            self.drift.append(size * np.array([math.cos(angle), math.sin(angle), 0.0]))
        # Lo que el integrador del controlador ya compensó del empuje (vuelve a cero al apoyarse).
        self.integral = [np.zeros(3) for _ in states]
        self.states = list(states)
        self.offset = [np.zeros(3) for _ in states]
        # Posición que sigue al setpoint con atraso, sin la perturbación (que se suma aparte).
        self.clean = [np.array(st.pos, dtype=float) for st in states]

    def time(self) -> float:
        return self.t

    def step(self, states_desired, actions):
        self.t += self.dt
        self.clock_publisher.publish(Clock(clock=Time(seconds=self.t).to_msg()))
        # Mientras el dron no recibió ninguna orden, el setpoint del firmware vale exactamente
        # cero (posición y velocidad). Seguirlo lo teletransportaría al origen: en ese caso el
        # dron se queda en su lugar. Después del primer takeoff el setpoint ya nunca vuelve a ser
        # cero exacto (al aterrizar queda en el punto de aterrizaje).
        for i, desired in enumerate(states_desired):
            if not (any(desired.pos) or any(desired.vel)):
                continue
            if not self.lag and not self.disturbance and not any(self.sag) and \
                    not any(d.any() for d in self.drift):
                self.states[i] = desired
                continue
            self.states[i] = self._imperfect_tracking(i, desired)
        return list(self.states)

    def _imperfect_tracking(self, i, desired):
        """Atraso de primer orden + perturbación lenta (Ornstein-Uhlenbeck con constante de
        tiempo de 2 s) + empuje fijo que el integrador compensa despacio, sumados a la
        posición limpia."""
        target = np.array(desired.pos, dtype=float)
        previous = np.array(self.states[i].pos, dtype=float)
        a = min(1.0, self.dt / self.lag) if self.lag else 1.0
        self.clean[i] = self.clean[i] + a * (target - self.clean[i])
        if self.disturbance and target[2] > GROUND_Z:  # en el piso no hay viento
            tau = 2.0
            noise = np.array([self.rng.gauss(0, 1) for _ in range(3)])
            self.offset[i] += -self.offset[i] * self.dt / tau + \
                self.disturbance * math.sqrt(2 * self.dt / tau) * noise
        elif target[2] <= GROUND_Z:
            self.offset[i] = np.zeros(3)
        position = self.clean[i] + self.offset[i] * np.array([1.0, 1.0, 0.3])  # en z, más chica
        if target[2] > GROUND_Z:
            position[2] -= self.sag[i]
            position += self.drift[i] - self.integral[i]
            # El integrador empuja para el lado contrario al error respecto del setpoint.
            self.integral[i] += (position - target) * np.array([1.0, 1.0, 0.0]) * \
                self.dt / self.drift_tau
        else:
            self.integral[i] = np.zeros(3)
        position[2] = max(position[2], 0.0)
        velocity = (position - previous) / self.dt
        return State(pos=position, vel=velocity, quat=desired.quat, omega=desired.omega)

    def shutdown(self):
        pass


def register_fast_backend():
    """El servidor carga el backend por nombre (crazyflie_sim.backend.<backend>) al arrancar."""
    module = types.ModuleType('crazyflie_sim.backend.fast')
    module.Backend = FastBackend
    sys.modules['crazyflie_sim.backend.fast'] = module


# ------------------------------------------------------------------ masa del modelo 'np'

def configurable_model_mass():
    """Permite cambiar la masa del modelo físico 'np' con el parámetro sim.mass.

    crazyswarm2 la tiene fija en 34 g, mientras el Mellinger del firmware supone 29 g. Con esa
    diferencia, el dron simulado vuela unos 5 cm más bajo de lo pedido. Los drones del lab usan
    ctrlMel.mass = 0,038: server_sim.yaml pone esa masa en el modelo (sim.mass) y en el
    Mellinger simulado (sim.controller_mass, ver extend_server).
    """
    original_init = backend_np.Backend.__init__

    def init(self, node, names, states):
        original_init(self, node, names, states)
        mass = node._ros_parameters.get('sim', {}).get('mass')
        if mass:
            for uav in self.uavs:
                uav.mass = float(mass)
            node.get_logger().info(f'backend np: masa del modelo {float(mass) * 1000:.1f} g')
    backend_np.Backend.__init__ = init


# ------------------------------------------------------------------ watchdog del firmware

def firmware_watchdog():
    """Imita al supervisor del firmware cuando dejan de llegar setpoints de bajo nivel (se activa
    por dron en extend_server, según sim.watchdog)."""
    original_cmd = CrazyflieSIL.cmdFullState
    original_setpoint = CrazyflieSIL.getSetpoint

    def cmd(self, pos, vel, acc, yaw, omega):
        self._t_last_cmd = self.time_func()
        self._watchdog_level = 0
        original_cmd(self, pos, vel, acc, yaw, omega)

    def setpoint(self):
        if not getattr(self, 'watchdog', False) or self.mode != CrazyflieSIL.MODE_LOW_FULLSTATE or \
                not hasattr(self, '_t_last_cmd'):
            return original_setpoint(self)
        now = self.time_func()
        age = now - self._t_last_cmd
        sp = self.setpoint
        dt = now - getattr(self, '_t_watchdog', now)
        self._t_watchdog = now
        if age > 2.0:
            if self._watchdog_level < 2:
                self._logger.error(f'[{self.name}] {age:.1f} s sin setpoints: el firmware corta '
                                   'los motores (el dron cae)')
                self._watchdog_level = 2
                self._t_fall = now
                self._z_fall = sp.position.z
            t = now - self._t_fall
            sp.position.z = max(0.0, self._z_fall - 0.5 * 9.81 * t * t)
            sp.velocity.x = sp.velocity.y = 0.0
            sp.velocity.z = -9.81 * t if sp.position.z > 0 else 0.0
            sp.acceleration.x = sp.acceleration.y = sp.acceleration.z = 0.0
        elif age > 0.5:
            if self._watchdog_level < 1:
                self._logger.warn(f'[{self.name}] {age:.1f} s sin setpoints: el firmware nivela '
                                  'el dron y deja de controlar la posición')
                self._watchdog_level = 1
            # Nivelado: sigue de largo con la velocidad horizontal que traía, a la misma altura.
            sp.position.x += sp.velocity.x * dt
            sp.position.y += sp.velocity.y * dt
            sp.velocity.z = 0.0
            sp.acceleration.x = sp.acceleration.y = sp.acceleration.z = 0.0
        # Que un land posterior arranque desde donde quedó el dron, no del último setpoint.
        self.cmdHl_pos = sil.firm.mkvec(sp.position.x, sp.position.y, sp.position.z)
        return original_setpoint(self)

    CrazyflieSIL.cmdFullState = cmd
    CrazyflieSIL.getSetpoint = setpoint


# ------------------------------------------------------------------ servidor

def set_initial_yaw(server):
    """Apoya cada dron con su initial_yaw_deg: el estado del backend (lo que ve el mocap) y el
    del firmware simulado (de donde arranca el takeoff, que lleva el yaw a 0)."""
    robots = server._ros_parameters.get('robots', {})
    for i, (name, cf) in enumerate(server.cfs.items()):
        yaw_deg = float(robots.get(name, {}).get('initial_yaw_deg', 0.0) or 0.0)
        if not yaw_deg:
            continue
        yaw = math.radians(yaw_deg)
        quat = np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])  # (w, x, y, z)
        backend = server.backend
        if isinstance(backend, FastBackend):
            backend.states[i] = State(pos=np.array(backend.states[i].pos), quat=quat)
        elif hasattr(backend, 'uavs'):
            backend.uavs[i].state.quat = quat
        cf.state.attitude.yaw = yaw_deg   # el firmware usa grados
        cf.cmdHl_yaw = yaw                # el high-level commander, radianes
        server.get_logger().info(f'{name}: apoyado con yaw {yaw_deg:.0f}°')


def extend_server():
    """Al crear los drones: activa el watchdog, pone ctrlMel.mass y ofrece /{name}/arm."""
    original_init = crazyflie_server.CrazyflieServer.__init__

    def init(self, *args, **kwargs):
        original_init(self, *args, **kwargs)
        sim = self._ros_parameters.get('sim', {})
        watchdog_on = bool(sim.get('watchdog', False))
        controller_mass = sim.get('controller_mass')
        for cf in self.cfs.values():
            cf.watchdog = watchdog_on
            cf._logger = self.get_logger()
            # ctrlMel.mass del Mellinger simulado (en el firmware vale 0,029; en el lab, 0,038).
            if controller_mass and getattr(cf, 'controller_name', '') == 'mellinger':
                cf.mellinger_control.mass = float(controller_mass)

        # /{name}/arm: no hace nada (los drones simulados no necesitan armarse), solo responde.
        def on_arm(request, response, name):
            self.get_logger().info(f'[{name}] arm={request.arm} (en simulación no hace nada)')
            return response
        self._arm_services = [
            self.create_service(Arm, f'{name}/arm',
                                lambda req, res, name=name: on_arm(req, res, name))
            for name in self.cfs]
        set_initial_yaw(self)
        if controller_mass and sim.get('controller') == 'mellinger':
            self.get_logger().info(f'Mellinger: ctrlMel.mass = {float(controller_mass) * 1000:.1f} g')
        if watchdog_on:
            self.get_logger().info('watchdog del firmware activado (cortes de setpoints)')
    crazyflie_server.CrazyflieServer.__init__ = init


def main():
    register_fast_backend()
    configurable_model_mass()
    firmware_watchdog()
    extend_server()
    try:
        crazyflie_server.main()
    except (ExternalShutdownException, RuntimeError):
        # Ctrl+C puede cerrar el contexto mientras crazyswarm2 todavía está en spin.
        if rclpy.ok():
            raise


if __name__ == '__main__':
    main()
