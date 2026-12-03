"""Chequeo previo al vuelo: revisa en unos segundos que todo esté conectado.

    ros2 run mision_aro chequeo --ros-args --params-file <lab.yaml o sim.yaml>
    (en simulación, agregar: -p use_sim_time:=true)

Revisa, con los mismos parámetros que usan los nodos de la misión:
  - que llegue la pose de cada dron, a qué frecuencia, y que estén en el piso y dentro del ENTORNO;
  - que llegue la VENTANA y que su normal sea horizontal (si no, `hoop_normal_axis` está mal);
  - que estén los servicios de cada dron (takeoff, land, notify_setpoints_stop, go_to) y que
    alguien escuche cmd_full_state;
  - que corran mission_manager y safety, y en qué estado está la misión;
  - que con lo que hay ahora el planificador encuentre un plan válido.
Sale con código 1 si algo falla.
"""
import sys
import time

import numpy as np
import rclpy
from crazyflie_interfaces.srv import GoTo, Land, NotifySetpointsStop, Takeoff
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import String

from mision_aro import comun, ros_params
from mision_aro.geometria import EJES, rotar
from mision_aro.planificador import PlanInvalido, Planificador

Z_EN_EL_PISO = 0.2


class Chequeo(Node):

    def __init__(self):
        super().__init__('chequeo')
        comun.declarar(self)
        ros_params.declarar(self)
        self.declare_parameter('duracion', 3.0)        # cuánto se escucha [s]
        self.declare_parameter('pose_rate_min', 50.0)  # frecuencia mínima aceptable [Hz]
        self.drones = list(comun.p(self, 'drones'))
        self.llegadas = {d: [] for d in self.drones}
        self.pose = {}
        self.aro = []
        self.estado = None
        for d in self.drones:
            self.create_subscription(PoseStamped, comun.topico(self, 'pose_topic', d),
                                     lambda m, d=d: self._pose(d, m), comun.QOS_POSES)
        self.create_subscription(PoseStamped, comun.p(self, 'hoop_topic'),
                                 lambda m: self.aro.append((time.monotonic(), m.pose)),
                                 comun.QOS_POSES)
        self.create_subscription(String, '/mision/estado',
                                 lambda m: setattr(self, 'estado', m.data), comun.QOS_LATCHED)
        self.objetivo = comun.Objetivo(self)

    def _pose(self, d, m):
        self.llegadas[d].append(time.monotonic())
        self.pose[d] = m.pose


def main():
    rclpy.init()
    n = Chequeo()
    filas = []

    def fila(ok, que, detalle):
        ok = None if ok is None else bool(ok)  # True = OK, False = FALLA, None = AVISO
        filas.append(('OK' if ok is True else 'AVISO' if ok is None else 'FALLA', que, detalle))

    dur = float(n.get_parameter('duracion').value)
    print(f'Escuchando {dur:.0f} s (ROS_DOMAIN_ID y tópicos según los parámetros)...')
    t0 = time.monotonic()
    while time.monotonic() - t0 < dur:
        rclpy.spin_once(n, timeout_sec=0.05)

    prm = ros_params.leer(n)
    lo, hi = np.array(prm.geofence_min), np.array(prm.geofence_max)
    rate_min = n.get_parameter('pose_rate_min').value

    # --- poses de los drones
    for d in n.drones:
        topico = comun.topico(n, 'pose_topic', d)
        ts = n.llegadas[d]
        if len(ts) < 2:
            fila(False, f'pose de {d}', f'no llega nada por {topico}')
            continue
        hz = (len(ts) - 1) / (ts[-1] - ts[0])
        hueco = max(np.diff(ts)) if len(ts) > 2 else 0.0
        q = comun.pose_a_np(n.pose[d])
        fila(hz >= rate_min, f'pose de {d}', f'{hz:.0f} Hz por {topico}, hueco máximo {hueco * 1000:.0f} ms')
        fila(q[2] < Z_EN_EL_PISO, f'{d} en el piso', f'z = {q[2]:.3f} m')
        fila(bool(np.all(q >= lo) and np.all(q <= hi)), f'{d} dentro del ENTORNO',
             f'en {np.round(q, 2).tolist()}')

    # --- VENTANA
    topico = comun.p(n, 'hoop_topic')
    if not n.aro:
        fila(False, 'VENTANA', f'no llega nada por {topico}')
        aro = None
    else:
        pose = n.aro[-1][1]
        q = (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
        eje = comun.p(n, 'hoop_normal_axis')
        normal_3d = rotar(q, EJES[eje])
        aro = comun.aro_desde_pose(n, pose)
        c = aro.centro
        fila(True, 'VENTANA', f'centro {np.round(c, 2).tolist()}, radio {aro.radio} m, '
                              f'normal (eje {eje}) {np.round(aro.normal, 2).tolist()}')
        inclinada = abs(normal_3d[2]) > 0.3
        fila(None if inclinada else True, 'normal de la VENTANA horizontal',
             f'componente vertical {normal_3d[2]:.2f}' +
             (': ¿hoop_normal_axis es el eje correcto?' if inclinada else ''))
        movimiento = max(np.linalg.norm(comun.pose_a_np(p) - c) for _, p in n.aro)
        fila(movimiento < 0.02 or None, 'VENTANA quieta', f'se movió {movimiento * 100:.1f} cm')

    # --- servicios y comandos
    for d in n.drones:
        pre = comun.topico(n, 'srv_prefix', d)
        faltan = []
        for nombre, tipo in (('takeoff', Takeoff), ('land', Land),
                             ('notify_setpoints_stop', NotifySetpointsStop), ('go_to', GoTo)):
            cli = n.create_client(tipo, f'{pre}/{nombre}')
            if not cli.wait_for_service(timeout_sec=1.0):
                faltan.append(nombre)
        fila(not faltan, f'servicios de {d}', 'todos' if not faltan else
             f'faltan {", ".join(faltan)} en {pre}/')
        fs = comun.topico(n, 'cmd_full_state_topic', d)
        subs = n.count_subscribers(fs)
        fila(subs > 0 or None, f'cmd_full_state de {d}',
             f'{subs} suscriptor(es) en {fs}' + ('' if subs else ' (solo importa en modo full_state)'))

    # --- nodos de la misión
    nombres = n.get_node_names()
    for nodo in ('mission_manager', 'safety'):
        fila(nodo in nombres, f'nodo {nodo}', 'corriendo' if nodo in nombres else 'no está')
    if n.estado is not None:
        fila(n.estado.startswith('LISTO') or None, 'estado de la misión', n.estado)

    # --- plan
    if aro is not None and all(d in n.pose for d in n.drones):
        pads = {d: comun.pose_a_np(n.pose[d]) for d in n.drones}
        try:
            plan = Planificador(prm).planificar_mision(pads, aro, n.objetivo.actual())
            fila(True, 'plan', f'{len(plan.pasos)} pasos, {plan.duracion:.0f} s')
        except PlanInvalido as e:
            fila(False, 'plan', ' | '.join(e.motivos[:3]))

    ancho = max(len(f[1]) for f in filas)
    print()
    for estado, que, detalle in filas:
        print(f'  [{estado:5s}] {que.ljust(ancho)}  {detalle}')
    fallas = sum(1 for f in filas if f[0] == 'FALLA')
    print()
    print('Todo listo para volar.' if not fallas else f'{fallas} cosa(s) para resolver.')
    n.destroy_node()
    rclpy.try_shutdown()
    return 1 if fallas else 0


if __name__ == '__main__':
    sys.exit(main())
