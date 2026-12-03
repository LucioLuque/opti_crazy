"""Planifica la misión y la ejecuta: el "seguidor de trayectorias" de la consigna (5.1).

Antes de despegar:
  - espera a tener la pose de todos los drones y la de la VENTANA;
  - planifica con el ORIGEN de cada dron (donde está en el piso) y publica el plan en RViz;
  - mientras no arranque, replanifica si algo cambia (por ejemplo, si acomodan la VENTANA).
Arranca con `ros2 service call /mision/start std_srvs/srv/Trigger` (o solo, con autostart).

VENTANA y OBJETIVO que cambian en vuelo, si `replan` está activo:
  - al terminar cada paso, si la VENTANA se movió (más de `hoop_move_tol` o `hoop_yaw_tol_deg`)
    y todavía hay que cruzarla, o si cambió el OBJETIVO y todavía no se llegó, se replanifica
    desde donde están (Planificador.replanificar);
  - antes de cruzar (ESPERAR_ARO_QUIETO) se espera a que la VENTANA esté quieta
    `hoop_still_time` segundos; si quedó en otro lugar, se replanifica; durante el cruce no se
    toca nada;
  - si no hay plan seguro, los drones esperan quietos en el aire (ESPERANDO_PLAN) y se vuelve
    a intentar cada `replan_retry` segundos (si la VENTANA vuelve, se sigue con el plan viejo).

Secuencia de niveles (consigna 4.1): con `levels` (por ejemplo ['cf1', 'cf1,cf2',
'cf1,cf2,cf3']) se hacen los niveles uno detrás del otro: cuando aterrizan los de un nivel se
espera `level_pause` segundos (ahí pueden mover la VENTANA), se vuelve a planificar con lo que
haya en ese momento y arranca el siguiente nivel, solo o con /mision/start
(`wait_start_between_levels`). Los drones que no vuelan en un nivel quedan en sus pads.
Cada paso del plan se ejecuta así:
  - DESPEGAR y ATERRIZAR: con los comandos de alto nivel `takeoff` y `land`.
  - Tramos y esperas, según `follower_mode`:
      full_state: se muestrea el tramo (posición, velocidad y aceleración del polinomio de
                  grado 7) a `stream_rate` Hz y se manda con cmd_full_state. Es el modo principal.
      go_to:      una orden go_to por tramo; el dron calcula la curva solo. Respaldo por si la
                  radio del lab no aguanta el streaming.
El control no usa la pose de los drones (lazo abierto). La pose la vigila el nodo de seguridad;
si publica una emergencia, este nodo deja de mandar comandos en el acto.
"""
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from builtin_interfaces.msg import Duration
from crazyflie_interfaces.msg import FullState
from crazyflie_interfaces.srv import GoTo, Land, NotifySetpointsStop, Takeoff
from geometry_msgs.msg import Point, PoseStamped
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import MarkerArray

from mision_aro import comun, marcadores, ros_params
from mision_aro.geometria import cuaternion_yaw
from mision_aro.planificador import (ESPERAR_ARO, GOTO, HOVER, LAND, TAKEOFF, Paso, Plan,
                                     PlanInvalido, Planificador, muestrear)

Z_EN_EL_PISO = 0.2  # para planificar, todos los drones tienen que estar debajo de esto [m]


def duracion_msg(segundos):
    sec = int(segundos)
    return Duration(sec=sec, nanosec=int((segundos - sec) * 1e9))


class MissionManager(Node):

    def __init__(self):
        super().__init__('mission_manager')
        comun.declarar(self)
        ros_params.declarar(self)
        self.declare_parameter('follower_mode', 'full_state')  # full_state | go_to
        self.declare_parameter('stream_rate', 25.0)            # [Hz]
        self.declare_parameter('step_slack', 0.5)              # margen tras takeoff/land/go_to [s]
        self.declare_parameter('pose_max_age', 0.5)            # pose vieja: no se planifica [s]
        self.declare_parameter('autostart', False)
        self.declare_parameter('autostart_delay', 3.0)         # [s] con el plan listo
        # Se suma a todas las alturas que se mandan (takeoff, go_to, full_state). Sirve para
        # compensar un dron que queda sistemáticamente más bajo: se calibra en el lab.
        self.declare_parameter('z_bias', 0.0)                  # [m]
        self.declare_parameter('levels', [''])                 # drones de cada nivel, ej. 'cf1,cf2'
        self.declare_parameter('level_pause', 5.0)             # [s] entre un nivel y el siguiente
        self.declare_parameter('wait_start_between_levels', False)
        self.declare_parameter('replan', True)                 # replanificar en vuelo
        self.declare_parameter('hoop_move_tol', 0.03)          # [m] la VENTANA "se movió"
        self.declare_parameter('hoop_yaw_tol_deg', 3.0)        # [°]
        self.declare_parameter('hoop_still_time', 1.0)         # [s] quieta antes de cruzar
        self.declare_parameter('replan_retry', 0.5)            # [s] reintento sin plan válido

        self.drones = list(comun.p(self, 'drones'))
        self.niveles = [[d.strip() for d in n.split(',') if d.strip()]
                        for n in self.get_parameter('levels').value if n.strip()]
        if not self.niveles:
            self.niveles = [list(self.drones)]  # una sola misión con todos
        for n in self.niveles:
            faltan = set(n) - set(self.drones)
            if faltan:
                raise ValueError(f'levels: {sorted(faltan)} no están en drones {self.drones}')
        self.nivel = 0
        self.activos = self.niveles[0]  # los drones que vuelan en el nivel actual
        self.ejecutando = False
        self._fin_nivel = None
        self.aro_hist = []       # [(instante, centro, normal)] de los últimos segundos
        self.plan_aro = None     # VENTANA con la que se hizo el plan actual
        self.plan_objetivo = None
        self.hover_hecho = False
        self._aviso_quieta = False
        self.poses = {}          # dron -> (PoseStamped, instante de llegada)
        self.aro_pose = None
        self.estado = ''
        self.plan = None
        self.origen = None       # dron -> posición en el piso al planificar
        self.yaw0 = {}           # dron -> yaw al planificar (se mantiene en todo el vuelo)
        self.motivos = []
        self._clave = None
        self._listo_desde = None

        for d in self.drones:
            self.create_subscription(PoseStamped, comun.topico(self, 'pose_topic', d),
                                     lambda m, d=d: self._pose(d, m), comun.QOS_POSES)
        self.create_subscription(PoseStamped, comun.p(self, 'hoop_topic'), self._aro,
                                 comun.QOS_POSES)
        self.create_subscription(String, comun.p(self, 'emergency_topic'), self._emergencia,
                                 comun.QOS_LATCHED)

        self.pub_estado = self.create_publisher(String, '/mision/estado', comun.QOS_LATCHED)
        # Qué drones vuelan en el nivel actual (para safety: los demás están en sus pads).
        self.pub_activos = self.create_publisher(String, '/mision/activos', comun.QOS_LATCHED)
        self.pub_plan = self.create_publisher(MarkerArray, '/mision/plan_markers',
                                              comun.QOS_LATCHED)
        self.pub_fs = {d: self.create_publisher(FullState,
                                                comun.topico(self, 'cmd_full_state_topic', d), 10)
                       for d in self.drones}
        pre = {d: comun.topico(self, 'srv_prefix', d) for d in self.drones}
        self.cli = {d: {'takeoff': self.create_client(Takeoff, pre[d] + '/takeoff'),
                        'land': self.create_client(Land, pre[d] + '/land'),
                        'go_to': self.create_client(GoTo, pre[d] + '/go_to'),
                        'notify': self.create_client(NotifySetpointsStop,
                                                     pre[d] + '/notify_setpoints_stop')}
                    for d in self.drones}
        self.objetivo = comun.Objetivo(self)
        self.create_service(Trigger, '/mision/start', self._start)

        self.create_timer(1.0 / self.get_parameter('stream_rate').value, self._tick)
        self.pub_activos.publish(String(data=','.join(self.activos)))
        self._cambiar_estado('ESPERANDO_DATOS')

    # ------------------------------------------------------------ entradas

    def _pose(self, dron, msg):
        self.poses[dron] = (msg, self.get_clock().now())

    def _aro(self, msg):
        self.aro_pose = msg.pose
        ahora = self.get_clock().now()
        aro = comun.aro_desde_pose(self, msg.pose)
        self.aro_hist.append((ahora, aro.centro, aro.normal))
        while self.aro_hist and (ahora - self.aro_hist[0][0]).nanoseconds * 1e-9 > 5.0:
            self.aro_hist.pop(0)

    def _emergencia(self, msg):
        if self.estado != 'EMERGENCIA':
            self.get_logger().error(f'EMERGENCIA: {msg.data}. Dejo de mandar comandos.')
            self._cambiar_estado('EMERGENCIA')

    def _cambiar_estado(self, nuevo, detalle=''):
        texto = nuevo + (f': {detalle}' if detalle else '')
        if len(self.niveles) > 1:
            texto += f' [nivel {self.nivel + 1}/{len(self.niveles)}: {",".join(self.activos)}]'
        if texto != self.estado:
            self.estado = nuevo
            self.pub_estado.publish(String(data=texto))
            self.get_logger().info(f'[estado] {texto}')

    # ------------------------------------------------------------ antes de despegar

    def _poses_frescas(self):
        ahora = self.get_clock().now()
        maximo = self.get_parameter('pose_max_age').value
        return all(d in self.poses and
                   (ahora - self.poses[d][1]).nanoseconds * 1e-9 <= maximo for d in self.activos)

    def _planificar_si_cambio(self):
        if self.aro_pose is None or not self._poses_frescas():
            self._cambiar_estado('ESPERANDO_DATOS')
            return
        origen = {d: comun.pose_a_np(self.poses[d][0].pose) for d in self.activos}
        if any(v[2] > Z_EN_EL_PISO for v in origen.values()):
            self._cambiar_estado('ESPERANDO_DATOS', 'algún dron no está en el piso')
            return
        aro = comun.aro_desde_pose(self, self.aro_pose)
        params = ros_params.leer(self)
        objetivo = self.objetivo.actual()
        # Se replanifica solo si algo cambió más que la tolerancia: con el ruido del OptiTrack
        # las posiciones cambian un poco en cada lectura, y replanificar por eso no deja
        # que el plan quede estable (ni que arranque con autostart).
        clave = (origen, aro, np.asarray(objetivo, dtype=float), params)
        if self._clave is not None and self._parecidos(self._clave, clave):
            return
        self._clave = clave
        try:
            self.plan = Planificador(params).planificar_mision(origen, aro, objetivo)
            self.origen, self.motivos = origen, []
            self.plan_aro, self.plan_objetivo = aro, np.array(objetivo, dtype=float)
            self.yaw0 = {d: comun.yaw_de_pose(self.poses[d][0].pose) for d in self.activos}
            self._listo_desde = self.get_clock().now()
            self._cambiar_estado('LISTO', f'{len(self.plan.pasos)} pasos, '
                                          f'{self.plan.duracion:.0f} s')
        except PlanInvalido as e:
            self.plan, self.origen, self.motivos = None, origen, e.motivos
            self._cambiar_estado('PLAN_INVALIDO', ' | '.join(e.motivos[:3]))
        self._publicar_plan(aro)

    def _parecidos(self, a, b):
        """¿Mismos datos de planificación, salvo diferencias menores que la tolerancia?"""
        tol = self.get_parameter('hoop_move_tol').value
        tol_ang = np.radians(self.get_parameter('hoop_yaw_tol_deg').value)
        (o1, aro1, g1, p1), (o2, aro2, g2, p2) = a, b
        return (p1 == p2 and set(o1) == set(o2) and
                all(np.linalg.norm(o1[d] - o2[d]) <= tol for d in o1) and
                np.linalg.norm(aro1.centro - aro2.centro) <= tol and
                np.arccos(np.clip(np.dot(aro1.normal, aro2.normal), -1, 1)) <= tol_ang and
                abs(aro1.radio - aro2.radio) < 1e-6 and np.linalg.norm(g1 - g2) <= tol)

    def _publicar_plan(self, aro, inicio=None):
        frame, stamp = comun.p(self, 'world_frame'), self.get_clock().now().to_msg()
        inicio = inicio if inicio is not None else (self.origen or {})
        ms = marcadores.recorridos(frame, stamp, self.drones, inicio, self.plan)
        arriba = aro.centro + np.array([0, 0, aro.radio + 0.35])
        if self.plan is not None and not self.motivos:
            ms.append(marcadores.texto(frame, stamp, 'plan_estado', arriba,
                                       f'Plan OK: {len(self.plan.pasos)} pasos, '
                                       f'{self.plan.duracion:.0f} s', (0.3, 0.95, 0.3)))
        else:
            ms.append(marcadores.texto(frame, stamp, 'plan_estado', arriba,
                                       'Plan inválido:\n' + '\n'.join(self.motivos[:3]),
                                       (1.0, 0.25, 0.25)))
        self.pub_plan.publish(MarkerArray(markers=ms))

    def _servicios_listos(self):
        modo = self.get_parameter('follower_mode').value
        necesarios = ['takeoff', 'land'] + (['go_to'] if modo == 'go_to' else ['notify'])
        return all(self.cli[d][s].service_is_ready() for d in self.activos for s in necesarios)

    def _start(self, request, response):
        if self.estado != 'LISTO':
            response.success, response.message = False, f'no está LISTO (estado {self.estado})'
            return response
        if not self._servicios_listos():
            response.success, response.message = False, 'faltan servicios de los drones'
            return response
        self._arrancar()
        response.success, response.message = True, 'misión en marcha'
        return response

    # ------------------------------------------------------------ ejecución

    def _arrancar(self):
        modo = self.get_parameter('follower_mode').value
        if modo not in ('full_state', 'go_to'):
            self.get_logger().error(f'follower_mode desconocido: {modo}')
            return
        self.modo = modo
        self.slack = float(self.get_parameter('step_slack').value)
        self.z_bias = float(self.get_parameter('z_bias').value)
        # Posición de cada dron al empezar cada paso (según el plan).
        self.antes, pos = [], dict(self.origen)
        for paso in self.plan.pasos:
            self.antes.append(pos)
            pos = paso.objetivos
        self.i = -1
        self.ejecutando = True
        self.hover_hecho = False
        self.get_logger().info(f'Arranca la misión (seguidor en modo {modo}, '
                               f'drones {",".join(self.activos)})')
        self._avanzar()

    # ------------------------------------------------------------ VENTANA y OBJETIVO en vuelo

    def _cambio(self, aro_tambien=True, objetivo_tambien=True):
        """Qué cambió respecto del plan (texto), o None."""
        if self.aro_pose is not None and aro_tambien and self.plan_aro is not None:
            aro = comun.aro_desde_pose(self, self.aro_pose)
            d = float(np.linalg.norm(aro.centro - self.plan_aro.centro))
            ang = np.degrees(np.arccos(np.clip(np.dot(aro.normal, self.plan_aro.normal), -1, 1)))
            if d > self.get_parameter('hoop_move_tol').value or \
                    ang > self.get_parameter('hoop_yaw_tol_deg').value:
                return f'la VENTANA se movió {d * 100:.0f} cm / {ang:.0f}°'
        if objetivo_tambien and self.plan_objetivo is not None:
            d = float(np.linalg.norm(self.objetivo.actual() - self.plan_objetivo))
            if d > self.get_parameter('hoop_move_tol').value:
                return f'el OBJETIVO cambió {d * 100:.0f} cm'
        return None

    def _aro_quieto(self):
        if not self.aro_hist:
            return False
        ahora, ventana = self.get_clock().now(), self.get_parameter('hoop_still_time').value
        recientes = [(c, n) for t, c, n in self.aro_hist
                     if (ahora - t).nanoseconds * 1e-9 <= ventana]
        if (ahora - self.aro_hist[0][0]).nanoseconds * 1e-9 < ventana or not recientes:
            return False
        c0 = recientes[-1][0]
        return all(np.linalg.norm(c - c0) <= self.get_parameter('hoop_move_tol').value / 2
                   for c, _ in recientes)

    def _falta_cruzar(self):
        return any(p.nombre == 'CRUZAR' for p in self.plan.pasos[self.i + 1:])

    def _replanificar(self, motivo):
        """Plan nuevo desde el final del paso actual. Devuelve True si arrancó uno."""
        actual = dict(self.plan.pasos[self.i].objetivos)
        aro = comun.aro_desde_pose(self, self.aro_pose)
        objetivo = self.objetivo.actual()
        try:
            plan = Planificador(ros_params.leer(self)).replanificar(
                actual, self.origen, aro, objetivo, self.hover_hecho)
        except PlanInvalido as e:
            self.get_logger().warn(f'{motivo}: no hay plan seguro ({" | ".join(e.motivos[:2])}). '
                                   'Espero quietos y reintento.')
            resto = self.plan.pasos[self.i + 1:]
            espera = Paso('ESPERANDO_PLAN', HOVER, actual,
                          float(self.get_parameter('replan_retry').value), 'espera')
            self._cargar_plan(Plan([espera] + resto), actual)
            self.motivos = e.motivos
            self._publicar_plan(aro, inicio=actual)
            return True
        self.get_logger().info(f'{motivo}: REPLANIFICADO ({len(plan.pasos)} pasos, '
                               f'{plan.duracion:.0f} s)')
        self.plan_aro, self.plan_objetivo = aro, np.array(objetivo, dtype=float)
        self.motivos = []
        self._cargar_plan(plan, actual)
        self._publicar_plan(aro, inicio=actual)
        return True

    def _cargar_plan(self, plan, actual):
        self.plan = plan
        self.antes, pos = [], dict(actual)
        for paso in plan.pasos:
            self.antes.append(pos)
            pos = paso.objetivos
        self.i = -1
        self._avanzar()

    def _siguiente_paso(self):
        """Terminó el paso actual: antes de seguir, ver si hay que replanificar."""
        if self.i >= 0 and self.plan.pasos[self.i].nombre == 'HOVER_OBJETIVO':
            self.hover_hecho = True
        if self.i >= 0 and self.get_parameter('replan').value:
            terminado = self.plan.pasos[self.i]
            sig = self.plan.pasos[self.i + 1] if self.i + 1 < len(self.plan.pasos) else None
            if sig is not None and sig.nombre not in ('CRUZAR', 'ATERRIZAR') and \
                    terminado.tipo != ESPERAR_ARO:
                motivo = self._cambio(aro_tambien=self._falta_cruzar(),
                                      objetivo_tambien=not self.hover_hecho)
                if motivo and self._replanificar(motivo):
                    return
        self._avanzar()

    def _esperar_aro(self):
        """ESPERAR_ARO_QUIETO: se cruza recién con la VENTANA quieta y donde dice el plan."""
        if not self.get_parameter('replan').value:
            self._siguiente_paso()
            return
        if not self._aro_quieto():
            if not self._aviso_quieta:
                self.get_logger().info('Esperando que la VENTANA se quede quieta para cruzar')
                self._aviso_quieta = True
            return
        self._aviso_quieta = False
        motivo = self._cambio(objetivo_tambien=not self.hover_hecho)
        if motivo:
            self._replanificar(motivo)
        else:
            self._siguiente_paso()

    def _avanzar(self):
        self.i += 1
        if self.i >= len(self.plan.pasos):
            self.ejecutando = False
            if self.nivel + 1 < len(self.niveles):
                self._fin_nivel = self.get_clock().now()
                self._cambiar_estado('ENTRE_NIVELES', f'nivel {self.nivel + 1} completo, '
                                     f'sigue el nivel {self.nivel + 2}')
            else:
                self._cambiar_estado('FIN', 'misión completa')
            return
        paso = self.plan.pasos[self.i]
        self.t_paso = self.get_clock().now()
        self._cambiar_estado(paso.nombre, f'paso {self.i + 1}/{len(self.plan.pasos)}, '
                                          f'{paso.fase}, {paso.duracion:.1f} s')
        if paso.tipo == TAKEOFF:
            for d in self.activos:
                self._llamar(d, 'takeoff', Takeoff.Request(
                    height=float(paso.objetivos[d][2]) + self.z_bias,
                    duration=duracion_msg(paso.duracion)))
        elif paso.tipo == LAND:
            for d in self.activos:
                pedido = Land.Request(height=float(paso.objetivos[d][2]),
                                      duration=duracion_msg(paso.duracion))
                if self.modo == 'full_state':
                    # Primero se le avisa al dron que no vienen más setpoints, para que el
                    # comando de alto nivel tome el control; recién después, land.
                    self._llamar(d, 'notify', NotifySetpointsStop.Request(
                        remain_valid_millisecs=100), luego=('land', pedido))
                else:
                    self._llamar(d, 'land', pedido)
        elif paso.tipo == GOTO and self.modo == 'go_to':
            for d in self.activos:
                g = paso.objetivos[d]
                self._llamar(d, 'go_to', GoTo.Request(
                    goal=Point(x=float(g[0]), y=float(g[1]), z=float(g[2]) + self.z_bias),
                    yaw=float(self.yaw0[d]), duration=duracion_msg(paso.duracion)))

    def _llamar(self, dron, servicio, pedido, luego=None):
        futuro = self.cli[dron][servicio].call_async(pedido)
        if luego is not None:
            sig, sig_pedido = luego
            futuro.add_done_callback(lambda _f: self._llamar(dron, sig, sig_pedido))

    def _mandar_full_state(self, paso, t):
        stamp = self.get_clock().now().to_msg()
        frame = comun.p(self, 'world_frame')
        for d in self.activos:
            if paso.tipo == GOTO:
                pos, vel, acc = muestrear(self.antes[self.i][d], paso.objetivos[d],
                                          paso.duracion, t)
            else:  # HOVER, ESPERAR_ARO: quieto en el lugar
                pos, vel, acc = np.asarray(paso.objetivos[d]), np.zeros(3), np.zeros(3)
            msg = FullState()
            msg.header.stamp, msg.header.frame_id = stamp, frame
            msg.pose.position = Point(x=float(pos[0]), y=float(pos[1]),
                                      z=float(pos[2]) + self.z_bias)
            qx, qy, qz, qw = cuaternion_yaw(self.yaw0[d])
            o = msg.pose.orientation
            o.x, o.y, o.z, o.w = qx, qy, qz, qw
            msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = (float(x) for x in vel)
            msg.acc.x, msg.acc.y, msg.acc.z = (float(x) for x in acc)
            self.pub_fs[d].publish(msg)

    def _tick(self):
        if self.estado == 'EMERGENCIA' or self.estado == 'FIN':
            return
        if self.estado == 'ENTRE_NIVELES':
            pausa = (self.get_clock().now() - self._fin_nivel).nanoseconds * 1e-9
            if pausa < self.get_parameter('level_pause').value:
                return
            # Siguiente nivel: se planifica de nuevo con lo que haya ahora (la VENTANA se
            # pudo haber movido durante la pausa).
            self.nivel += 1
            self.activos = self.niveles[self.nivel]
            self.pub_activos.publish(String(data=','.join(self.activos)))
            self.plan, self._clave = None, None
            self._cambiar_estado('ESPERANDO_DATOS')
        if not self.ejecutando:
            self._planificar_si_cambio()
            arranque_solo = self.get_parameter('autostart').value if self.nivel == 0 else \
                not self.get_parameter('wait_start_between_levels').value
            if self.estado == 'LISTO' and arranque_solo and self._servicios_listos():
                espera = (self.get_clock().now() - self._listo_desde).nanoseconds * 1e-9
                if espera >= self.get_parameter('autostart_delay').value:
                    self._arrancar()
            return

        paso = self.plan.pasos[self.i]
        t = (self.get_clock().now() - self.t_paso).nanoseconds * 1e-9
        if self.modo == 'full_state' and paso.tipo in (GOTO, HOVER, ESPERAR_ARO):
            self._mandar_full_state(paso, t)
        if paso.tipo == ESPERAR_ARO:
            self._esperar_aro()
            return
        # Los comandos de alto nivel los ejecuta el dron: se espera un margen extra.
        alto_nivel = paso.tipo in (TAKEOFF, LAND) or (paso.tipo == GOTO and self.modo == 'go_to')
        if t >= paso.duracion + (self.slack if alto_nivel else 0.0):
            self._siguiente_paso()


def main():
    rclpy.init()
    nodo = MissionManager()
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
