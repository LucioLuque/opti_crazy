"""Planificador de la misión, sin ROS.

Recibe dónde están los drones (sus pads), el aro y el objetivo, y devuelve la lista de pasos
de la misión: despegar, ir al aro en formación, armar la fila, cruzar, rearmar la formación,
ir al objetivo, volver por el aro y aterrizar cada uno en su pad.

Cada paso es una orden por dron (takeoff, go_to o land) con una duración común. Todos los
drones de un paso arrancan juntos y tardan lo mismo, así que se mueven en línea recta y
"sincronizados": en todo momento cada uno recorrió la misma fracción de su tramo. Eso permite
verificar la distancia entre drones sin conocer el perfil de velocidad del firmware.

Antes de devolver el plan se valida todo (pared, aro, geofence, separación). Si algo no
cumple se levanta PlanInvalido con todos los motivos: la misión no despega.
"""
from dataclasses import dataclass, field
import itertools
import math

import numpy as np

from mision_aro.geometria import lado_de_la_pared

# Los go_to y takeoff del firmware usan un polinomio de grado 7 con velocidad y aceleración
# nulas en los extremos: la velocidad pico es 35/16 = 2,19 veces la media.
FACTOR_PICO = 35.0 / 16.0

TAKEOFF, GOTO, LAND, HOVER, ESPERAR_ARO = 'takeoff', 'go_to', 'land', 'hover', 'esperar_aro'


class PlanInvalido(Exception):

    def __init__(self, motivos):
        self.motivos = list(motivos)
        super().__init__('; '.join(self.motivos))


@dataclass
class Parametros:
    """Valores por defecto según la consigna (tp2-uav.pdf); todos se pueden cambiar."""
    v_max: float = 0.3            # velocidad pico de los tramos [m/s]
    flight_height: float = 0.5    # despegue: altura sobre el ORIGEN (consigna 3.1) [m]
    min_duration: float = 1.0     # duración mínima de un paso [s]
    land_duration: float = 3.0    # [s]
    t_goal: float = 2.0           # permanencia en el OBJETIVO (consigna 3.1) [s]
    settle_time: float = 1.0      # quieto a 0,5 m después de despegar y antes de aterrizar [s]

    r_dron: float = 0.07          # radio del dron con hélices [m]
    hoop_margin: float = 0.05     # margen extra contra el borde de la VENTANA [m]
    r_util_min: float = 0.05      # radio útil mínimo para intentar el cruce [m]

    formation: str = 'auto'       # auto | line | triangle | column
    goal_reference: str = 'center'  # center | leader
    s_form: float = 0.275         # lado de la formación: el centro del rango 0,25-0,30 [m]
    form_dist_min: float = 0.25   # distancia mínima entre CF en formación (consigna 4.2) [m]
    form_dist_max: float = 0.30   # distancia máxima entre CF en formación (consigna 4.2) [m]
    s_fila: float = 0.4           # distancia entre drones en la fila (no es formación) [m]
    d_pre: float = 0.45           # distancia de P_pre y P_post al plano de la PARED [m]
    wall_thickness: float = 0.05  # espesor de la PARED, ΔP (consigna 2.2) [m]
    wall_distance: float = 0.3    # distancia a mantener con la PARED, D_P (consigna 2.3) [m]
    min_separation: float = 0.25  # distancia mínima entre drones al planificar [m]
    downwash_radius: float = 0.2  # nadie vuela debajo de otro a menos de esto en horizontal [m]

    geofence_min: tuple = (-2.0, -2.0, 0.0)  # ENTORNO (consigna 2.1)
    geofence_max: tuple = (2.0, 2.0, 2.0)
    geofence_margin: float = 0.2  # los puntos de vuelo quedan a esta distancia del borde [m]
    z_min_vuelo: float = 0.5      # altura mínima de vuelo (consigna 3.3) [m]

    @property
    def wall_clearance(self):
        """Distancia mínima al plano medio de la PARED fuera del cruce: ΔP/2 + D_P."""
        return self.wall_thickness / 2 + self.wall_distance


@dataclass
class Aro:
    centro: np.ndarray
    normal: np.ndarray            # horizontal y unitaria
    radio: float


@dataclass
class Paso:
    nombre: str                   # estado de la máquina de estados (docs/maquina_estados.svg)
    tipo: str                     # takeoff | go_to | land | hover | esperar_aro
    objetivos: dict               # dron -> posición al terminar el paso (np.ndarray)
    duracion: float
    fase: str = ''                # ida | vuelta
    comprometido: bool = False    # no se replanifica durante este paso


@dataclass
class Plan:
    pasos: list = field(default_factory=list)

    @property
    def duracion(self):
        return sum(p.duracion for p in self.pasos)


# ------------------------------------------------------------------ formaciones

def offsets_formacion(n, tipo, s):
    """Posiciones de la formación, centradas en su centroide.

    Coordenadas (adelante, costado). El slot 0 es el "líder" (el de adelante, o el de la
    izquierda en la línea).
    """
    if tipo == 'auto':
        tipo = {1: 'column', 2: 'line', 3: 'triangle'}.get(n, 'line')
    if n == 1:
        return np.zeros((1, 2))
    if tipo == 'line':  # uno al lado del otro
        return np.array([[0.0, (n - 1) / 2 * s - k * s] for k in range(n)])
    if tipo == 'column':  # uno detrás del otro
        return np.array([[(n - 1) / 2 * s - k * s, 0.0] for k in range(n)])
    if tipo == 'triangle' and n == 3:
        h = s * math.sqrt(3) / 2
        return np.array([[2 * h / 3, 0.0], [-h / 3, s / 2], [-h / 3, -s / 2]])
    raise ValueError(f'formación "{tipo}" no válida para {n} drones')


def colocar(centro, adelante, offsets):
    """Pasa offsets (adelante, costado) al mundo, a la altura del centro."""
    f = np.array([adelante[0], adelante[1], 0.0])
    f /= np.linalg.norm(f)
    u = np.array([-f[1], f[0], 0.0])
    return [np.asarray(centro, dtype=float) + a * f + b * u for a, b in offsets]


def asignar(desde, hacia):
    """Qué dron va a qué lugar: minimiza la suma de distancias al cuadrado.

    Con movimientos rectos y sincronizados, esta asignación evita que las trayectorias se
    crucen (idea de CAPT, Turpin et al. 2014). Igual después se verifica la separación.
    Devuelve una lista: el dron i va a hacia[perm[i]].
    """
    n = len(desde)
    mejor, perm_mejor = None, None
    for perm in itertools.permutations(range(n)):
        costo = sum(float(np.sum((desde[i] - hacia[perm[i]]) ** 2)) for i in range(n))
        if mejor is None or costo < mejor - 1e-12:
            mejor, perm_mejor = costo, perm
    return perm_mejor


def horizontal(v):
    v = np.array([v[0], v[1], 0.0])
    largo = np.linalg.norm(v)
    return v / largo if largo > 1e-6 else None


# ------------------------------------------------------------------ planificador

class Planificador:

    def __init__(self, params=None):
        self.p = params or Parametros()

    # --- utilidades -------------------------------------------------------

    def duracion_para(self, distancia):
        return max(self.p.min_duration, FACTOR_PICO * distancia / self.p.v_max)

    def _goto(self, nombre, actual, objetivos, fase, comprometido=False):
        dist = max(float(np.linalg.norm(objetivos[d] - actual[d])) for d in actual)
        if dist < 1e-3:
            return None  # nadie se mueve: el paso sobra
        return Paso(nombre, GOTO, {d: objetivos[d].copy() for d in objetivos},
                    self.duracion_para(dist), fase, comprometido)

    def _mover(self, nombre, actual, objetivos, fase, e, aro):
        """Pasos para llevar a todos de `actual` a `objetivos` sin acercarse de más.

        Prueba en orden:
          1. directo: todos juntos en línea recta;
          2. en L: primero sobre el eje `e` y después de costado, o al revés;
          3. de a uno, en el orden que funcione;
          4. trasladar a todos juntos hasta el destino y después 1, 2 o 3.
        En 1 y 4 también se prueba cambiar primero de altura todos juntos.
        Se queda con la primera opción que respeta min_separation en todo momento, en la que
        nadie pasa por debajo de otro y cuyos puntos intermedios no se acercan a la pared. Si ninguna sirve, devuelve la directa y la
        validación del plan lo reporta.
        """
        e = np.array([e[0], e[1], 0.0])
        c, n = np.asarray(aro.centro, dtype=float), np.asarray(aro.normal, dtype=float)

        lo = np.array(self.p.geofence_min) + self.p.geofence_margin
        hi = np.array(self.p.geofence_max) - self.p.geofence_margin

        def lejos_de_la_pared(pos):
            """Punto intermedio válido: lejos de la pared, del mismo lado y dentro del ENTORNO."""
            return all(abs(float(np.dot(q - c, n))) >= self.p.wall_clearance - 1e-9 and
                       lado_de_la_pared(q, c, n) == lado_de_la_pared(actual[d], c, n) and
                       np.all(q[:2] >= lo[:2]) and np.all(q[:2] <= hi[:2]) and
                       self.p.z_min_vuelo - 1e-6 <= q[2] <= hi[2]
                       for d, q in pos.items())
        directo = [objetivos]

        def formas(desde):
            """Secuencias de posiciones para ir de `desde` a `objetivos`."""
            def intermedio(sobre_eje):
                out = {}
                for d in desde:
                    delta = objetivos[d] - desde[d]
                    avance = float(np.dot(delta, e)) * e
                    out[d] = desde[d] + (avance if sobre_eje else delta - avance)
                return out

            # Primero todos a su altura final y después en horizontal: así nadie pasa por
            # debajo de otro mientras sube o baja.
            altura = {d: np.array([desde[d][0], desde[d][1], objetivos[d][2]]) for d in desde}
            out = [[objetivos], [altura, objetivos],
                   [intermedio(True), objetivos], [intermedio(False), objetivos]]
            for orden in itertools.permutations(list(desde)):
                secuencia, pos = [], dict(desde)
                for d in orden:
                    pos = dict(pos)
                    pos[d] = objetivos[d]
                    secuencia.append(pos)
                out.append(secuencia)
            return out

        # 4. Trasladar la formación entera hasta el centro del destino (una traslación nunca
        # acerca a los drones entre sí) y recién ahí acomodarse con movimientos cortos.
        corrimiento = (np.mean(list(objetivos.values()), axis=0) -
                       np.mean(list(actual.values()), axis=0))
        trasladados = {d: actual[d] + corrimiento for d in actual}
        opciones = formas(actual) + [[trasladados] + f for f in formas(trasladados)]

        for opcion in opciones:
            pos, ok = dict(actual), True
            for objetivo in opcion:
                if separacion_minima(pos, objetivo) < self.p.min_separation - 1e-9 or \
                        debajo_de_otro(pos, objetivo, self.p.downwash_radius) or \
                        (objetivo is not objetivos and not lejos_de_la_pared(objetivo)):
                    ok = False
                    break
                pos = objetivo
            if ok:
                break
        else:
            opcion = directo

        pasos, pos = [], dict(actual)
        for objetivo in opcion:
            paso = self._goto(nombre, pos, objetivo, fase)
            if paso is not None:
                pasos.append(paso)
                pos = dict(objetivo)
        return pasos, ok

    def _hacia_slots(self, actual, slots):
        drones = list(actual)
        perm = asignar([actual[d] for d in drones], slots)
        return {d: slots[perm[i]].copy() for i, d in enumerate(drones)}

    @staticmethod
    def _asignaciones(actual, slots):
        """Todas las formas de repartir los slots, de la más corta a la más larga."""
        drones = list(actual)
        opciones = []
        for perm in itertools.permutations(range(len(drones))):
            asig = {d: np.asarray(slots[perm[i]], dtype=float).copy() for i, d in enumerate(drones)}
            costo = sum(float(np.sum((asig[d] - actual[d]) ** 2)) for d in drones)
            opciones.append((costo, asig))
        opciones.sort(key=lambda x: x[0])
        return [a for _, a in opciones]

    # --- misión completa --------------------------------------------------

    def planificar_mision(self, pads, aro, objetivo):
        """pads: dron -> posición en el piso (ORIGEN). objetivo: punto (x, y, z).

        Secuencia: DESPEGAR (cada uno sobre su pad) -> ARMAR_FORMACION (ahí arriba) -> tramo de
        ida hasta el OBJETIVO -> HOVER_OBJETIVO -> tramo de vuelta hasta arriba de los pads ->
        SEPARARSE (cada uno sobre su pad) -> ATERRIZAR.

        La formación tiene siempre la misma orientación (mirando hacia la VENTANA desde el lado
        de los pads) y los viajes en formación son traslaciones puras: así las distancias entre
        drones no cambian mientras viajan (consigna 4.2: entre 0,25 y 0,30 m).
        """
        p = self.p
        pads = {d: np.asarray(v, dtype=float) for d, v in pads.items()}
        objetivo = np.asarray(objetivo, dtype=float)
        self._validar_entrada(pads, aro, objetivo)
        c, normal = np.asarray(aro.centro, dtype=float), np.asarray(aro.normal, dtype=float)
        n = len(pads)

        # 0,5 m sobre cada ORIGEN (si el mocap da el pad apenas por debajo de z = 0, la suma
        # quedaría en 0,4999: nunca por debajo de la altura mínima de vuelo).
        arriba = self._arriba(pads)
        centroide_pads = np.mean(list(arriba.values()), axis=0)
        e = -lado_de_la_pared(centroide_pads, c, normal) * normal  # sentido del cruce de ida
        offs = offsets_formacion(n, p.formation, p.s_form)

        pasos = [Paso('DESPEGAR', TAKEOFF, arriba,
                      max(p.min_duration, FACTOR_PICO * p.flight_height / p.v_max), 'ida')]
        # Consigna 3.1.1: alcanzar los 0,5 m antes de avanzar. Un rato quieto ahí arriba.
        if p.settle_time > 0:
            pasos.append(Paso('ESTABILIZAR', HOVER, dict(arriba), p.settle_time, 'ida'))

        # Formación arriba de los pads: se prueba cada reparto de lugares hasta uno seguro.
        armado, actual = [], dict(arriba)
        for asig in self._asignaciones(arriba, colocar(centroide_pads, e, offs)):
            armado, ok = self._mover('ARMAR_FORMACION', arriba, asig, 'ida', e, aro)
            if ok:
                actual = asig
                break
        else:
            actual = self._asignaciones(arriba, colocar(centroide_pads, e, offs))[0]
        pasos += armado

        pasos += self._resto(actual, pads, aro, objetivo, e, hover_hecho=False)
        plan = Plan(pasos)
        self.validar(plan, pads, aro)
        return plan

    def _arriba(self, pads):
        """0,5 m sobre cada ORIGEN, pero nunca por debajo de la altura mínima de vuelo."""
        p = self.p
        return {d: np.array([pads[d][0], pads[d][1],
                             max(pads[d][2] + p.flight_height, p.z_min_vuelo)]) for d in pads}

    def _resto(self, actual, pads, aro, objetivo, e, hover_hecho):
        """Pasos desde `actual` (la formación en el aire) hasta aterrizar.

        Si todavía no se hizo el HOVER_OBJETIVO: ir al OBJETIVO (cruzando la VENTANA si hace
        falta), hover, y volver. Si ya se hizo: volver. "Si hace falta cruzar" se decide por
        geometría: de qué lado de la pared está la formación y de qué lado está el destino.
        """
        p = self.p
        c, normal = np.asarray(aro.centro, dtype=float), np.asarray(aro.normal, dtype=float)
        offs = offsets_formacion(len(actual), p.formation, p.s_form)
        arriba = self._arriba(pads)
        centroide_pads = np.mean(list(arriba.values()), axis=0)
        pasos = []

        def tramo(destino, fase, cierre=None):
            """Hasta `destino` (centro de la formación): cruza si está del otro lado."""
            nonlocal actual
            centroide = np.mean(list(actual.values()), axis=0)
            if lado_de_la_pared(centroide, c, normal) != lado_de_la_pared(destino, c, normal):
                nuevos, actual = self.planificar_tramo(actual, aro, destino, fase, e, cierre=cierre)
            else:
                viaje = self._trasladar('IR_AL_DESTINO', actual, destino, fase)
                nuevos = [viaje] if viaje else []
                fin = viaje.objetivos if viaje else dict(actual)
                extra, _ = cierre(fin) if cierre else ([], True)
                nuevos += extra
                actual = dict(nuevos[-1].objetivos) if nuevos else dict(actual)
            pasos.extend(nuevos)

        if not hover_hecho:
            # Ida: el centro de la formación al OBJETIVO (o el líder, con goal_reference=leader).
            centro_obj = np.asarray(objetivo, dtype=float).copy()
            if p.goal_reference == 'leader':
                centro_obj = centro_obj - (colocar(np.zeros(3), e, offs)[0])
            tramo(centro_obj, 'ida')
            pasos.append(Paso('HOVER_OBJETIVO', HOVER, dict(actual), p.t_goal, 'ida'))

        # Vuelta: la formación hasta arriba de los pads y ahí cada uno a su lugar.
        def separarse(pos):
            return self._mover('SEPARARSE', pos, arriba, 'vuelta', e, aro)
        tramo(centroide_pads, 'vuelta', cierre=separarse)
        # Consigna 3.1.4: llegar a 0,5 m sobre el ORIGEN; quieto ahí antes de aterrizar.
        if p.settle_time > 0:
            pasos.append(Paso('ESTABILIZAR', HOVER, dict(pasos[-1].objetivos), p.settle_time,
                              'vuelta'))
        pasos.append(Paso('ATERRIZAR', LAND, {d: pads[d].copy() for d in pads},
                          p.land_duration, 'vuelta'))
        return pasos

    def replanificar(self, actual, pads, aro, objetivo, hover_hecho):
        """Plan nuevo desde `actual` (drones en el aire, quietos al final de un paso).

        Se usa cuando cambian la VENTANA o el OBJETIVO en vuelo. Primero REACOMODAR: la
        formación, centrada donde están, pero alejada de la pared lo necesario (puede ser que
        estuvieran en fila frente a la VENTANA vieja). Después, lo que falte de la misión.
        Levanta PlanInvalido si no hay un plan seguro.
        """
        p = self.p
        actual = {d: np.asarray(v, dtype=float) for d, v in actual.items()}
        pads = {d: np.asarray(v, dtype=float) for d, v in pads.items()}
        objetivo = np.asarray(objetivo, dtype=float)
        self._validar_entrada(pads, aro, objetivo)
        c, normal = np.asarray(aro.centro, dtype=float), np.asarray(aro.normal, dtype=float)
        offs = offsets_formacion(len(actual), p.formation, p.s_form)
        centroide_pads = np.mean(list(self._arriba(pads).values()), axis=0)
        e = -lado_de_la_pared(centroide_pads, c, normal) * normal

        centro = np.mean(list(actual.values()), axis=0)
        lado = lado_de_la_pared(centro, c, normal)
        if lado == 0:
            raise PlanInvalido(['la formación está sobre el plano de la pared'])
        radio_form = float(np.max(np.linalg.norm(offs, axis=1)))
        necesita = p.wall_clearance + radio_form + 0.05
        dist = abs(float(np.dot(centro - c, normal)))
        if dist < necesita:
            centro = centro + lado * (necesita - dist) * normal
        centro[2] = max(centro[2], p.z_min_vuelo)

        pasos, formacion = [], None
        for asig in self._asignaciones(actual, colocar(centro, e, offs)):
            nuevos, ok = self._mover('REACOMODAR', actual, asig, 'ida' if not hover_hecho
                                     else 'vuelta', e, aro)
            if ok:
                pasos, formacion = nuevos, asig
                break
        if formacion is None:
            raise PlanInvalido(['no hay forma segura de reacomodar la formación'])
        pasos += self._resto(formacion, pads, aro, objetivo, e, hover_hecho)
        plan = Plan(pasos)
        self.validar(plan, actual, aro)
        return plan

    def _trasladar(self, nombre, actual, centro, fase):
        """Traslación pura de la formación: el centroide va a `centro`."""
        delta = np.asarray(centro, dtype=float) - np.mean(list(actual.values()), axis=0)
        return self._goto(nombre, actual, {d: actual[d] + delta for d in actual}, fase)

    def planificar_tramo(self, actual, aro, centro_destino, fase, e_form, cierre=None):
        """Pasos para llevar la formación desde `actual` hasta el otro lado del aro.

        IR_A_A (traslación) -> ARMAR_FILA -> ESPERAR_ARO_QUIETO -> CRUZAR -> REARMAR_FORMACION
        -> IR_AL_DESTINO (traslación hasta `centro_destino`) [-> cierre(posiciones)].
        `e_form` es la orientación fija de la formación. Devuelve (pasos, posiciones finales).
        Sirve también para replanificar a mitad de camino.
        """
        p = self.p
        actual = {d: np.asarray(v, dtype=float) for d, v in actual.items()}
        n = len(actual)
        c, normal = np.asarray(aro.centro, dtype=float), np.asarray(aro.normal, dtype=float)

        centroide = np.mean(list(actual.values()), axis=0)
        lado = lado_de_la_pared(centroide, c, normal)
        if lado == 0:
            raise PlanInvalido(['los drones están sobre el plano del aro'])
        e = -lado * normal  # dirección del cruce

        # Fila sobre el eje del aro: el primero en P_pre y el resto detrás.
        fila_antes = [c - (p.d_pre + k * p.s_fila) * e for k in range(n)]
        recorrido = 2 * p.d_pre + (n - 1) * p.s_fila
        a = c - (p.d_pre + (n - 1) * p.s_fila / 2) * e  # punto A: centro de la fila
        b = c + (p.d_pre + (n - 1) * p.s_fila / 2) * e  # punto B: centro de la fila al salir
        offs = offsets_formacion(n, p.formation, p.s_form)

        ida_a = self._trasladar('IR_A_A', actual, a, fase)
        pasos_a = [ida_a] if ida_a else []
        en_a = ida_a.objetivos if ida_a else dict(actual)

        # El orden de la fila decide quién sale primero del otro lado, y el lugar de cada uno
        # en la formación de B decide quién queda dónde en el destino (y, a la vuelta, si
        # cada uno puede llegar seguro a su pad). Se eligen juntos: se prueban las combinaciones
        # de la más corta a la más larga hasta que todos los movimientos son seguros.
        primera, elegida = None, None
        for fila in self._asignaciones(en_a, fila_antes):
            pasos_fila, ok_fila = self._mover('ARMAR_FILA', en_a, fila, fase, e, aro)
            if not ok_fila and primera is not None:
                continue
            cruce = {d: fila[d] + recorrido * e for d in fila}
            espera_y_cruce = [
                Paso('ESPERAR_ARO_QUIETO', ESPERAR_ARO, dict(fila), 0.0, fase, True),
                Paso('CRUZAR', GOTO, cruce, self.duracion_para(recorrido), fase, True)]
            for formacion_b in self._asignaciones(cruce, colocar(b, e_form, offs)):
                pasos_b, ok_b = self._mover('REARMAR_FORMACION', cruce, formacion_b, fase,
                                            e, aro)
                viaje = self._trasladar('IR_AL_DESTINO', formacion_b, centro_destino, fase)
                pasos_d = [viaje] if viaje else []
                fin = viaje.objetivos if viaje else formacion_b
                pasos_c, ok_c = cierre(fin) if cierre else ([], True)
                candidato = (pasos_a + pasos_fila + espera_y_cruce + pasos_b + pasos_d +
                             pasos_c)
                if primera is None:
                    primera = candidato
                if ok_fila and ok_b and ok_c:
                    elegida = candidato
                    break
            if elegida:
                break
        # Si ninguna combinación es segura queda la primera y la validación lo reporta.
        pasos = elegida or primera
        return pasos, dict(pasos[-1].objetivos)

    # --- validación -------------------------------------------------------

    def _validar_entrada(self, pads, aro, objetivo):
        p = self.p
        motivos = []
        r_util = aro.radio - p.r_dron - p.hoop_margin
        if r_util < p.r_util_min:
            motivos.append(f'el aro es muy chico: radio {aro.radio:.2f} m deja {r_util:.2f} m '
                           f'útiles (mínimo {p.r_util_min:.2f})')
        if len(pads) < 1:
            motivos.append('no hay drones')
        c, n = np.asarray(aro.centro, dtype=float), np.asarray(aro.normal, dtype=float)
        lados = {lado_de_la_pared(v, c, n) for v in pads.values()}
        if 0 in lados or len(lados) > 1:
            motivos.append('los drones no arrancan todos del mismo lado del aro')
        else:
            # Si el OBJETIVO está del mismo lado que los drones, se va sin cruzar (consigna
            # 3.3.2: se cruza solo si ORIGEN y OBJETIVO están en sectores distintos).
            offs = offsets_formacion(len(pads), p.formation, p.s_form)
            if p.goal_reference == 'leader':
                offs = offs - offs[0]
            necesita = p.wall_clearance + float(np.max(np.linalg.norm(offs, axis=1)))
            dist = abs(float(np.dot(objetivo - c, n)))
            if dist < necesita - 1e-9:
                motivos.append(f'el objetivo está a {dist:.2f} m de la pared y la formación '
                               f'necesita {necesita:.2f} m')
        for d, v in pads.items():
            dist = abs(float(np.dot(v - c, n)))
            if dist < p.wall_clearance:
                motivos.append(f'el pad de {d} está a {dist:.2f} m de la pared '
                               f'(mínimo {p.wall_clearance})')
        if len(pads) > 1:
            offs = offsets_formacion(len(pads), p.formation, p.s_form)
            dists = [float(np.linalg.norm(a - b)) for a, b in itertools.combinations(offs, 2)]
            if min(dists) < p.form_dist_min - 1e-9 or max(dists) > p.form_dist_max + 1e-9:
                motivos.append(f'la formación "{p.formation}" con lado {p.s_form} m deja drones '
                               f'a {min(dists):.2f}-{max(dists):.2f} m (tiene que estar entre '
                               f'{p.form_dist_min} y {p.form_dist_max})')
        if p.s_fila < p.min_separation:
            motivos.append('s_fila tiene que ser al menos min_separation')
        if p.d_pre < p.wall_clearance:
            motivos.append(f'd_pre ({p.d_pre} m) tiene que ser al menos ΔP/2 + D_P '
                           f'({p.wall_clearance:.2f} m)')
        if objetivo[2] < p.z_min_vuelo - 1e-9:
            motivos.append(f'el objetivo está a {objetivo[2]:.2f} m de altura '
                           f'(mínimo {p.z_min_vuelo})')
        if float(aro.centro[2]) < p.z_min_vuelo - 1e-9:
            motivos.append(f'el centro de la ventana está a {aro.centro[2]:.2f} m de altura '
                           f'(mínimo de vuelo {p.z_min_vuelo})')
        if motivos:
            raise PlanInvalido(motivos)

    def validar(self, plan, pads, aro):
        """Revisa pared, geofence y separación en todos los pasos."""
        p = self.p
        motivos = []
        c, n = np.asarray(aro.centro, dtype=float), np.asarray(aro.normal, dtype=float)
        lo = np.array(p.geofence_min) + p.geofence_margin
        hi = np.array(p.geofence_max) - p.geofence_margin

        actual = {d: np.asarray(v, dtype=float) for d, v in pads.items()}
        for paso in plan.pasos:
            ini, fin = actual, paso.objetivos
            for d in fin:
                q = fin[d]
                if paso.tipo != LAND:
                    if np.any(q[:2] < lo[:2]) or np.any(q[:2] > hi[:2]) or q[2] > hi[2]:
                        motivos.append(f'{paso.nombre}: {d} queda fuera del geofence '
                                       f'en {np.round(q, 2).tolist()}')
                    if paso.tipo == GOTO and q[2] < p.z_min_vuelo - 1e-6:
                        motivos.append(f'{paso.nombre}: {d} vuela muy bajo ({q[2]:.2f} m)')
                if paso.nombre == 'CRUZAR':
                    continue
                # Fuera del cruce, nadie atraviesa la pared ni se le acerca.
                if (lado_de_la_pared(ini[d], c, n) != lado_de_la_pared(q, c, n)):
                    motivos.append(f'{paso.nombre}: {d} atraviesa la pared fuera del aro')
                elif abs(float(np.dot(q - c, n))) < p.wall_clearance - 1e-9 and \
                        paso.tipo == GOTO:
                    motivos.append(f'{paso.nombre}: {d} queda a menos de {p.wall_clearance} m '
                                   f'de la pared')
            sep = separacion_minima(ini, fin)
            if sep < p.min_separation - 1e-9:
                motivos.append(f'{paso.nombre}: dos drones quedan a {sep:.2f} m '
                               f'(mínimo {p.min_separation})')
            par = debajo_de_otro(ini, fin, p.downwash_radius)
            if par:
                motivos.append(f'{paso.nombre}: {par[0]} pasa por debajo de {par[1]}')
            if paso.tipo == GOTO and paso.duracion > 0:
                dist = max(float(np.linalg.norm(fin[d] - ini[d])) for d in fin)
                if FACTOR_PICO * dist / paso.duracion > p.v_max + 1e-6:
                    motivos.append(f'{paso.nombre}: supera v_max')
            actual = dict(fin)

        cruces = [paso for paso in plan.pasos if paso.nombre == 'CRUZAR']
        for paso in cruces:
            for d in paso.objetivos:
                # El cruce es un tramo recto sobre el eje: tiene que pasar por el centro.
                if distancia_punto_recta(c, _antes_de(plan, paso, pads)[d], paso.objetivos[d]) > 1e-6:
                    motivos.append(f'CRUZAR: {d} no pasa por el centro del aro')
        if motivos:
            raise PlanInvalido(motivos)


def _antes_de(plan, paso, pads):
    actual = {d: np.asarray(v, dtype=float) for d, v in pads.items()}
    for q in plan.pasos:
        if q is paso:
            return actual
        actual = dict(q.objetivos)
    raise ValueError('paso fuera del plan')


def distancia_punto_recta(punto, a, b):
    """Distancia de `punto` al segmento a-b."""
    ab = b - a
    t = 0.0 if np.dot(ab, ab) < 1e-12 else float(np.clip(np.dot(punto - a, ab) / np.dot(ab, ab), 0, 1))
    return float(np.linalg.norm(a + t * ab - punto))


def separacion_minima(inicio, fin, muestras=101):
    """Distancia mínima entre drones durante un paso sincronizado y en línea recta."""
    drones = list(fin)
    if len(drones) < 2:
        return math.inf
    a = np.array([inicio[d] for d in drones])
    b = np.array([fin[d] for d in drones])
    s = np.linspace(0.0, 1.0, muestras)[:, None, None]
    pos = a[None] + s * (b - a)[None]                       # (muestras, drones, 3)
    i, j = np.triu_indices(len(drones), k=1)
    return float(np.min(np.linalg.norm(pos[:, i] - pos[:, j], axis=2)))


def debajo_de_otro(inicio, fin, radio, dz_min=0.05, muestras=101):
    """Primer par (de abajo, de arriba) en que un dron queda debajo de otro durante el paso.

    "Debajo" es a menos de `radio` en horizontal y más bajo que `dz_min`: ahí lo afecta la
    estela del rotor del de arriba (consigna 4.2). Devuelve None si no pasa nunca.
    """
    drones = list(fin)
    if len(drones) < 2:
        return None
    a = np.array([inicio[d] for d in drones])
    b = np.array([fin[d] for d in drones])
    s = np.linspace(0.0, 1.0, muestras)[:, None, None]
    pos = a[None] + s * (b - a)[None]
    for i, j in itertools.combinations(range(len(drones)), 2):
        horiz = np.linalg.norm(pos[:, i, :2] - pos[:, j, :2], axis=1)
        dz = pos[:, i, 2] - pos[:, j, 2]
        malo = (horiz < radio) & (np.abs(dz) > dz_min)
        if np.any(malo):
            k = int(np.argmax(malo))
            return (drones[i], drones[j]) if dz[k] < 0 else (drones[j], drones[i])
    return None


# ------------------------------------------------------------------ muestreo (seguidor)

def perfil(t, duracion):
    """Fracción recorrida, y sus derivadas, del polinomio de grado 7 que usan go_to y takeoff.

    s(τ) = 35τ⁴ − 84τ⁵ + 70τ⁶ − 20τ⁷, con τ = t / duracion: arranca y termina con velocidad,
    aceleración y jerk nulos. Devuelve (s, ds/dt, d²s/dt²).
    """
    if duracion <= 0:
        return 1.0, 0.0, 0.0
    tau = min(max(t / duracion, 0.0), 1.0)
    s = tau ** 4 * (35 - 84 * tau + 70 * tau ** 2 - 20 * tau ** 3)
    ds = tau ** 3 * (140 - 420 * tau + 420 * tau ** 2 - 140 * tau ** 3) / duracion
    dds = tau ** 2 * (420 - 1680 * tau + 2100 * tau ** 2 - 840 * tau ** 3) / duracion ** 2
    return s, ds, dds


def muestrear(inicio, fin, duracion, t):
    """Posición, velocidad y aceleración en el instante t de un tramo recto inicio -> fin."""
    inicio = np.asarray(inicio, dtype=float)
    delta = np.asarray(fin, dtype=float) - inicio
    s, ds, dds = perfil(t, duracion)
    return inicio + s * delta, ds * delta, dds * delta
