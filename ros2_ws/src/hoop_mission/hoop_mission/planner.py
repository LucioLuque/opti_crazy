"""Planificador de la misión, sin ROS.

Recibe dónde están los drones (su ORIGEN, donde están apoyados), el aro y el objetivo, y
devuelve la lista de pasos de la misión: despegar, ir al aro en formación, armar la fila, cruzar,
rearmar la formación, ir al objetivo, volver por el aro y aterrizar cada uno en su ORIGEN.

Cada paso es una orden por dron (takeoff, go_to o land) con una duración común. Todos los
drones de un paso arrancan juntos y tardan lo mismo, así que se mueven en línea recta (o, si la
formación gira, en un movimiento rígido) y "sincronizados": en todo momento cada uno recorrió la
misma fracción de su tramo. Eso permite
verificar la distancia entre drones sin conocer el perfil de velocidad del firmware.

Antes de devolver el plan se valida todo (pared, aro, geofence, separación). Si algo no
cumple se levanta InvalidPlan con todos los motivos: la misión no despega.
"""
from dataclasses import dataclass, field
import itertools
import math

import numpy as np

from hoop_mission.geometry import wall_side

# Los takeoff, land y go_to del firmware usan un polinomio de grado 7 que arranca y termina
# quieto (ver `profile`, al final): la velocidad pico es 35/16 = 2,19 veces la media. Para no
# pasarse de v_max, un tramo de largo L dura PEAK_FACTOR * L / v_max.
PEAK_FACTOR = 35.0 / 16.0

TAKEOFF, GOTO, LAND, HOVER, WAIT_HOOP = 'takeoff', 'go_to', 'land', 'hover', 'esperar_aro'


# ------------------------------------------------------------------ datos

class InvalidPlan(Exception):

    def __init__(self, reasons):
        self.reasons = list(reasons)
        super().__init__('; '.join(self.reasons))


@dataclass
class Params:
    """Valores por defecto según la consigna (tp2-uav.pdf); todos se pueden cambiar."""
    v_max: float = 0.3            # velocidad pico de los tramos [m/s]
    flight_height: float = 0.5    # despegue: altura sobre el ORIGEN (consigna 3.1) [m]
    min_duration: float = 1.0     # duración mínima de un paso [s]
    land_duration: float = 3.0    # [s]
    t_goal: float = 2.0           # permanencia en el OBJETIVO (consigna 3.1) [s]
    settle_time: float = 1.0      # quieto a 0,5 m sobre el ORIGEN antes de aterrizar [s]
    # Quieto a 0,5 m después de despegar, antes de armar la formación [s]. En el lab cada dron
    # termina el despegue corrido 4-7 cm y lo corrige solo, despacio (10/12): esperar más acá
    # hace que la formación arranque mejor armada.
    takeoff_settle_time: float = 1.0
    # Quietos en formación al terminar de armarla, antes de viajar: los drones llegan unos cm
    # atrasados y, si arrancan enseguida, la formación empieza deformada [s].
    formation_settle_time: float = 1.0
    # Cuánto gira la formación sobre su centro en cada viaje (IR_A_LA_VENTANA, IR_AL_OBJETIVO,
    # VOLVER_A_LOS_PADS) [°].
    # 0 = no gira. Con 120 (triángulo) o 180 (línea) termina con la misma forma con que empezó,
    # solo que con los drones cambiados de lugar. Positivo = antihorario visto desde arriba.
    # Si con ese giro los drones quedan en un orden que no deja seguir seguro (p. ej. bajar
    # cada uno a su pad sin cruzarse), el planificador prueba girar una vuelta de simetría más
    # (120 -> 240 -> 360 con el triángulo): siempre gira al menos esto.
    formation_spin_deg: float = 0.0

    drone_radius: float = 0.07          # radio del dron con hélices [m]
    hoop_margin: float = 0.05     # margen extra contra el borde de la VENTANA [m]
    min_usable_radius: float = 0.05      # radio útil mínimo para intentar el cruce [m]

    formation: str = 'auto'       # auto | line | triangle | column
    goal_reference: str = 'center'  # center | leader
    s_form: float = 0.275         # lado de la formación: el centro del rango 0,25-0,30 [m]
    form_dist_min: float = 0.25   # distancia mínima entre CF en formación (consigna 4.2) [m]
    form_dist_max: float = 0.30   # distancia máxima entre CF en formación (consigna 4.2) [m]
    line_spacing: float = 0.4           # distancia entre drones en la fila (no es formación) [m]
    d_pre: float = 0.45           # distancia de P_pre y P_post al plano de la PARED [m]
    wall_thickness: float = 0.05  # espesor de la PARED, ΔP (consigna 2.2) [m]
    wall_distance: float = 0.3    # distancia a mantener con la PARED, D_P (consigna 2.3) [m]
    min_separation: float = 0.25  # distancia mínima entre drones al planificar [m]
    downwash_radius: float = 0.2  # nadie vuela debajo de otro a menos de esto en horizontal [m]

    geofence_min: tuple = (-2.0, -2.0, 0.0)  # ENTORNO (consigna 2.1)
    geofence_max: tuple = (2.0, 2.0, 2.0)
    geofence_margin: float = 0.2  # los puntos de vuelo quedan a esta distancia del borde [m]
    min_flight_z: float = 0.5      # altura mínima de vuelo (consigna 3.3) [m]

    @property
    def wall_clearance(self):
        """Distancia mínima al plano medio de la PARED fuera del cruce: ΔP/2 + D_P."""
        return self.wall_thickness / 2 + self.wall_distance


@dataclass
class Hoop:
    center: np.ndarray
    normal: np.ndarray            # horizontal y unitaria
    radius: float


@dataclass
class Step:
    name: str                   # estado de la máquina de estados (docs/maquina_estados.svg)
    kind: str                     # takeoff | go_to | land | hover | esperar_aro
    targets: dict               # dron -> posición al terminar el paso (np.ndarray)
    duration: float
    phase: str = ''                # ida | vuelta
    committed: bool = False    # no se replanifica durante este paso
    # Giro de la formación sobre su centro durante el paso [rad] (solo en los viajes en
    # formación). Con 0 cada dron va en línea recta; si no, el centro va en línea recta y la
    # formación gira rígida alrededor de él (ver `sweep` y `sample_step`).
    rotation: float = 0.0


@dataclass
class Plan:
    steps: list = field(default_factory=list)

    @property
    def duration(self):
        return sum(p.duration for p in self.steps)


# ------------------------------------------------------------------ formaciones

def formation_offsets(n, kind, s):
    """Posiciones de la formación, centradas en su centroide.

    Coordenadas (adelante, costado). El slot 0 es el "líder" (el de adelante, o el de la
    izquierda en la línea).
    """
    if kind == 'auto':
        kind = {1: 'column', 2: 'line', 3: 'triangle'}.get(n, 'line')
    if n == 1:
        return np.zeros((1, 2))
    if kind == 'line':  # uno al lado del otro
        return np.array([[0.0, (n - 1) / 2 * s - k * s] for k in range(n)])
    if kind == 'column':  # uno detrás del otro
        return np.array([[(n - 1) / 2 * s - k * s, 0.0] for k in range(n)])
    if kind == 'triangle' and n == 3:
        h = s * math.sqrt(3) / 2
        return np.array([[2 * h / 3, 0.0], [-h / 3, s / 2], [-h / 3, -s / 2]])
    raise ValueError(f'formación "{kind}" no válida para {n} drones')


def place(center, forward, offsets):
    """Pasa offsets (adelante, costado) al mundo, a la altura del centro."""
    f = np.array([forward[0], forward[1], 0.0])
    f /= np.linalg.norm(f)
    u = np.array([-f[1], f[0], 0.0])
    return [np.asarray(center, dtype=float) + a * f + b * u for a, b in offsets]


def horizontal(v):
    v = np.array([v[0], v[1], 0.0])
    length = np.linalg.norm(v)
    return v / length if length > 1e-6 else None


# ------------------------------------------------------------------ planificador

class Planner:

    def __init__(self, params=None):
        self.p = params or Params()

    # --- utilidades -------------------------------------------------------

    # ------------------------------------------------------------ duraciones y movimientos

    def duration_for(self, distance):
        return max(self.p.min_duration, PEAK_FACTOR * distance / self.p.v_max)

    def _goto(self, name, current, targets, phase, committed=False):
        dist = max(float(np.linalg.norm(targets[d] - current[d])) for d in current)
        if dist < 1e-3:
            return None  # nadie se mueve: el paso sobra
        return Step(name, GOTO, {d: targets[d].copy() for d in targets},
                    self.duration_for(dist), phase, committed)

    def _move(self, name, current, targets, phase, e, hoop):
        """Pasos para llevar a todos de `current` a `targets` sin acercarse de más.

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
        c, n = np.asarray(hoop.center, dtype=float), np.asarray(hoop.normal, dtype=float)

        lo = np.array(self.p.geofence_min) + self.p.geofence_margin
        hi = np.array(self.p.geofence_max) - self.p.geofence_margin

        def away_from_wall(pos):
            """Punto intermedio válido: lejos de la pared, del mismo lado y dentro del ENTORNO."""
            return all(abs(float(np.dot(q - c, n))) >= self.p.wall_clearance - 1e-9 and
                       wall_side(q, c, n) == wall_side(current[d], c, n) and
                       np.all(q[:2] >= lo[:2]) and np.all(q[:2] <= hi[:2]) and
                       self.p.min_flight_z - 1e-6 <= q[2] <= hi[2]
                       for d, q in pos.items())
        direct = [targets]

        def ways(from_pos):
            """Secuencias de posiciones para ir de `from_pos` a `targets`."""
            def midpoint(on_axis):
                out = {}
                for d in from_pos:
                    delta = targets[d] - from_pos[d]
                    advance = float(np.dot(delta, e)) * e
                    out[d] = from_pos[d] + (advance if on_axis else delta - advance)
                return out

            # Primero todos a su altura final y después en horizontal: así nadie pasa por
            # debajo de otro mientras sube o baja.
            height = {d: np.array([from_pos[d][0], from_pos[d][1], targets[d][2]]) for d in from_pos}
            out = [[targets], [height, targets],
                   [midpoint(True), targets], [midpoint(False), targets]]
            for order in itertools.permutations(list(from_pos)):
                sequence, pos = [], dict(from_pos)
                for d in order:
                    pos = dict(pos)
                    pos[d] = targets[d]
                    sequence.append(pos)
                out.append(sequence)
            return out

        # 4. Trasladar la formación entera hasta el centro del destino (una traslación nunca
        # acerca a los drones entre sí) y recién ahí acomodarse con movimientos cortos.
        shift = (np.mean(list(targets.values()), axis=0) -
                       np.mean(list(current.values()), axis=0))
        translated = {d: current[d] + shift for d in current}
        options = ways(current) + [[translated] + f for f in ways(translated)]

        for option in options:
            pos, ok = dict(current), True
            for goal in option:
                if min_pair_distance(pos, goal) < self.p.min_separation - 1e-9 or \
                        below_another(pos, goal, self.p.downwash_radius) or \
                        (goal is not targets and not away_from_wall(goal)):
                    ok = False
                    break
                pos = goal
            if ok:
                break
        else:
            option = direct

        steps, pos = [], dict(current)
        for goal in option:
            step = self._goto(name, pos, goal, phase)
            if step is not None:
                steps.append(step)
                pos = dict(goal)
        return steps, ok

    @staticmethod
    def _assignments(current, slots):
        """Todas las formas de repartir los slots, de la más corta a la más larga.

        La primera minimiza la suma de distancias al cuadrado: con movimientos rectos y
        sincronizados, esa asignación evita que las trayectorias se crucen (idea de CAPT,
        Turpin et al. 2014). Igual después se verifica la separación y, si no alcanza, se
        prueba con la siguiente.
        """
        drones = list(current)
        options = []
        for perm in itertools.permutations(range(len(drones))):
            assignment = {d: np.asarray(slots[perm[i]], dtype=float).copy() for i, d in enumerate(drones)}
            cost = sum(float(np.sum((assignment[d] - current[d]) ** 2)) for d in drones)
            options.append((cost, assignment))
        options.sort(key=lambda x: x[0])
        return [a for _, a in options]

    # ------------------------------------------------------------ la misión

    def plan_mission(self, origins, hoop, goal):
        """origins: dron -> posición en el piso (ORIGEN). goal: punto (x, y, z).

        Secuencia: DESPEGAR (cada uno sobre su pad) -> ARMAR_FORMACION (ahí arriba) ->
        FORMACION_QUIETA -> tramo de ida hasta el OBJETIVO -> HOVER_OBJETIVO -> tramo de vuelta hasta arriba de los ORIGEN ->
        SEPARARSE (cada uno sobre su ORIGEN) -> ATERRIZAR.

        La formación se arma mirando hacia la VENTANA desde el lado de los ORIGEN y los viajes en
        formación son movimientos rígidos (traslaciones, o traslación más giro si
        formation_spin_deg no es 0): así las distancias entre drones no cambian mientras viajan
        (consigna 4.2: entre 0,25 y 0,30 m).
        """
        p = self.p
        origins = {d: np.asarray(v, dtype=float) for d, v in origins.items()}
        goal = np.asarray(goal, dtype=float)
        self._validate_inputs(origins, hoop, goal)
        c, normal = np.asarray(hoop.center, dtype=float), np.asarray(hoop.normal, dtype=float)
        n = len(origins)

        # 0,5 m sobre cada ORIGEN (si el mocap da el pad apenas por debajo de z = 0, la suma
        # quedaría en 0,4999: nunca por debajo de la altura mínima de vuelo).
        above = self._above_origins(origins)
        origins_centroid = np.mean(list(above.values()), axis=0)
        e = -wall_side(origins_centroid, c, normal) * normal  # sentido del cruce de ida
        offs = formation_offsets(n, p.formation, p.s_form)

        steps = [Step('DESPEGAR', TAKEOFF, above,
                      max(p.min_duration, PEAK_FACTOR * p.flight_height / p.v_max), 'ida')]
        # Consigna 3.1.1: alcanzar los 0,5 m antes de avanzar. Un rato quieto ahí arriba.
        if p.takeoff_settle_time > 0:
            steps.append(Step('ESTABILIZAR', HOVER, dict(above), p.takeoff_settle_time, 'ida'))

        # Formación arriba de los ORIGEN: se prueba cada reparto de lugares hasta uno seguro.
        formation_steps, current = [], dict(above)
        for assignment in self._assignments(above, place(origins_centroid, e, offs)):
            formation_steps, ok = self._move('ARMAR_FORMACION', above, assignment, 'ida', e, hoop)
            if ok:
                current = assignment
                break
        else:
            current = self._assignments(above, place(origins_centroid, e, offs))[0]
        steps += formation_steps + self._settle_formation(current, 'ida')

        steps += self._rest(current, origins, hoop, goal, e, goal_hover_done=False)
        plan = Plan(steps)
        self.validate(plan, origins, hoop)
        return plan

    def _above_origins(self, origins):
        """0,5 m sobre cada ORIGEN, pero nunca por debajo de la altura mínima de vuelo."""
        p = self.p
        return {d: np.array([origins[d][0], origins[d][1],
                             max(origins[d][2] + p.flight_height, p.min_flight_z)]) for d in origins}

    def _rest(self, current, origins, hoop, goal, e, goal_hover_done):
        """Pasos desde `current` (la formación en el aire) hasta aterrizar.

        Si todavía no se hizo el HOVER_OBJETIVO: ir al OBJETIVO (cruzando la VENTANA si hace
        falta), hover, y volver. Si ya se hizo: volver. "Si hace falta cruzar" se decide por
        geometría: de qué lado de la pared está la formación y de qué lado está el destino.
        """
        p = self.p
        c, normal = np.asarray(hoop.center, dtype=float), np.asarray(hoop.normal, dtype=float)
        offs = formation_offsets(len(current), p.formation, p.s_form)
        above = self._above_origins(origins)
        origins_centroid = np.mean(list(above.values()), axis=0)
        steps = []

        def segment(destination, phase, closing=None):
            """Hasta `destination` (centro de la formación): cruza si está del otro lado."""
            nonlocal current
            centroid = np.mean(list(current.values()), axis=0)
            if wall_side(centroid, c, normal) != wall_side(destination, c, normal):
                new_targets, current = self.plan_segment(current, hoop, destination, phase, e, closing=closing)
            else:
                options = []
                for rotation in self._spin_options(len(current)):
                    travel = self._translate(self._travel_name(phase), current, destination, phase,
                                             rotation)
                    candidate = [travel] if travel else []
                    end = travel.targets if travel else dict(current)
                    extra, ok = closing(end) if closing else ([], True)
                    options.append(candidate + extra)
                    if ok:
                        break
                new_targets = options[-1] if ok else options[0]
                current = dict(new_targets[-1].targets) if new_targets else dict(current)
            steps.extend(new_targets)

        if not goal_hover_done:
            # Ida: el centro de la formación al OBJETIVO (o el líder, con goal_reference=leader).
            goal_center = np.asarray(goal, dtype=float).copy()
            if p.goal_reference == 'leader':
                goal_center = goal_center - (place(np.zeros(3), e, offs)[0])
            segment(goal_center, 'ida')
            steps.append(Step('HOVER_OBJETIVO', HOVER, dict(current), p.t_goal, 'ida'))

        # Vuelta: la formación hasta arriba de los ORIGEN y ahí cada uno a su lugar.
        def separate(pos):
            return self._move('SEPARARSE', pos, above, 'vuelta', e, hoop)
        segment(origins_centroid, 'vuelta', closing=separate)
        # Consigna 3.1.4: llegar a 0,5 m sobre el ORIGEN; quieto ahí antes de aterrizar.
        if p.settle_time > 0:
            steps.append(Step('ESTABILIZAR', HOVER, dict(steps[-1].targets), p.settle_time,
                              'vuelta'))
        steps.append(Step('ATERRIZAR', LAND, {d: origins[d].copy() for d in origins},
                          p.land_duration, 'vuelta'))
        return steps

    def replan(self, current, origins, hoop, goal, goal_hover_done):
        """Plan nuevo desde `current` (drones en el aire, quietos al final de un paso).

        Se usa cuando cambian la VENTANA o el OBJETIVO en vuelo. Primero REACOMODAR: la
        formación, centrada donde están, pero alejada de la pared lo necesario (puede ser que
        estuvieran en fila frente a la VENTANA vieja). Después, lo que falte de la misión.
        Levanta InvalidPlan si no hay un plan seguro.
        """
        p = self.p
        current = {d: np.asarray(v, dtype=float) for d, v in current.items()}
        origins = {d: np.asarray(v, dtype=float) for d, v in origins.items()}
        goal = np.asarray(goal, dtype=float)
        self._validate_inputs(origins, hoop, goal)
        c, normal = np.asarray(hoop.center, dtype=float), np.asarray(hoop.normal, dtype=float)
        offs = formation_offsets(len(current), p.formation, p.s_form)
        origins_centroid = np.mean(list(self._above_origins(origins).values()), axis=0)
        e = -wall_side(origins_centroid, c, normal) * normal

        center = np.mean(list(current.values()), axis=0)
        side = wall_side(center, c, normal)
        if side == 0:
            raise InvalidPlan(['la formación está sobre el plano de la pared'])
        formation_radius = float(np.max(np.linalg.norm(offs, axis=1)))
        needs = p.wall_clearance + formation_radius + 0.05
        dist = abs(float(np.dot(center - c, normal)))
        if dist < needs:
            center = center + side * (needs - dist) * normal
        center[2] = max(center[2], p.min_flight_z)

        steps, form_positions = [], None
        for assignment in self._assignments(current, place(center, e, offs)):
            new_targets, ok = self._move('REACOMODAR', current, assignment, 'ida' if not goal_hover_done
                                     else 'vuelta', e, hoop)
            if ok:
                steps, form_positions = new_targets, assignment
                break
        if form_positions is None:
            raise InvalidPlan(['no hay forma segura de reacomodar la formación'])
        steps += self._settle_formation(form_positions, 'ida' if not goal_hover_done else 'vuelta')
        steps += self._rest(form_positions, origins, hoop, goal, e, goal_hover_done)
        plan = Plan(steps)
        self.validate(plan, current, hoop)
        return plan

    def _settle_formation(self, positions, phase):
        """FORMACION_QUIETA: un rato quietos en la formación recién armada (con 2 o más drones)."""
        if len(positions) < 2 or self.p.formation_settle_time <= 0:
            return []
        return [Step('FORMACION_QUIETA', HOVER, dict(positions), self.p.formation_settle_time,
                     phase)]

    @staticmethod
    def _travel_name(phase):
        """Viaje en formación hasta el destino: el OBJETIVO a la ida, arriba de los pads a la vuelta."""
        return 'IR_AL_OBJETIVO' if phase == 'ida' else 'VOLVER_A_LOS_PADS'

    def _spin_options(self, n):
        """Giros posibles para un viaje [rad]: el pedido y los que le suman una vuelta de
        simetría de la formación (120° el triángulo, 180° la línea), en el mismo sentido."""
        spin = self.p.formation_spin_deg
        if n < 2 or abs(spin) < 1e-9:
            return [0.0]
        kind = self.p.formation
        if kind == 'auto':
            kind = {2: 'line', 3: 'triangle'}.get(n, 'line')
        symmetry = 3 if kind == 'triangle' else 2
        step = math.copysign(360.0 / symmetry, spin)
        return [math.radians(spin + k * step) for k in range(symmetry)]

    def _translate(self, name, current, center, phase, rotation=None):
        """Viaje de la formación: el centroide va en línea recta a `center`.

        Sin giro (formation_spin_deg = 0) es una traslación pura. Con giro, la formación además
        rota formation_spin_deg sobre su centro mientras viaja. En los dos casos es un movimiento
        rígido: las distancias entre drones no cambian en ningún momento.
        """
        center0 = np.mean(list(current.values()), axis=0)
        delta = np.asarray(center, dtype=float) - center0
        if rotation is None:
            rotation = self._spin_options(len(current))[0]
        if abs(rotation) < 1e-9:
            return self._goto(name, current, {d: current[d] + delta for d in current}, phase)
        targets = {d: center0 + delta + rotate_z(current[d] - center0, rotation) for d in current}
        length = travel_length(current, targets, rotation)
        return Step(name, GOTO, targets, self.duration_for(length), phase, rotation=rotation)

    def plan_segment(self, current, hoop, destination_center, phase, e_form, closing=None):
        """Pasos para llevar la formación desde `current` hasta el otro lado del aro.

        IR_A_LA_VENTANA (hasta el punto A) -> ARMAR_FILA -> ESPERAR_ARO_QUIETO -> CRUZAR ->
        REARMAR_FORMACION -> FORMACION_QUIETA -> IR_AL_OBJETIVO o VOLVER_A_LOS_PADS (hasta
        `destination_center`) [-> closing(posiciones)].
        `e_form` es la orientación fija de la formación. Devuelve (pasos, posiciones finales).
        Sirve también para replanificar a mitad de camino.
        """
        p = self.p
        current = {d: np.asarray(v, dtype=float) for d, v in current.items()}
        n = len(current)
        c, normal = np.asarray(hoop.center, dtype=float), np.asarray(hoop.normal, dtype=float)

        centroid = np.mean(list(current.values()), axis=0)
        side = wall_side(centroid, c, normal)
        if side == 0:
            raise InvalidPlan(['los drones están sobre el plano del aro'])
        e = -side * normal  # dirección del cruce

        # Fila sobre el eje del aro: el primero en P_pre y el resto detrás.
        line_before = [c - (p.d_pre + k * p.line_spacing) * e for k in range(n)]
        path_length = 2 * p.d_pre + (n - 1) * p.line_spacing
        a = c - (p.d_pre + (n - 1) * p.line_spacing / 2) * e  # punto A: centro de la fila
        b = c + (p.d_pre + (n - 1) * p.line_spacing / 2) * e  # punto B: centro de la fila al salir
        offs = formation_offsets(n, p.formation, p.s_form)

        # El orden de la fila decide quién sale primero del otro lado, y el lugar de cada uno
        # en la formación de B decide quién queda dónde en el destino (y, a la vuelta, si
        # cada uno puede llegar seguro a su pad). Se eligen juntos: se prueban las combinaciones
        # de la más corta a la más larga hasta que todos los movimientos son seguros. Si la
        # formación gira, también se prueba cuánto gira en cada viaje (ver _spin_options).
        first, chosen = None, None
        spins = self._spin_options(n)
        for spin_a in spins:
            to_a = self._translate('IR_A_LA_VENTANA', current, a, phase, spin_a)
            steps_a = [to_a] if to_a else []
            at_a = to_a.targets if to_a else dict(current)
            for line in self._assignments(at_a, line_before):
                line_steps, ok_line = self._move('ARMAR_FILA', at_a, line, phase, e, hoop)
                if not ok_line and first is not None:
                    continue
                crossing = {d: line[d] + path_length * e for d in line}
                wait_and_cross = [
                    Step('ESPERAR_ARO_QUIETO', WAIT_HOOP, dict(line), 0.0, phase, True),
                    Step('CRUZAR', GOTO, crossing, self.duration_for(path_length), phase, True)]
                for form_b in self._assignments(crossing, place(b, e_form, offs)):
                    steps_b, ok_b = self._move('REARMAR_FORMACION', crossing, form_b, phase,
                                                e, hoop)
                    steps_b += self._settle_formation(form_b, phase)
                    for spin_d in spins:
                        travel = self._translate(self._travel_name(phase), form_b, destination_center,
                                                 phase, spin_d)
                        steps_d = [travel] if travel else []
                        end = travel.targets if travel else form_b
                        steps_c, ok_c = closing(end) if closing else ([], True)
                        candidate = (steps_a + line_steps + wait_and_cross + steps_b + steps_d +
                                     steps_c)
                        if first is None:
                            first = candidate
                        if ok_line and ok_b and ok_c:
                            chosen = candidate
                            break
                        if not ok_b:
                            break  # girar distinto no arregla el REARMAR
                    if chosen:
                        break
                if chosen:
                    break
            if chosen:
                break
        # Si ninguna combinación es segura queda la primera y la validación lo reporta.
        steps = chosen or first
        return steps, dict(steps[-1].targets)

    # --- validación -------------------------------------------------------

    # ------------------------------------------------------------ validación

    def _validate_inputs(self, origins, hoop, goal):
        p = self.p
        reasons = []
        usable_radius = hoop.radius - p.drone_radius - p.hoop_margin
        if usable_radius < p.min_usable_radius:
            reasons.append(f'el aro es muy chico: radio {hoop.radius:.2f} m deja {usable_radius:.2f} m '
                           f'útiles (mínimo {p.min_usable_radius:.2f})')
        if len(origins) < 1:
            reasons.append('no hay drones')
        c, n = np.asarray(hoop.center, dtype=float), np.asarray(hoop.normal, dtype=float)
        sides = {wall_side(v, c, n) for v in origins.values()}
        if 0 in sides or len(sides) > 1:
            reasons.append('los drones no arrancan todos del mismo lado del aro')
        else:
            # Si el OBJETIVO está del mismo lado que los drones, se va sin cruzar (consigna
            # 3.3.2: se cruza solo si ORIGEN y OBJETIVO están en sectores distintos).
            offs = formation_offsets(len(origins), p.formation, p.s_form)
            if p.goal_reference == 'leader':
                offs = offs - offs[0]
            needs = p.wall_clearance + float(np.max(np.linalg.norm(offs, axis=1)))
            dist = abs(float(np.dot(goal - c, n)))
            if dist < needs - 1e-9:
                reasons.append(f'el objetivo está a {dist:.2f} m de la pared y la formación '
                               f'necesita {needs:.2f} m')
        for d, v in origins.items():
            dist = abs(float(np.dot(v - c, n)))
            if dist < p.wall_clearance:
                reasons.append(f'el pad de {d} está a {dist:.2f} m de la pared '
                               f'(mínimo {p.wall_clearance})')
        if len(origins) > 1:
            offs = formation_offsets(len(origins), p.formation, p.s_form)
            dists = [float(np.linalg.norm(a - b)) for a, b in itertools.combinations(offs, 2)]
            if min(dists) < p.form_dist_min - 1e-9 or max(dists) > p.form_dist_max + 1e-9:
                reasons.append(f'la formación "{p.formation}" con lado {p.s_form} m deja drones '
                               f'a {min(dists):.2f}-{max(dists):.2f} m (tiene que estar entre '
                               f'{p.form_dist_min} y {p.form_dist_max})')
        if p.line_spacing < p.min_separation:
            reasons.append('line_spacing tiene que ser al menos min_separation')
        if p.d_pre < p.wall_clearance:
            reasons.append(f'd_pre ({p.d_pre} m) tiene que ser al menos ΔP/2 + D_P '
                           f'({p.wall_clearance:.2f} m)')
        if goal[2] < p.min_flight_z - 1e-9:
            reasons.append(f'el objetivo está a {goal[2]:.2f} m de altura '
                           f'(mínimo {p.min_flight_z})')
        if float(hoop.center[2]) < p.min_flight_z - 1e-9:
            reasons.append(f'el centro de la ventana está a {hoop.center[2]:.2f} m de altura '
                           f'(mínimo de vuelo {p.min_flight_z})')
        if reasons:
            raise InvalidPlan(reasons)

    def validate(self, plan, origins, hoop):
        """Revisa pared, geofence y separación en todos los pasos."""
        p = self.p
        reasons = []
        c, n = np.asarray(hoop.center, dtype=float), np.asarray(hoop.normal, dtype=float)
        lo = np.array(p.geofence_min) + p.geofence_margin
        hi = np.array(p.geofence_max) - p.geofence_margin

        current = {d: np.asarray(v, dtype=float) for d, v in origins.items()}
        for step in plan.steps:
            begin, end = current, step.targets
            if abs(step.rotation) > 1e-9:
                reasons += self._check_spin(step, begin, c, n, lo, hi)
            for d in end:
                q = end[d]
                if step.kind != LAND:
                    if np.any(q[:2] < lo[:2]) or np.any(q[:2] > hi[:2]) or q[2] > hi[2]:
                        reasons.append(f'{step.name}: {d} queda fuera del geofence '
                                       f'en {np.round(q, 2).tolist()}')
                    if step.kind == GOTO and q[2] < p.min_flight_z - 1e-6:
                        reasons.append(f'{step.name}: {d} vuela muy bajo ({q[2]:.2f} m)')
                if step.name == 'CRUZAR':
                    continue
                # Fuera del cruce, nadie atraviesa la pared ni se le acerca.
                if (wall_side(begin[d], c, n) != wall_side(q, c, n)):
                    reasons.append(f'{step.name}: {d} atraviesa la pared fuera del aro')
                elif abs(float(np.dot(q - c, n))) < p.wall_clearance - 1e-9 and \
                        step.kind == GOTO:
                    reasons.append(f'{step.name}: {d} queda a menos de {p.wall_clearance} m '
                                   f'de la pared')
            sep = min_pair_distance(begin, end, rotation=step.rotation)
            if sep < p.min_separation - 1e-9:
                reasons.append(f'{step.name}: dos drones quedan a {sep:.2f} m '
                               f'(mínimo {p.min_separation})')
            pair = below_another(begin, end, p.downwash_radius, rotation=step.rotation)
            if pair:
                reasons.append(f'{step.name}: {pair[0]} pasa por debajo de {pair[1]}')
            if step.kind == GOTO and step.duration > 0:
                dist = travel_length(begin, end, step.rotation)
                if PEAK_FACTOR * dist / step.duration > p.v_max + 1e-6:
                    reasons.append(f'{step.name}: supera v_max')
            current = dict(end)

        crossings = [step for step in plan.steps if step.name == 'CRUZAR']
        for step in crossings:
            for d in step.targets:
                # El cruce es un tramo recto sobre el eje: tiene que pasar por el centro.
                if point_line_distance(c, _positions_before(plan, step, origins)[d], step.targets[d]) > 1e-6:
                    reasons.append(f'CRUZAR: {d} no pasa por el centro del aro')
        if reasons:
            raise InvalidPlan(reasons)

    def _check_spin(self, step, begin, c, n, lo, hi):
        """En un paso que gira, los drones no van en línea recta: se revisa todo el recorrido
        (y no solo el final) contra el ENTORNO y la pared."""
        reasons = []
        drones = list(step.targets)
        pos = sweep(begin, step.targets, step.rotation)
        for k, d in enumerate(drones):
            path = pos[:, k]
            if np.any(path[:, :2] < lo[:2]) or np.any(path[:, :2] > hi[:2]):
                reasons.append(f'{step.name}: {d} sale del geofence mientras la formación gira')
            dist = np.abs((path - c) @ n)
            if np.min(dist) < self.p.wall_clearance - 1e-9:
                reasons.append(f'{step.name}: {d} se acerca a {np.min(dist):.2f} m de la pared '
                               f'mientras la formación gira')
        return reasons


# ------------------------------------------------------------------ distancias en un movimiento

def _positions_before(plan, step, origins):
    current = {d: np.asarray(v, dtype=float) for d, v in origins.items()}
    for q in plan.steps:
        if q is step:
            return current
        current = dict(q.targets)
    raise ValueError('paso fuera del plan')


def point_line_distance(point, a, b):
    """Distancia de `point` al segmento a-b."""
    ab = b - a
    t = 0.0 if np.dot(ab, ab) < 1e-12 else float(np.clip(np.dot(point - a, ab) / np.dot(ab, ab), 0, 1))
    return float(np.linalg.norm(a + t * ab - point))


def rotate_z(v, angle):
    """Rota `v` (x, y, z) un ángulo `angle` [rad] alrededor del eje z."""
    c, s = math.cos(angle), math.sin(angle)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]])


def _rigid(start, end, rotation, s):
    """Posiciones de un paso que gira, en las fracciones `s` (de 0 a 1): (muestras, drones, 3).

    El centro de la formación va en línea recta del centro inicial al final, y cada dron
    conserva su offset respecto del centro, rotado s·rotation.
    """
    drones = list(end)
    a = np.array([start[d] for d in drones])
    c0 = a.mean(axis=0)
    c1 = np.array([end[d] for d in drones]).mean(axis=0)
    offsets = a - c0
    phi = np.asarray(s, dtype=float)[:, None] * rotation             # (muestras, 1)
    cos, sin = np.cos(phi), np.sin(phi)
    x = cos * offsets[None, :, 0] - sin * offsets[None, :, 1]
    y = sin * offsets[None, :, 0] + cos * offsets[None, :, 1]
    rotated = np.stack([x, y, np.broadcast_to(offsets[None, :, 2], x.shape)], axis=2)
    return c0 + np.asarray(s, dtype=float)[:, None, None] * (c1 - c0) + rotated


def sweep(start, end, rotation=0.0, samples=101):
    """Posiciones de todos los drones a lo largo de un paso: (muestras, drones, 3).

    Sin giro, cada dron va en línea recta de `start` a `end` (todos sincronizados). Con giro,
    ver `_rigid`. Las columnas siguen el orden de `end`.
    """
    s = np.linspace(0.0, 1.0, samples)
    if abs(rotation) > 1e-9:
        return _rigid(start, end, rotation, s)
    drones = list(end)
    a = np.array([start[d] for d in drones])
    b = np.array([end[d] for d in drones])
    return a[None] + s[:, None, None] * (b - a)[None]


def travel_length(start, end, rotation=0.0):
    """Cota del camino más largo de un dron en el paso: con eso se calcula la duración.

    Sin giro es la recta más larga. Con giro, el centro avanza |Δc| y el dron más alejado del
    centro recorre como mucho |rotation|·r de arco: la velocidad nunca pasa de la suma.
    """
    drones = list(end)
    a = np.array([start[d] for d in drones])
    b = np.array([end[d] for d in drones])
    if abs(rotation) < 1e-9:
        return float(np.max(np.linalg.norm(b - a, axis=1)))
    shift = float(np.linalg.norm(b.mean(axis=0) - a.mean(axis=0)))
    radius = float(np.max(np.linalg.norm((a - a.mean(axis=0))[:, :2], axis=1)))
    return shift + abs(rotation) * radius


def min_pair_distance(start, end, samples=101, rotation=0.0):
    """Distancia mínima entre drones durante un paso sincronizado (recto o girando)."""
    drones = list(end)
    if len(drones) < 2:
        return math.inf
    pos = sweep(start, end, rotation, samples)               # (muestras, drones, 3)
    i, j = np.triu_indices(len(drones), k=1)
    return float(np.min(np.linalg.norm(pos[:, i] - pos[:, j], axis=2)))


def below_another(start, end, radius, dz_min=0.05, samples=101, rotation=0.0):
    """Primer par (de abajo, de arriba) en que un dron queda debajo de otro durante el paso.

    "Debajo" es a menos de `radius` en horizontal y más bajo que `dz_min`: ahí lo afecta la
    estela del rotor del de arriba (consigna 4.2). Devuelve None si no pasa nunca.
    """
    drones = list(end)
    if len(drones) < 2:
        return None
    pos = sweep(start, end, rotation, samples)
    for i, j in itertools.combinations(range(len(drones)), 2):
        horiz = np.linalg.norm(pos[:, i, :2] - pos[:, j, :2], axis=1)
        dz = pos[:, i, 2] - pos[:, j, 2]
        bad = (horiz < radius) & (np.abs(dz) > dz_min)
        if np.any(bad):
            k = int(np.argmax(bad))
            return (drones[i], drones[j]) if dz[k] < 0 else (drones[j], drones[i])
    return None


# ------------------------------------------------------------------ muestreo (seguidor)

def profile(t, duration):
    """Fracción recorrida de un tramo, y sus derivadas: el polinomio de grado 7 del firmware.

    s(τ) = 35τ⁴ − 84τ⁵ + 70τ⁶ − 20τ⁷, con τ = t / duration (de 0 a 1). s va de 0 a 1, y en
    los dos extremos la velocidad, la aceleración y el jerk (la derivada de la aceleración)
    valen 0: el dron arranca y frena suave. La velocidad es máxima en la mitad (τ = 0,5):
    ds/dτ = 35/16 (PEAK_FACTOR).

    Es el mismo que usa el firmware del Crazyflie para takeoff, land y go_to (high-level
    commander): `poly7_nojerk` en src/modules/src/pptraj.c, llamado por
    `piecewise_plan_7th_order_no_jerk` desde src/modules/src/planner.c. Con posición inicial 0,
    final 1 y velocidad y aceleración nulas en los extremos, sus coeficientes dan exactamente
    35, −84, 70 y −20. Usar el mismo hace que en modo full_state el dron se mueva igual que si
    hubiera recibido un go_to.

    Devuelve (s, ds/dt, d²s/dt²).
    """
    if duration <= 0:
        return 1.0, 0.0, 0.0
    tau = min(max(t / duration, 0.0), 1.0)
    s = tau ** 4 * (35 - 84 * tau + 70 * tau ** 2 - 20 * tau ** 3)
    ds = tau ** 3 * (140 - 420 * tau + 420 * tau ** 2 - 140 * tau ** 3) / duration
    dds = tau ** 2 * (420 - 1680 * tau + 2100 * tau ** 2 - 840 * tau ** 3) / duration ** 2
    return s, ds, dds


def sample(start, end, duration, t):
    """Posición, velocidad y aceleración en el instante t de un tramo recto start -> end.

    Es lo que manda el mission_manager en cada setpoint de cmd_full_state (25 veces por segundo).
    """
    start = np.asarray(start, dtype=float)
    delta = np.asarray(end, dtype=float) - start
    s, ds, dds = profile(t, duration)
    return start + s * delta, ds * delta, dds * delta


def sample_step(start, step, t):
    """Posición, velocidad y aceleración de cada dron en el instante t de un paso GOTO.

    `start`: dron -> posición al empezar el paso. Devuelve dron -> (pos, vel, acc). Si el paso
    gira, el centro sigue el mismo perfil que un tramo recto y el ángulo también: φ = s·rotation.
    """
    if abs(step.rotation) < 1e-9:
        return {d: sample(start[d], step.targets[d], step.duration, t) for d in step.targets}
    drones = list(step.targets)
    c0 = np.mean([np.asarray(start[d], dtype=float) for d in drones], axis=0)
    c1 = np.mean([np.asarray(step.targets[d], dtype=float) for d in drones], axis=0)
    s, ds, dds = profile(t, step.duration)
    phi, w = s * step.rotation, step.rotation
    out = {}
    for d in drones:
        o = np.asarray(start[d], dtype=float) - c0
        o_flat = np.array([o[0], o[1], 0.0])
        r = rotate_z(o_flat, phi)                       # offset rotado
        dr = rotate_z(o_flat, phi + math.pi / 2)        # su derivada respecto de φ
        pos = c0 + s * (c1 - c0) + r + np.array([0.0, 0.0, o[2]])
        vel = ds * ((c1 - c0) + w * dr)
        acc = dds * ((c1 - c0) + w * dr) - (ds * w) ** 2 * r
        out[d] = (pos, vel, acc)
    return out
