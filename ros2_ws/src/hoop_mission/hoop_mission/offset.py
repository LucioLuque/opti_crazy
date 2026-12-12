"""Corrección del corrimiento de cada dron (usa la pose del OptiTrack).

En el lab cada dron termina el despegue corrido 4-7 cm en x-y de su setpoint y el controlador lo
corrige muy despacio (en 3 s, solo 1-2 cm; 10/12 y 11/12): es su integrador, que arranca en cero
en cada despegue. Además, en z todos vuelan siempre 0,4-2 cm más bajos que el setpoint. Esperar no
alcanza, así que se corrige el setpoint:

  - Solo se mide con los drones quietos, en los pasos de `steps` que duran lo suficiente:
    se espera `settle` segundos desde que empezó el paso, y durante `window` segundos se promedia
    (objetivo del paso - pose medida).
  - Si el promedio es menor que `min_error`, no se toca: es temblor o una ráfaga, no un
    corrimiento fijo (corregirlo sería perseguir ruido).
  - Si no, la corrección de cada dron pasa a ser la anterior + `gain` x ese promedio (con `gain` < 1
    para no pasarse: el integrador del controlador del dron también lo va corrigiendo), con un
    tope de `max_offset`. El cambio se aplica de a poco, en `ramp` segundos.
  - Desde ahí, a todo setpoint que se le manda al dron se le suma su corrección, también en los
    viajes. La parte en x-y se apaga sola de a poco (constante de tiempo `decay`), al ritmo en
    que el integrador del dron compensa el corrimiento: si quedara fija, cuando el dron lo
    compensara solo, la corrección lo empujaría para el otro lado. La parte en z queda fija. Durante los viajes no se mide: el error en movimiento incluye el atraso, que no es
    corrimiento fijo. Como se mide pocas veces y con el dron quieto, la demora de la pose por la
    radio no hace oscilar al dron.
  - Vuelve a cero en cada nivel (cada despegue arranca de nuevo).
"""
import math

import numpy as np

# Por defecto se mide solo después del despegue (el ESTABILIZAR de la vuelta dura 1 s, así que no
# alcanza y queda afuera solo). Con FORMACION_QUIETA también se corrige el achique del triángulo,
# pero en el simulador termina persiguiendo el ruido: queda como opción.
MEASURE_STEPS = ('ESTABILIZAR',)


class OffsetCorrection:
    """Corrección de cada dron: se mide en los pasos quietos y se suma a los setpoints."""

    def __init__(self, drones, settle=0.5, window=1.0, gain=0.7, max_offset=0.06, ramp=0.5,
                 min_error=0.015, decay=10.0, steps=MEASURE_STEPS):
        self.drones = list(drones)
        self.settle, self.window, self.gain, self.min_error = settle, window, gain, min_error
        self.max_offset, self.ramp, self.decay = max_offset, ramp, decay
        self.steps = tuple(steps)
        self.reset()

    def reset(self):
        """Todo en cero (al empezar un nivel)."""
        # dron -> (corrección anterior, corrección nueva, instante en que empezó el cambio)
        self._offset = {d: (np.zeros(3), np.zeros(3), -np.inf) for d in self.drones}
        self._step_key = None
        self._samples = {}
        self._done = True

    def measures(self, step):
        """¿En este paso se mide? (quieto y con tiempo para esperar, medir y aplicar)."""
        return step.name in self.steps and \
            step.duration >= self.settle + self.window + self.ramp

    def update(self, step_key, step, t, now, poses):
        """Llamar en cada tick. `step_key` identifica el paso (cambia al empezar otro), `t` es el
        tiempo desde que empezó, `now` el reloj [s] y `poses` {dron: posición medida}.

        Devuelve {dron: (error medido, corrección nueva)} de los drones que se corrigieron al
        terminar una medición; si no, {}.
        """
        if step_key != self._step_key:
            self._step_key = step_key
            self._samples = {d: [] for d in self.drones}
            self._done = not self.measures(step)
        if self._done or t < self.settle:
            return {}
        if t < self.settle + self.window:
            for d, pose in poses.items():
                if d in step.targets and d in self._samples and pose is not None:
                    self._samples[d].append(np.asarray(step.targets[d]) - np.asarray(pose))
            return {}
        self._done = True
        result = {}
        for d, samples in self._samples.items():
            if not samples:
                continue
            error = np.mean(samples, axis=0)
            if np.linalg.norm(error) < self.min_error:
                continue
            new = self.value(d, now) + self.gain * error
            size = np.linalg.norm(new)
            if size > self.max_offset:
                new = new * self.max_offset / size
            self._offset[d] = (self.value(d, now), new, now)
            result[d] = (error, new)
        return result

    def value(self, d, now):
        """Corrección del dron `d` en el instante `now`: el cambio se aplica de a poco en `ramp`
        segundos y después la parte x-y se apaga con constante de tiempo `decay`."""
        old, new, since = self._offset[d]
        elapsed = now - since
        if elapsed < self.ramp:
            a = max(0.0, elapsed / self.ramp)
            return old + a * (new - old)
        if self.decay <= 0:
            return new
        fade = math.exp(-(elapsed - self.ramp) / self.decay)
        return np.array([new[0] * fade, new[1] * fade, new[2]])
