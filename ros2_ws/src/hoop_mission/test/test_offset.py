"""Corrección del corrimiento (offset.py), sin ROS."""
import numpy as np

from hoop_mission.offset import OffsetCorrection
from hoop_mission.planner import HOVER, Step

STEPS = ('ESTABILIZAR', 'FORMACION_QUIETA')


def hover(name, duration, targets):
    return Step(name, HOVER, targets, duration, 'ida')


def run_step(corr, key, step, poses, start, rate=25.0):
    """Recorre el paso entero con poses fijas; devuelve lo que midió."""
    result = {}
    for k in range(int(step.duration * rate) + 1):
        t = k / rate
        result.update(corr.update(key, step, t, start + t, poses))
    return result


def test_measures_and_corrects_with_gain():
    corr = OffsetCorrection(['cf1'], settle=0.5, window=1.0, gain=0.5, max_offset=0.1, ramp=0.5,
                            decay=0)
    step = hover('ESTABILIZAR', 3.0, {'cf1': (0.0, 0.0, 0.5)})
    result = run_step(corr, 1, step, {'cf1': np.array([0.04, 0.0, 0.5])}, start=0.0)
    error, offset = result['cf1']
    assert np.allclose(error, [-0.04, 0, 0])
    assert np.allclose(offset, [-0.02, 0, 0])
    assert np.allclose(corr.value('cf1', 10.0), [-0.02, 0, 0])


def test_ramp_applies_change_gradually():
    corr = OffsetCorrection(['cf1'], settle=0.5, window=1.0, gain=1.0, max_offset=0.1, ramp=0.5,
                            decay=0)
    step = hover('ESTABILIZAR', 3.0, {'cf1': (0.0, 0.0, 0.5)})
    run_step(corr, 1, step, {'cf1': np.array([0.04, 0.0, 0.5])}, start=0.0)
    # La medición termina en el primer tick después de 1,5 s (1,52 s a 25 Hz): a los 0,25 s de
    # eso va por la mitad.
    assert np.allclose(corr.value('cf1', 1.52 + 0.25), [-0.02, 0, 0], atol=1e-3)


def test_clamped_to_max():
    corr = OffsetCorrection(['cf1'], gain=1.0, max_offset=0.05, decay=0, steps=STEPS)
    step = hover('FORMACION_QUIETA', 2.5, {'cf1': (0.0, 0.0, 0.5)})
    run_step(corr, 1, step, {'cf1': np.array([0.3, 0.4, 0.5])}, start=0.0)
    assert np.isclose(np.linalg.norm(corr.value('cf1', 10.0)), 0.05)


def test_accumulates_and_resets():
    corr = OffsetCorrection(['cf1'], gain=1.0, max_offset=0.1, decay=0, steps=STEPS)
    target = {'cf1': (0.0, 0.0, 0.5)}
    run_step(corr, 1, hover('ESTABILIZAR', 3.0, target), {'cf1': np.array([0.03, 0, 0.5])}, 0.0)
    run_step(corr, 2, hover('FORMACION_QUIETA', 2.5, target), {'cf1': np.array([0.02, 0, 0.5])}, 5.0)
    assert np.allclose(corr.value('cf1', 20.0), [-0.05, 0, 0])
    corr.reset()
    assert np.allclose(corr.value('cf1', 20.0), 0)


def test_short_or_other_steps_do_not_measure():
    corr = OffsetCorrection(['cf1'], steps=STEPS)
    poses = {'cf1': np.array([0.05, 0, 0.5])}
    assert run_step(corr, 1, hover('ESTABILIZAR', 1.0, {'cf1': (0, 0, 0.5)}), poses, 0.0) == {}
    assert run_step(corr, 2, hover('HOVER_OBJETIVO', 3.0, {'cf1': (0, 0, 0.5)}), poses, 5.0) == {}
    assert np.allclose(corr.value('cf1', 20.0), 0)


def test_small_error_is_ignored():
    corr = OffsetCorrection(['cf1'], gain=1.0, min_error=0.015, steps=STEPS)
    step = hover('FORMACION_QUIETA', 2.5, {'cf1': (0.0, 0.0, 0.5)})
    assert run_step(corr, 1, step, {'cf1': np.array([0.01, 0.0, 0.5])}, start=0.0) == {}
    assert np.allclose(corr.value('cf1', 10.0), 0)


def test_xy_decays_and_z_stays():
    corr = OffsetCorrection(['cf1'], gain=1.0, ramp=0.5, decay=10.0)
    step = hover('ESTABILIZAR', 3.0, {'cf1': (0.0, 0.0, 0.5)})
    run_step(corr, 1, step, {'cf1': np.array([0.04, 0.0, 0.48])}, start=0.0)
    full = corr.value('cf1', 1.52 + 0.5)
    assert np.allclose(full, [-0.04, 0, 0.02], atol=1e-3)
    later = corr.value('cf1', 1.52 + 0.5 + 10.0)
    assert np.allclose(later, [-0.04 * np.exp(-1.0), 0, 0.02], atol=1e-3)


def test_formation_not_measured_by_default():
    corr = OffsetCorrection(['cf1'])
    step = hover('FORMACION_QUIETA', 2.5, {'cf1': (0.0, 0.0, 0.5)})
    assert run_step(corr, 1, step, {'cf1': np.array([0.05, 0, 0.5])}, start=0.0) == {}
