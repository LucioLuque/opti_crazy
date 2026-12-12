import itertools
import math

import numpy as np
import pytest

from hoop_mission.geometry import hoop_normal, wall_side, yaw_quaternion
from hoop_mission.planner import (GOTO, LAND, PEAK_FACTOR, TAKEOFF, Hoop, InvalidPlan, Params,
                                  Planner, Step, below_another, min_pair_distance,
                                  point_line_distance, sample, sample_step)

# Escenario de la consigna: ENTORNO de 4 x 4 m centrado en el origen, pads de un lado de la
# PARED, ventana en el centro y OBJETIVO del otro lado.
PADS3 = {'cf1': [-0.65, -1.5, 0.0], 'cf2': [0.0, -1.5, 0.0], 'cf3': [0.65, -1.5, 0.0]}
GOAL = [0.0, 1.5, 1.0]
# Viajes en formación.
TRAVELS = ('IR_A_LA_VENTANA', 'IR_AL_OBJETIVO', 'VOLVER_A_LOS_PADS')


def hoop(yaw_deg=90.0, center=(0.0, 0.0, 1.0), radius=0.3):
    a = math.radians(yaw_deg)
    return Hoop(np.array(center, dtype=float), np.array([math.cos(a), math.sin(a), 0.0]), radius)


def pads(n):
    return {d: PADS3[d] for d in list(PADS3)[:n]}


def walk(plan, pads_):
    """Devuelve [(paso, inicio, fin)] con las posiciones de cada dron."""
    current = {d: np.asarray(v, dtype=float) for d, v in pads_.items()}
    out = []
    for step in plan.steps:
        out.append((step, current, step.targets))
        current = step.targets
    return out


@pytest.mark.parametrize('n', [1, 2, 3])
def test_basic_mission_is_valid(n):
    plan = Planner().plan_mission(pads(n), hoop(), GOAL)
    names = [p.name for p in plan.steps]
    assert names[0] == 'DESPEGAR' and names[-1] == 'ATERRIZAR'
    assert names.count('CRUZAR') == 2
    assert 'HOVER_OBJETIVO' in names
    # Termina cada uno en su pad.
    for d, v in pads(n).items():
        assert np.allclose(plan.steps[-1].targets[d], v)


@pytest.mark.parametrize('n', [1, 2, 3])
@pytest.mark.parametrize('yaw', [90.0, 60.0, 120.0])
def test_crosses_through_center_and_wall(n, yaw):
    a = hoop(yaw)
    plan = Planner().plan_mission(pads(n), a, GOAL)
    for step, start, end in walk(plan, pads(n)):
        for d in end:
            crosses = wall_side(start[d], a.center, a.normal) != \
                wall_side(end[d], a.center, a.normal)
            if step.name == 'CRUZAR':
                assert crosses
                assert point_line_distance(a.center, start[d], end[d]) < 1e-6
            else:
                assert not crosses, f'{step.name}: {d} atraviesa la pared'


@pytest.mark.parametrize('n', [2, 3])
def test_separation_during_whole_plan(n):
    prm = Params()
    plan = Planner(prm).plan_mission(pads(n), hoop(), GOAL)
    for step, start, end in walk(plan, pads(n)):
        assert min_pair_distance(start, end) >= prm.min_separation - 1e-9, step.name


def test_respects_v_max():
    prm = Params(v_max=0.3)
    plan = Planner(prm).plan_mission(pads(3), hoop(), GOAL)
    for step, start, end in walk(plan, pads(3)):
        if step.kind == GOTO:
            dist = max(np.linalg.norm(end[d] - start[d]) for d in end)
            assert PEAK_FACTOR * dist / step.duration <= prm.v_max + 1e-9


def test_crossing_in_line_along_axis():
    a = hoop()
    plan = Planner().plan_mission(pads(3), a, GOAL)
    for step, start, end in walk(plan, pads(3)):
        if step.name == 'CRUZAR':
            displacements = [end[d] - start[d] for d in end]
            # Todos se corren lo mismo (cruce tipo tren) ...
            assert all(np.allclose(v, displacements[0]) for v in displacements)
            # ... a lo largo de la normal del aro.
            assert np.allclose(np.cross(displacements[0], a.normal), 0)
            assert step.committed


def test_goal_formation_is_centered():
    plan = Planner().plan_mission(pads(3), hoop(), GOAL)
    hover = next(p for p in plan.steps if p.name == 'HOVER_OBJETIVO')
    assert np.allclose(np.mean(list(hover.targets.values()), axis=0), GOAL)


def test_goal_relative_to_leader():
    plan = Planner(Params(goal_reference='leader')).plan_mission(
        pads(3), hoop(), GOAL)
    hover = next(p for p in plan.steps if p.name == 'HOVER_OBJETIVO')
    assert any(np.allclose(v, GOAL) for v in hover.targets.values())


def test_start_on_other_side():
    pads_ = {'cf1': [-0.3, 1.5, 0.0], 'cf2': [0.3, 1.5, 0.0]}
    plan = Planner().plan_mission(pads_, hoop(), [0.0, -1.5, 1.0])
    assert [p.name for p in plan.steps].count('CRUZAR') == 2


def test_small_hoop_does_not_take_off():
    with pytest.raises(InvalidPlan, match='aro es muy chico'):
        Planner().plan_mission(pads(1), hoop(radius=0.12), GOAL)


@pytest.mark.parametrize('n', [1, 2, 3])
def test_goal_on_same_side(n):
    """Consigna 3.3.2: si ORIGEN y OBJETIVO están del mismo lado, no se cruza la VENTANA."""
    goal = [0.0, -0.7, 1.0]
    plan = Planner().plan_mission(pads(n), hoop(), goal)
    assert 'CRUZAR' not in [p.name for p in plan.steps]
    hover = next(p for p in plan.steps if p.name == 'HOVER_OBJETIVO')
    assert np.allclose(np.mean(list(hover.targets.values()), axis=0), goal)
    for d, v in pads(n).items():
        assert np.allclose(plan.steps[-1].targets[d], v)


def test_small_geofence():
    prm = Params(geofence_max=(2.0, 1.2, 2.0))
    with pytest.raises(InvalidPlan, match='geofence'):
        Planner(prm).plan_mission(pads(3), hoop(), GOAL)


def test_step_kinds():
    plan = Planner().plan_mission(pads(2), hoop(), GOAL)
    assert plan.steps[0].kind == TAKEOFF and plan.steps[-1].kind == LAND
    assert plan.duration > 0


def test_goal_too_close_to_wall():
    with pytest.raises(InvalidPlan, match='objetivo está a'):
        Planner().plan_mission(pads(3), hoop(), [0.0, 0.4, 1.0])


def test_formation_tie_does_not_break_return():
    # Con el aro a 60 grados exactos hay un empate en el reparto de la formación del objetivo
    # que dejaba a dos drones cruzados para volver a sus pads.
    a = Hoop(np.array([0.8, 1.5, 1.0]), hoop_normal(yaw_quaternion(math.radians(60.0))), 0.3)
    old_pads = {'cf1': [0.12, -0.08, 0.0], 'cf2': [0.83, -0.02, 0.0], 'cf3': [1.46, -0.03, 0.0]}
    prm = Params(geofence_min=(-1.7, -1.0, 0.0), geofence_max=(3.3, 4.0, 2.2))
    Planner(prm).plan_mission(old_pads, a, [0.8, 3.5, 1.0])


def test_pad_too_close_to_wall():
    with pytest.raises(InvalidPlan, match='pad de cf1'):
        Planner().plan_mission(pads(1), hoop(center=(0.0, -1.3, 1.0)), GOAL)


def test_assignment_constraints():
    """Altura mínima, despegue a 0,5 m, formación entre 0,25 y 0,30 m, nadie debajo de otro."""
    prm = Params()
    for n in (2, 3):
        plan = Planner(prm).plan_mission(pads(n), hoop(), GOAL)
        assert np.allclose([v[2] for v in plan.steps[0].targets.values()], 0.5)
        for step, start, end in walk(plan, pads(n)):
            if step.kind == GOTO:
                assert all(v[2] >= 0.5 - 1e-9 for v in end.values())
        hover = next(p for p in plan.steps if p.name == 'HOVER_OBJETIVO')
        dists = [np.linalg.norm(a - b) for a, b in
                 itertools.combinations(hover.targets.values(), 2)]
        assert 0.25 - 1e-9 <= min(dists) and max(dists) <= 0.30 + 1e-9


def test_formation_out_of_range():
    with pytest.raises(InvalidPlan, match='formación'):
        Planner(Params(s_form=0.5)).plan_mission(pads(3), hoop(), GOAL)


def test_goal_too_low():
    with pytest.raises(InvalidPlan, match='altura'):
        Planner().plan_mission(pads(1), hoop(), [0.0, 1.5, 0.3])


def test_below_another():
    start = {'a': np.array([0.0, 0.0, 1.0]), 'b': np.array([1.0, 0.0, 0.5])}
    end = {'a': np.array([0.0, 0.0, 1.0]), 'b': np.array([0.0, 0.0, 0.5])}
    assert below_another(start, end, 0.2) == ('b', 'a')
    end['b'] = np.array([0.0, 0.5, 0.5])
    assert below_another(start, end, 0.2) is None


def test_segment_sampling():
    a, b, T = np.array([0.0, 0.0, 1.0]), np.array([1.0, 0.0, 1.0]), 4.0
    p0, v0, acc0 = sample(a, b, T, 0.0)
    p1, v1, _ = sample(a, b, T, T)
    assert np.allclose(p0, a) and np.allclose(v0, 0) and np.allclose(acc0, 0)
    assert np.allclose(p1, b) and np.allclose(v1, 0)
    pm, vm, _ = sample(a, b, T, T / 2)
    assert np.allclose(pm, (a + b) / 2)
    assert np.isclose(np.linalg.norm(vm), PEAK_FACTOR * 1.0 / T)  # pico = 35/16 · media
    # La velocidad es la derivada de la posición.
    h = 1e-4
    pa, _, _ = sample(a, b, T, 1.3 - h)
    pb, vb, _ = sample(a, b, T, 1.3 + h)
    _, v13, _ = sample(a, b, T, 1.3)
    assert np.allclose((pb - pa) / (2 * h), v13, atol=1e-6)


@pytest.mark.parametrize('n', [2, 3])
def test_formation_during_travel(n):
    """En los viajes en formación las distancias quedan entre 0,25 y 0,30 m todo el tiempo."""
    plan = Planner().plan_mission(pads(n), hoop(), GOAL)
    names = [p.name for p in plan.steps]
    assert names[1] == 'ESTABILIZAR' and names[2] == 'ARMAR_FORMACION'
    assert names[-3] == 'SEPARARSE' and names[-2] == 'ESTABILIZAR'
    for step, start, end in walk(plan, pads(n)):
        if step.name in ('IR_A_LA_VENTANA', 'IR_AL_OBJETIVO', 'VOLVER_A_LOS_PADS', 'HOVER_OBJETIVO'):
            for s in np.linspace(0, 1, 11):
                pos = [start[d] + s * (end[d] - start[d]) for d in end]
                dists = [np.linalg.norm(a - b) for a, b in itertools.combinations(pos, 2)]
                assert 0.25 - 1e-9 <= min(dists) and max(dists) <= 0.30 + 1e-9, step.name


def test_pad_slightly_below_zero():
    """Tras aterrizar en el sim el pad queda en z = -0,0001: el plan igual tiene que valer."""
    pads_ = {d: [v[0], v[1], -1e-4] for d, v in PADS3.items()}
    plan = Planner().plan_mission(pads_, hoop(), GOAL)
    assert all(v[2] >= 0.5 for v in plan.steps[0].targets.values())


# ---------------------------------------------------------------- replanificar (ventana u objetivo que cambian en vuelo)

def _positions_after(plan, name, which=0):
    seen = 0
    for step in plan.steps:
        if step.name == name:
            if seen == which:
                return dict(step.targets)
            seen += 1
    raise AssertionError(f'no hay {name}')


def _check_crossings(plan, start, a):
    current = {d: np.asarray(v, dtype=float) for d, v in start.items()}
    crossings = 0
    for step in plan.steps:
        for d in step.targets:
            crosses = wall_side(current[d], a.center, a.normal) != \
                wall_side(step.targets[d], a.center, a.normal)
            if step.name == 'CRUZAR':
                assert crosses and point_line_distance(a.center, current[d],
                                                        step.targets[d]) < 1e-6
            else:
                assert not crosses, f'{step.name}: {d} atraviesa la pared'
        crossings += step.name == 'CRUZAR'
        current = step.targets
    return crossings


@pytest.mark.parametrize('n', [1, 2, 3])
def test_replan_hoop_moved_before_crossing(n):
    pl = Planner()
    plan = pl.plan_mission(pads(n), hoop(), GOAL)
    current = _positions_after(plan, 'IR_A_LA_VENTANA')
    new_hoop = hoop(center=(0.6, 0.0, 1.0))
    replan = pl.replan(current, pads(n), new_hoop, GOAL, goal_hover_done=False)
    assert _check_crossings(replan, current, new_hoop) == 2   # ida y vuelta por la ventana nueva
    for d, v in pads(n).items():
        assert np.allclose(replan.steps[-1].targets[d], v)


@pytest.mark.parametrize('n', [2, 3])
def test_replan_while_waiting_in_line(n):
    """Los drones esperan en fila frente a la VENTANA vieja y la corren medio metro."""
    pl = Planner()
    plan = pl.plan_mission(pads(n), hoop(), GOAL)
    current = _positions_after(plan, 'ESPERAR_ARO_QUIETO')
    new_hoop = hoop(center=(-0.5, 0.0, 1.1))
    replan = pl.replan(current, pads(n), new_hoop, GOAL, goal_hover_done=False)
    assert replan.steps[0].name == 'REACOMODAR'
    assert _check_crossings(replan, current, new_hoop) == 2


def test_replan_new_goal_after_crossing():
    pl = Planner()
    plan = pl.plan_mission(pads(3), hoop(), GOAL)
    current = _positions_after(plan, 'REARMAR_FORMACION', which=0)
    new_goal = [0.8, 1.3, 1.2]
    replan = pl.replan(current, pads(3), hoop(), new_goal, goal_hover_done=False)
    assert _check_crossings(replan, current, hoop()) == 1   # solo la vuelta
    hover = next(p for p in replan.steps if p.name == 'HOVER_OBJETIVO')
    assert np.allclose(np.mean(list(hover.targets.values()), axis=0), new_goal)


def test_replan_on_return():
    pl = Planner()
    plan = pl.plan_mission(pads(2), hoop(), GOAL)
    current = _positions_after(plan, 'HOVER_OBJETIVO')
    new_hoop = hoop(center=(0.7, 0.1, 0.9))
    replan = pl.replan(current, pads(2), new_hoop, GOAL, goal_hover_done=True)
    assert 'HOVER_OBJETIVO' not in [p.name for p in replan.steps]
    assert _check_crossings(replan, current, new_hoop) == 1


def test_replan_impossible_hoop():
    pl = Planner()
    plan = pl.plan_mission(pads(1), hoop(), GOAL)
    current = _positions_after(plan, 'IR_A_LA_VENTANA')
    with pytest.raises(InvalidPlan):
        pl.replan(current, pads(1), hoop(radius=0.1), GOAL, goal_hover_done=False)


@pytest.mark.parametrize('n', [2, 3])
def test_formation_settles_before_travelling(n):
    """Después de armar (o rearmar) la formación, un rato quietos ahí antes de viajar."""
    plan = Planner().plan_mission(pads(n), hoop(), GOAL)
    names = [p.name for p in plan.steps]
    for k, name in enumerate(names):
        if name in TRAVELS and names[k - 1] != name:
            assert names[k - 1] in ('FORMACION_QUIETA', 'HOVER_OBJETIVO'), names
    settle = [s for s in plan.steps if s.name == 'FORMACION_QUIETA']
    assert len(settle) == 3  # al despegar, y al salir del aro a la ida y a la vuelta
    assert all(s.duration == Params().formation_settle_time for s in settle)


def test_no_formation_settle_with_one_drone():
    plan = Planner().plan_mission(pads(1), hoop(), GOAL)
    assert 'FORMACION_QUIETA' not in [s.name for s in plan.steps]


# ------------------------------------------------------------------ formación que gira

def test_formation_does_not_spin_by_default():
    plan = Planner().plan_mission(pads(3), hoop(), GOAL)
    assert all(s.rotation == 0.0 for s in plan.steps)


@pytest.mark.parametrize('n', [2, 3])
@pytest.mark.parametrize('spin', [90.0, 120.0, -120.0, 360.0])
def test_spinning_formation_is_rigid(n, spin):
    """Solo giran los viajes en formación, y mientras giran las distancias no cambian."""
    prm = Params(formation_spin_deg=spin)
    plan = Planner(prm).plan_mission(pads(n), hoop(), GOAL)
    spinning = [s for s in plan.steps if s.rotation != 0.0]
    assert {s.name for s in spinning} == set(TRAVELS)
    # Gira lo pedido o una vuelta de simetría más (120° el triángulo, 180° la línea).
    symmetry = 120.0 if n == 3 else 180.0
    for step in spinning:
        extra = (math.degrees(step.rotation) - spin) / math.copysign(symmetry, spin)
        assert extra == pytest.approx(round(extra)) and 0 <= round(extra) < 360 / symmetry
    for step, start, end in walk(plan, pads(n)):
        if step.rotation == 0.0:
            continue
        before = {pair: np.linalg.norm(start[pair[0]] - start[pair[1]])
                  for pair in itertools.combinations(start, 2)}
        for t in np.linspace(0.0, step.duration, 40):
            now = sample_step(start, step, t)
            for (a, b), dist in before.items():
                assert np.linalg.norm(now[a][0] - now[b][0]) == pytest.approx(dist, abs=1e-9)
        # Empieza y termina quieto, en sus puntos del plan.
        for d, (pos, vel, acc) in sample_step(start, step, step.duration).items():
            assert np.allclose(pos, end[d]) and np.allclose(vel, 0) and np.allclose(acc, 0)
        for d, (pos, vel, _) in sample_step(start, step, 0.0).items():
            assert np.allclose(pos, start[d]) and np.allclose(vel, 0)


def test_spinning_setpoints_are_consistent():
    """La velocidad y la aceleración que se mandan son las derivadas de la posición, y la
    velocidad pico no pasa de v_max."""
    prm = Params(formation_spin_deg=120.0)
    plan = Planner(prm).plan_mission(pads(3), hoop(), GOAL)
    step, start, _ = next(w for w in walk(plan, pads(3)) if w[0].rotation != 0.0)
    h = 1e-4
    peak = 0.0
    for t in np.linspace(0.3, step.duration - 0.3, 25):
        a, now, b = (sample_step(start, step, t + dt) for dt in (-h, 0.0, h))
        for d in now:
            assert np.allclose((b[d][0] - a[d][0]) / (2 * h), now[d][1], atol=1e-5)
            assert np.allclose((b[d][1] - a[d][1]) / (2 * h), now[d][2], atol=1e-4)
            peak = max(peak, float(np.linalg.norm(now[d][1])))
    assert peak <= prm.v_max + 1e-6


def test_spin_that_hits_the_wall_is_rejected():
    """Un giro se revisa en todo el recorrido: acá los extremos quedan lejos de la pared, pero
    a mitad del giro un vértice del triángulo apunta hacia ella."""
    prm = Params()
    pl = Planner(prm)
    r = prm.s_form / math.sqrt(3)  # radio del triángulo
    start = {d: np.array([r * math.cos(a), r * math.sin(a), 1.0])
             for d, a in zip(['cf1', 'cf2', 'cf3'], np.radians([-90.0, 30.0, 150.0]))}
    # Girar 120° en el lugar: termina con la misma forma (el y máximo es r/2 al principio y
    # al final, y r a los 60°).
    targets = {'cf1': start['cf2'], 'cf2': start['cf3'], 'cf3': start['cf1']}
    step = Step('IR_A_LA_VENTANA', GOTO, targets, 5.0, 'ida', rotation=math.radians(120.0))
    n = np.array([0.0, 1.0, 0.0])
    lo = np.array(prm.geofence_min) + prm.geofence_margin
    hi = np.array(prm.geofence_max) - prm.geofence_margin
    far = np.array([0.0, prm.wall_clearance + r + 0.01, 1.0])
    near = np.array([0.0, prm.wall_clearance + 0.75 * r, 1.0])
    assert pl._check_spin(step, start, far, n, lo, hi) == []
    assert all(abs(float(np.dot(q - near, n))) >= prm.wall_clearance for q in targets.values())
    assert any('gira' in reason for reason in pl._check_spin(step, start, near, n, lo, hi))
