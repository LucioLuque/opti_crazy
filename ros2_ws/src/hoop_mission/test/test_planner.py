import itertools
import math

import numpy as np
import pytest

from hoop_mission.geometry import hoop_normal, wall_side, yaw_quaternion
from hoop_mission.planner import (GOTO, LAND, PEAK_FACTOR, TAKEOFF, Hoop, InvalidPlan, Params,
                                  Planner, below_another, min_pair_distance,
                                  point_line_distance, sample)

# Escenario de la consigna: ENTORNO de 4 x 4 m centrado en el origen, pads de un lado de la
# PARED, ventana en el centro y OBJETIVO del otro lado.
PADS3 = {'cf1': [-0.65, -1.5, 0.0], 'cf2': [0.0, -1.5, 0.0], 'cf3': [0.65, -1.5, 0.0]}
GOAL = [0.0, 1.5, 1.0]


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
        if step.name in ('IR_A_A', 'IR_AL_DESTINO', 'HOVER_OBJETIVO'):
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
    current = _positions_after(plan, 'IR_A_A')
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
    current = _positions_after(plan, 'IR_A_A')
    with pytest.raises(InvalidPlan):
        pl.replan(current, pads(1), hoop(radius=0.1), GOAL, goal_hover_done=False)
