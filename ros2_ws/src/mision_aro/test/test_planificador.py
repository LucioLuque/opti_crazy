import math

import numpy as np
import pytest

from mision_aro.geometria import lado_de_la_pared
from mision_aro.planificador import (FACTOR_PICO, GOTO, LAND, TAKEOFF, Aro, Parametros,
                                     PlanInvalido, Planificador, distancia_punto_recta,
                                     separacion_minima)

# Escenario de la consigna: ENTORNO de 4 x 4 m centrado en el origen, pads de un lado de la
# PARED, ventana en el centro y OBJETIVO del otro lado.
PADS3 = {'cf1': [-0.65, -1.5, 0.0], 'cf2': [0.0, -1.5, 0.0], 'cf3': [0.65, -1.5, 0.0]}
OBJETIVO = [0.0, 1.5, 1.0]


def aro(yaw_deg=90.0, centro=(0.0, 0.0, 1.0), radio=0.3):
    a = math.radians(yaw_deg)
    return Aro(np.array(centro, dtype=float), np.array([math.cos(a), math.sin(a), 0.0]), radio)


def pads(n):
    return {d: PADS3[d] for d in list(PADS3)[:n]}


def recorrer(plan, pads_):
    """Devuelve [(paso, inicio, fin)] con las posiciones de cada dron."""
    actual = {d: np.asarray(v, dtype=float) for d, v in pads_.items()}
    out = []
    for paso in plan.pasos:
        out.append((paso, actual, paso.objetivos))
        actual = paso.objetivos
    return out


@pytest.mark.parametrize('n', [1, 2, 3])
def test_mision_basica_valida(n):
    plan = Planificador().planificar_mision(pads(n), aro(), OBJETIVO)
    nombres = [p.nombre for p in plan.pasos]
    assert nombres[0] == 'DESPEGAR' and nombres[-1] == 'ATERRIZAR'
    assert nombres.count('CRUZAR') == 2
    assert 'HOVER_OBJETIVO' in nombres
    # Termina cada uno en su pad.
    for d, v in pads(n).items():
        assert np.allclose(plan.pasos[-1].objetivos[d], v)


@pytest.mark.parametrize('n', [1, 2, 3])
@pytest.mark.parametrize('yaw', [90.0, 60.0, 120.0])
def test_cruce_por_el_centro_y_pared(n, yaw):
    a = aro(yaw)
    plan = Planificador().planificar_mision(pads(n), a, OBJETIVO)
    for paso, ini, fin in recorrer(plan, pads(n)):
        for d in fin:
            cambia = lado_de_la_pared(ini[d], a.centro, a.normal) != \
                lado_de_la_pared(fin[d], a.centro, a.normal)
            if paso.nombre == 'CRUZAR':
                assert cambia
                assert distancia_punto_recta(a.centro, ini[d], fin[d]) < 1e-6
            else:
                assert not cambia, f'{paso.nombre}: {d} atraviesa la pared'


@pytest.mark.parametrize('n', [2, 3])
def test_separacion_en_todo_el_plan(n):
    prm = Parametros()
    plan = Planificador(prm).planificar_mision(pads(n), aro(), OBJETIVO)
    for paso, ini, fin in recorrer(plan, pads(n)):
        assert separacion_minima(ini, fin) >= prm.min_separation - 1e-9, paso.nombre


def test_respeta_v_max():
    prm = Parametros(v_max=0.3)
    plan = Planificador(prm).planificar_mision(pads(3), aro(), OBJETIVO)
    for paso, ini, fin in recorrer(plan, pads(3)):
        if paso.tipo == GOTO:
            dist = max(np.linalg.norm(fin[d] - ini[d]) for d in fin)
            assert FACTOR_PICO * dist / paso.duracion <= prm.v_max + 1e-9


def test_cruce_en_fila_sobre_el_eje():
    a = aro()
    plan = Planificador().planificar_mision(pads(3), a, OBJETIVO)
    for paso, ini, fin in recorrer(plan, pads(3)):
        if paso.nombre == 'CRUZAR':
            desplazamientos = [fin[d] - ini[d] for d in fin]
            # Todos se corren lo mismo (cruce tipo tren) ...
            assert all(np.allclose(v, desplazamientos[0]) for v in desplazamientos)
            # ... a lo largo de la normal del aro.
            assert np.allclose(np.cross(desplazamientos[0], a.normal), 0)
            assert paso.comprometido


def test_formacion_en_el_objetivo_centrada():
    plan = Planificador().planificar_mision(pads(3), aro(), OBJETIVO)
    hover = next(p for p in plan.pasos if p.nombre == 'HOVER_OBJETIVO')
    assert np.allclose(np.mean(list(hover.objetivos.values()), axis=0), OBJETIVO)


def test_objetivo_referido_al_lider():
    plan = Planificador(Parametros(goal_reference='leader')).planificar_mision(
        pads(3), aro(), OBJETIVO)
    hover = next(p for p in plan.pasos if p.nombre == 'HOVER_OBJETIVO')
    assert any(np.allclose(v, OBJETIVO) for v in hover.objetivos.values())


def test_arranque_del_otro_lado():
    pads_ = {'cf1': [-0.3, 1.5, 0.0], 'cf2': [0.3, 1.5, 0.0]}
    plan = Planificador().planificar_mision(pads_, aro(), [0.0, -1.5, 1.0])
    assert [p.nombre for p in plan.pasos].count('CRUZAR') == 2


def test_aro_chico_no_despega():
    with pytest.raises(PlanInvalido, match='aro es muy chico'):
        Planificador().planificar_mision(pads(1), aro(radio=0.12), OBJETIVO)


@pytest.mark.parametrize('n', [1, 2, 3])
def test_objetivo_del_mismo_lado(n):
    """Consigna 3.3.2: si ORIGEN y OBJETIVO están del mismo lado, no se cruza la VENTANA."""
    objetivo = [0.0, -0.7, 1.0]
    plan = Planificador().planificar_mision(pads(n), aro(), objetivo)
    assert 'CRUZAR' not in [p.nombre for p in plan.pasos]
    hover = next(p for p in plan.pasos if p.nombre == 'HOVER_OBJETIVO')
    assert np.allclose(np.mean(list(hover.objetivos.values()), axis=0), objetivo)
    for d, v in pads(n).items():
        assert np.allclose(plan.pasos[-1].objetivos[d], v)


def test_geofence_chico():
    prm = Parametros(geofence_max=(2.0, 1.2, 2.0))
    with pytest.raises(PlanInvalido, match='geofence'):
        Planificador(prm).planificar_mision(pads(3), aro(), OBJETIVO)


def test_tipos_de_paso():
    plan = Planificador().planificar_mision(pads(2), aro(), OBJETIVO)
    assert plan.pasos[0].tipo == TAKEOFF and plan.pasos[-1].tipo == LAND
    assert plan.duracion > 0


def test_objetivo_pegado_a_la_pared():
    with pytest.raises(PlanInvalido, match='objetivo está a'):
        Planificador().planificar_mision(pads(3), aro(), [0.0, 0.4, 1.0])


def test_empate_en_la_formacion_no_rompe_la_vuelta():
    # Con el aro a 60 grados exactos hay un empate en el reparto de la formación del objetivo
    # que dejaba a dos drones cruzados para volver a sus pads.
    from mision_aro.geometria import cuaternion_yaw, normal_del_aro
    a = Aro(np.array([0.8, 1.5, 1.0]), normal_del_aro(cuaternion_yaw(math.radians(60.0))), 0.3)
    pads_viejos = {'cf1': [0.12, -0.08, 0.0], 'cf2': [0.83, -0.02, 0.0], 'cf3': [1.46, -0.03, 0.0]}
    prm = Parametros(geofence_min=(-1.7, -1.0, 0.0), geofence_max=(3.3, 4.0, 2.2))
    Planificador(prm).planificar_mision(pads_viejos, a, [0.8, 3.5, 1.0])


def test_pad_pegado_a_la_pared():
    with pytest.raises(PlanInvalido, match='pad de cf1'):
        Planificador().planificar_mision(pads(1), aro(centro=(0.0, -1.3, 1.0)), OBJETIVO)


def test_restricciones_de_la_consigna():
    """Altura mínima, despegue a 0,5 m, formación entre 0,25 y 0,30 m, nadie debajo de otro."""
    prm = Parametros()
    for n in (2, 3):
        plan = Planificador(prm).planificar_mision(pads(n), aro(), OBJETIVO)
        assert np.allclose([v[2] for v in plan.pasos[0].objetivos.values()], 0.5)
        for paso, ini, fin in recorrer(plan, pads(n)):
            if paso.tipo == GOTO:
                assert all(v[2] >= 0.5 - 1e-9 for v in fin.values())
        hover = next(p for p in plan.pasos if p.nombre == 'HOVER_OBJETIVO')
        dists = [np.linalg.norm(a - b) for a, b in
                 __import__('itertools').combinations(hover.objetivos.values(), 2)]
        assert 0.25 - 1e-9 <= min(dists) and max(dists) <= 0.30 + 1e-9


def test_formacion_fuera_de_rango():
    with pytest.raises(PlanInvalido, match='formación'):
        Planificador(Parametros(s_form=0.5)).planificar_mision(pads(3), aro(), OBJETIVO)


def test_objetivo_muy_bajo():
    with pytest.raises(PlanInvalido, match='altura'):
        Planificador().planificar_mision(pads(1), aro(), [0.0, 1.5, 0.3])


def test_debajo_de_otro():
    from mision_aro.planificador import debajo_de_otro
    ini = {'a': np.array([0.0, 0.0, 1.0]), 'b': np.array([1.0, 0.0, 0.5])}
    fin = {'a': np.array([0.0, 0.0, 1.0]), 'b': np.array([0.0, 0.0, 0.5])}
    assert debajo_de_otro(ini, fin, 0.2) == ('b', 'a')
    fin['b'] = np.array([0.0, 0.5, 0.5])
    assert debajo_de_otro(ini, fin, 0.2) is None


def test_muestreo_del_tramo():
    from mision_aro.planificador import muestrear
    a, b, T = np.array([0.0, 0.0, 1.0]), np.array([1.0, 0.0, 1.0]), 4.0
    p0, v0, acc0 = muestrear(a, b, T, 0.0)
    p1, v1, _ = muestrear(a, b, T, T)
    assert np.allclose(p0, a) and np.allclose(v0, 0) and np.allclose(acc0, 0)
    assert np.allclose(p1, b) and np.allclose(v1, 0)
    pm, vm, _ = muestrear(a, b, T, T / 2)
    assert np.allclose(pm, (a + b) / 2)
    assert np.isclose(np.linalg.norm(vm), FACTOR_PICO * 1.0 / T)  # pico = 35/16 · media
    # La velocidad es la derivada de la posición.
    h = 1e-4
    pa, _, _ = muestrear(a, b, T, 1.3 - h)
    pb, vb, _ = muestrear(a, b, T, 1.3 + h)
    _, v13, _ = muestrear(a, b, T, 1.3)
    assert np.allclose((pb - pa) / (2 * h), v13, atol=1e-6)


@pytest.mark.parametrize('n', [2, 3])
def test_formacion_durante_los_viajes(n):
    """En los viajes en formación las distancias quedan entre 0,25 y 0,30 m todo el tiempo."""
    import itertools
    plan = Planificador().planificar_mision(pads(n), aro(), OBJETIVO)
    nombres = [p.nombre for p in plan.pasos]
    assert nombres[1] == 'ESTABILIZAR' and nombres[2] == 'ARMAR_FORMACION'
    assert nombres[-3] == 'SEPARARSE' and nombres[-2] == 'ESTABILIZAR'
    for paso, ini, fin in recorrer(plan, pads(n)):
        if paso.nombre in ('IR_A_A', 'IR_AL_DESTINO', 'HOVER_OBJETIVO'):
            for s in np.linspace(0, 1, 11):
                pos = [ini[d] + s * (fin[d] - ini[d]) for d in fin]
                dists = [np.linalg.norm(a - b) for a, b in itertools.combinations(pos, 2)]
                assert 0.25 - 1e-9 <= min(dists) and max(dists) <= 0.30 + 1e-9, paso.nombre


def test_pad_apenas_bajo_cero():
    """Tras aterrizar en el sim el pad queda en z = -0,0001: el plan igual tiene que valer."""
    pads_ = {d: [v[0], v[1], -1e-4] for d, v in PADS3.items()}
    plan = Planificador().planificar_mision(pads_, aro(), OBJETIVO)
    assert all(v[2] >= 0.5 for v in plan.pasos[0].objetivos.values())


# ---------------------------------------------------------------- replanificar (ventana u objetivo que cambian en vuelo)

def _posiciones_al_terminar(plan, nombre, cual=0):
    vistos = 0
    for paso in plan.pasos:
        if paso.nombre == nombre:
            if vistos == cual:
                return dict(paso.objetivos)
            vistos += 1
    raise AssertionError(f'no hay {nombre}')


def _chequear_cruces(plan, inicio, a):
    actual = {d: np.asarray(v, dtype=float) for d, v in inicio.items()}
    cruces = 0
    for paso in plan.pasos:
        for d in paso.objetivos:
            cambia = lado_de_la_pared(actual[d], a.centro, a.normal) != \
                lado_de_la_pared(paso.objetivos[d], a.centro, a.normal)
            if paso.nombre == 'CRUZAR':
                assert cambia and distancia_punto_recta(a.centro, actual[d],
                                                        paso.objetivos[d]) < 1e-6
            else:
                assert not cambia, f'{paso.nombre}: {d} atraviesa la pared'
        cruces += paso.nombre == 'CRUZAR'
        actual = paso.objetivos
    return cruces


@pytest.mark.parametrize('n', [1, 2, 3])
def test_replanificar_ventana_movida_antes_de_cruzar(n):
    pl = Planificador()
    plan = pl.planificar_mision(pads(n), aro(), OBJETIVO)
    actual = _posiciones_al_terminar(plan, 'IR_A_A')
    nueva = aro(centro=(0.6, 0.0, 1.0))
    replan = pl.replanificar(actual, pads(n), nueva, OBJETIVO, hover_hecho=False)
    assert _chequear_cruces(replan, actual, nueva) == 2   # ida y vuelta por la ventana nueva
    for d, v in pads(n).items():
        assert np.allclose(replan.pasos[-1].objetivos[d], v)


@pytest.mark.parametrize('n', [2, 3])
def test_replanificar_esperando_en_fila(n):
    """Los drones esperan en fila frente a la VENTANA vieja y la corren medio metro."""
    pl = Planificador()
    plan = pl.planificar_mision(pads(n), aro(), OBJETIVO)
    actual = _posiciones_al_terminar(plan, 'ESPERAR_ARO_QUIETO')
    nueva = aro(centro=(-0.5, 0.0, 1.1))
    replan = pl.replanificar(actual, pads(n), nueva, OBJETIVO, hover_hecho=False)
    assert replan.pasos[0].nombre == 'REACOMODAR'
    assert _chequear_cruces(replan, actual, nueva) == 2


def test_replanificar_objetivo_nuevo_despues_de_cruzar():
    pl = Planificador()
    plan = pl.planificar_mision(pads(3), aro(), OBJETIVO)
    actual = _posiciones_al_terminar(plan, 'REARMAR_FORMACION', cual=0)
    nuevo_obj = [0.8, 1.3, 1.2]
    replan = pl.replanificar(actual, pads(3), aro(), nuevo_obj, hover_hecho=False)
    assert _chequear_cruces(replan, actual, aro()) == 1   # solo la vuelta
    hover = next(p for p in replan.pasos if p.nombre == 'HOVER_OBJETIVO')
    assert np.allclose(np.mean(list(hover.objetivos.values()), axis=0), nuevo_obj)


def test_replanificar_a_la_vuelta():
    pl = Planificador()
    plan = pl.planificar_mision(pads(2), aro(), OBJETIVO)
    actual = _posiciones_al_terminar(plan, 'HOVER_OBJETIVO')
    nueva = aro(centro=(0.7, 0.1, 0.9))
    replan = pl.replanificar(actual, pads(2), nueva, OBJETIVO, hover_hecho=True)
    assert 'HOVER_OBJETIVO' not in [p.nombre for p in replan.pasos]
    assert _chequear_cruces(replan, actual, nueva) == 1


def test_replanificar_ventana_imposible():
    pl = Planificador()
    plan = pl.planificar_mision(pads(1), aro(), OBJETIVO)
    actual = _posiciones_al_terminar(plan, 'IR_A_A')
    with pytest.raises(PlanInvalido):
        pl.replanificar(actual, pads(1), aro(radio=0.1), OBJETIVO, hover_hecho=False)
