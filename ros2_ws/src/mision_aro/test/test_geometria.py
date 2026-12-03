import math

import numpy as np
import pytest

from mision_aro.geometria import (cuaternion_yaw, lado_de_la_pared, normal_del_aro,
                                  yaw_de_normal)


@pytest.mark.parametrize('yaw_deg', [0, 30, 90, 180, -135])
def test_normal_sigue_al_yaw(yaw_deg):
    n = normal_del_aro(cuaternion_yaw(math.radians(yaw_deg)))
    assert np.allclose(n, [math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg)), 0])
    assert math.isclose(math.degrees(yaw_de_normal(n)) % 360, yaw_deg % 360, abs_tol=1e-9)


def test_eje_y_como_normal():
    n = normal_del_aro(cuaternion_yaw(0.0), eje='y')
    assert np.allclose(n, [0, 1, 0])


def test_inclinacion_chica_no_cambia_la_normal():
    # giro de 5 grados alrededor de y (el rigid body un poco inclinado)
    a = math.radians(5)
    q = (0.0, math.sin(a / 2), 0.0, math.cos(a / 2))
    assert np.allclose(normal_del_aro(q), [1, 0, 0])


def test_lado_de_la_pared():
    c, n = np.array([0.8, 1.5, 1.0]), np.array([0.0, 1.0, 0.0])
    assert lado_de_la_pared([0.8, 0.0, 0.0], c, n) == -1
    assert lado_de_la_pared([0.8, 3.5, 1.0], c, n) == 1
    assert lado_de_la_pared([5.0, 1.5, 0.3], c, n) == 0
