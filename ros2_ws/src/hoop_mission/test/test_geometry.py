import math

import numpy as np
import pytest

from hoop_mission.geometry import (yaw_quaternion, wall_side, hoop_normal,
                                   normal_yaw)


@pytest.mark.parametrize('yaw_deg', [0, 30, 90, 180, -135])
def test_normal_follows_yaw(yaw_deg):
    n = hoop_normal(yaw_quaternion(math.radians(yaw_deg)))
    assert np.allclose(n, [math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg)), 0])
    assert math.isclose(math.degrees(normal_yaw(n)) % 360, yaw_deg % 360, abs_tol=1e-9)


def test_y_axis_as_normal():
    n = hoop_normal(yaw_quaternion(0.0), axis='y')
    assert np.allclose(n, [0, 1, 0])


def test_small_tilt_keeps_normal():
    # giro de 5 grados alrededor de y (el rigid body un poco inclinado)
    a = math.radians(5)
    q = (0.0, math.sin(a / 2), 0.0, math.cos(a / 2))
    assert np.allclose(hoop_normal(q), [1, 0, 0])


def test_wall_side():
    c, n = np.array([0.8, 1.5, 1.0]), np.array([0.0, 1.0, 0.0])
    assert wall_side([0.8, 0.0, 0.0], c, n) == -1
    assert wall_side([0.8, 3.5, 1.0], c, n) == 1
    assert wall_side([5.0, 1.5, 0.3], c, n) == 0
