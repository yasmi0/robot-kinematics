import math

import pytest

from diffdrive.odometry import odometry_from_ticks


def test_odometri_maju_lurus():
    ds, dtheta = odometry_from_ticks(100, 100, 1000, 0.05, 0.30)
    assert ds == pytest.approx(0.01 * math.pi)
    assert dtheta == pytest.approx(0.0)


def test_odometri_putar_di_tempat():
    ds, dtheta = odometry_from_ticks(-100, 100, 1000, 0.05, 0.30)
    assert ds == pytest.approx(0.0)
    assert dtheta == pytest.approx(math.pi / 15.0)


def test_odometri_mundur():
    ds, dtheta = odometry_from_ticks(-100, -100, 1000, 0.05, 0.30)
    assert ds == pytest.approx(-0.01 * math.pi)
    assert dtheta == pytest.approx(0.0)


def test_odometri_wheel_base_nol_ditolak():
    with pytest.raises(ValueError, match="harus > 0"):
        odometry_from_ticks(100, 100, 1000, 0.05, 0.0)
