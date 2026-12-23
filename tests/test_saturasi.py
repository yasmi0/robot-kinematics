import pytest

from diffdrive.kinematics import forward, saturate


@pytest.mark.parametrize(
    ("v_left", "v_right", "v_max", "expected"),
    [
        (0.3, 0.6, 1.0, (0.3, 0.6)),
        (0.5, -1.0, 1.0, (0.5, -1.0)),
        (0.0, 0.0, 1.0, (0.0, 0.0)),
        (2.0, 4.0, 1.0, (0.5, 1.0)),
        (4.0, 2.0, 1.0, (1.0, 0.5)),
        (-4.0, -2.0, 1.0, (-1.0, -0.5)),
        (-2.0, 4.0, 1.0, (-0.5, 1.0)),
        (-3.0, 3.0, 1.0, (-1.0, 1.0)),
        (0.0, 2.0, 1.0, (0.0, 1.0)),
        (2.0, -4.0, 0.0, (0.0, 0.0)),
    ],
)
def test_saturate_batas_kecepatan(v_left, v_right, v_max, expected):
    left, right = saturate(v_left, v_right, v_max)
    assert (left, right) == pytest.approx(expected)
    assert max(abs(left), abs(right)) <= v_max


@pytest.mark.parametrize(("v_left", "v_right"), [(2.0, 4.0), (-4.0, -2.0), (-2.0, 4.0)])
def test_saturate_mempertahankan_rasio(v_left, v_right):
    left, right = saturate(v_left, v_right, 1.0)
    assert left / right == pytest.approx(v_left / v_right)

    v, w = forward(v_left, v_right, 0.30)
    v_sat, w_sat = forward(left, right, 0.30)
    assert v_sat / w_sat == pytest.approx(v / w)
    assert w_sat * w > 0


@pytest.mark.parametrize("v_max", [-1.0, float("nan"), float("inf")])
def test_saturate_batas_tidak_valid(v_max):
    with pytest.raises(ValueError):
        saturate(1.0, 2.0, v_max)


@pytest.mark.parametrize(("v_left", "v_right"), [(float("inf"), 1.0), (1.0, float("nan"))])
def test_saturate_kecepatan_tidak_valid(v_left, v_right):
    with pytest.raises(ValueError):
        saturate(v_left, v_right, 1.0)
