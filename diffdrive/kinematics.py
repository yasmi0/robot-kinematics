"""Kinematika robot differential drive."""

import math


def saturate(v_left: float, v_right: float, v_max: float) -> tuple[float, float]:
    """Batasi kecepatan roda (m/s) tanpa mengubah rasio dan arah belok.

    Kedua roda diskalakan secara proporsional jika salah satu melebihi v_max.
    v_max harus berhingga dan tidak negatif; nilai nol menghentikan kedua roda.
    """
    if not math.isfinite(v_max) or v_max < 0:
        raise ValueError("v_max harus berhingga dan tidak negatif")
    if not (math.isfinite(v_left) and math.isfinite(v_right)):
        raise ValueError("Kecepatan roda harus berhingga")

    peak = max(abs(v_left), abs(v_right))
    if peak <= v_max:
        return v_left, v_right

    return (v_left / peak) * v_max, (v_right / peak) * v_max


def forward(v_left: float, v_right: float, wheel_base: float) -> tuple[float,
float]:
    """Kecepatan roda kiri/kanan (m/s) -> kecepatan linier v (m/s) dan sudut w
(rad/s)."""
    v = (v_right + v_left) / 2.0
    w = (v_right - v_left) / wheel_base
    return v, w

def integrate_pose(x: float, y: float, theta: float, v: float, w: float, dt:
float):
    """Perbarui pose (x, y, theta) dengan integrasi Euler selama dt detik."""
    x += v * math.cos(theta) * dt
    y += v * math.sin(theta) * dt
    theta = math.atan2(math.sin(theta + w * dt), math.cos(theta + w * dt))
    return x, y, theta

def inverse(v: float, w: float, wheel_base: float) -> tuple[float, float]:
    """Kecepatan v (m/s) dan w (rad/s) -> kecepatan roda kiri dan kanan (m/s)."""
    v_left = v - w * wheel_base / 2.0
    v_right = v + w * wheel_base / 2.0
    return v_left, v_right