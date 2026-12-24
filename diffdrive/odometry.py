"""Perpindahan robot differential drive dari delta tick encoder."""

import math


def odometry_from_ticks(
    ticks_l: float,
    ticks_r: float,
    ticks_per_rev: float,
    wheel_radius: float,
    wheel_base: float,
) -> tuple[float, float]:
    """Menghitung perpindahan robot dari delta tick encoder.

    ticks_l dan ticks_r adalah perubahan tick encoder bertanda.
    ticks_per_rev adalah jumlah tick efektif per putaran roda.
    wheel_radius dan wheel_base menggunakan satuan meter.

    Mengembalikan:
        ds: perpindahan pusat robot dalam meter.
        dtheta: perubahan sudut robot dalam radian.
    """

    values = (ticks_l, ticks_r, ticks_per_rev, wheel_radius, wheel_base)

    if not all(math.isfinite(value) for value in values):
        raise ValueError("Semua parameter harus berupa bilangan finite.")

    if ticks_per_rev <= 0 or wheel_radius <= 0 or wheel_base <= 0:
        raise ValueError(
            "ticks_per_rev, wheel_radius, dan wheel_base harus > 0."
        )

    meter_per_tick = 2.0 * math.pi * wheel_radius / ticks_per_rev

    distance_l = ticks_l * meter_per_tick
    distance_r = ticks_r * meter_per_tick

    ds = (distance_l + distance_r) / 2.0
    dtheta = (distance_r - distance_l) / wheel_base

    return ds, dtheta

