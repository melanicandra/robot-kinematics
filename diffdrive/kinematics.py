"""Kinematika robot differential drive."""

import math


def forward(v_left: float, v_right: float, wheel_base: float) -> tuple[float, float]:
    """Kecepatan roda menjadi kecepatan linier dan sudut."""
    v = (v_right + v_left) / 2.0
    w = (v_right - v_left) / wheel_base
    return v, w


def integrate_pose(x: float, y: float, theta: float, v: float, w: float, dt: float):
    """Perbarui pose dengan integrasi Euler."""
    x += v * math.cos(theta) * dt
    y += v * math.sin(theta) * dt
    theta = math.atan2(math.sin(theta + w * dt), math.cos(theta + w * dt))
    return x, y, theta

def inverse(v: float, w: float, wheel_base: float) -> tuple[float, float]:
    """Kecepatan v (m/s) dan w (rad/s) -> kecepatan roda kiri dan kanan (m/s)."""
    v_left = v - w * wheel_base / 2.0
    v_right = v + w * wheel_base / 2.0
    return v_left, v_right

def saturate(v_left: float, v_right: float, v_max: float) -> tuple[float, float]:
    """Skalakan kedua roda secara proporsional agar tidak melebihi v_max.

    Rasio kiri/kanan dipertahankan sehingga arah belok robot tidak berubah.
    """
    peak = max(abs(v_left), abs(v_right))
    if peak <= v_max:
        return v_left, v_right
    k = v_max / peak
    return v_left * k, v_right * k

def odometry_from_ticks(
    ticks_left: int,
    ticks_right: int,
    ticks_per_rev: int,
    wheel_radius: float,
    wheel_base: float,
) -> tuple[float, float]:
    """Hitung perpindahan linier ds (m) dan sudut dtheta (rad) dari selisih tick encoder."""
    dist_left = 2.0 * math.pi * wheel_radius * (ticks_left / ticks_per_rev)
    dist_right = 2.0 * math.pi * wheel_radius * (ticks_right / ticks_per_rev)
    ds = (dist_right + dist_left) / 2.0
    dtheta = (dist_right - dist_left) / wheel_base
    return ds, dtheta
