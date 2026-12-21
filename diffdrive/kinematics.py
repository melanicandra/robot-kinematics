import math


def forward(v_left: float, v_right: float, wheel_base: float) -> tuple[float, float]:
    """Menghitung kecepatan linear dan angular robot."""
    v = (v_right + v_left) / 2.0
    omega = (v_right - v_left) / wheel_base
    return v, omega


def integrate_pose(
    x: float,
    y: float,
    theta: float,
    v: float,
    omega: float,
    dt: float,
) -> tuple[float, float, float]:
    """Mengintegrasikan pose robot berdasarkan kecepatannya."""
    x_new = x + v * math.cos(theta) * dt
    y_new = y + v * math.sin(theta) * dt
    theta_new = theta + omega * dt
    return x_new, y_new, theta_new


def saturate(v_left: float, v_right: float, v_max: float) -> tuple[float, float]:
    """Skalakan kedua roda secara proporsional agar tidak melebihi v_max."""
    peak = max(abs(v_left), abs(v_right))

    if peak <= v_max:
        return v_left, v_right

    k = v_max / peak
    return v_left * k, v_right * k

def inverse(v: float, w: float, wheel_base: float) -> tuple[float, float]:
    """Kecepatan v (m/s) dan w (rad/s) -> kecepatan roda kiri dan kanan (m/s)."""
    v_left = v - w * wheel_base / 2.0
    v_right = v + w * wheel_base / 2.0
    return v_left, v_right
