import pytest

from diffdrive.kinematics import forward, integrate_pose, saturate


def test_forward_straight():
    v, omega = forward(1.0, 1.0, 0.5)
    assert v == pytest.approx(1.0)
    assert omega == pytest.approx(0.0)


def test_forward_turn():
    v, omega = forward(0.5, 1.0, 0.5)
    assert v == pytest.approx(0.75)
    assert omega == pytest.approx(1.0)


def test_integrate_pose():
    x, y, theta = integrate_pose(0.0, 0.0, 0.0, 1.0, 0.0, 1.0)
    assert x == pytest.approx(1.0)
    assert y == pytest.approx(0.0)
    assert theta == pytest.approx(0.0)


def test_saturasi_menjaga_rasio():
    vl, vr = saturate(0.5, 1.0, 0.8)
    assert vr == pytest.approx(0.8)
    assert vl / vr == pytest.approx(0.5)