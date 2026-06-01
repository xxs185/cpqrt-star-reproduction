"""Unit tests for the steer function."""
import numpy as np
from src.geometry.steer import steer


def test_steer_short_distance_returns_target():
    p1 = np.array([0.0, 0.0])
    p2 = np.array([3.0, 0.0])
    out = steer(p1, p2, delta=20.0)
    assert np.allclose(out, p2)


def test_steer_long_distance_caps_at_delta():
    p1 = np.array([0.0, 0.0])
    p2 = np.array([100.0, 0.0])
    out = steer(p1, p2, delta=20.0)
    assert np.allclose(out, [20.0, 0.0])


def test_steer_diagonal_direction():
    p1 = np.array([0.0, 0.0])
    p2 = np.array([3.0, 4.0])  # dist = 5
    out = steer(p1, p2, delta=2.5)
    # half of direction vector
    assert np.allclose(out, [1.5, 2.0])


def test_steer_3d():
    p1 = np.array([0.0, 0.0, 0.0])
    p2 = np.array([10.0, 0.0, 0.0])
    out = steer(p1, p2, delta=3.0)
    assert np.allclose(out, [3.0, 0.0, 0.0])
