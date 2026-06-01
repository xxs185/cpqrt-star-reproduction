"""Unit tests for collision primitives."""
import numpy as np
from src.geometry.collision import (
    line_circle_intersect,
    point_line_distance_2d,
    segment_intersects_thick_line,
    segment_intersects_box,
    line_cylinder_intersect,
)


def test_circle_miss():
    assert not line_circle_intersect(
        np.array([0.0, 0.0]), np.array([10.0, 0.0]), np.array([20.0, 0.0]), 5.0
    )


def test_circle_hit():
    assert line_circle_intersect(
        np.array([0.0, 0.0]), np.array([10.0, 0.0]), np.array([5.0, 0.0]), 3.0
    )


def test_circle_pass_through():
    # Segment goes from outside one side, through the circle, to the other side
    assert line_circle_intersect(
        np.array([-5.0, 0.0]), np.array([5.0, 0.0]), np.array([0.0, 0.0]), 2.0
    )


def test_thick_line_hit():
    p1 = np.array([0.0, 5.0])
    p2 = np.array([10.0, 5.0])
    a = np.array([5.0, 0.0])
    b = np.array([5.0, 10.0])
    assert segment_intersects_thick_line(p1, p2, a, b, thickness=1.0)


def test_thick_line_miss():
    p1 = np.array([0.0, 0.0])
    p2 = np.array([10.0, 0.0])
    a = np.array([5.0, 20.0])
    b = np.array([5.0, 30.0])
    assert not segment_intersects_thick_line(p1, p2, a, b, thickness=5.0)


def test_box_hit():
    p1 = np.array([0.0, 0.0])
    p2 = np.array([10.0, 10.0])
    assert segment_intersects_box(
        p1, p2, np.array([3.0, 3.0, 0.0]), np.array([7.0, 7.0, 5.0])
    )


def test_box_miss():
    p1 = np.array([0.0, 0.0])
    p2 = np.array([2.0, 2.0])
    assert not segment_intersects_box(
        p1, p2, np.array([10.0, 10.0, 0.0]), np.array([20.0, 20.0, 5.0])
    )


def test_cylinder_hit():
    p1 = np.array([0.0, 0.0, 30.0])
    p2 = np.array([10.0, 10.0, 90.0])
    center = np.array([5.0, 5.0, 60.0])
    assert line_cylinder_intersect(p1, p2, center, 1.0, 0.0, 120.0)


def test_cylinder_z_miss():
    p1 = np.array([0.0, 0.0, 0.0])
    p2 = np.array([10.0, 10.0, 10.0])
    center = np.array([5.0, 5.0, 60.0])
    # xy projects to circle but z range is 0..10, cylinder z is 0..120 — actually
    # this DOES intersect. Use disjoint z instead.
    assert not line_cylinder_intersect(
        np.array([0.0, 0.0, 200.0]),
        np.array([10.0, 10.0, 210.0]),
        center,
        1.0,
        0.0,
        120.0,
    )
