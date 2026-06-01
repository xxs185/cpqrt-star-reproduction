"""Regression tests for maps reconstructed from paper Figure 10."""
import numpy as np

from src.maps import Map1, Map2, Map3


def test_map1_walls_match_figure10_gaps():
    m = Map1()

    assert not m.is_collision_free(np.array([500.0, 640.0]), np.array([500.0, 650.0]))
    assert m.is_collision_free(np.array([200.0, 640.0]), np.array([200.0, 650.0]))

    assert not m.is_collision_free(np.array([400.0, 40.0]), np.array([400.0, 50.0]))
    assert m.is_collision_free(np.array([600.0, 40.0]), np.array([600.0, 50.0]))


def test_map1_circle_obstacles_match_figure10():
    m = Map1()

    circles = sorted(m.circles)
    expected = sorted(
        [
            (205.0, 253.0, 76.0),
            (306.0, 482.0, 22.0),
            (535.0, 247.0, 25.0),
            (629.0, 483.0, 66.0),
        ]
    )

    for got, want in zip(circles, expected):
        assert np.allclose(got, want, atol=5.0)


def test_map2_has_all_nine_figure10_circles():
    m = Map2()

    assert len(m.circles) == 9
    assert any(np.allclose(c, (212.0, 210.0, 108.0), atol=6.0) for c in m.circles)
    assert any(np.allclose(c, (564.0, 520.0, 78.0), atol=6.0) for c in m.circles)
    assert any(np.allclose(c, (656.0, 272.0, 59.0), atol=6.0) for c in m.circles)


def test_map3_uses_two_full_height_wall_planes():
    m = Map3()

    assert len(m.wall_boxes) == 2
    for box_min, box_max in m.wall_boxes:
        assert box_min[2] == 0.0
        assert box_max[2] == 120.0
        assert box_max[2] - box_min[2] == 120.0
