"""Regression tests for experiment correctness."""
import numpy as np

from src.algorithms.base import PlannerBase
from src.core.node import Node
from src.maps import Map1
from src.maps.base import Map


class _SingleNearGoalPlanner(PlannerBase):
    def _extend(self, map_: Map):
        parent = self.tree.root
        pos = np.array([9.0, 0.0])
        return self.tree.add(pos, parent=parent, cost=9.0)


def test_random_free_point_can_sample_non_visible_free_space():
    m = Map1()
    rng = np.random.default_rng(2)
    samples = np.array([m.random_free_point(rng) for _ in range(200)])

    assert any(
        m.is_point_free(sample) and not m.is_collision_free(m.start, sample)
        for sample in samples
    )


def test_successful_path_is_extended_to_goal_for_metrics():
    class LineMap(Map):
        def __init__(self):
            super().__init__(
                dim=2,
                bounds=[(0.0, 10.0), (0.0, 1.0)],
                start=np.array([0.0, 0.0]),
                goal=np.array([10.0, 0.0]),
            )

        def is_collision_free(self, p1, p2):
            return self.is_in_bounds(p1) and self.is_in_bounds(p2)

    result = _SingleNearGoalPlanner(delta=1.0, tol=2.0, k_max=1).run(LineMap())

    assert result["success"]
    assert np.allclose(result["path"][-1], np.array([10.0, 0.0]))
    assert result["path_length"] == 10.0


def test_trial_summary_reports_failures_instead_of_hiding_them():
    from experiments.simulation_stats import summarize_results

    rows = [
        {"success": True, "path_length": 10.0, "elapsed_s": 1.0, "max_deflection_deg": 20.0},
        {"success": False, "path_length": None, "elapsed_s": 5.0, "max_deflection_deg": None},
    ]

    summary = summarize_results(rows, requested_trials=2)

    assert summary["requested_trials"] == 2
    assert summary["successes"] == 1
    assert summary["failures"] == 1
    assert summary["success_rate"] == 0.5
    assert summary["time_mean_all"] == 3.0
