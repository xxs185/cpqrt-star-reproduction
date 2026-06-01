"""Shared trial aggregation for simulation runners."""
from __future__ import annotations

import numpy as np


def summarize_results(results: list[dict], requested_trials: int) -> dict:
    successes = [r for r in results if r["success"]]
    failures = requested_trials - len(successes)
    lens = [r["path_length"] for r in successes]
    success_times = [r["elapsed_s"] for r in successes]
    all_times = [r["elapsed_s"] for r in results]
    defls = [
        r["max_deflection_deg"]
        for r in successes
        if r["max_deflection_deg"] is not None
    ]

    return {
        "requested_trials": requested_trials,
        "trials": len(successes),
        "successes": len(successes),
        "failures": failures,
        "success_rate": len(successes) / requested_trials if requested_trials else 0.0,
        "path_length_mean": float(np.mean(lens)) if lens else None,
        "path_length_std": float(np.std(lens)) if lens else None,
        "time_mean": float(np.mean(success_times)) if success_times else None,
        "time_std": float(np.std(success_times)) if success_times else None,
        "time_mean_all": float(np.mean(all_times)) if all_times else None,
        "deflection_mean": float(np.mean(defls)) if defls else None,
        "deflection_max": float(np.max(defls)) if defls else None,
    }
