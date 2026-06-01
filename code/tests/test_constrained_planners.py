"""Regression tests for constrained planners."""

from src.algorithms import CPQRRTStar
from src.maps import Map2, Map3
from experiments.run_map import build_params


def test_cp_qrrt_star_map3_respects_deflection_limit():
    m = Map3()
    params = build_params(CPQRRTStar, is_3d=True)
    params["seed"] = 0

    result = CPQRRTStar(**params).run(m)

    assert result["success"]
    assert result["max_deflection_deg"] <= 33.53 + 1e-9


def test_cp_qrrt_star_map2_respects_deflection_limit():
    m = Map2()
    params = build_params(CPQRRTStar, is_3d=False)
    params["seed"] = 0

    result = CPQRRTStar(**params).run(m)

    assert result["success"]
    assert result["max_deflection_deg"] <= 33.53 + 1e-9
