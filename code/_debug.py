"""Debug script to check planner success on Map2."""
from src.maps import Map2
from src.algorithms import PSOQRRTStar, CQRRTStar, CPQRRTStar
from experiments.run_map import build_params

m = Map2()

print("=== PSO-QRRT* (no constraint) ===")
params = build_params(PSOQRRTStar, is_3d=False)
params["seed"] = 0
print("k_max:", params["k_max"], "p_pso:", params.get("p_pso"))
r = PSOQRRTStar(**params).run(m)
print(f"success={r['success']}  len={r['path_length']}  time={r['elapsed_s']:.2f}s  nodes={r['n_nodes']}")

print()
print("=== C-QRRT* (constraint, no PSO) ===")
params2 = build_params(CQRRTStar, is_3d=False)
params2["seed"] = 0
r2 = CQRRTStar(**params2).run(m)
print(f"success={r2['success']}  len={r2['path_length']}  time={r2['elapsed_s']:.2f}s  nodes={r2['n_nodes']}")

print()
print("=== CP-QRRT* (PSO + constraint) ===")
params3 = build_params(CPQRRTStar, is_3d=False)
params3["seed"] = 0
print("k_max:", params3["k_max"], "p_pso:", params3.get("p_pso"))
r3 = CPQRRTStar(**params3).run(m)
print(f"success={r3['success']}  len={r3['path_length']}  time={r3['elapsed_s']:.2f}s  nodes={r3['n_nodes']}")
