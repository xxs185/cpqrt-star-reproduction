# AGENTS.md

Guide for AI coding sessions in this project.

## What this is

Reproduction of the CP-QRRT* constrained path planning algorithm from Wang et al.
(*Sensors* 2025, 25(5):1490). Six RRT-family planners implemented in Python against
three test maps, targeting L2 reproduction fidelity (path length ±10%, time ±20%).

## Quick commands

```bash
cd code
pip install -r requirements.txt
pytest tests/ -v
python -m experiments.run_map --map map1 --algo cp_qrrt_star --trials 10
python -m experiments.run_simulation1 --output results/table2.csv
```

## Code structure

```
code/src/
  core/        Node (position/cost/parent/children), Tree (cKDTree-backed)
  geometry/    steer(), collision primitives, apply_constraint()/Constraint module
  maps/        Map1, Map2 (2D), Map3 (3D)
  sampling/    ParticleSwarmOptimizer (Shi & Eberhart 1998 LDIW)
  algorithms/  base.PlannerBase → RRT → RRTStar → QRRTStar → PSOQRRTStar → (CQRRTStar, CPQRRTStar)
code/tests/    pytest, import from src.*
code/experiments/  run_map, run_simulation1/2, plot_*
code/results/      output CSV, figures, per_trial.jsonl
```

## Key invariants

- All algorithms inherit from `PlannerBase` with `run(map_) -> dict`
- `Tree` uses `scipy.spatial.cKDTree` for Nearest/Near queries
- `ConstraintTreeMixin` is mixed into CQRRTStar and CPQRRTStar via multiple inheritance
- Map obstacles are measured from paper Figure 10; Map3 positions are eyeball estimates
- Random seeds are chainable: `seed + trial` for reproducibility
- PSO uses `p_pso < 1.0` — not every sample goes through PSO (runtime tradeoff)

## Testing

- Run from `code/` directory: `pytest tests/ -v`
- All 28 tests must pass before committing
- `src/__init__.py` is not empty (contains package docstring)

## Don't

- Don't add new dependencies without updating requirements.txt
- Don't change Map obstacle coordinates without updating tests
- Don't modify CLAUDE.md without also updating AGENTS.md
- Don't leave `__pycache__/` committed (see .gitignore)
