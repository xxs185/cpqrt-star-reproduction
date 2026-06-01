# CLAUDE.md

Guide for AI coding sessions in this project.

## Project overview

**Language:** Python 3.10+
**Domain:** Robotics path planning / sampling-based motion planning
**Goal:** Reproduce CP-QRRT* algorithm from Wang et al. (Sensors 2025, 25(5):1490)

This project implements 6 RRT-family algorithms (RRT, RRT*, QRRT*, PSO-QRRT*, C-QRRT*, CP-QRRT*)
and benchmarks them on 3 test maps (Map1/Map2/Map3) against the paper's Table 2/3 results.

## Running

```bash
cd code
pip install -r requirements.txt
pytest tests/ -v

# Single run
python -m experiments.run_map --map map1 --algo cp_qrrt_star --trials 1

# Batch experiments
python -m experiments.run_simulation1 --trials 10 --output results/table2.csv
python -m experiments.run_simulation2 --trials 10 --output results/table3.csv

# Generate plots
python -m experiments.plot_paths --map map1 --algo cp_qrrt_star
python -m experiments.plot_paper_comparison
python -m experiments.plot_figure10_comparison

# Generate report
python -m scripts.gen_2d_report
```

## Code layout

```
code/src/
  core/        Node, Tree (cKDTree-backed)
  geometry/    Steer, collision primitives, constraint module
  maps/        Map1 (walls+diagonal+circles), Map2 (walls+9 circles), Map3 (3D walls+cylinder)
  sampling/    PSO sampler
  algorithms/  RRT → RRT* → QRRT* → PSO-QRRT* → C-QRRT* → CP-QRRT*
code/tests/         pytest unit tests
code/experiments/   batch runners and plotting
code/results/       CSV tables, figures, per_trial.jsonl
```

## Key reproduction parameters

| Parameter | 2D | 3D | Source |
|-----------|-----|-----|--------|
| delta (step) | 20.0 | 5.0 | Map scale |
| radius | 50.0 | 15.0 | Fixed r |
| tol | 20.0 | 8.0 | Goal tolerance |
| k_max | 5000 (2000 for PSO) | 5000 (2000 for PSO) | Iterations |
| p_bias | 0.1-0.15 | 0.2 | Goal bias |
| depth | 2 | 2 | Paper §5.2 |
| phi_max | 33.53° | 33.53° | Paper Table 1 |
| PSO s/n_iter | 10/10 | 10/10 | Reduced for runtime |
| PSO w/c1/c2 | 0.7/1.5/1.5 | 0.7/1.5/1.5 | Shi & Eberhart 1998 |
| PSO omega1/omega2/P | 1.0/1000.0/1000.0 | same | Fitness weights |
| p_pso | 0.2-0.5 | 0.1 | PSO sampling probability |

## Map definitions

- **Map1** (800×650): Two horizontal walls with gaps + one diagonal wall + 4 circular obstacles
- **Map2** (800×650): Same walls as Map1 + 9 circular obstacles
- **Map3** (100×100×120, 3D): Two full-height wall planes + one vertical cylinder

## Known deviations from paper

1. Map3 obstacle positions are eyeball-estimated from Figure 10(c) — paper never gave coordinates
2. PSO uses reduced particles/iterations (10/10 vs suggested 20/20) for runtime
3. PSO mixes with uniform sampling (p_pso < 1.0) — paper likely used PSO every iteration
4. Fixed neighborhood radius instead of Karaman 2011 dynamic formula

## Testing conventions

- Run `pytest tests/ -v` before committing
- Tests import from `src.*` (run from `code/` directory)
- Seed-based reproducibility via `np.random.default_rng(seed)`

## Important files

- `reproduction_plan.md` — Full reproduction plan (Chinese)
- `technical_report.md` — Paper digest and key formulas (Chinese)
- `notes/` — Deep-dive notes on RRT*, Quick-RRT*, PSO
- `code/results/2d_results.md` — Latest run results vs paper
- `code/results/per_trial.jsonl` — Raw per-trial data
