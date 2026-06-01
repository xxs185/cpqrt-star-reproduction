# CP-QRRT* Reproduction

Python implementation of the CP-QRRT* algorithm and 5 baseline RRT-family planners
for hyper-redundant manipulator path planning. See `../technical_report.md`
and `../reproduction_plan.md` for the full plan.

## Quick start

```bash
# install
pip install -r requirements.txt

# run unit tests
pytest tests/ -v

# single trial
python -m experiments.run_map --map map1 --algo cp_qrrt_star --trials 1

# batch
python -m experiments.run_simulation1 --output results/table2.csv
python -m experiments.run_simulation2 --output results/table3.csv
```

## Layout

```
src/
  core/        Node, Tree (cKDTree-backed)
  geometry/    Steer, collision primitives
  maps/        Map1, Map2, Map3
  sampling/    uniform + PSO samplers
  algorithms/  RRT, RRT*, QRRT*, PSO-QRRT*, C-QRRT*, CP-QRRT*
tests/         unit tests
experiments/   batch runners
results/       tables, figures, raw JSON
```

## Defaults

See `reproduction_plan.md` Appendix B for full parameter table.
