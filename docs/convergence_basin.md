# Convergence Basin Evaluation

The convergence basin sweep measures how far an initial pose can be from the correct answer before a method becomes unreliable.

`configs/initial_pose_sweep.yaml` controls the sweep:

```yaml
experiment: initial_pose_sweep
rotation_degrees: [0, 5, 10, 20, 45]
translation_meters: [0, 0.1, 0.5, 1.0, 2.0]
```

For each rotation and translation perturbation, the benchmark runs each method and writes raw rows to `results/convergence_basin_raw.csv`. The analysis script then writes `results/analysis/convergence_basin.csv` with success rate, median final rotation error, median final translation error, and median runtime.

Expected interpretation:

- Low initial error should favor all ICP variants on clean data.
- Larger initial error should reduce ICP success because nearest-neighbor correspondences become wrong.
- NDT can be more tolerant when voxel size matches scene scale, but coarse voxels can hide local detail.
- Degenerate geometry can appear successful by RMSE while still drifting along weakly constrained directions. Check condition number and geometry class before trusting low RMSE.

A failure at large initial error is not automatically a bug. It is evidence about the basin of convergence for that method and parameter set.