# Failure Cases

Common failure modes:

- `not_enough_correspondences`: overlap or correspondence threshold is too small.
- `linear_solve_failed`: Hessian became singular or numerically unstable.
- `empty_voxel_model`: NDT voxel size is too small for the target density.
- `rgb_required`: colored ICP was requested on non-RGB point clouds.
- `max_iterations`: optimization did not satisfy convergence thresholds.

Degenerate environments such as flat floors, long corridors, and symmetric
industrial structures can produce low RMSE with wrong yaw or translation. Inspect
both pose error and degeneracy score before calling a registration successful.

