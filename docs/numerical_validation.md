# Numerical Validation

v0.2 focuses on making the benchmark numerically checkable before adding more integrations.

The validation suite covers:

- SVD rigid transform recovery from known point correspondences.
- Identity alignment with near-zero pose error.
- Small SE(3) perturbation recovery with point-to-point ICP.
- Rotation and translation error metrics against known ground truth.
- Fixed-seed randomized clean ICP regressions.
- Failure handling for empty or too-small point clouds.
- Degeneracy classification for sparse, planar, line-like, and full 3D geometry.

Randomized tests use fixed seeds and report seed, scenario, method, and failure reason when a regression fails. This keeps failures reproducible.

The benchmark also records initial and final pose error, improvement ratio, RMSE, fitness, runtime, iterations, failure reason, target covariance eigenvalue ratios, condition number, and geometry class.
