# Benchmark Interpretation

A registration benchmark should be judged by pose error, convergence status, failure reason, and scene degeneracy together. Low RMSE alone can be misleading in repeated or underconstrained geometry.

## Expected Patterns

- Clean rigid transformation: ICP, GICP, and NDT should usually converge.
- Gaussian noise: point-to-plane ICP and GICP should generally be more stable than point-to-point ICP.
- Outliers: robust point-to-plane updates should reduce the impact of large residuals.
- Partial overlap: fitness and success rate should drop as overlap decreases.
- Low overlap: failures or wrong local minima are expected.
- Planar degeneracy: covariance condition number should be high and geometry should be classified as planar or ill-conditioned.
- Corridor degeneracy: drift along weakly constrained axes is plausible.
- Symmetric ambiguity: a method can converge with low residual to the wrong repeated structure.
- Large initial pose error: local methods can fail because nearest-neighbor correspondences are wrong.
- RGB-assisted case: colored ICP should only run when RGB is present; non-RGB cases should report `rgb_required`.

## Reading Summary Files

- `method_summary.csv` compares methods across all configured scenarios.
- `scenario_summary.csv` identifies difficult scenarios and degenerate geometry.
- `failure_summary.csv` groups failures by method, scenario, and failure reason.

Treat convergence as credible only when final pose error, improvement ratio, and degeneracy diagnostics agree.
