# Benchmark Protocol

Each scenario contains `source.pcd`, `target.pcd`, and `ground_truth.txt`.
Methods start from identity unless a caller supplies a different initial pose.

Reported metrics:

- rotation error in degrees
- translation error in meters
- RMSE
- fitness / inlier ratio
- number of iterations
- runtime in milliseconds
- convergence success flag
- failure reason
- degeneracy score from Hessian or covariance condition number

Scenarios cover clean rigid transforms, Gaussian noise, outliers, partial and
low overlap, planar degeneracy, corridor degeneracy, symmetric ambiguity, large
initial pose error, sparse clouds, and RGB-assisted registration.

