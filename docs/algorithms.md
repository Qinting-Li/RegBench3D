# Algorithms

## Point-to-Point ICP

Point-to-point ICP uses nearest-neighbor correspondences and estimates the rigid
increment with SVD. It is fast and stable on well-conditioned geometry, but it is
sensitive to outliers, poor initialization, and low overlap.

## Point-to-Plane ICP

Point-to-plane ICP estimates target normals, linearizes the signed point-to-plane
distance, and solves a 6-DoF least-squares system. A Huber-style weight reduces
the influence of large residuals.

## Generalized ICP

GICP models local geometry with covariance matrices and minimizes a probabilistic
plane-to-plane residual. Small covariance eigenvalues are regularized to avoid
singular systems on planar, sparse, or repeated structures.

## NDT

NDT builds Gaussian distributions in target voxels and optimizes source points
against the occupied voxel distributions. Voxel size controls the basin of
convergence and the amount of geometric detail.

## Colored ICP

Colored ICP combines geometric and RGB residuals. It is only valid when both
clouds provide color. This benchmark treats missing RGB as an explicit failure
condition instead of silently falling back to geometry-only ICP.

