# Real Data Pair Protocol

v0.3 adds a YAML protocol for pairwise registration outside the synthetic case generator. A pair defines source and target clouds, plus optional ground truth and optional initial transform.

```yaml
experiment: real_pairs
output_csv: results/real_pairs.csv
methods: [point_to_point_icp, point_to_plane_icp, gicp, ndt]
pairs:
  - name: warehouse_scan_0001_0002
    source: ../data/warehouse/0001.pcd
    target: ../data/warehouse/0002.pcd
    ground_truth: ../data/warehouse/0001_to_0002_gt.txt
    initial_transform: ../data/warehouse/0001_to_0002_initial.txt
```

Paths are resolved relative to the YAML file unless they are absolute. Transform files are plain 4x4 matrices in row-major text form.

If `ground_truth` is omitted, the benchmark still reports RMSE, fitness, runtime, iterations, convergence status, failure reason, and degeneracy diagnostics. Rotation and translation error fields are left as NaN because there is no reference pose.

Supported cloud formats:

- KITTI `.bin` with float32 x, y, z, intensity records
- ASCII `.pcd`
- ASCII `.ply`
- simple `.xyz`, `.txt`, or `.csv` with x y z rows

Interpret failures by separating registration failure from data protocol failure. A missing file or invalid transform is a protocol failure and stops the run. A method that reaches `max_iterations`, finds too few correspondences, or rejects RGB-free input is reported per row through `failure_reason`.