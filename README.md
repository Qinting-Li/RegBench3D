# Robust ICP NDT Registration Lab

Status: v0.3 extends the verified synthetic benchmark to real point cloud pair protocols, KITTI/PCD/PLY loading, convergence-basin sweeps, overlap sweeps, and noise/outlier robustness sweeps. ROS2, CUDA, FAST-LIO, and large system integration remain intentionally deferred.

Modular C++/Python toolkit for benchmarking robust 3D point cloud registration
under realistic and degenerate robotics conditions. The focus is SLAM front-end
registration, LiDAR map alignment, UAV/UGV localization, 3D reconstruction, and
failure analysis.

## Supported Algorithms

- Point-to-point ICP with nearest-neighbor correspondences and SVD transform estimation
- Point-to-plane ICP with normal estimation and Huber robust weighting
- Generalized ICP with local covariance models and ill-conditioned covariance handling
- NDT registration with configurable voxel Gaussian models
- Colored ICP with combined geometric and RGB residuals
- Optional CUDA backend hooks for future nearest-neighbor and residual acceleration

## Repository Layout

The C++ core lives in `include/` and `src/registration/`. Command-line tools live
in `src/apps/`. Python is used for plotting, Open3D visualization, and external
dataset helpers.

## Dependencies

Windows is tested with Visual Studio Build Tools, CMake, and vcpkg. The project
uses a vcpkg manifest (`vcpkg.json`) for:

- Eigen3
- yaml-cpp
- PCL
- GTest

If your Windows user path contains non-ASCII characters, set `TEMP` and `TMP` to
an ASCII path before running vcpkg or CMake. This avoids MSVC `c1.dll` failures
observed during vcpkg try-compile checks.

```powershell
New-Item -ItemType Directory -Force F:\tmp
set TEMP=F:\tmp
set TMP=F:\tmp
```

Install vcpkg on `F:`:

```powershell
git clone https://github.com/microsoft/vcpkg.git F:\vcpkg
F:\vcpkg\bootstrap-vcpkg.bat
```

## Build

```powershell
cd F:\Robust-ICP-NDT-Registration-Lab
F:\vcpkg\vcpkg.exe install --triplet x64-windows
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE=F:/vcpkg/scripts/buildsystems/vcpkg.cmake
cmake --build build --config Release -j 8
ctest --test-dir build -C Release --output-on-failure
```

## Smoke Test

Run the verified Windows pipeline end to end:

```powershell
cd F:\Robust-ICP-NDT-Registration-Lab
.\scripts\smoke_test.ps1 -VcpkgRoot F:\vcpkg
``` 

The smoke test configures, builds, runs unit tests, generates synthetic data, runs the benchmark, runs lightweight v0.3 sweeps, and creates analysis summaries. It fails on the first broken step. Add `-RunRealDataTests` to run the real-pair protocol example when sample pair files exist.

## Complete Synthetic Example

No external dataset is required.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install numpy pandas matplotlib open3d pyyaml
build\Release\generate_synthetic_cases.exe --config configs\benchmark.yaml --output data\synthetic
build\Release\run_benchmark.exe --config configs\benchmark.yaml --data data\synthetic --output results\benchmark.csv
.\.venv\Scripts\python.exe scripts\analyze_results.py --input results\benchmark.csv --output results\analysis
```

Run one method on one pair:

```powershell
build\Release\run_registration.exe point_to_plane_icp `
  data\synthetic\clean\source.pcd `
  data\synthetic\clean\target.pcd `
  configs\icp.yaml `
  data\synthetic\clean\ground_truth.txt
```

Visualize with Open3D:

```powershell
.\.venv\Scripts\python.exe scripts\visualize_registration.py `
  data\synthetic\clean\source.pcd `
  data\synthetic\clean\target.pcd
```

## v0.3 Real Data and Sweep Examples

Run a YAML-defined pair. Ground truth is optional; without it, pose-error fields are NaN but RMSE, fitness, runtime, iterations, success, and failure reason are still reported.

```powershell
build\Release\run_benchmark.exe --config configs\real_pair_example.yaml --output results\real_pairs.csv
```

Run convergence, overlap, and robustness sweeps:

```powershell
build\Release\run_benchmark.exe --config configs\initial_pose_sweep.yaml --output results\convergence_basin_raw.csv
build\Release\run_benchmark.exe --config configs\overlap_sweep.yaml --output results\overlap_sweep_raw.csv
build\Release\run_benchmark.exe --config configs\noise_outlier_sweep.yaml --output results\noise_outlier_sweep_raw.csv
```

Generate v0.3 summaries and plots:

```powershell
.\.venv\Scripts\python.exe scripts\analyze_results.py --input results\convergence_basin_raw.csv --output results\analysis
.\.venv\Scripts\python.exe scripts\analyze_results.py --input results\overlap_sweep_raw.csv --output results\analysis
.\.venv\Scripts\python.exe scripts\analyze_results.py --input results\noise_outlier_sweep_raw.csv --output results\analysis
```

Expected outputs include `convergence_basin.csv`, `overlap_sweep.csv`, `noise_outlier_sweep.csv`, and the corresponding success-rate plots under `results/analysis`.
## Benchmark Protocol

The default benchmark evaluates:

- clean rigid transformation
- Gaussian noise
- outliers
- partial overlap
- low-overlap registration
- planar degeneracy
- corridor / tunnel-like degeneracy
- symmetric structure ambiguity
- large initial pose error
- sparse point cloud
- RGB-assisted registration

Each scenario stores `source.pcd`, `target.pcd`, and `ground_truth.txt`.
Benchmark outputs are saved to both CSV and JSON.

## Metrics

- rotation error in degrees
- translation error in meters
- RMSE
- fitness / inlier ratio
- number of iterations
- runtime in milliseconds
- convergence success rate
- failure reason
- degeneracy score from Hessian or covariance condition number

Interpret results by checking pose error and degeneracy score together. Low RMSE
alone is not sufficient in corridors, planes, repeated racks, or symmetric
industrial structures.

## Known Failure Cases

- Low overlap can produce plausible local minima.
- Planar scenes leave translation along the plane weakly constrained.
- Corridors often underconstrain motion along the tunnel axis.
- Symmetric structures can align to the wrong repeated element.
- NDT is sensitive to voxel size relative to point density.
- Colored ICP requires calibrated RGB point clouds and should not be used as a
  fallback when color is missing.

## Dataset Support

The built-in loader supports ASCII PCD, ASCII PLY, KITTI-style `.bin`, `.xyz`,
`.txt`, and `.csv`. Open3D-compatible formats can be inspected and converted via
the Python scripts.

## Extending Toward ROS2 and SLAM

The `RegistrationMethod` interface is intentionally small: source cloud, target
cloud, initial guess, and result metadata. This makes it straightforward to wrap
the algorithms as ROS2 components, plug them into FAST-LIO or LiDAR-inertial
front-ends, or replace the nearest-neighbor and residual loops with CUDA kernels.



## Validation Docs

- docs/numerical_validation.md
- docs/benchmark_interpretation.md
- docs/windows_vcpkg_notes.md
- docs/real_data_protocol.md
- docs/kitti_format.md
- docs/convergence_basin.md
- docs/pcl_baseline_comparison.md
