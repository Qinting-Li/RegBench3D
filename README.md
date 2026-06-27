# Robust ICP-NDT Registration Lab

A modular C++/Python toolkit for benchmarking robust 3D point cloud registration under realistic and degenerate robotics conditions.

The project focuses on SLAM front-end registration, LiDAR map alignment, UAV/UGV localization, 3D reconstruction, and registration failure analysis.

## Project Scope

This repository provides:

* Synthetic point cloud registration benchmarks
* Real point cloud pair evaluation protocols
* KITTI `.bin`, ASCII `.pcd`, ASCII `.ply`, `.xyz`, `.txt`, and `.csv` loading
* Initial-pose convergence-basin evaluation
* Partial-overlap robustness evaluation
* Noise and outlier robustness evaluation
* Degeneracy-aware registration diagnostics
* CSV/JSON benchmark outputs
* Python-based analysis and visualization tools

The following components are outside the current scope:

* ROS2 integration
* CUDA acceleration
* FAST-LIO integration
* Full SLAM system integration

## Supported Registration Methods

| Method             | Description                                                                |
| ------------------ | -------------------------------------------------------------------------- |
| Point-to-point ICP | Nearest-neighbor correspondences with SVD-based rigid transform estimation |
| Point-to-plane ICP | Normal estimation with Huber robust weighting                              |
| Generalized ICP    | Local covariance models with ill-conditioned covariance handling           |
| NDT                | Voxel Gaussian registration with configurable voxel size                   |
| Colored ICP        | Joint geometric and RGB residuals                                          |
| CUDA backend hooks | Extension hooks for future acceleration                                    |

## Repository Layout

```text
.
├── configs/              # Benchmark and method configuration files
├── data/                 # Synthetic or external point cloud data
├── docs/                 # Validation notes and protocol documentation
├── include/              # Public C++ headers
├── results/              # Benchmark outputs and analysis artifacts
├── scripts/              # Python analysis, visualization, and helper scripts
├── src/
│   ├── apps/             # Command-line applications
│   └── registration/     # Core registration implementations
├── tests/                # Unit tests
├── CMakeLists.txt
└── vcpkg.json
```

## Dependencies

The project is tested on Windows with:

* Visual Studio Build Tools
* CMake
* vcpkg
* Python 3

C++ dependencies are managed through the `vcpkg.json` manifest:

* Eigen3
* yaml-cpp
* PCL
* GTest

Python scripts require:

* numpy
* pandas
* matplotlib
* open3d
* pyyaml

## Windows Setup

If the Windows user path contains non-ASCII characters, set `TEMP` and `TMP` to an ASCII-only path before running vcpkg or CMake.

```powershell
New-Item -ItemType Directory -Force F:\tmp
```

```powershell
set TEMP=F:\tmp
```

```powershell
set TMP=F:\tmp
```

Install vcpkg:

```powershell
git clone https://github.com/microsoft/vcpkg.git F:\vcpkg
```

```powershell
F:\vcpkg\bootstrap-vcpkg.bat
```

## Build

```powershell
cd F:\Robust-ICP-NDT-Registration-Lab
```

```powershell
F:\vcpkg\vcpkg.exe install --triplet x64-windows
```

```powershell
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE=F:/vcpkg/scripts/buildsystems/vcpkg.cmake
```

```powershell
cmake --build build --config Release -j 8
```

```powershell
ctest --test-dir build -C Release --output-on-failure
```

## Smoke Test

Run the Windows smoke test:

```powershell
cd F:\Robust-ICP-NDT-Registration-Lab
```

```powershell
.\scripts\smoke_test.ps1 -VcpkgRoot F:\vcpkg
```

The smoke test performs the following checks:

1. CMake configuration
2. C++ build
3. Unit tests
4. Synthetic data generation
5. Benchmark execution
6. Sweep execution
7. Analysis summary generation

To include real-pair tests when sample files are available:

```powershell
.\scripts\smoke_test.ps1 -VcpkgRoot F:\vcpkg -RunRealDataTests
```

## Synthetic Benchmark

Create a Python environment:

```powershell
python -m venv .venv
```

```powershell
.\.venv\Scripts\python.exe -m pip install numpy pandas matplotlib open3d pyyaml
```

Generate synthetic cases:

```powershell
build\Release\generate_synthetic_cases.exe --config configs\benchmark.yaml --output data\synthetic
```

Run the benchmark:

```powershell
build\Release\run_benchmark.exe --config configs\benchmark.yaml --data data\synthetic --output results\benchmark.csv
```

Analyze the results:

```powershell
.\.venv\Scripts\python.exe scripts\analyze_results.py --input results\benchmark.csv --output results\analysis
```

## Single-Pair Registration

```powershell
build\Release\run_registration.exe point_to_plane_icp data\synthetic\clean\source.pcd data\synthetic\clean\target.pcd configs\icp.yaml data\synthetic\clean\ground_truth.txt
```

## Visualization

```powershell
.\.venv\Scripts\python.exe scripts\visualize_registration.py data\synthetic\clean\source.pcd data\synthetic\clean\target.pcd
```

## Real Point Cloud Pair Evaluation

Run a YAML-defined real point cloud pair:

```powershell
build\Release\run_benchmark.exe --config configs\real_pair_example.yaml --output results\real_pairs.csv
```

Ground truth is optional. If ground truth is unavailable, pose-error fields are reported as `NaN`. Other fields, including RMSE, fitness, runtime, iteration count, success flag, and failure reason, are still reported.

## Robustness Sweeps

Initial-pose convergence basin:

```powershell
build\Release\run_benchmark.exe --config configs\initial_pose_sweep.yaml --output results\convergence_basin_raw.csv
```

Partial-overlap robustness:

```powershell
build\Release\run_benchmark.exe --config configs\overlap_sweep.yaml --output results\overlap_sweep_raw.csv
```

Noise and outlier robustness:

```powershell
build\Release\run_benchmark.exe --config configs\noise_outlier_sweep.yaml --output results\noise_outlier_sweep_raw.csv
```

Generate analysis summaries:

```powershell
.\.venv\Scripts\python.exe scripts\analyze_results.py --input results\convergence_basin_raw.csv --output results\analysis
```

```powershell
.\.venv\Scripts\python.exe scripts\analyze_results.py --input results\overlap_sweep_raw.csv --output results\analysis
```

```powershell
.\.venv\Scripts\python.exe scripts\analyze_results.py --input results\noise_outlier_sweep_raw.csv --output results\analysis
```

Expected outputs include:

* `convergence_basin.csv`
* `overlap_sweep.csv`
* `noise_outlier_sweep.csv`
* Success-rate plots under `results/analysis/`

## Benchmark Scenarios

The default synthetic benchmark covers:

* Clean rigid transformation
* Gaussian noise
* Outliers
* Partial overlap
* Low-overlap registration
* Planar degeneracy
* Corridor or tunnel-like degeneracy
* Symmetric structure ambiguity
* Large initial pose error
* Sparse point cloud
* RGB-assisted registration

Each scenario contains:

* `source.pcd`
* `target.pcd`
* `ground_truth.txt`

Benchmark outputs are saved in CSV and JSON formats.

## Metrics

The benchmark reports:

* Rotation error in degrees
* Translation error in meters
* RMSE
* Fitness or inlier ratio
* Number of iterations
* Runtime in milliseconds
* Convergence success flag
* Failure reason
* Degeneracy score from Hessian or covariance condition number

RMSE should not be interpreted alone. In planar scenes, corridors, repeated structures, and symmetric scenes, a low residual can still correspond to an incorrect or weakly constrained pose.

## Supported Data Formats

The built-in loader supports:

* ASCII `.pcd`
* ASCII `.ply`
* KITTI-style `.bin`
* `.xyz`
* `.txt`
* `.csv`

Open3D-compatible formats can be inspected or converted with the Python helper scripts.

## Known Failure Cases

| Case                 | Failure Mode                                 |
| -------------------- | -------------------------------------------- |
| Low overlap          | Plausible but incorrect local minima         |
| Planar scenes        | Weak translation constraint along the plane  |
| Corridors            | Weak motion constraint along the tunnel axis |
| Symmetric structures | Alignment to the wrong repeated element      |
| NDT                  | Sensitivity to voxel size and point density  |
| Colored ICP          | Requires calibrated RGB point clouds         |

## Extension Points

The core `RegistrationMethod` interface contains:

* Source cloud
* Target cloud
* Initial pose estimate
* Result metadata

This design supports future integration with:

* ROS2 components
* LiDAR-inertial front-ends
* FAST-LIO-style pipelines
* CUDA nearest-neighbor search
* CUDA residual and Jacobian evaluation
* External registration baselines

## Documentation

Additional protocol and validation notes are provided in:

* `docs/numerical_validation.md`
* `docs/benchmark_interpretation.md`
* `docs/windows_vcpkg_notes.md`
* `docs/real_data_protocol.md`
* `docs/kitti_format.md`
* `docs/convergence_basin.md`
* `docs/pcl_baseline_comparison.md`

## License

See `LICENSE`.
