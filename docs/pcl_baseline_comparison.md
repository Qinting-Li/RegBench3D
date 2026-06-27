# PCL Baseline Comparison

v0.3 keeps PCL baseline comparison optional. The project must build and run without this mode.

Configure with baseline support:

```powershell
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE=F:/vcpkg/scripts/buildsystems/vcpkg.cmake -DENABLE_PCL_BASELINE=ON
cmake --build build --config Release
```

Run the baseline config:

```powershell
build\Release\run_benchmark.exe --config configs\pcl_baseline.yaml --output results\baseline_comparison.csv
```

The current baseline protocol uses the same synthetic pair and output schema as the project methods. Baseline rows are isolated in `baseline_comparison.csv` so they do not affect the primary benchmark unless explicitly requested.

Interpretation rules:

- Use PCL baselines as sanity checks, not as absolute ground truth.
- Compare final error, RMSE, fitness, and runtime on simple clean pairs first.
- Do not treat baseline disagreement on degenerate, low-overlap, or symmetric scenes as a single-method bug without inspecting correspondences and condition number.
- Keep baseline failures non-fatal in normal CI unless the build is explicitly configured to require baseline parity.