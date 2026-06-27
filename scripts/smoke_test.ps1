param(
    [string]$VcpkgRoot = "F:\vcpkg",
    [string]$BuildDir = "build",
    [string]$TempDir = "F:\tmp",
    [switch]$RunRealDataTests
)

$ErrorActionPreference = "Stop"

function Run-Step {
    param([string]$Name, [scriptblock]$Command)
    Write-Host "==> $Name"
    & $Command
    if ($LASTEXITCODE -ne 0) {
        throw "$Name failed with exit code $LASTEXITCODE"
    }
}

$ProjectRoot = Resolve-Path (Join-Path $PSScriptRoot "..")
Set-Location $ProjectRoot
New-Item -ItemType Directory -Force $TempDir | Out-Null
$env:TEMP = $TempDir
$env:TMP = $TempDir

$Toolchain = Join-Path $VcpkgRoot "scripts\buildsystems\vcpkg.cmake"
if (!(Test-Path $Toolchain)) {
    throw "vcpkg toolchain not found: $Toolchain"
}

$RunBenchmark = Join-Path $BuildDir "Release\run_benchmark.exe"
$GenerateSynthetic = Join-Path $BuildDir "Release\generate_synthetic_cases.exe"

Run-Step "vcpkg install" { & (Join-Path $VcpkgRoot "vcpkg.exe") install --triplet x64-windows }
Run-Step "configure" { cmake -S . -B $BuildDir -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE=$Toolchain }
Run-Step "build" { cmake --build $BuildDir --config Release -j 8 }
Run-Step "ctest" { ctest --test-dir $BuildDir -C Release --output-on-failure }
Run-Step "generate synthetic data" { & $GenerateSynthetic --config configs\benchmark.yaml --output data\synthetic }
Run-Step "run synthetic benchmark" { & $RunBenchmark --config configs\benchmark.yaml --data data\synthetic --output results\benchmark.csv }
Run-Step "run initial pose sweep" { & $RunBenchmark --config configs\initial_pose_sweep.yaml --output results\convergence_basin_raw.csv }
Run-Step "run overlap sweep" { & $RunBenchmark --config configs\overlap_sweep.yaml --output results\overlap_sweep_raw.csv }
Run-Step "run noise outlier sweep" { & $RunBenchmark --config configs\noise_outlier_sweep.yaml --output results\noise_outlier_sweep_raw.csv }

if ($RunRealDataTests) {
    $SampleSource = Join-Path $ProjectRoot "data\synthetic\clean\source.pcd"
    $SampleTarget = Join-Path $ProjectRoot "data\synthetic\clean\target.pcd"
    if ((Test-Path $SampleSource) -and (Test-Path $SampleTarget)) {
        Run-Step "run real pair protocol example" { & $RunBenchmark --config configs\real_pair_example.yaml --output results\real_pairs.csv }
    } else {
        throw "real-data tests requested, but sample pair files are missing"
    }
}

$Python = Join-Path ".venv" "Scripts\python.exe"
if (!(Test-Path $Python)) {
    Run-Step "create python venv" { python -m venv .venv }
    Run-Step "install python deps" { & $Python -m pip install numpy pandas matplotlib open3d pyyaml }
}
Run-Step "analyze benchmark" { & $Python scripts\analyze_results.py --input results\benchmark.csv --output results\analysis }
Run-Step "analyze initial pose sweep" { & $Python scripts\analyze_results.py --input results\convergence_basin_raw.csv --output results\analysis }
Run-Step "analyze overlap sweep" { & $Python scripts\analyze_results.py --input results\overlap_sweep_raw.csv --output results\analysis }
Run-Step "analyze noise outlier sweep" { & $Python scripts\analyze_results.py --input results\noise_outlier_sweep_raw.csv --output results\analysis }
Run-Step "restore benchmark summaries" { & $Python scripts\analyze_results.py --input results\benchmark.csv --output results\analysis }

Write-Host "Smoke test completed."