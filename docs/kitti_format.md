# KITTI Point Cloud Format

KITTI Velodyne scans are stored as binary float32 tuples:

```text
x y z intensity
```

Each point uses four little-endian 32-bit floats. The loader reads all complete 16-byte records, stores x/y/z as the point position, and preserves intensity in `PointXYZRGBN::intensity` with `has_intensity = true`.

Example usage:

```powershell
build\Release\run_registration.exe point_to_point_icp data\kitti\000000.bin data\kitti\000001.bin configs\icp.yaml
```

KITTI scans do not include normals, colors, timestamps, calibration, or poses in the `.bin` file itself. Ground truth and initial guesses should be supplied through the real-pair YAML protocol as 4x4 transform text files.

Large raw LiDAR scans can contain moving objects, ground dominance, and low overlap. For fair registration evaluation, record the initial transform source, the frame spacing, and whether dynamic objects were filtered.