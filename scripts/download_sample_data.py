#!/usr/bin/env python3
"""External dataset staging helper.

The benchmark is runnable from synthetic data only. This script records the
expected extension point for KITTI, PCD, PLY, and Open3D-compatible datasets.
"""

from pathlib import Path


def main() -> None:
    data_dir = Path("data/external")
    data_dir.mkdir(parents=True, exist_ok=True)
    print("External dataset download is intentionally opt-in.")
    print("Place KITTI .bin, PCD, PLY, or Open3D-readable files under:", data_dir)


if __name__ == "__main__":
    main()

