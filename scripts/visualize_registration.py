#!/usr/bin/env python3
"""Visualize source, target, initial alignment, and final alignment with Open3D."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
import open3d as o3d


def read_transform(path: str | None) -> np.ndarray:
    if not path:
        return np.eye(4)
    return np.loadtxt(path).reshape(4, 4)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("source")
    parser.add_argument("target")
    parser.add_argument("--initial", default=None)
    parser.add_argument("--final", default=None)
    args = parser.parse_args()

    source = o3d.io.read_point_cloud(args.source)
    target = o3d.io.read_point_cloud(args.target)
    initial = o3d.geometry.PointCloud(source).transform(read_transform(args.initial))
    final = o3d.geometry.PointCloud(source).transform(read_transform(args.final))

    source.paint_uniform_color([0.9, 0.2, 0.2])
    target.paint_uniform_color([0.2, 0.7, 0.9])
    initial.paint_uniform_color([0.9, 0.7, 0.2])
    final.paint_uniform_color([0.2, 0.9, 0.35])

    o3d.visualization.draw_geometries(
        [target, initial, final],
        window_name=f"Registration: {Path(args.source).name} -> {Path(args.target).name}",
    )


if __name__ == "__main__":
    main()

