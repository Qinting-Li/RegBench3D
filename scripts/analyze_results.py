#!/usr/bin/env python3
"""Summarize benchmark CSV files and generate publication-style plots."""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import pandas as pd


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("csv", nargs="?", default=None)
    parser.add_argument("--input", dest="input_csv", default=None)
    parser.add_argument("--output", default=None)
    parser.add_argument("--out", default=None)
    args = parser.parse_args()

    csv_path = Path(args.input_csv or args.csv or "results/benchmark.csv")
    out_dir = Path(args.output or args.out or "results/analysis")
    out_dir.mkdir(parents=True, exist_ok=True)

    df = pd.read_csv(csv_path)
    summary = (
        df.groupby("method")
        .agg(
            success_rate=("converged", "mean"),
            median_rotation_error_deg=("rotation_error_deg", "median"),
            median_translation_error_m=("translation_error_m", "median"),
            median_runtime_ms=("runtime_ms", "median"),
            median_degeneracy_score=("degeneracy_score", "median"),
        )
        .sort_values("success_rate", ascending=False)
    )
    summary.to_csv(out_dir / "method_summary.csv")
    print(summary)

    for metric in ["rotation_error_deg", "translation_error_m", "runtime_ms", "degeneracy_score"]:
        pivot = df.pivot_table(index="scenario", columns="method", values=metric, aggfunc="median")
        ax = pivot.plot(kind="bar", figsize=(12, 5))
        ax.set_title(metric)
        ax.set_ylabel(metric)
        ax.grid(axis="y", alpha=0.3)
        plt.tight_layout()
        plt.savefig(out_dir / f"{metric}.png", dpi=180)
        plt.close()

    failures = df.loc[~df["converged"].astype(bool), ["scenario", "method", "failure_reason"]]
    failures.to_csv(out_dir / "failures.csv", index=False)


if __name__ == "__main__":
    main()

