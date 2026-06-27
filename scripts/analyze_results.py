#!/usr/bin/env python3
"""Summarize benchmark CSV files and generate plots."""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import pandas as pd


def success_column(df: pd.DataFrame) -> pd.Series:
    if "success" in df.columns:
        return df["success"].astype(str).str.lower().isin(["1", "true", "yes"])
    return df["converged"].astype(str).str.lower().isin(["1", "true", "yes"])


def metric_columns(df: pd.DataFrame) -> tuple[str, str]:
    rot_col = "final_rotation_error_deg" if "final_rotation_error_deg" in df.columns else "rotation_error_deg"
    trans_col = "final_translation_error_m" if "final_translation_error_m" in df.columns else "translation_error_m"
    return rot_col, trans_col


def write_standard_summaries(df: pd.DataFrame, out_dir: Path) -> None:
    rot_col, trans_col = metric_columns(df)
    group_scenario = "scenario" if "scenario" in df.columns else "pair"

    method_summary = (
        df.groupby("method")
        .agg(
            success_rate=("success_bool", "mean"),
            median_rotation_error_deg=(rot_col, "median"),
            median_translation_error_m=(trans_col, "median"),
            median_runtime_ms=("runtime_ms", "median"),
            failure_count=("success_bool", lambda s: int((~s).sum())),
            median_degeneracy_score=("degeneracy_score", "median"),
        )
        .sort_values("success_rate", ascending=False)
    )
    method_summary.to_csv(out_dir / "method_summary.csv")

    scenario_summary = (
        df.groupby(group_scenario)
        .agg(
            success_rate=("success_bool", "mean"),
            median_rotation_error_deg=(rot_col, "median"),
            median_translation_error_m=(trans_col, "median"),
            median_runtime_ms=("runtime_ms", "median"),
            failure_count=("success_bool", lambda s: int((~s).sum())),
            median_condition_number=("condition_number", "median") if "condition_number" in df.columns else ("degeneracy_score", "median"),
        )
        .sort_values("success_rate")
    )
    scenario_summary.to_csv(out_dir / "scenario_summary.csv")

    failure_cols = [c for c in ["method", group_scenario, "failure_reason"] if c in df.columns]
    failure_summary = (
        df.loc[~df["success_bool"]]
        .groupby(failure_cols, dropna=False)
        .size()
        .reset_index(name="count")
        .sort_values(failure_cols)
    )
    failure_summary.to_csv(out_dir / "failure_summary.csv", index=False)
    keep = [c for c in [group_scenario, "pair", "method", "failure_reason"] if c in df.columns]
    df.loc[~df["success_bool"], keep].to_csv(out_dir / "failures.csv", index=False)

    print(method_summary)

    for metric in [rot_col, trans_col, "runtime_ms", "degeneracy_score"]:
        if metric not in df.columns:
            continue
        pivot = df.pivot_table(index=group_scenario, columns="method", values=metric, aggfunc="median")
        ax = pivot.plot(kind="bar", figsize=(12, 5))
        ax.set_title(metric)
        ax.set_ylabel(metric)
        ax.grid(axis="y", alpha=0.3)
        plt.tight_layout()
        plt.savefig(out_dir / f"{metric}.png", dpi=180)
        plt.close()


def plot_success(summary: pd.DataFrame, x: str, out: Path, title: str) -> None:
    if summary.empty:
        return
    pivot = summary.pivot_table(index=x, columns="method", values="success_rate", aggfunc="mean")
    ax = pivot.plot(marker="o", figsize=(8, 5))
    ax.set_ylim(-0.05, 1.05)
    ax.set_title(title)
    ax.set_ylabel("success_rate")
    ax.grid(alpha=0.3)
    plt.tight_layout()
    plt.savefig(out, dpi=180)
    plt.close()


def write_sweep_summaries(df: pd.DataFrame, out_dir: Path) -> None:
    if "sweep_type" not in df.columns:
        return
    rot_col, trans_col = metric_columns(df)

    basin = df[df["sweep_type"].astype(str) == "initial_pose"].copy()
    if not basin.empty:
        basin["initial_error_index"] = basin["rotation_perturbation_deg"].fillna(0.0) + basin["translation_perturbation_m"].fillna(0.0)
        summary = (
            basin.groupby(["method", "rotation_perturbation_deg", "translation_perturbation_m"])
            .agg(
                success_rate=("success_bool", "mean"),
                median_rotation_error_deg=(rot_col, "median"),
                median_translation_error_m=(trans_col, "median"),
                median_runtime_ms=("runtime_ms", "median"),
            )
            .reset_index()
        )
        summary.to_csv(out_dir / "convergence_basin.csv", index=False)
        plot_success(summary.assign(initial_error_index=summary["rotation_perturbation_deg"] + summary["translation_perturbation_m"]),
                     "initial_error_index", out_dir / "success_vs_initial_error.png", "Success rate versus initial error")

    overlap = df[df["sweep_type"].astype(str) == "overlap"]
    if not overlap.empty:
        summary = (
            overlap.groupby(["method", "overlap_ratio"])
            .agg(
                success_rate=("success_bool", "mean"),
                median_rotation_error_deg=(rot_col, "median"),
                median_translation_error_m=(trans_col, "median"),
                median_runtime_ms=("runtime_ms", "median"),
            )
            .reset_index()
        )
        summary.to_csv(out_dir / "overlap_sweep.csv", index=False)
        plot_success(summary, "overlap_ratio", out_dir / "success_vs_overlap_ratio.png", "Success rate versus overlap")

    robust = df[df["sweep_type"].astype(str) == "noise_outlier"]
    if not robust.empty:
        summary = (
            robust.groupby(["method", "noise_sigma", "outlier_ratio", "structured_outlier"])
            .agg(
                success_rate=("success_bool", "mean"),
                median_rotation_error_deg=(rot_col, "median"),
                median_translation_error_m=(trans_col, "median"),
                median_runtime_ms=("runtime_ms", "median"),
            )
            .reset_index()
        )
        summary.to_csv(out_dir / "noise_outlier_sweep.csv", index=False)
        plot_success(summary.groupby(["method", "noise_sigma"], as_index=False)["success_rate"].mean(),
                     "noise_sigma", out_dir / "success_vs_noise_sigma.png", "Success rate versus noise")
        plot_success(summary.groupby(["method", "outlier_ratio"], as_index=False)["success_rate"].mean(),
                     "outlier_ratio", out_dir / "success_vs_outlier_ratio.png", "Success rate versus outliers")

    baseline = df[df["sweep_type"].astype(str) == "pcl_baseline"]
    if not baseline.empty:
        baseline.to_csv(out_dir / "baseline_comparison.csv", index=False)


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
    df["success_bool"] = success_column(df)
    write_standard_summaries(df, out_dir)
    write_sweep_summaries(df, out_dir)


if __name__ == "__main__":
    main()