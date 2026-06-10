#!/usr/bin/env python3
"""Aggregate a perf_monitor.py CSV into per-node summary statistics.

For each node (detected from `<label>_cpu`/`<label>_rss_mb`/`<label>_n` triplets)
prints mean / p50 / p95 / max CPU and mean / max RSS, plus mean rate for any
`*_hz` columns from --topic-hz. By default ignores samples taken before the
process was discovered (n == 0) and a configurable warmup window.

Usage:
  python3 analyze_perf.py perf_cluttered_high.csv
  python3 analyze_perf.py perf_cluttered_high.csv --warmup 30 --out summary.csv
"""

import argparse
import sys
from pathlib import Path

import pandas as pd


def find_node_labels(columns):
    cpu_cols = [c for c in columns if c.endswith("_cpu") and c != "sys_cpu_pct"]
    return [c[:-4] for c in cpu_cols]


def find_hz_labels(columns):
    return [c[:-3] for c in columns if c.endswith("_hz")]


def summarize(df, warmup, alive_only):
    if "t_mono" in df.columns and warmup > 0:
        df = df[df["t_mono"] >= warmup].copy()
    if df.empty:
        sys.exit("no rows remain after warmup filter")

    labels = find_node_labels(df.columns)
    rows = []
    for label in labels:
        cpu = df[f"{label}_cpu"]
        rss = df[f"{label}_rss_mb"]
        n   = df[f"{label}_n"] if f"{label}_n" in df.columns else None

        if alive_only and n is not None:
            alive = n > 0
            cpu = cpu[alive]
            rss = rss[alive]
            n_samples = int(alive.sum())
        else:
            n_samples = len(cpu)

        if n_samples == 0:
            rows.append({
                "node": label, "n_samples": 0,
                "cpu_mean": float("nan"), "cpu_p50": float("nan"),
                "cpu_p95": float("nan"), "cpu_max": float("nan"),
                "rss_mean_mb": float("nan"), "rss_max_mb": float("nan"),
            })
            continue

        rows.append({
            "node": label,
            "n_samples": n_samples,
            "cpu_mean":  round(cpu.mean(),         2),
            "cpu_p50":   round(cpu.quantile(0.50), 2),
            "cpu_p95":   round(cpu.quantile(0.95), 2),
            "cpu_max":   round(cpu.max(),          2),
            "rss_mean_mb": round(rss.mean(),       2),
            "rss_max_mb":  round(rss.max(),        2),
        })

    summary = pd.DataFrame(rows).sort_values("cpu_mean", ascending=False,
                                             na_position="last")

    hz_labels = find_hz_labels(df.columns)
    hz_rows = []
    for label in hz_labels:
        col = df[f"{label}_hz"].dropna()
        col = col[col > 0]
        if col.empty:
            hz_rows.append({"topic": label, "mean_hz": float("nan"),
                            "min_hz": float("nan"), "max_hz": float("nan")})
        else:
            hz_rows.append({
                "topic": label,
                "mean_hz": round(col.mean(), 2),
                "min_hz":  round(col.min(),  2),
                "max_hz":  round(col.max(),  2),
            })
    hz_summary = pd.DataFrame(hz_rows) if hz_rows else None

    sys_summary = None
    if "sys_cpu_pct" in df.columns:
        sys_summary = pd.DataFrame([{
            "sys_cpu_mean_pct": round(df["sys_cpu_pct"].mean(), 2),
            "sys_cpu_max_pct":  round(df["sys_cpu_pct"].max(),  2),
            "sys_mem_mean_pct": round(df["sys_mem_pct"].mean(), 2),
            "sys_mem_max_pct":  round(df["sys_mem_pct"].max(),  2),
        }])

    return summary, hz_summary, sys_summary


def main():
    parser = argparse.ArgumentParser(
        description="Summarize a perf_monitor.py CSV.")
    parser.add_argument("csv", type=Path, help="Input CSV from perf_monitor.py")
    parser.add_argument("--warmup", type=float, default=10.0,
                        help="Seconds to drop from the start (default 10)")
    parser.add_argument("--all-samples", action="store_true",
                        help="Include samples where the process was not yet "
                             "discovered (n=0). Default: skip them.")
    parser.add_argument("--out", type=Path, default=None,
                        help="Optional path to write the per-node summary as CSV")
    args = parser.parse_args()

    df = pd.read_csv(args.csv, comment="#")
    duration = df["t_mono"].max() - df["t_mono"].min() if "t_mono" in df else float("nan")
    print(f"# input: {args.csv}  rows={len(df)}  duration={duration:.1f}s")
    print(f"# warmup dropped: {args.warmup:.1f}s   "
          f"alive_only={not args.all_samples}")

    summary, hz_summary, sys_summary = summarize(
        df, warmup=args.warmup, alive_only=not args.all_samples)

    if sys_summary is not None:
        print("\n== system ==")
        print(sys_summary.to_string(index=False))

    print("\n== per-node ==")
    print(summary.to_string(index=False))

    if hz_summary is not None and not hz_summary.empty:
        print("\n== topic rates ==")
        print(hz_summary.to_string(index=False))

    if args.out:
        summary.to_csv(args.out, index=False)
        print(f"\n# wrote {args.out}")


if __name__ == "__main__":
    main()
