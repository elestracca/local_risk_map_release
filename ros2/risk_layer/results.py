import argparse
from itertools import combinations
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.stats import fisher_exact


def parse_args():
    parser = argparse.ArgumentParser(
        description="Generate a LaTeX table from one or more result CSV files."
    )
    parser.add_argument(
        "csv_files",
        nargs="+",
        help="One or more CSV files to compare.",
    )
    parser.add_argument(
        "--labels",
        nargs="+",
        help="Optional column labels, one for each CSV file.",
    )
    parser.add_argument(
        "--significance",
        action="store_true",
        help="Also print pairwise significance tests "
             "(Fisher's exact on binary outcomes, Mann-Whitney U on times).",
    )
    parser.add_argument(
        "--baseline",
        default=None,
        help="If set, only compare each method against this label "
             "(instead of all pairs).",
    )
    parser.add_argument(
        "--alpha",
        type=float,
        default=0.05,
        help="Significance threshold for the * marker (default 0.05).",
    )
    return parser.parse_args()


goal_cols = ["Goal X", "Goal Y", "Goal Yaw"]
time_col = "Time (s)"
status_col = "Status"
collisions_col = "Collisions"
aborts_col = "Aborts"
area_violations_col = "AreaViolations"


def compute_goal_stats(df, goal_order_ids):
    df = df.copy()
    df["goal_id"] = df[goal_cols].astype(str).agg("_".join, axis=1)
    df[collisions_col] = pd.to_numeric(df[collisions_col], errors="coerce")
    df[aborts_col] = pd.to_numeric(df[aborts_col], errors="coerce")
    df[area_violations_col] = pd.to_numeric(df[area_violations_col], errors="coerce")

    grouped = df.groupby(goal_cols, sort=False)

    rows = []
    for gid in goal_order_ids:
        gx, gy, gyaw = map(float, gid.split("_"))
        gkey = (gx, gy, gyaw)

        if gkey not in grouped.groups:
            rows.append({
                "goal_id": gid,
                "Goal": np.nan,
                "collisions": np.nan,
                "aborts": np.nan,
                "area_violations": np.nan,
                "success_rate": np.nan,
                "success_rate_unc": np.nan,
                "mean_time": np.nan,
                "time_unc": np.nan,
            })
            continue

        gdf = grouped.get_group(gkey)

        n_total = len(gdf)
        success_df = gdf[gdf[status_col] == "SUCCESS"]
        n_success = len(success_df)
        n_collisions = (gdf[collisions_col] > 0).sum()
        n_aborts = (gdf[aborts_col] > 0).sum()
        n_area_violations = (gdf[area_violations_col] > 0).sum()

        success_rate = n_success / n_total if n_total > 0 else np.nan
        success_rate_std = (
            np.sqrt(success_rate * (1 - success_rate) / n_total)
            if n_total > 0
            else np.nan
        )

        if n_success > 0:
            mean_time = success_df[time_col].mean()
            std_time = success_df[time_col].std(ddof=1)
            sem_time = std_time / np.sqrt(n_success) if n_success > 0 else np.nan
        else:
            mean_time = np.nan
            sem_time = np.nan

        rows.append({
            "goal_id": gid,
            "Goal": np.nan,
            "collisions": n_collisions,
            "aborts": n_aborts,
            "area_violations": n_area_violations,
            "success_rate": success_rate,
            "success_rate_unc": success_rate_std,
            "mean_time": mean_time,
            "time_unc": sem_time,
        })

    return pd.DataFrame(rows)


def fmt_rate(x):
    return "-" if pd.isna(x) else f"{x:.2f}"


def fmt_count(x):
    return "-" if pd.isna(x) else f"{int(x)}"


def fmt_time(mu, unc):
    if pd.isna(mu) or pd.isna(unc):
        return "-"
    return f"{mu:.2f} $\\pm$ {unc:.2f}"


def default_labels(csv_files):
    return [Path(csv_file).stem for csv_file in csv_files]


def build_table(csv_files, labels):
    dataframes = [pd.read_csv(csv_file) for csv_file in csv_files]

    reference_df = dataframes[0].copy()
    reference_df["goal_id"] = reference_df[goal_cols].astype(str).agg("_".join, axis=1)
    goal_order = reference_df["goal_id"].drop_duplicates().tolist()
 
    out = pd.DataFrame()
    out[("", "Goal")] = range(1, len(goal_order) + 1)

    for label, df in zip(labels, dataframes):
        stats = compute_goal_stats(df, goal_order)
        out[(label, "collisions")] = stats["collisions"].map(fmt_count)
        out[(label, "aborts")] = stats["aborts"].map(fmt_count)
        # out[(label, "area violations")] = stats["area_violations"].map(fmt_count)
        out[(label, "success rate")] = stats["success_rate"].map(fmt_rate)
        out[(label, "time")] = [
            fmt_time(mean_time, unc)
            for mean_time, unc in zip(stats["mean_time"], stats["time_unc"])
        ]

    out.columns = pd.MultiIndex.from_tuples(out.columns)
    column_format = "l" + "ccccc" * len(labels)

    return out.to_latex(
        index=False,
        escape=False,
        multicolumn=True,
        multicolumn_format="c",
        column_format=column_format,
    )


def binary_outcomes(df):
    """Return dict outcome_name -> np.ndarray of 0/1 per run."""
    coll = pd.to_numeric(df[collisions_col], errors="coerce").fillna(0) > 0
    abrt = pd.to_numeric(df[aborts_col], errors="coerce").fillna(0) > 0
    area = pd.to_numeric(df[area_violations_col], errors="coerce").fillna(0) > 0
    return {
        "collisions":      coll.astype(int).to_numpy(),
        "aborts":          abrt.astype(int).to_numpy(),
        "area_violations": area.astype(int).to_numpy(),
    }


def fisher_compare(a, b):
    """Two-sided Fisher's exact test on binary samples a, b.

    Returns (rate_a, rate_b, rate_diff, odds_ratio, p_value).
    """
    k_a, n_a = int(a.sum()), len(a)
    k_b, n_b = int(b.sum()), len(b)
    table = [[k_a, n_a - k_a], [k_b, n_b - k_b]]
    if n_a == 0 or n_b == 0:
        return (np.nan, np.nan, np.nan, np.nan, np.nan)
    odds, p = fisher_exact(table, alternative="two-sided")
    rate_a = k_a / n_a
    rate_b = k_b / n_b
    return (rate_a, rate_b, rate_a - rate_b, odds, p)


def star(p, alpha):
    if pd.isna(p):
        return " "
    if p < 0.001:
        return "***"
    if p < 0.01:
        return "**"
    if p < alpha:
        return "*"
    return "ns"


def fmt_p(p):
    if pd.isna(p):
        return "n/a"
    if p < 0.001:
        return "<0.001"
    return f"{p:.3f}"


def print_significance(csv_files, labels, baseline, alpha):
    data = {}
    for label, csv_file in zip(labels, csv_files):
        df = pd.read_csv(csv_file)
        data[label] = {
            "binary": binary_outcomes(df),
            "n":      len(df),
        }

    if baseline is not None and baseline not in data:
        raise SystemExit(f"--baseline '{baseline}' not in labels {list(data)}")

    pairs = []
    if baseline is not None:
        for label in labels:
            if label != baseline:
                pairs.append((baseline, label))
    else:
        pairs = list(combinations(labels, 2))

    print(f"\n=== Significance tests (pooled across all goals) ===")
    print(f"two-sided Fisher's exact test on per-run binary outcomes")
    print(f"alpha = {alpha}   "
          f"(* p<{alpha},  ** p<0.01,  *** p<0.001,  ns: not significant)\n")

    header = f"{'comparison':<32}  {'metric':<18}  " \
             f"{'A':>10}  {'B':>10}  {'A-B':>10}  {'p':>8}  sig"
    print(header)
    print("-" * len(header))

    for a_lbl, b_lbl in pairs:
        a = data[a_lbl]
        b = data[b_lbl]
        comp = f"{a_lbl} (n={a['n']}) vs {b_lbl} (n={b['n']})"

        for metric in ("collisions", "aborts", "area_violations"):
            ra, rb, diff, _, p = fisher_compare(a["binary"][metric],
                                                b["binary"][metric])
            print(f"{comp:<32}  {metric:<18}  "
                  f"{ra:>10.3f}  {rb:>10.3f}  {diff:>+10.3f}  "
                  f"{fmt_p(p):>8}  {star(p, alpha)}")
        print()


def main():
    args = parse_args()
    labels = args.labels or default_labels(args.csv_files)

    if len(labels) != len(args.csv_files):
        raise SystemExit(
            f"Expected {len(args.csv_files)} labels, received {len(labels)}."
        )

    latex = build_table(args.csv_files, labels)
    print("\n=== Tabella LaTeX ===\n")
    print(latex)

    if args.significance:
        if len(args.csv_files) < 2:
            print("\n(--significance ignored: need at least 2 CSVs to compare)")
        else:
            print_significance(args.csv_files, labels,
                               baseline=args.baseline, alpha=args.alpha)


if __name__ == "__main__":
    main()
