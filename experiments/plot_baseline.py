"""Draw the three baseline water-level comparisons for one experiment date."""

import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


DATA_DIR = Path(__file__).resolve().parent
METHODS = {"1": "Threshold", "2": "Early start", "3": "Predictive"}
COLORS = {"1": "#3366a9", "2": "#d78227", "3": "#1b8a77"}
SCENARIOS = ["S1: constant supply, 40%", "S2: constant supply, 60%", "S3: supply surge"]


def plot(date, output_path):
    with (DATA_DIR / "runs.csv").open(encoding="utf-8", newline="") as stream:
        runs = [row for row in csv.DictReader(stream)
                if row["date"] == date and row["stage"] == "baseline"]

    fig, axes = plt.subplots(3, 1, figsize=(9, 8), sharex=True, sharey=True,
                             constrained_layout=True)
    for index, ax in enumerate(axes):
        scenario = str(index + 1)
        group = sorted((r for r in runs if r["scenario"] == scenario),
                       key=lambda r: r["method"])
        if [r["method"] for r in group] != list(METHODS):
            raise ValueError(f"Expected one baseline run per method for S{scenario}")
        for run in group:
            times, levels = [], []
            with (DATA_DIR / "trials" / f"{run['uid']}.csv").open(
                encoding="utf-8", newline=""
            ) as stream:
                for row in csv.DictReader(stream):
                    time = float(row["time_s"])
                    if time >= 0 and row["phase"] != "PREPARE":
                        times.append(time)
                        levels.append(float(row["level_est_cm"]))
            method = run["method"]
            ax.plot(times, levels, label=METHODS[method], color=COLORS[method],
                    linewidth=1.45)
        limit = float(group[0]["risk_threshold_cm"])
        ax.axhline(limit, color="#ae4b42", linestyle="--", linewidth=1,
                   label=f"Risk level ({limit:g} cm)")
        ax.set_title(SCENARIOS[index], loc="left")
        ax.set_ylabel("Water level (cm)")
        ax.grid(axis="y", alpha=0.25)
    axes[0].legend(loc="best", ncol=2, fontsize=8)
    axes[-1].set_xlabel("Time since trial start (s)")
    fig.suptitle(f"Baseline drainage control: {date}")
    fig.savefig(output_path, dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--date", choices=["11-05", "11-29"], default="11-29")
    parser.add_argument("--output", type=Path, default=Path("baseline.png"))
    args = parser.parse_args()
    plot(args.date, args.output)
