"""Recalculate peak water level, time above the threshold and pump starts."""

import csv
import math
from pathlib import Path


DATA_DIR = Path(__file__).resolve().parent
MAX_INTERVAL_S = 0.3  # The original audit excludes gaps longer than 0.3 seconds.


def above_threshold_time(start_level, end_level, seconds, threshold):
    """Time strictly above threshold between adjacent samples (linear crossing)."""
    if not (math.isfinite(start_level) and math.isfinite(end_level)):
        return 0.0
    low, high = sorted((start_level, end_level))
    if high <= threshold:
        return 0.0
    if low >= threshold:
        return seconds
    return seconds * (high - threshold) / (high - low)


def summarize_trial(path, threshold):
    peak = -math.inf
    above_seconds = 0.0
    starts = 0
    pump_was_on = False
    previous_time = None
    previous_level = math.nan
    with path.open(encoding="utf-8", newline="") as stream:
        for row in csv.DictReader(stream):
            time = float(row["time_s"])
            if time < 0 or row["phase"] == "PREPARE":
                continue  # Preparation uses a separate, negative time axis.
            level = float(row["level_est_cm"])
            pump_on = int(row["pwm_A"]) > 0

            if pump_on and not pump_was_on:
                starts += 1
            if math.isfinite(level):
                peak = max(peak, level)
            if previous_time is not None:
                elapsed = time - previous_time
                if elapsed <= 0:
                    raise ValueError(f"Non-increasing trial time in {path.name}")
                if elapsed <= MAX_INTERVAL_S:
                    above_seconds += above_threshold_time(
                        previous_level, level, elapsed, threshold
                    )
            previous_time, previous_level = time, level
            pump_was_on = pump_on

    if not math.isfinite(peak):
        raise ValueError(f"No valid water levels after trial start in {path.name}")
    return peak, above_seconds, starts


def main():
    print(f"{'trial':44} {'peak_cm':>8} {'above_s':>9} {'starts':>7}")
    with (DATA_DIR / "runs.csv").open(encoding="utf-8", newline="") as stream:
        for run in csv.DictReader(stream):
            uid = run["uid"]
            path = DATA_DIR / "trials" / f"{uid}.csv"
            peak, above, starts = summarize_trial(path, float(run["risk_threshold_cm"]))
            print(f"{uid:44} {peak:8.3f} {above:9.1f} {starts:7d}")


if __name__ == "__main__":
    main()
