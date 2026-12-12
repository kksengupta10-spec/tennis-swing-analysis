"""Compare labeled, full-effort swings using a peak instead of a step in acceleration."""

import argparse
import csv
from pathlib import Path

import numpy as np

from analyze_vibration import inventory, measure, time_series, write_csv
from compact_export import racket_range

CONDITIONS = ("no_band", "band", "gel")
BANDS = ("20_40", "40_100", "100_200")


def check_swing(row, files):
    for board in ("arm", "racket"):
        if len(files.get(board, {})) != 1:
            return board + " missing or duplicated"

    racket, samples, _ = next(iter(files["racket"].values()))
    arm, arm_samples, _ = next(iter(files["arm"].values()))
    average, _ = racket_range(racket, samples)
    row["racket_mean_g"] = average
    if average is None:
        return "check racket recording"
    if not 6.3 <= average <= 6.8:
        return "outside mean acceleration range"
    if arm["recording_quality_flags"] or racket["recording_quality_flags"]:
        return "review recording flags"

    t, xyz, flags = time_series(racket, samples, "racket")["racket"]
    first_second = (t >= 0) & (t <= 1)
    if np.any(flags[first_second]):
        return "review racket samples"
    magnitude = np.linalg.norm(xyz[first_second], axis=1)
    peak_time = t[first_second][np.argmax(magnitude)]
    row["peak_ms"] = peak_time * 1000
    row["peak_g"] = magnitude.max()

    elbow = time_series(arm, arm_samples, "arm").get("elbow")
    if elbow is None:
        return "missing elbow data"
    for name, series, meta in [
        ("racket", (t, xyz, flags), racket),
        ("elbow", elbow, arm),
    ]:
        result, _ = measure(*series, peak_time, meta["nominal_rate_hz"])
        if result["status"] != "usable":
            return name + " " + result["status"]
        for band in BANDS:
            row[f"{name}_{band}_g"] = result[f"post_psd_{band}_rms_g"]
    return "included"


def summarize(rows):
    summary = []
    for band in BANDS:
        baseline = None
        for condition in CONDITIONS:
            values = [
                r[f"elbow_{band}_g"]
                for r in rows
                if r["status"] == "included" and r["condition"] == condition
            ]
            mean = np.mean(values) if values else None
            if condition == "no_band":
                baseline = mean
            change = 100 * (mean / baseline - 1) if baseline and values else None
            summary.append(
                dict(
                    band_hz=band,
                    condition=condition,
                    n=len(values),
                    mean_g=mean,
                    sample_sd_g=np.std(values, ddof=1) if len(values) > 1 else None,
                    change_percent=change,
                )
            )
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    folder = parser.parse_args().folder
    groups, _ = inventory(folder, session_mode=True)
    if not groups:
        parser.error("No physical radio recordings found")
    labels = folder / "trials.csv"
    if not labels.exists():
        write_csv(
            labels,
            [
                dict(session_id=s, swing_id=i, condition="", effort="")
                for _, s, i in sorted(groups)
            ],
        )
        print(
            "Fill in",
            labels,
            "using no_band/band/gel and mark full efforts as full. Then rerun.",
        )
        return
    rows = []
    seen = set()
    with labels.open(newline="", encoding="utf-8-sig") as file:
        for row in csv.DictReader(file):
            key = ("session", int(row["session_id"]), int(row["swing_id"]))
            if key in seen or key not in groups:
                parser.error(f"Duplicate or unknown trial {key}")
            seen.add(key)
            if row["condition"] not in CONDITIONS or row["effort"] != "full":
                row["status"] = "unlabeled or not full effort"
            else:
                row["status"] = check_swing(row, groups[key])
            rows.append(row)
    if seen != set(groups):
        parser.error(
            "Missing labels. Add a row for each swing, leaving unknown conditions blank."
        )
    write_csv(folder / "peak_review.csv", rows)
    write_csv(folder / "band_summary.csv", summarize(rows))
    print("Check peak_review.csv for exclusions before interpreting band_summary.csv.")


if __name__ == "__main__":
    main()
