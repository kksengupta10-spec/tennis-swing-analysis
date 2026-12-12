"""Folder names, labels and plots for the original November trials."""

from collections import Counter, defaultdict
import csv
import json
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

SENSORS = ("racket", "wrist", "elbow")
NOV15 = "sleeve_band_taps_2026-11-15"
NOV30 = "swing_followup_2026-11-30"
PILOT_ROOTS = {
    NOV30: (".", None),
    "impact_check_2026-11-25": (".", "nov25_condition_trial_metrics.csv"),
    "speed_swings_2026-11-23": (".", "trial_metrics.csv"),
    "lab_full_swings_2026-11-23": (".", "trial_metrics.csv"),
    "full_swing_transitions_2026-11-23": ("analysis_data", "trial_metrics.csv"),
    "half_swings_speed_2026-11-22": (".", "speed_trial_metrics.csv"),
    "swing_recovery_2026-11-22": (".", "half_swing_trial_metrics.csv"),
}
VOLLEY_FOLDERS = {"automatic_volley_01", "sleeve_only_remaining_nine", "band_only_ten"}


def pilot_batch(path):
    parts = path.parts
    if len(parts) < 4 or parts[0] != "outputs":
        return None
    dataset = parts[1]
    if dataset == NOV15 and parts[2] in VOLLEY_FOLDERS:
        return f"{dataset}/{parts[2]}"
    if dataset in PILOT_ROOTS:
        subdirectory, _ = PILOT_ROOTS[dataset]
        role_path = parts[2:-1]
        expected = () if subdirectory == "." else (subdirectory,)
        if role_path[:-1] == expected and role_path[-1:] in (
            ("arm",),
            ("racket",),
            ("sleeve",),
        ):
            return dataset
    return None


def load_labels(root, groups):
    labels = {}
    manifest = root / "outputs" / NOV15 / "condition_trial_manifest.json"
    if manifest.exists():
        data = json.loads(manifest.read_text())
        for section, note in (
            ("confirmed_trials", "confirmed volley"),
            (
                "pending_confirmation_trials",
                "documented sleeve; individual contact pending",
            ),
        ):
            for row in data[section]:
                labels[
                    (f"{NOV15}/{row['folder']}", row["session_id"], row["swing_id"])
                ] = ("Sleeve only", "", note, str(manifest.relative_to(root)))
    comparison = root / "outputs" / NOV15 / "analysis/trial_metrics.csv"
    if comparison.exists():
        with comparison.open() as handle:
            for row in csv.DictReader(handle):
                if row["condition"] == "Band, no insert":
                    labels[
                        (
                            f"{NOV15}/band_only_ten",
                            int(row["session_id"]),
                            int(row["swing_id"]),
                        )
                    ] = (
                        "Band only",
                        "",
                        "documented band volley",
                        str(comparison.relative_to(root)),
                    )
    sessions = defaultdict(set)
    for (batch, session, _), roles in groups.items():
        if len(roles.get("racket", {})) == 1:
            sessions[batch].add(session)
    for batch, (folder, filename) in PILOT_ROOTS.items():
        if not filename:
            continue
        path = root / "outputs" / batch / folder / filename
        if not path.exists():
            continue
        with path.open() as handle:
            for row in csv.DictReader(handle):
                if row.get("session_id"):
                    session = int(row["session_id"])
                elif row.get("session"):
                    session = int(row["session"], 16)
                elif len(sessions[batch]) == 1:
                    session = next(iter(sessions[batch]))
                else:
                    continue
                condition = row.get("condition", "")
                if len(condition) == 1:
                    condition = f"Documented group {condition}"
                labels[(batch, session, int(row["swing"]))] = (
                    condition,
                    row.get("speed", ""),
                    (
                        "trial metadata; contact time unverified"
                        if not row.get("assumed_speed")
                        else f"estimated effort in prior analysis: {row['assumed_speed']}; contact time unverified"
                    ),
                    str(path.relative_to(root)),
                )
    return labels


def eligible(row, *sites):
    return (
        row["reference"] == "racket_transient_relative"
        and bool(row["condition"])
        and row["trial_disposition"] == "included for signal review"
        and not row.get("arm_recording_quality_flags", 0) & 0x300
        and all(row[site + "_status"] == "usable" for site in sites)
    )


def figures(out, rows, examples):
    plt.rcParams.update(
        {
            "font.size": 11,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "axes.grid": True,
            "grid.alpha": 0.22,
            "figure.dpi": 150,
        }
    )
    colors = ("#214e78", "#208274", "#b15130")
    if examples:
        # Prefer the first verified volley with three clean streams.
        example, detail = min(
            examples,
            key=lambda entry: (
                entry[0]["label_note"] != "confirmed volley",
                entry[0]["batch"],
                entry[0]["swing_id"],
            ),
        )
        label = f'{example["batch"].split("/")[0]} · session {example["session_id"]} · swing {example["swing_id"]}'
        fig, axes = plt.subplots(
            3, 1, figsize=(9, 7), sharex=True, layout="constrained"
        )
        for ax, site in zip(axes, SENSORS):
            t, xyz, _, _ = detail[site]
            visible = (t >= -0.22) & (t <= 0.24)
            for axis, series, color in zip("XYZ", xyz.T, colors):
                ax.plot(
                    1000 * t[visible],
                    series[visible],
                    label=axis,
                    color=color,
                    linewidth=0.9,
                )
            ax.axvline(0, color="#252525", linestyle="--", linewidth=0.8)
            ax.axvspan(0, 200, color="#458bc4", alpha=0.09)
            ax.set_ylabel(f"{site.title()} (g)")
        axes[0].legend(loc="upper right", ncol=3, frameon=False)
        axes[-1].set_xlabel("Time from racket transient proxy (ms)")
        fig.suptitle("Signed acceleration by sensor · 20–200 Hz\n" + label, fontsize=13)
        fig.savefig(out / "01_swing_time_series.png")
        plt.close(fig)

        fig, ax = plt.subplots(figsize=(9, 4.8), layout="constrained")
        for site, color in zip(SENSORS, colors):
            _, _, f, p = detail[site]
            ax.semilogy(
                f,
                np.maximum(p, np.finfo(float).tiny),
                label=site.title(),
                color=color,
                linewidth=1.6,
            )
        ax.set(xlim=(0, 240), xlabel="Frequency (Hz)", ylabel="Summed XYZ PSD (g²/Hz)")
        ax.axvspan(20, 200, alpha=0.09, color="#458bc4")
        ax.legend(frameon=False)
        ax.set_title(
            "First 200 ms after the racket transient · Hann periodogram\n" + label,
            fontsize=12,
        )
        fig.savefig(out / "02_swing_spectra.png")
        plt.close(fig)

    panels = [
        ("Nov 15 short volleys", [r for r in rows if r["batch"].startswith(NOV15)]),
        ("Nov 30 light ball hits", [r for r in rows if r["batch"] == NOV30]),
    ]
    fig, axes = plt.subplots(1, 2, figsize=(11, 5), layout="constrained")
    style = {
        "Sleeve only": ("#214e78", "o"),
        "Band only": ("#208274", "s"),
        "Band + insert": ("#b15130", "^"),
        "No band or insert": ("#214e78", "o"),
    }
    for ax, (title, subset) in zip(axes, panels):
        accepted = [r for r in subset if eligible(r, "racket", "elbow")]
        for condition in sorted({r["condition"] for r in accepted}):
            points = [r for r in accepted if r["condition"] == condition]
            color, marker = style[condition]
            ax.scatter(
                [r["racket_post_rms_g"] for r in points],
                [r["elbow_post_rms_g"] for r in points],
                color=color,
                marker=marker,
                alpha=0.82,
                label=f"{condition} ({len(points)})",
            )
        if accepted:
            ax.legend(frameon=False, fontsize=9)
        ax.set(xlabel="Racket RMS (g)", ylabel="Elbow RMS (g)", title=title)
    fig.suptitle(
        "Forearm vibration versus measured racket input\n20–200 Hz · 200 ms after unverified racket transient proxy",
        fontsize=13,
    )
    fig.savefig(out / "03_elbow_vs_racket.png")
    plt.close(fig)


def reports(out, rows, entries, labels):
    counts = Counter(entry["disposition"] for entry in entries)
    statuses = Counter(row["anchor_status"] for row in rows)
    observed_keys = {(r["batch"], r["session_id"], r["swing_id"]) for r in rows}
    missing_labels = sorted(labels.keys() - observed_keys)
    quality = [
        "# Recording quality",
        "",
        f"Inventoried **{len(entries)} files** ({len({e['sha256'] for e in entries if e['sha256']})} exact byte signatures).",
        f"Reconciled **{len(rows)} pilot event keys** by batch, session ID and swing ID.",
        "Conflicting same-role files are preserved and never selected automatically.",
        "",
        "| File disposition | Count |",
        "|---|---:|",
    ]
    quality += [f"| {status} | {count} |" for status, count in sorted(counts.items())]
    quality += [
        "",
        "| Batch | Event keys | Unique paired files | Missing arm | Missing racket | Ambiguous role | Labels |",
        "|---|---:|---:|---:|---:|---:|---:|",
    ]
    for batch in sorted({r["batch"] for r in rows}):
        subset = [r for r in rows if r["batch"] == batch]
        quality.append(
            f"| {batch} | {len(subset)} | "
            f"{sum(r['racket_file_count'] == r['arm_file_count'] == 1 for r in subset)} | "
            f"{sum(r['arm_file_count'] == 0 for r in subset)} | "
            f"{sum(r['racket_file_count'] == 0 for r in subset)} | "
            f"{sum(max(r['arm_file_count'], r['racket_file_count']) > 1 for r in subset)} | "
            f"{sum(bool(r['condition']) for r in subset)} |"
        )
    quality += ["", "| Timing assessment | Events |", "|---|---:|"]
    quality += [f"| {status} | {count} |" for status, count in sorted(statuses.items())]
    quality += [
        "",
        "| Sensor | Primary metrics available | Advisory spike within filter segment | Median reconstructed rate (Hz) |",
        "|---|---:|---:|---:|",
    ]
    for site in SENSORS:
        rates = [
            r[site + "_mean_timestamp_rate_hz"]
            for r in rows
            if site + "_mean_timestamp_rate_hz" in r
        ]
        rate = f"{np.median(rates):.1f}" if rates else "unavailable"
        quality.append(
            f"| {site} | {sum(site+'_post_rms_g' in r for r in rows)} | "
            f"{sum(r.get(site+'_filter_segment_advisory_spike_samples', 0)>0 for r in rows)} | {rate} |"
        )
        quality += [
            f"| ↳ {status} | {count} | | |"
            for status, count in sorted(
                Counter(r[site + "_status"] for r in rows).items()
            )
        ]
    quality += [
        "",
        f"Documented label keys without a decoded pilot event: {len(missing_labels)}.",
        *[
            f"- {batch}, session {session}, swing {event}"
            for batch, session, event in missing_labels
        ],
        "",
        "The file inventory includes archived backups, other engineering sessions, and diagnostic/manual/synthetic recordings. "
        "The per-swing table covers canonical folders for the Nov 15 and Nov 22–30 pilots. "
        "Copies outside those folders remain in the inventory. Unknown conditions stay blank. "
        "An attempted swing with no saved files cannot be counted from binaries alone.",
        "",
        "Raw bytes were decoded through the existing compact exporter with header and payload CRC verification. "
        "Calibration was applied from each header as (counts − bias) × gain in g. "
        "Arm calibration is preliminary static and racket gain is nominal. CRC verifies file integrity, not sensor accuracy. "
        "The legacy CSV validity mask omits 0x40. This pipeline reads the raw flags and treats it as corruption.",
        "",
        "FIFO full (0x02), clipping (0x04), incomplete (0x08), advisory spike (0x10), corruption (0x40) "
        "and legacy invalid (0x80) have independent counts. Cadence breaks are counted separately. "
        "The compact recordings do not expose a confirmed overrun bit, so FIFO full cannot diagnose overruns. "
        "A channel can have a usable window and still have flags elsewhere. Advisory samples remain in metrics and are counted. "
        "The figures use clean channel windows, with no advisory flags within the contiguous filter segment.",
        "",
        "Host-reconstructed times are not independent timestamps. A contact time was never filled from a gyro trigger "
        "or a racket transient. Header synchronization problems prevent paired ratios and condition plots. "
        "When no clear timing proxy is available, the output uses a gyro-trigger-relative window with a separate label.",
    ]
    (out / "RECORDING_QUALITY.md").write_text("\n".join(quality) + "\n")

    findings = [
        "# What the recordings support",
        "",
        "The pilot data can describe forearm surface vibration under specific recorded conditions. "
        "These fixed-order, small runs also show why incoming racket vibration needs to be reported with elbow vibration.",
        "",
        "| Pilot | Condition | Plotted n | Racket RMS (g) | Elbow RMS (g) | Pre-event elbow RMS (g) | Mean elbow/racket |",
        "|---|---|---:|---:|---:|---:|---:|",
    ]
    for label, match in (
        ("Nov 15", lambda r: r["batch"].startswith(NOV15)),
        ("Nov 30", lambda r: r["batch"] == NOV30),
    ):
        sample = [r for r in rows if match(r) and eligible(r, "racket", "elbow")]
        for condition in sorted({r["condition"] for r in sample}):
            group = [r for r in sample if r["condition"] == condition]
            avg = [
                np.mean([r[k] for r in group])
                for k in (
                    "racket_post_rms_g",
                    "elbow_post_rms_g",
                    "elbow_pre_rms_g",
                    "elbow_to_racket_rms",
                )
            ]
            findings.append(
                f"| {label} | {condition} | {len(group)} | "
                + " | ".join(f"{x:.3f}" for x in avg)
                + " |"
            )
    findings += [
        "",
        "These are descriptive averages of the plotted records under the new window and filter. "
        "They should not be treated as reproductions of the earlier 500 ms periodogram analysis. "
        "Tabulated input differences, small samples, and fixed condition order limit causal attribution. "
        "Racket acceleration is a local input proxy, and the elbow/racket ratio can fall because its denominator rises. "
        "The pilot cannot establish the insert's effect on tendon force, muscle activation, or injury.",
        "",
        "## Sensitivity",
        "",
        "Median percent change relative to primary elbow post-event RMS, on clean, documented proxy-aligned elbow windows:",
        "",
        "| Choice | n | Median change | Median absolute change |",
        "|---|---:|---:|---:|",
    ]
    for key, label in (
        ("post_100ms_rms_g", "100 ms window"),
        ("post_350ms_rms_g", "350 ms window"),
        ("post_order2_rms_g", "Order-2 vs order-4 bandpass"),
        ("post_hann_psd_20_200_rms_g", "Hann PSD-derived RMS"),
        ("post_boxcar_psd_20_200_rms_g", "Boxcar PSD-derived RMS"),
    ):
        changes = [
            100 * (r["elbow_" + key] / r["elbow_post_rms_g"] - 1)
            for r in rows
            if eligible(r, "elbow")
            and r.get("elbow_" + key) not in (None, "")
            and r["elbow_post_rms_g"] > 0
        ]
        if changes:
            findings.append(
                f"| {label} | {len(changes)} | {np.median(changes):+.1f}% | "
                f"{np.median(np.abs(changes)):.1f}% |"
            )
    findings += [
        "",
        "## How to explain the measurements",
        "",
        "- **RMS (g)** is the square root of the mean squared XYZ acceleration after filtering each signed axis. "
        "It measures how large the vibration was across the window. For one sine wave it is peak amplitude divided by √2.",
        "- **Dynamic peak (g)** is the largest high-pass XYZ magnitude from 10 ms before to 25 ms after the reference. "
        "It characterizes the short shock transient and depends on the sensor bandwidth and sampling.",
        "- **Exposure (g²·s)** is the mean squared band-limited acceleration times the fixed 200 ms duration. "
        "This estimates the time integral of squared acceleration. It is a duration-weighted acceleration measure, not energy in joules.",
        "- **PSD (g²/Hz)** shows how variance is distributed across frequencies. Sum the three signed-axis PSDs, "
        "integrate bins in a band, then take the square root to get band RMS. "
        "A 200 ms window resolves bins about 5 Hz apart. A largest bin is descriptive and may be broad or taper-sensitive. "
        "None of these bands is an injury threshold.",
        "- **Pre-event RMS** is motion and noise before the reference. "
        "The pipeline reports it separately because the moving arm need not have stationary additive noise.",
        "",
        "## Tuesday's 25 swings",
        "",
        "Keep the three full-effort conditions plus medium and easy baseline swings. Log every attempt, its condition, "
        "intended effort, actual contact or mishit, and both saved IDs. Verify storage and confirm that a slow swing "
        "can produce paired files during the warmup. If feasible, interleave full-effort conditions, standardize ball feed "
        "and sensor seating, and document any remounts. Compare per-swing elbow RMS at comparable racket input "
        "with observed racket gyro speed where it was recorded. Use an independent contact reference if available. "
        "Freeze windows and exclusion rules before comparing conditions, and report incomplete or non-overlapping groups.",
        "",
        "## Reproduce",
        "",
        "`python3 analyze_vibration.py` with NumPy, SciPy and Matplotlib. "
        "`--root` selects a workspace with the same pilot layout and `--out` selects a destination.",
        "",
        "The proxy detector searches −200 to +700 ms around the gyro trigger for an isolated, cadence-normalized "
        "racket XYZ step of at least 2 g and above the median by eight robust scale units. "
        "A second transient more than 35 ms away and at least 70% as large marks ambiguity. "
        "These are exploratory choices, without independently labeled contact timing. A unique transient can still be a mishit, another "
        "contact, or a sensor artifact. Filter signed axes on the longest covering clean segment with 100 ms margins. "
        "Reject cadence breaks outside 0.4–2.5 nominal intervals and grids outside ±15% of nominal or below 500 Hz. "
        "Primary filter is a forward/backward order-4 Butterworth (20–200 Hz). Main pre and post windows are −220 to −20 ms "
        "and 0 to 200 ms. Filtering can smear shock energy into nearby samples. "
        "PSD is computed on detrended resampled axes before bandpass, using a Hann taper with a rectangular sensitivity check. "
        "The time-domain and PSD-derived RMS can therefore differ substantially around transients. "
        "The data do not validate absolute frequency response, anti-alias performance, or cross-board phase.",
    ]
    (out / "FINDINGS.md").write_text("\n".join(findings) + "\n")
