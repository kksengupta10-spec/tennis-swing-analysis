#!/usr/bin/env python3
"""Reconcile compact recordings and measure surface vibration offline."""

import argparse
from collections import defaultdict
import csv
import hashlib
from pathlib import Path

from pilot_reports import (
    NOV15,
    NOV30,
    pilot_batch,
    load_labels,
    reports,
    figures,
    eligible,
    PILOT_ROOTS,
    VOLLEY_FOLDERS,
)
import numpy as np
from scipy import signal

from compact_export import decode, gyro_rows

ROOT = Path(__file__).resolve().parents[1]

SENSORS = ("racket", "wrist", "elbow")
FLAGS = {
    "fifo_full": 0x02,
    "clipped": 0x04,
    "incomplete": 0x08,
    "advisory_spike": 0x10,
    "corrupt": 0x40,
    "legacy_invalid": 0x80,
}
HARD = 0xCE  # Includes FIFO-full as a conservative policy, independently of overrun.


def write_csv(path, rows):
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with path.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fields)
        writer.writeheader()
        writer.writerows(rows)


def inventory(root, session_mode=False):
    files = sorted(root.rglob("*.arm"))
    groups = defaultdict(lambda: defaultdict(dict))
    entries, first_seen = [], {}
    for path in files:
        relative = path.relative_to(root)
        batch = "session" if session_mode else pilot_batch(relative)
        try:
            data = path.read_bytes()
        except OSError as error:
            entries.append(
                dict(
                    file=str(relative),
                    sha256="",
                    batch=batch or "",
                    decode_status=str(error),
                    disposition="unreadable; no metrics",
                )
            )
            continue
        digest = hashlib.sha256(data).hexdigest()
        role = "racket" if path.name.startswith("RACKET_") else "arm"
        row = dict(
            file=str(relative),
            sha256=digest,
            role=role,
            exact_copy_of=first_seen.get(digest, ""),
            batch=batch or "",
            disposition="archive/control (outside trial analysis)",
        )
        first_seen.setdefault(digest, str(relative))
        entries.append(row)
        try:
            meta, records = decode(data)
        except ValueError as error:
            row.update(decode_status=str(error), disposition="unreadable; no metrics")
            continue
        row.update(decode_status="CRC and structure OK", **meta)
        if not batch or meta["source"] != "physical_radio_triggered":
            continue
        key = (batch, meta["session_id"], meta["swing_id"])
        if digest in groups[key][role]:
            row["disposition"] = "exact duplicate within trial"
            continue
        row["disposition"] = "session file" if session_mode else "pilot file"
        gyro = (
            gyro_rows(data, meta, meta.get("gyro_samples", 0))
            if meta["format_version"] == 2
            else []
        )
        groups[key][role][digest] = (row, records, gyro)
    return groups, entries


def time_series(meta, records, role):
    result = {}
    for name in ("wrist", "elbow") if role == "arm" else ("racket",):
        channel = [
            r for r in records if r["sensor"] == ("wrist" if name == "racket" else name)
        ]
        if not channel:
            continue
        index = channel[0]["sensor_index"]
        raw = np.array([r["raw"] for r in channel])
        acceleration = (raw - meta["bias_counts"][index]) * meta["g_per_count"][index]
        result[name] = (
            np.array([r["relative_time_us"] for r in channel]) * 1e-6,
            acceleration,
            np.array([r["flags"] for r in channel]),
        )
    return result


def candidate_contact(t, xyz, flags, nominal):
    """Use the largest short-timescale signed-vector change as a timing proxy."""
    if len(t) < 20 or nominal <= 0:
        return dict(anchor_status="insufficient racket data")
    dt = np.diff(t)
    change = np.linalg.norm(np.diff(xyz, axis=0), axis=1) / (dt * nominal)
    valid = ((flags[1:] | flags[:-1]) & (HARD | 0x10)) == 0
    valid &= (dt >= 0.4 / nominal) & (dt <= 2.5 / nominal)
    # Search late enough to have a pre-window and early enough to have a post-window.
    search = (t[1:] >= -0.20) & (t[1:] <= 0.70)
    eligible = valid & search
    if not np.any(eligible):
        return dict(anchor_status="no eligible racket samples")
    values = change[eligible]
    median = np.median(values)
    threshold = max(2.0, median + 8 * 1.4826 * np.median(np.abs(values - median)))
    idx = int(np.argmax(np.where(eligible, change, -np.inf)))
    time = t[idx + 1]
    separated = eligible & (np.abs(t[1:] - time) > 0.035)
    second = float(np.max(change[separated])) if np.any(separated) else 0.0
    result = dict(
        candidate_trigger_ms=time * 1000,
        candidate_step_g=change[idx],
        candidate_threshold_g=threshold,
        competing_step_g=second,
    )
    if change[idx] < threshold:
        result["anchor_status"] = "weak candidate"
    elif second >= 0.70 * change[idx]:
        result["anchor_status"] = "competing transients"
    elif np.any(search & ((flags[1:] & 0x40) != 0)) and np.any(
        ((flags[1:] & 0x40) != 0) & (np.abs(t[1:] - time) < 0.040)
    ):
        result["anchor_status"] = "corruption close to candidate"
    else:
        result["anchor_status"] = "racket transient proxy (unverified contact)"
    return result


def vector_rms(xyz):
    return float(np.sqrt(np.mean(np.sum(xyz**2, axis=1))))


def spectrum(xyz, fs, taper="hann"):
    frequency, density = signal.periodogram(
        xyz, fs=fs, window=taper, axis=0, detrend="constant", scaling="density"
    )
    return frequency, density.sum(axis=1)


def band_from_psd(frequency, density, low, high):
    bins = (frequency >= low - 1e-8) & (frequency < high - 1e-8)
    return float(np.sqrt(density[bins].sum() * (frequency[1] - frequency[0])))


def filtered(xyz, fs, kind, cutoff, order):
    sos = signal.butter(order, cutoff, btype=kind, fs=fs, output="sos")
    return signal.sosfiltfilt(sos, xyz, axis=0)


def measure(t, xyz, flags, anchor, nominal):
    result = {"samples": len(t), "nominal_rate_hz": nominal}
    result.update(
        {
            name + "_samples": int(np.count_nonzero(flags & bit))
            for name, bit in FLAGS.items()
        }
    )
    result["unrecognized_sample_flag_count"] = int(np.count_nonzero(flags & ~0xDF))
    if len(t) < 20 or nominal <= 0:
        return dict(result, status="insufficient samples or nominal rate"), None
    dt = np.diff(t)
    breaks = (dt > 2.5 / nominal) | (dt < 0.4 / nominal)
    result.update(
        mean_timestamp_rate_hz=(len(t) - 1) / (t[-1] - t[0]),
        median_dt_ms=np.median(dt) * 1000,
        max_dt_ms=dt.max() * 1000,
        interval_p05_ms=np.percentile(dt, 5) * 1000,
        interval_p95_ms=np.percentile(dt, 95) * 1000,
        interval_breaks=int(np.count_nonzero(breaks)),
    )
    bad = (flags & (HARD | ~0xDF)) != 0
    # Split at bad samples or cadence breaks. Never interpolate across either.
    left = np.r_[True, breaks | bad[:-1]]
    right = np.r_[breaks | bad[1:], True]
    starts = np.flatnonzero(~bad & left)
    ends = np.flatnonzero(~bad & right)
    # Leave 100 ms on either side for filter edge effects, no extrapolation.
    covering = [
        (i, j)
        for i, j in zip(starts, ends)
        if t[i] <= anchor - 0.32 and t[j] >= anchor + 0.30
    ]
    if not covering:
        return (
            dict(
                result,
                status="no clean coverage for primary windows and filter margins",
            ),
            None,
        )
    i, j = covering[0]
    fs = (j - i) / (t[j] - t[i])
    result["analysis_grid_rate_hz"] = fs
    result["filter_segment_advisory_spike_samples"] = int(
        np.count_nonzero(flags[i : j + 1] & 0x10)
    )
    if not 0.85 * nominal <= fs <= 1.15 * nominal or fs < 500:
        return dict(result, status="analysis segment rate outside policy"), None
    grid = (
        anchor
        + np.arange(np.ceil((t[i] - anchor) * fs), np.floor((t[j] - anchor) * fs) + 1)
        / fs
    )
    uniform = np.column_stack(
        [np.interp(grid, t[i : j + 1], axis) for axis in xyz[i : j + 1].T]
    )
    # Filter each axis before cutting out the 200 ms window.
    band = filtered(uniform, fs, "bandpass", (20, 200), 4)
    alternate = filtered(uniform, fs, "bandpass", (20, 200), 2)
    dynamic = filtered(uniform, fs, "highpass", 20, 4)

    def window(array, start, stop):
        relative = grid - anchor
        return array[(relative >= start - 1e-10) & (relative < stop - 1e-10)]

    post = window(band, 0, 0.2)
    pre = window(band, -0.22, -0.02)
    shock = window(dynamic, -0.010, 0.025)
    # The spectrum uses the unfiltered window so the filter does not shape the peaks.
    analysis_xyz = window(uniform, 0, 0.2)
    f, psd = spectrum(analysis_xyz, fs)
    _, boxcar = spectrum(analysis_xyz, fs, "boxcar")
    in_band = (f >= 20) & (f < 200)
    peak_in_band = np.flatnonzero(in_band)[np.argmax(psd[in_band])]
    result.update(
        status=(
            "usable with advisory spikes"
            if result["filter_segment_advisory_spike_samples"]
            else "usable"
        ),
        pre_rms_g=vector_rms(pre),
        post_rms_g=vector_rms(post),
        exposure_g2_s=vector_rms(post) ** 2 * 0.2,
        dynamic_peak_g=float(np.linalg.norm(shock, axis=1).max()),
        post_100ms_rms_g=vector_rms(window(band, 0, 0.1)),
        post_350ms_rms_g=(
            vector_rms(window(band, 0, 0.35)) if grid[-1] >= anchor + 0.45 else ""
        ),
        post_order2_rms_g=vector_rms(window(alternate, 0, 0.2)),
        post_hann_psd_20_200_rms_g=band_from_psd(f, psd, 20, 200),
        post_boxcar_psd_20_200_rms_g=band_from_psd(f, boxcar, 20, 200),
        dominant_psd_bin_hz=f[peak_in_band],
        psd_bin_spacing_hz=f[1] - f[0],
    )
    for low, high in ((20, 40), (40, 100), (100, 200)):
        result[f"post_psd_{low}_{high}_rms_g"] = band_from_psd(f, psd, low, high)
    return result, (grid - anchor, band, f, psd)


def synthetic_checks():
    fs = 800
    t = np.arange(-400, 801) / fs
    xyz = np.column_stack(
        (
            3 * np.sin(2 * np.pi * 60 * t),
            4 * np.cos(2 * np.pi * 60 * t),
            np.ones(t.size) * 1.5,
        )
    )
    flags = np.zeros(t.size, dtype=int)
    expected_rms = np.sqrt(12.5)
    result, _ = measure(t, xyz, flags, 0, fs)
    np.testing.assert_allclose(result["post_rms_g"], expected_rms, rtol=0.005)
    np.testing.assert_allclose(
        result["exposure_g2_s"], 0.2 * expected_rms**2, rtol=0.006
    )
    np.testing.assert_allclose(result["dominant_psd_bin_hz"], 60, atol=0.5)
    f, p = spectrum(xyz[400:560], fs, "boxcar")
    np.testing.assert_allclose(p.sum() * (f[1] - f[0]), expected_rms**2)
    np.testing.assert_allclose(band_from_psd(f, p, 40, 100), expected_rms)
    np.testing.assert_allclose(result["dynamic_peak_g"], 4, atol=0.03)
    pulse = np.zeros_like(xyz)
    pulse[520:524, 0] = (10, 13, 9, 4)
    assert abs(candidate_contact(t, pulse, flags, fs)["candidate_trigger_ms"] - 150) < 2
    pulse[640:644, 0] = pulse[520:524, 0]
    assert (
        candidate_contact(t, pulse, flags, fs)["anchor_status"]
        == "competing transients"
    )
    flags[450] = 0x40
    assert measure(t, xyz, flags, 0, fs)[1] is None
    flags[450] = 0x10
    assert measure(t, xyz, flags, 0, fs)[0]["status"] == "usable with advisory spikes"
    flags[450] = 0
    keep = np.abs(t - 0.05) > 0.005
    assert measure(t[keep], xyz[keep], flags[keep], 0, fs)[1] is None


def analyze_groups(groups, labels, root):
    rows, spectra, examples = [], [], []
    for key, roles in sorted(groups.items()):
        batch, session, event = key
        condition, speed, note, source = labels.get(key, ("", "", "", ""))
        disposition = "included for signal review"
        if batch.startswith(NOV15) and not condition:
            disposition = (
                "excluded from experiment: extra/handling according to trial manifest"
            )
        if batch == NOV30 and len(roles.get("racket", {})) == 1:
            debrief = root / "outputs/StrapSense Swing Test Debrief 2026-11-30.docx"
            if debrief.is_file():
                # The debrief names these groups by racket swing number.
                if 19 <= event <= 26:
                    condition = "Band + insert"
                elif 34 <= event <= 43:
                    condition = "No band or insert"
                elif 45 <= event <= 48:
                    condition = "Band only"
                if condition:
                    note, source = "documented light ball hits", str(
                        debrief.relative_to(root)
                    )
        row = dict(
            batch=batch,
            session_id=session,
            swing_id=event,
            condition=condition,
            speed=speed,
            label_note=note,
            label_source=source,
            trial_disposition=disposition,
        )
        rows.append(row)
        streams, metadata = {}, {}
        for role in ("racket", "arm"):
            choices = list(roles.get(role, {}).values())
            row[role + "_file_count"] = len(choices)
            row[role + "_files"] = " | ".join(item[0]["file"] for item in choices)
            row[role + "_pair_status"] = (
                "unique"
                if len(choices) == 1
                else "missing" if not choices else "ambiguous duplicate"
            )
            if len(choices) != 1:
                continue
            meta, records, gyro = choices[0]
            series = time_series(meta, records, role)
            streams.update(series)
            metadata.update(dict.fromkeys(series, meta))
            for field in (
                "format_version",
                "calibration_id",
                "recording_quality_flags",
                "sync_rtt_us",
                "sync_offset_us",
                "bias_counts",
                "g_per_count",
            ):
                row[f"{role}_{field}"] = meta[field]
            if role == "racket":
                row["racket_gyro_samples"] = len(gyro)
                valid_gyro = [
                    (x, y, z) for time, x, y, z, flag in gyro if not flag and time >= 0
                ]
                if valid_gyro:
                    row["racket_gyro_post_trigger_peak_dps"] = (
                        np.linalg.norm(valid_gyro, axis=1).max() / 16.4
                    )
        candidate = dict(
            anchor_status=(
                "racket file has no acceleration samples"
                if row["racket_pair_status"] == "unique"
                else f"racket file {row['racket_pair_status']}"
            )
        )
        if "racket" in streams:
            candidate = candidate_contact(
                *streams["racket"], metadata["racket"]["nominal_rate_hz"]
            )
        row.update(candidate)
        proxy = candidate["anchor_status"].startswith("racket transient proxy")
        row["confirmed_contact_ms"] = ""
        row["reference"] = (
            "racket_transient_relative" if proxy else "gyro_trigger_relative"
        )
        anchor = candidate["candidate_trigger_ms"] * 0.001 if proxy else 0.0
        details = {}
        for sensor in SENSORS:
            if sensor not in streams:
                role = "racket" if sensor == "racket" else "arm"
                pair_status = row[role + "_pair_status"]
                row[sensor + "_status"] = (
                    "file has no samples for this sensor"
                    if pair_status == "unique"
                    else f"{role} file {pair_status}"
                )
                continue
            meta = metadata[sensor]
            result, detail = measure(*streams[sensor], anchor, meta["nominal_rate_hz"])
            # Header-only timing/quality issues can apply across the whole recording.
            quality = meta["recording_quality_flags"]
            explained = quality & 0x5E
            if quality & ~0x5E or (
                explained
                & HARD
                & ~int(np.bitwise_or.reduce(streams[sensor][2], initial=0))
                and sensor == "racket"
            ):
                result["status"] += "; header quality requires review"
            row.update({sensor + "_" + name: value for name, value in result.items()})
            if detail is None:
                continue
            details[sensor] = detail
            for frequency, density in zip(detail[2], detail[3]):
                spectra.append(
                    dict(
                        batch=batch,
                        session_id=session,
                        swing_id=event,
                        sensor=sensor,
                        reference=row["reference"],
                        frequency_hz=frequency,
                        density_g2_hz=density,
                    )
                )
        for site in ("elbow", "wrist"):
            if (
                row.get("racket_post_rms_g", 0) > 0
                and row.get(site + "_post_rms_g") is not None
                and (row.get("arm_recording_quality_flags", 0) & 0x300) == 0
            ):
                row[site + "_to_racket_rms"] = (
                    row[site + "_post_rms_g"] / row["racket_post_rms_g"]
                )
        if (
            proxy
            and condition
            and len(details) == 3
            and all(row[s + "_status"] == "usable" for s in SENSORS)
        ):
            examples.append((row, details))
    return rows, spectra, examples


def analyze_session(folder, out):
    """Match downloads by session and swing number without guessing trial conditions."""
    if not folder.is_dir():
        raise SystemExit(f"Missing folder {folder}")
    groups, entries = inventory(folder, session_mode=True)
    out.mkdir(parents=True, exist_ok=True)
    write_csv(out / "file_inventory.csv", entries)
    if not groups:
        raise SystemExit(
            "No physical radio recordings found. Check file_inventory.csv."
        )
    rows, spectra, _ = analyze_groups(groups, {}, folder)
    write_csv(out / "per_swing.csv", rows)
    write_csv(out / "spectra.csv", spectra)
    print(
        f"{len(rows)} swing IDs in {out}. Check pair status and reference before comparing."
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=ROOT)
    parser.add_argument(
        "--session", type=Path, help="Folder with downloads from one recording session"
    )
    parser.add_argument("--out", type=Path)
    parser.add_argument("--check-only", action="store_true")
    args = parser.parse_args()
    synthetic_checks()
    print(
        "Known-signal RMS, exposure, PSD, peak, timing ambiguity, gaps and flag checks passed."
    )
    if args.check_only:
        return
    if args.session:
        analyze_session(args.session, args.out or args.session / "results")
        return
    out = args.out or args.root / "outputs/offline_vibration_analysis"
    groups, entries = inventory(args.root)
    labels = load_labels(args.root, groups)
    if not groups:
        parser.error("No pilot event groups found in the expected directory layout.")
    rows, spectra, examples = analyze_groups(groups, labels, args.root)
    out.mkdir(parents=True, exist_ok=True)
    write_csv(out / "file_inventory.csv", entries)
    write_csv(out / "per_swing.csv", rows)
    write_csv(out / "spectra.csv", spectra)
    reports(out, rows, entries, labels)
    figures(out, rows, examples)
    print(
        f"{len(entries)} file records, {len(rows)} pilot event keys, {len(spectra)} PSD bins. {out}"
    )


if __name__ == "__main__":
    main()
