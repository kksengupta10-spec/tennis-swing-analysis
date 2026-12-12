#!/usr/bin/env python3
"""Frequency analysis for combined tennis-sensor CSV files.

Uses every valid X/Y/Z sample, uniform interpolation, mean removal, a Hann
window, a one-sided real FFT, and a three-axis combined PSD.
"""

import argparse, csv
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

SENSORS = ("racket", "wrist", "elbow")
AXES = ("x", "y", "z")


def load_sensor(path, sensor, start_us, end_us):
    rows = []
    with path.open(newline="") as f:
        for r in csv.DictReader(f):
            if r["sensor"] != sensor or r["valid"] != "1":
                continue
            time_us = int(r["relative_time_us"])
            if start_us <= time_us <= end_us:
                rows.append(
                    (time_us, float(r["x_g"]), float(r["y_g"]), float(r["z_g"]))
                )
    if len(rows) < 16:
        raise ValueError(f"{sensor}: only {len(rows)} valid samples in analysis window")
    rows.sort()
    samples = np.asarray(rows, dtype=float)
    # np.interp requires unique increasing timestamps.
    _, unique = np.unique(samples[:, 0], return_index=True)
    return samples[np.sort(unique)]


def one_sided_spectra(signal, fs):
    n = len(signal)
    centered = signal - np.mean(signal)
    window = np.hanning(n)
    transformed = np.fft.rfft(centered * window)
    freq = np.fft.rfftfreq(n, d=1 / fs)
    # Hann coherent-gain correction gives sinusoidal peak amplitude in g.
    amplitude = np.abs(transformed) * 2.0 / np.sum(window)
    amplitude[0] /= 2
    if n % 2 == 0:
        amplitude[-1] /= 2
    # Periodogram normalization: g^2/Hz. Double positive-frequency energy.
    psd = np.abs(transformed) ** 2 / (fs * np.sum(window**2))
    if len(psd) > 2:
        psd[1:-1] *= 2
        if n % 2:
            psd[-1] *= 2
    return freq, amplitude, psd


def sensor_fft(path, sensor, fs, start_ms, end_ms):
    raw = load_sensor(path, sensor, round(start_ms * 1000), round(end_ms * 1000))
    intervals = np.diff(raw[:, 0])
    measured_rate = 1e6 / np.median(intervals)
    # Common uniform timebase required by the ordinary FFT.
    step_us = 1e6 / fs
    time_us = np.arange(raw[0, 0], raw[-1, 0] + step_us * 0.25, step_us)
    xyz = np.column_stack(
        [np.interp(time_us, raw[:, 0], raw[:, i]) for i in range(1, 4)]
    )
    spectra = [one_sided_spectra(xyz[:, i], fs) for i in range(3)]
    freq = spectra[0][0]
    amplitudes = np.column_stack([s[1] for s in spectra])
    psds = np.column_stack([s[2] for s in spectra])
    return raw, time_us, measured_rate, freq, amplitudes, psds


def analyze(path, fs, start_ms, end_ms, min_hz, max_hz, outdir):
    outdir.mkdir(parents=True, exist_ok=True)
    spectrum_rows = []
    summaries = []
    plotted = {}
    for sensor in SENSORS:
        raw, time_us, measured_rate, freq, amplitudes, psds = sensor_fft(
            path, sensor, fs, start_ms, end_ms
        )
        combined_psd = psds.sum(axis=1)
        combined_asd = np.sqrt(combined_psd)
        selection = (freq >= min_hz) & (freq <= min(max_hz, fs / 2))
        if not np.any(selection):
            raise ValueError("No FFT bins in requested dominant-frequency range")
        selected = np.flatnonzero(selection)
        dominant_index = selected[np.argmax(combined_psd[selection])]
        axis_indices = [selected[np.argmax(psds[selection, i])] for i in range(3)]
        resolution = fs / len(time_us)
        summaries.append(
            {
                "sensor": sensor,
                "analysis_start_ms": start_ms,
                "analysis_end_ms": end_ms,
                "nominal_resample_rate_hz": fs,
                "measured_median_rate_hz": measured_rate,
                "source_valid_samples": len(raw),
                "uniform_fft_samples": len(time_us),
                "frequency_bin_spacing_hz": resolution,
                "dominant_combined_hz": freq[dominant_index],
                "dominant_x_hz": freq[axis_indices[0]],
                "dominant_y_hz": freq[axis_indices[1]],
                "dominant_z_hz": freq[axis_indices[2]],
                "low_frequency_exclusion_hz": min_hz,
                "maximum_analyzed_hz": min(max_hz, fs / 2),
            }
        )
        for i, f in enumerate(freq):
            spectrum_rows.append(
                {
                    "sensor": sensor,
                    "frequency_hz": f,
                    "x_amplitude_g": amplitudes[i, 0],
                    "y_amplitude_g": amplitudes[i, 1],
                    "z_amplitude_g": amplitudes[i, 2],
                    "x_psd_g2_per_hz": psds[i, 0],
                    "y_psd_g2_per_hz": psds[i, 1],
                    "z_psd_g2_per_hz": psds[i, 2],
                    "combined_psd_g2_per_hz": combined_psd[i],
                    "combined_asd_g_per_sqrt_hz": combined_asd[i],
                }
            )
        plotted[sensor] = (freq, combined_asd, freq[dominant_index])

    stem = path.stem.replace("combined_", "")
    spectrum_path = outdir / f"frequency_spectrum_{stem}.csv"
    summary_path = outdir / f"frequency_summary_{stem}.csv"
    plot_path = outdir / f"frequency_plot_{stem}.png"
    with spectrum_path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=spectrum_rows[0])
        w.writeheader()
        w.writerows(spectrum_rows)
    with summary_path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=summaries[0])
        w.writeheader()
        w.writerows(summaries)
    fig, ax = plt.subplots(figsize=(10, 6))
    for sensor, (freq, asd, dominant) in plotted.items():
        keep = (freq >= min_hz) & (freq <= min(max_hz, fs / 2))
        ax.plot(freq[keep], asd[keep], label=f"{sensor}: {dominant:.1f} Hz")
    ax.set(
        title=f"Post-impact vibration spectrum: {path.name}",
        xlabel="Frequency (Hz)",
        ylabel="Combined amplitude spectral density (g/√Hz)",
    )
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(plot_path, dpi=180)
    plt.close(fig)
    print(f"Analysis window: {start_ms:g} to {end_ms:g} ms; resampled at {fs:g} Hz")
    for s in summaries:
        print(
            f"{s['sensor']:6s}: combined dominant frequency {s['dominant_combined_hz']:.2f} Hz (bin spacing {s['frequency_bin_spacing_hz']:.2f} Hz)"
        )
    print(f"Wrote {summary_path}\nWrote {spectrum_path}\nWrote {plot_path}")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("csv", type=Path, help="combined_swing_XXXXXX.csv")
    p.add_argument("--sample-rate", type=float, default=800)
    p.add_argument("--start-ms", type=float, default=5)
    p.add_argument("--end-ms", type=float, default=250)
    p.add_argument("--min-hz", type=float, default=20)
    p.add_argument("--max-hz", type=float, default=400)
    p.add_argument("--output-dir", type=Path, default=Path("frequency_outputs"))
    a = p.parse_args()
    if not (a.start_ms < a.end_ms):
        p.error("start-ms must be less than end-ms")
    analyze(
        a.csv, a.sample_rate, a.start_ms, a.end_ms, a.min_hz, a.max_hz, a.output_dir
    )


if __name__ == "__main__":
    main()
