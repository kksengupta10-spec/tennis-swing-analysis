#!/usr/bin/env python3
"""Lossless raw-data reader for StrapSense compact .arm recordings. CSV export uses only Python's standard library."""

import argparse, csv, json, math, struct, zlib
from pathlib import Path

HEADER_SIZE = 160
RECORD = struct.Struct("<ihhhB")
# Match the OLED's full-power reference range in Arm_Compact.ino.
FULL_POWER_RANGE_G = (6.3, 7.3)


def racket_range(metadata, records):
    if (
        metadata["recording_quality_flags"] & ~0x10
        or metadata["source"] != "physical_radio_triggered"
    ):
        return None, ""
    window = [r for r in records if 0 <= r["relative_time_us"] <= 1_000_000]
    if (
        len(window) < 640
        or window[0]["relative_time_us"] > 5000
        or window[-1]["relative_time_us"] < 995000
    ):
        return None, ""
    if any(r["flags"] & 0x0E for r in window) or any(
        b["relative_time_us"] - a["relative_time_us"] > 5000
        for a, b in zip(window, window[1:])
    ):
        return None, ""
    average = math.fsum(math.hypot(*r["raw"]) * 0.049 for r in window) / len(window)
    low, high = FULL_POWER_RANGE_G
    return average, "Y" if low <= average <= high else "N"


def decode(data):
    if len(data) < HEADER_SIZE:
        raise ValueError("Truncated header")
    magic = data[:8]
    version, hsize, rsize, source = struct.unpack_from("<4H", data, 8)
    if magic != b"SSARM01\0" or version not in (1, 2) or (hsize, rsize) != (160, 11):
        raise ValueError("Unsupported file format")
    session, swing, wcount, ecount, pre, post = struct.unpack_from("<6I", data, 16)
    trigger, offset, rtt, rate, quality = struct.unpack_from("<qqIHH", data, 40)
    values = struct.unpack_from("<12f", data, 64)
    bias = [list(values[:3]), list(values[3:6])]
    gain = [list(values[6:9]), list(values[9:12])]
    calibration = data[112:144].split(b"\0", 1)[0].decode("ascii")
    payloadcrc, headercrc = struct.unpack_from("<II", data, 152)
    if source & ~7 or not source & 3 or (source & 3) == 3:
        raise ValueError("Invalid source flags")
    # Version 2 stores the gyro count in previously reserved header bytes.
    gyro_count = struct.unpack_from("<I", data, 144)[0] if version == 2 else 0
    if version == 2 and (ecount or gyro_count > 151 or source != 2):
        raise ValueError("Invalid racket gyro header")
    if len(data) != HEADER_SIZE + (wcount + ecount + gyro_count) * RECORD.size:
        raise ValueError("Truncated recording or inconsistent counts")
    if (
        zlib.crc32(data[:156]) != headercrc
        or zlib.crc32(data[HEADER_SIZE:]) != payloadcrc
    ):
        raise ValueError("CRC mismatch: corrupted recording")
    if not all(math.isfinite(v) for v in values) or not all(
        v > 0 for row in gain for v in row
    ):
        raise ValueError("Invalid calibration coefficients")
    # Racket files reuse the wrist slot. Keep this layout until export.
    records = []
    for name, count, index in [("wrist", wcount, 0), ("elbow", ecount, 1)]:
        last = None
        for _ in range(count):
            t, x, y, z, flags = RECORD.unpack_from(
                data, HEADER_SIZE + len(records) * RECORD.size
            )
            if last is not None and t <= last:
                raise ValueError("Nonmonotonic sensor timestamps")
            if not -pre <= t <= post:
                raise ValueError("Sample outside header window")
            last = t
            records.append(
                dict(
                    sensor=name,
                    relative_time_us=t,
                    raw=(x, y, z),
                    flags=flags,
                    sensor_index=index,
                )
            )
    if source & 1:
        source_name = "synthetic"
    elif source & 4:
        source_name = "physical_manual"
    else:
        source_name = "physical_radio_triggered"
    metadata = dict(
        format_version=version,
        source=source_name,
        session_id=session,
        swing_id=swing,
        wrist_samples=wcount,
        elbow_samples=ecount,
        pre_us=pre,
        post_us=post,
        trigger_arm_us=trigger,
        sync_offset_us=offset,
        sync_rtt_us=None if rtt == 0xFFFFFFFF else rtt,
        nominal_rate_hz=rate,
        recording_quality_flags=quality,
        calibration_id=calibration,
        bias_counts=bias,
        g_per_count=gain,
        payload_crc32=f"{payloadcrc:08x}",
        header_crc32=f"{headercrc:08x}",
    )
    if version == 2:
        gyro = gyro_rows(data, metadata, gyro_count)
        metadata.update(
            gyro_samples=gyro_count,
            gyro_valid_samples=sum(not flags for _, _, _, _, flags in gyro),
        )
    return metadata, records


def gyro_rows(data, metadata, count):
    offset = (
        HEADER_SIZE
        + (metadata["wrist_samples"] + metadata["elbow_samples"]) * RECORD.size
    )
    rows = list(RECORD.iter_unpack(data[offset:]))
    times = [r[0] for r in rows]
    if (
        len(rows) != count
        or any(not -metadata["pre_us"] <= t <= metadata["post_us"] for t in times)
        or any(b <= a for a, b in zip(times, times[1:]))
    ):
        raise ValueError("Invalid gyro samples or timestamps")
    if any(flags & ~1 for *_, flags in rows):
        raise ValueError("Invalid gyro sample flags")
    return rows


def write_acceleration(destination, metadata, records, average, in_range):
    with destination.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "session_id",
                "swing_id",
                "source",
                "sensor",
                "relative_time_us",
                "x_raw",
                "y_raw",
                "z_raw",
                "x_g",
                "y_g",
                "z_g",
                "magnitude_g",
                "sample_flags",
                "valid",
                "recording_quality_flags",
                "calibration_id",
                "racket_avg_g",
                "full_power_in_range",
            ]
        )
        for r in records:
            s = r["sensor_index"]
            xyz = [
                (v - b) * g
                for v, b, g in zip(
                    r["raw"], metadata["bias_counts"][s], metadata["g_per_count"][s]
                )
            ]
            writer.writerow(
                [
                    metadata["session_id"],
                    metadata["swing_id"],
                    metadata["source"],
                    r["sensor"],
                    r["relative_time_us"],
                    *r["raw"],
                    *[f"{v:.8f}" for v in xyz],
                    f"{math.sqrt(sum(v*v for v in xyz)):.8f}",
                    r["flags"],
                    int(not r["flags"] & 0x8E),
                    metadata["recording_quality_flags"],
                    metadata["calibration_id"],
                    f"{average:.8f}" if average is not None else "",
                    in_range,
                ]
            )


def write_gyro(destination, metadata, data):
    with destination.with_suffix(".gyro.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "session_id",
                "swing_id",
                "relative_time_us",
                "gx_raw",
                "gy_raw",
                "gz_raw",
                "gx_dps",
                "gy_dps",
                "gz_dps",
                "angular_speed_dps",
                "valid",
            ]
        )
        for t, x, y, z, flags in gyro_rows(data, metadata, metadata["gyro_samples"]):
            values = (x / 16.4, y / 16.4, z / 16.4)
            writer.writerow(
                [
                    metadata["session_id"],
                    metadata["swing_id"],
                    t,
                    *(
                        [x, y, z, *values, math.hypot(*values)]
                        if not flags
                        else [""] * 7
                    ),
                    int(not flags),
                ]
            )


def export_file(source, destination=None):
    source = Path(source)
    destination = Path(destination) if destination else source.with_suffix(".csv")
    data = source.read_bytes()
    metadata, records = decode(data)
    average, in_range = None, ""
    if source.name.startswith("RACKET_"):
        metadata["sensor_role"] = "racket"
        metadata["clock_domain"] = "racket_local"
        metadata["calibration_scope"] = "nominal_scale_not_individually_calibrated"
        average, in_range = racket_range(metadata, records)
        metadata.update(
            racket_avg_g=average,
            full_power_in_range=in_range,
            full_power_range_g=FULL_POWER_RANGE_G,
        )
        for record in records:
            record["sensor"] = "racket"
    destination.parent.mkdir(parents=True, exist_ok=True)
    write_acceleration(destination, metadata, records, average, in_range)
    if metadata["format_version"] == 2:
        write_gyro(destination, metadata, data)
    destination.with_suffix(".metadata.json").write_text(json.dumps(metadata, indent=2))
    return metadata


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("files", nargs="+")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    for file in args.files:
        source = Path(file)
        dest = args.output / (source.stem + ".csv") if args.output else None
        m = export_file(source, dest)
        print(
            source.name,
            "-> CSV;",
            m["wrist_samples"],
            "wrist,",
            m["elbow_samples"],
            "elbow; CRC OK",
        )
