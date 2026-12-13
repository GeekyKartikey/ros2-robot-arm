#!/usr/bin/env python3
"""Read-only joint-position telemetry analysis, independent of ROS and Gazebo."""

import argparse
import json
import math
import re
import statistics
import sys
from pathlib import Path


def _number(value, context):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{context}: expected a number")
    try:
        value = float(value)
    except OverflowError as exc:
        raise ValueError(f"{context}: number is too large") from exc
    if not math.isfinite(value):
        raise ValueError(f"{context}: expected a finite number")
    return value


def summarize(trace):
    """Return metrics from timestamped position samples; never infer commands."""
    if not isinstance(trace, dict):
        raise ValueError("trace must be a JSON object")
    columns = trace.get("columns")
    if (not isinstance(columns, list) or len(columns) < 2
            or columns[0] != "time_s"
            or any(not isinstance(name, str) or not re.fullmatch(
                r"[A-Za-z_][A-Za-z0-9_]*_rad", name) for name in columns[1:])):
        raise ValueError("columns must be time_s followed by joint names ending in _rad")
    if len(set(columns)) != len(columns):
        raise ValueError("duplicate column names")
    samples = trace.get("samples")
    if not isinstance(samples, list) or len(samples) < 2:
        raise ValueError("at least two samples are required")
    rows = []
    for i, row in enumerate(samples):
        if not isinstance(row, list) or len(row) != len(columns):
            raise ValueError(f"sample {i}: expected {len(columns)} values")
        values = [_number(v, f"sample {i}, {name}") for name, v in zip(columns, row)]
        if values[0] < 0 or (rows and values[0] <= rows[-1][0]):
            raise ValueError(f"sample {i}: timestamps must be nonnegative and strictly increasing")
        rows.append(values)
    times = [row[0] for row in rows]
    intervals = [b - a for a, b in zip(times, times[1:])]
    duration = times[-1] - times[0]
    median_interval = statistics.median(intervals)
    joints = {}
    for index, name in enumerate(columns[1:], start=1):
        positions = [row[index] for row in rows]
        changes = [b - a for a, b in zip(positions, positions[1:])]
        try:
            metrics = {
                "initial_rad": positions[0],
                "final_rad": positions[-1],
                "min_rad": min(positions),
                "max_rad": max(positions),
                "range_rad": max(positions) - min(positions),
                "net_change_rad": positions[-1] - positions[0],
                "sampled_travel_rad": math.fsum(abs(x) for x in changes),
                "max_sampled_speed_rad_s": max(abs(d) / dt for d, dt in zip(changes, intervals)),
            }
        except (OverflowError, ZeroDivisionError) as exc:
            raise ValueError(f"{name}: numeric range exceeds analysis precision") from exc
        if not all(math.isfinite(v) for v in metrics.values()):
            raise ValueError(f"{name}: nonfinite derived metric")
        joints[name[:-4]] = metrics
    frequency = (len(rows) - 1) / duration
    if not math.isfinite(frequency):
        raise ValueError("sampling frequency exceeds analysis precision")
    return {
        "sample_count": len(rows),
        "duration_s": duration,
        "mean_sample_rate_hz": frequency,
        "median_interval_s": median_interval,
        "max_interval_s": max(intervals),
        "joints": joints,
    }


def format_text(report):
    lines = [
        f"Samples: {report['sample_count']}",
        f"Duration: {report['duration_s']:.6f} s",
        f"Mean sample rate: {report['mean_sample_rate_hz']:.6f} Hz",
        f"Median / maximum interval: {report['median_interval_s']:.6f} / "
        f"{report['max_interval_s']:.6f} s",
        "",
        "Joint | range (rad) | net change (rad) | sampled travel (rad) | max sampled speed (rad/s)",
    ]
    for name, metrics in report["joints"].items():
        lines.append(f"{name} | {metrics['range_rad']:.6f} | "
                     f"{metrics['net_change_rad']:.6f} | {metrics['sampled_travel_rad']:.6f} | "
                     f"{metrics['max_sampled_speed_rad_s']:.6f}")
    lines.append("\nDescriptive sampled feedback only; not a controller or safety acceptance test.")
    return "\n".join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path, help="JSON position trace")
    parser.add_argument("--format", choices=("text", "json"), default="text")
    args = parser.parse_args(argv)
    try:
        with args.trace.open(encoding="utf-8") as stream:
            report = summarize(json.load(stream))
    except (OSError, UnicodeError, ValueError, OverflowError) as exc:
        print(f"telemetry: {exc}", file=sys.stderr)
        return 1
    if args.format == "json":
        print(json.dumps(report, indent=2, allow_nan=False))
    else:
        print(format_text(report))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
