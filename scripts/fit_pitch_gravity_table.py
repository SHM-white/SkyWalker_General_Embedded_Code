#!/usr/bin/env python3
"""Fit an encoder-keyed pitch gravity table from recorded CSV telemetry."""

import argparse
from bisect import bisect_left, bisect_right
from collections import defaultdict
import csv
from dataclasses import dataclass
import math
from pathlib import Path
from statistics import median
import sys


JOINT = "gimbal.pitch_joint"
EFFORT = "gimbal.pitch_effort"
TORQUE = "motor.pitch_torque"
VELOCITY = "motor.pitch_vel"
FLAGS = "gimbal.flags"
PITCH_VALID = (1 << 8) | (1 << 16)
TIME_NAMES = ("sample_time_us", "time_s", "t_s", "time_ms", "timestamp_ms",
              "timestamp_us", "elapsed_us", "host_time_us", "time")
NAME_COLUMNS = ("name", "variable", "channel")
VOFA_COLUMNS = ("Schema", "PitchJointMeasured", "PitchVelocityMeasured",
                "PitchEffortNm", "StateBits", "TimeLow", "TimeHigh")
VOFA_INDICES = (0, 21, 25, 26, 7, 3, 4)


@dataclass
class Sample:
    pos: float
    torque: float
    vel: float | None
    time: float | None


@dataclass
class Point:
    angle: float
    torque: float
    n: int
    n_up: int
    n_down: int
    friction: float | None


def number(value):
    try:
        result = float(value)
    except ValueError:
        return None
    return result if math.isfinite(result) else None


def cell(row, index):
    return number(row[index]) if index is not None and index < len(row) else None


def column(header, names):
    return next((header.index(name) for name in names if name in header), None)


def time_scale(name):
    if name.endswith("_ms"):
        return 1e-3
    if name.endswith("_us"):
        return 1e-6
    return 1.0


def pitch_valid(flags):
    return flags is not None and (round(flags) & PITCH_VALID) == PITCH_VALID


def torque_channel(names, source):
    return EFFORT if source == "effort" and EFFORT in names else TORQUE


def detect_format(header):
    schema = cell(header, 0)
    if (len(header) == 32 and (schema is not None and round(schema) == 113
                               or header == [f"I{i}" for i in range(32)])) or all(
            name in header for name in VOFA_COLUMNS):
        return "vofa113"
    if JOINT in header and (EFFORT in header or TORQUE in header):
        return "sirin-wide"
    if "value" in header and column(header, NAME_COLUMNS) is not None and column(
            header, (*TIME_NAMES, "timestamp")) is not None:
        return "sirin-long"
    raise ValueError("unrecognized CSV format (use --format generic for custom columns)")


def read_vofa(header, rows):
    if all(name in header for name in VOFA_COLUMNS):
        indices = [header.index(name) for name in VOFA_COLUMNS]
    elif header == [f"I{i}" for i in range(32)]:
        indices = VOFA_INDICES
    else:
        indices = VOFA_INDICES
        rows = [header, *rows]
    samples = []
    for row in rows:
        schema, pos, vel, torque, flags, low, high = (cell(row, i) for i in indices)
        if None in (schema, pos, torque, low, high) or round(schema) != 113 or not pitch_valid(flags):
            continue
        samples.append(Sample(pos, torque, vel, (round(low) + round(high) * 65536) * 1e-3))
    return len(rows), samples


def nearest(series, times, timestamp):
    index = bisect_left(times, timestamp)
    candidates = range(max(0, index - 1), min(len(times), index + 1))
    match = min(candidates, key=lambda i: abs(times[i] - timestamp), default=None)
    if match is not None and abs(times[match] - timestamp) <= 0.005:
        return series[match][1]
    return None


def read_long(header, rows, source):
    time_index = column(header, (*TIME_NAMES, "timestamp"))
    name_index = column(header, NAME_COLUMNS)
    value_index = column(header, ("value",))
    valid_index = column(header, ("valid",))
    if None in (time_index, name_index, value_index):
        raise ValueError("sirin-long requires timestamp, name and value columns")
    scale = time_scale(header[time_index])
    channels = defaultdict(list)
    seen = set()
    raw = 0
    for row in rows:
        if name_index >= len(row):
            continue
        if valid_index is not None and (valid_index >= len(row) or row[valid_index] != "1"):
            continue
        name = row[name_index]
        if name not in (JOINT, EFFORT, TORQUE, VELOCITY, FLAGS):
            continue
        seen.add(name)
        raw += name == JOINT
        time = cell(row, time_index)
        value = cell(row, value_index)
        if time is not None and value is not None:
            channels[name].append((time * scale, value))
    torque_name = torque_channel(seen, source)
    for name in (torque_name, VELOCITY, FLAGS):
        channels[name].sort()
    torque_times, vel_times, flag_times = (
        [time for time, _ in channels[name]] for name in (torque_name, VELOCITY, FLAGS)
    )
    samples = []
    for time, pos in channels[JOINT]:
        if FLAGS in seen and not pitch_valid(nearest(channels[FLAGS], flag_times, time)):
            continue
        torque = nearest(channels[torque_name], torque_times, time)
        if torque is not None:
            vel = nearest(channels[VELOCITY], vel_times, time)
            samples.append(Sample(pos, torque, vel, time))
    return raw, samples


def generic_index(header, spec):
    if spec is None:
        return None
    if spec.isdecimal() and int(spec) < len(header):
        return int(spec)
    if spec in header:
        return header.index(spec)
    raise ValueError(f"column {spec!r} not found")


def read_wide(header, rows, fmt, args):
    flags_index = None
    if fmt == "generic":
        if args.pos_col is None or args.torque_col is None:
            raise ValueError("generic format requires --pos-col and --torque-col")
        pos_index, torque_index, vel_index, time_index = (
            generic_index(header, spec)
            for spec in (args.pos_col, args.torque_col, args.vel_col, args.time_col)
        )
        if all(number(value) is not None for value in header):
            rows = [header, *rows]
    else:
        pos_index = column(header, (JOINT,))
        torque_index = column(header, (torque_channel(header, args.torque_source),))
        vel_index = column(header, (VELOCITY,))
        time_index = column(header, TIME_NAMES)
        flags_index = column(header, (FLAGS,))
        if None in (pos_index, torque_index):
            raise ValueError("sirin-wide requires pitch joint and selected torque columns")
    scale = time_scale(header[time_index]) if time_index is not None else 1.0
    samples = []
    for row in rows:
        pos = cell(row, pos_index)
        torque = cell(row, torque_index)
        if pos is None or torque is None:
            continue
        if flags_index is not None and not pitch_valid(cell(row, flags_index)):
            continue
        time = cell(row, time_index)
        samples.append(Sample(pos, torque, cell(row, vel_index),
                              time * scale if time is not None else None))
    return len(rows), samples


def read_samples(path, args):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = [[value.strip() for value in row] for row in csv.reader(stream)]
    rows = [row for row in rows if any(row)]
    if not rows:
        return 0, []
    header, *data = rows
    fmt = detect_format(header) if args.format == "auto" else args.format
    if fmt == "vofa113":
        return read_vofa(header, data)
    if fmt == "sirin-long":
        return read_long(header, data, args.torque_source)
    return read_wide(header, data, fmt, args)


def adjacent(left, right):
    return (left.time is not None and right.time is not None
            and left.vel is not None and right.vel is not None
            and 0 < right.time - left.time <= 0.2)


def filter_samples(samples, args):
    for i, sample in enumerate(samples):
        if abs(sample.torque) > args.torque_abs_max:
            continue
        if args.angle_min is not None and sample.pos < args.angle_min:
            continue
        if args.angle_max is not None and sample.pos > args.angle_max:
            continue
        if sample.vel is not None and abs(sample.vel) > args.max_vel:
            continue
        left = samples[i - 1] if i > 0 and adjacent(samples[i - 1], sample) else sample
        right = samples[i + 1] if i + 1 < len(samples) and adjacent(sample, samples[i + 1]) else sample
        if left is not right and abs((right.vel - left.vel) / (right.time - left.time)) > args.max_accel:
            continue
        yield sample


def estimate_viscous_damping(samples, vel_split):
    moving = [s for s in samples if s.vel is not None and abs(s.vel) >= vel_split]
    n_up = sum(1 for s in moving if s.vel > 0.0)
    n_down = len(moving) - n_up
    if n_up < 10 or n_down < 10:
        return 0.0
    q_mid = median(s.pos for s in moving)
    m = 5
    xtx = [[0.0] * m for _ in range(m)]
    xty = [0.0] * m
    for s in moving:
        dq = s.pos - q_mid
        x = (1.0, dq, dq * dq, 1.0 if s.vel > 0.0 else -1.0, s.vel)
        for i in range(m):
            xty[i] += x[i] * s.torque
            for j in range(m):
                xtx[i][j] += x[i] * x[j]
    aug = [row[:] + [xty[i]] for i, row in enumerate(xtx)]
    for i in range(m):
        pivot = max(range(i, m), key=lambda r: abs(aug[r][i]))
        if abs(aug[pivot][i]) < 1e-12:
            return 0.0
        aug[i], aug[pivot] = aug[pivot], aug[i]
        for j in range(i + 1, m):
            factor = aug[j][i] / aug[i][i]
            for k in range(i, m + 1):
                aug[j][k] -= factor * aug[i][k]
    beta = [0.0] * m
    for i in range(m - 1, -1, -1):
        beta[i] = (aug[i][m] - sum(aug[i][k] * beta[k] for k in range(i + 1, m))) / aug[i][i]
    return max(0.0, beta[4]) if math.isfinite(beta[4]) else 0.0


def fit(samples, low, high, args):
    viscous_b = estimate_viscous_damping(samples, args.vel_split)
    edges = [low + (high - low) * (i / args.points) for i in range(1, args.points)]
    bins = [[] for _ in range(args.points)]
    for sample in samples:
        bins[bisect_right(edges, sample.pos)].append(sample)
    points = []
    for bucket in bins:
        if len(bucket) < args.min_samples:
            continue
        # Enforce strict ordering at the precision emitted in the initializer.
        angle = round(median(sample.pos for sample in bucket), 4)
        if points and angle <= points[-1].angle:
            continue
        up = [sample.torque - viscous_b * sample.vel for sample in bucket
              if sample.vel is not None and sample.vel >= args.vel_split]
        down = [sample.torque - viscous_b * sample.vel for sample in bucket
                if sample.vel is not None and sample.vel <= -args.vel_split]
        friction = None
        if min(len(up), len(down)) >= args.min_dir_samples:
            up_torque, down_torque = median(up), median(down)
            torque = 0.5 * (up_torque + down_torque)
            friction = 0.5 * (up_torque - down_torque)
        else:
            torque = median(sample.torque for sample in bucket)
        points.append(Point(angle, round(torque, 4), len(bucket), len(up), len(down), friction))
    return points, viscous_b


def diagnostics(raw, samples, low, high, points, viscous_b):
    print(f"Samples: raw={raw}, kept={len(samples)}", file=sys.stderr)
    print(f"Observed angle range: [{low:.4f}, {high:.4f}] rad", file=sys.stderr)
    if viscous_b > 0.0:
        print(f"Estimated viscous damping: {viscous_b:.4f} Nm/(rad/s)", file=sys.stderr)
    print("   angle   torque      n   n_up n_down friction_est mode", file=sys.stderr)
    for point in points:
        friction = "-" if point.friction is None else f"{point.friction:.4f}"
        mode = "hold/one-way" if point.friction is None else "bidir"
        print(f"{point.angle:8.4f} {point.torque:8.4f} {point.n:6} {point.n_up:6} "
              f"{point.n_down:6} {friction:>12} {mode}", file=sys.stderr)
    if not points:
        return
    angles = [point.angle for point in points]
    errors = []
    for sample in samples:
        index = bisect_left(angles, sample.pos)
        if index == 0 or index == len(points):
            predicted = points[0 if index == 0 else -1].torque
        else:
            left, right = points[index - 1:index + 1]
            fraction = (sample.pos - left.angle) / (right.angle - left.angle)
            predicted = left.torque + fraction * (right.torque - left.torque)
        errors.append(abs(predicted - sample.torque))
    rmse = math.hypot(*errors) / math.sqrt(len(errors))
    print(f"Interpolation RMSE: {rmse:.4f} Nm, max abs error: {max(errors):.4f} Nm", file=sys.stderr)
    if angles[0] > 2.67 or angles[-1] < 3.40:
        print("Warning: fitted table does not cover [2.67, 3.40] rad", file=sys.stderr)
    if any(point.friction is None for point in points):
        print("Warning: some bins lack bidirectional friction cancellation", file=sys.stderr)


def initializer(points):
    rows = ",\n                           ".join(
        f"{{{point.angle:.4f}f, {point.torque:.4f}f}}" for point in points
    )
    return (
        ".pitch_gravity = {.torque_nm = 0.9937f,\n"
        "                  .angle_offset_rad = 0.1028f,\n"
        "                  .use_table = true,\n"
        f"                  .table_count = {len(points)},\n"
        "                  .table = {{" + rows + "}}},\n"
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inputs", nargs="+", type=Path)
    parser.add_argument("--format", choices=("auto", "sirin-wide", "sirin-long", "vofa113", "generic"),
                        default="auto")
    parser.add_argument("--torque-source", choices=("effort", "motor"), default="effort")
    for name in ("pos", "torque", "vel", "time"):
        parser.add_argument(f"--{name}-col")
    parser.add_argument("--points", type=int, default=11)
    parser.add_argument("--min-samples", type=int, default=5)
    parser.add_argument("--min-dir-samples", type=int, default=3)
    parser.add_argument("--vel-split", type=float, default=0.02)
    parser.add_argument("--max-vel", type=float, default=0.35)
    parser.add_argument("--max-accel", type=float, default=1.5)
    parser.add_argument("--torque-abs-max", type=float, default=5.0)
    parser.add_argument("--angle-min", type=float)
    parser.add_argument("--angle-max", type=float)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if not 2 <= args.points <= 32:
        parser.error("--points must be between 2 and 32")
    if min(args.min_samples, args.min_dir_samples) < 1:
        parser.error("minimum sample counts must be positive")
    if not math.isfinite(args.vel_split) or args.vel_split <= 0:
        parser.error("--vel-split must be finite and positive")
    for name, value in (("--max-vel", args.max_vel), ("--max-accel", args.max_accel),
                        ("--torque-abs-max", args.torque_abs_max)):
        if not math.isfinite(value) or value < 0:
            parser.error(f"{name} must be finite and nonnegative")
    if any(value is not None and not math.isfinite(value) for value in (args.angle_min, args.angle_max)):
        parser.error("angle limits must be finite")
    if args.angle_min is not None and args.angle_max is not None and args.angle_min > args.angle_max:
        parser.error("--angle-min must not exceed --angle-max")

    raw = 0
    kept = []
    for path in args.inputs:
        try:
            count, samples = read_samples(path, args)
        except (OSError, ValueError, csv.Error) as error:
            parser.exit(1, f"{path}: {error}\n")
        raw += count
        kept.extend(filter_samples(samples, args))
    if not kept:
        print(f"Samples: raw={raw}, kept=0", file=sys.stderr)
        parser.exit(1, "No valid pitch gravity points remain\n")
    low = min(sample.pos for sample in kept)
    high = max(sample.pos for sample in kept)
    points, viscous_b = fit(kept, low, high, args)
    diagnostics(raw, kept, low, high, points, viscous_b)
    if not points:
        parser.exit(1, "No valid pitch gravity points remain\n")

    result = initializer(points)
    if args.output is not None:
        try:
            args.output.write_text(result, encoding="utf-8")
        except OSError as error:
            parser.exit(1, f"{args.output}: {error}\n")
    print(result, end="")


if __name__ == "__main__":
    main()
