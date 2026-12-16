#!/usr/bin/env python3
"""Build /etc/rpi-max-boost-power.csv from the measured raw samples.

Uses the median of each (frequency, worker-count) sample set, which rejects
the PMIC spikes/dips seen at 3400 MHz. Emits 31 frequency rows (500-3500 MHz,
100 MHz steps) x 5 usage points (0/25/50/75/100 %) = 155 points, under the
loader's 512-point cap.
"""
import argparse
import csv
import os
import statistics

USAGES = [0, 25, 50, 75, 100]
FREQS = list(range(500, 3501, 100))


def add(points, freq_mhz, usage, power, priority):
    key = (int(freq_mhz), int(usage))
    if key not in points or priority > points[key][1]:
        points[key] = (float(power), priority)


def load_raw(points, path, priority):
    """Median power per (frequency, workers), skipping invalid samples."""
    if not os.path.exists(path):
        print("missing:", path)
        return
    agg = {}
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            try:
                freq = int(r["freq_target_khz"])
                actual = int(r["freq_actual_khz"])
                workers = int(r["workers"])
                thr = int((r["throttled"] or "0x0").strip(), 16)
                if actual != freq or (thr & 0xF) != 0:
                    continue
                if r.get("valid", "1") == "0":
                    continue
                agg.setdefault((freq // 1000, workers), []).append(
                    float(r["power_mw"]))
            except (KeyError, ValueError):
                continue
    for (freq, workers), vals in agg.items():
        add(points, freq, workers * 25, statistics.median(vals), priority)
    print("%-40s %d points" % (os.path.basename(path), len(agg)))


def load_idle(points, path, priority):
    """Override the 0% column with a fresh idle-only measurement."""
    if not os.path.exists(path):
        print("missing:", path)
        return
    n = 0
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            try:
                if int(r["workers"]) != 0:
                    continue
                if r.get("valid", "1") == "0":
                    continue
                add(points, int(r["freq_mhz"]), 0,
                    float(r["power_mw"]), priority)
                n += 1
            except (KeyError, ValueError):
                continue
    print("%-40s %d idle points" % (os.path.basename(path), n))


def interp(points, x):
    """Piecewise-linear interpolation, linear extrapolation at both ends."""
    if len(points) == 1:
        return points[0][1]
    if x <= points[0][0]:
        (x0, y0), (x1, y1) = points[0], points[1]
    elif x >= points[-1][0]:
        (x0, y0), (x1, y1) = points[-2], points[-1]
    else:
        for (x0, y0), (x1, y1) in zip(points, points[1:]):
            if x0 <= x <= x1:
                break
    if x1 == x0:
        return y0
    return y0 + (y1 - y0) * (x - x0) / (x1 - x0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="/etc/rpi-max-boost-power.csv")
    ap.add_argument("--raw", action="append", required=True,
                    help="raw measurement CSV (repeatable)")
    ap.add_argument("--idle-summary", default=None,
                    help="optional summary CSV used to override the 0%% column")
    args = ap.parse_args()

    points = {}
    for i, path in enumerate(args.raw):
        load_raw(points, path, 1 + i)
    if args.idle_summary:
        load_idle(points, args.idle_summary, 20)

    if not points:
        raise SystemExit("no measured points")

    # Full usage curve per measured frequency.
    rows = {}
    for (freq, usage), (power, _pri) in points.items():
        rows.setdefault(freq, {})[usage] = power

    curves = {}
    for freq, d in rows.items():
        pts = sorted(d.items())
        curves[freq] = [interp(pts, u) for u in USAGES]

    measured = sorted(curves)
    out = {}
    for i, usage in enumerate(USAGES):
        col = [(f, curves[f][i]) for f in measured]
        for freq in FREQS:
            out[(freq, usage)] = interp(col, freq)

    # 3500 has no OPP; hold the 3400 values.
    for usage in USAGES:
        out[(3500, usage)] = out[(3400, usage)]

    with open(args.out, "w") as f:
        f.write("# rpi-max-boost CPU power table (VDD_CORE, mW, median)\n")
        f.write("# measured: 500-3000 (0-100%), 3100-3300 (0-100%), 3400 (0-100%)\n")
        f.write("# interpolated: 100 MHz rows; 3500 holds 3400\n")
        f.write("freq_mhz,usage_pct,power_mw\n")
        for freq in FREQS:
            for usage in USAGES:
                f.write("%d,%d,%d\n" % (freq, usage, round(out[(freq, usage)])))

    print("\nwrote %s: %d points" % (args.out, len(FREQS) * len(USAGES)))
    print("measured freqs:", measured)
    print()
    print("%5s %7s %7s %7s %7s %7s" % ("MHz", "0%", "25%", "50%", "75%", "100%"))
    for freq in FREQS:
        print("%5d " % freq + " ".join("%7d" % round(out[(freq, u)])
                                       for u in USAGES))


if __name__ == "__main__":
    main()
