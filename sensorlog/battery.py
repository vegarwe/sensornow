#!/usr/bin/env python3
"""Battery reading over time, out of any mix of sensorlog and 2022-era logs.

    ./battery.py --summary                       what is in the files, per device
    ./battery.py                                 CSV of every battery reading
    ./battery.py --mac c8:2b:96:b5:90:e0         one device
    ./battery.py --temps                         CSV of samples instead
    ./battery.py --plot                          needs matplotlib

Default output is the raw ADC count, because that is what the sensor actually
measured. --volts applies the classic EZSBC divider, which is not right for
every device on record -- see README.
"""

import argparse
import csv
import glob
import sys
from collections import defaultdict

from sensorlog_parse import CLASSIC_DIVIDER, read_files, to_volts

DEFAULT_GLOBS = ["/var/lib/sensorlog/now.log"]


def collect(paths, wanted_mac):
    frames = defaultdict(list)
    for frame in read_files(paths):
        if wanted_mac and frame.mac != wanted_mac:
            continue
        frames[frame.mac].append(frame)
    for mac in frames:
        frames[mac].sort(key=lambda f: f.t)
    return frames


def summary(frames):
    rows = []
    for mac, group in sorted(frames.items(), key=lambda kv: str(kv[0])):
        batteries = [f.battery_raw for f in group if f.battery_raw]
        rows.append(
            {
                "mac": mac or "(unknown)",
                "frames": len(group),
                "samples": sum(len(f.samples) for f in group),
                "first": group[0].t.isoformat(timespec="seconds"),
                "last": group[-1].t.isoformat(timespec="seconds"),
                "batt_first": batteries[0] if batteries else "",
                "batt_last": batteries[-1] if batteries else "",
                "batt_min": min(batteries) if batteries else "",
                "batt_max": max(batteries) if batteries else "",
            }
        )
    writer = csv.DictWriter(sys.stdout, fieldnames=list(rows[0]) if rows else ["mac"])
    writer.writeheader()
    writer.writerows(rows)


def emit_battery(frames, as_volts, adjustment):
    writer = csv.writer(sys.stdout)
    writer.writerow(["t", "mac", "battery_raw"] + (["volts"] if as_volts else []))
    for mac, group in sorted(frames.items(), key=lambda kv: str(kv[0])):
        for frame in group:
            if frame.battery_raw is None:
                continue
            # A board without a voltage divider reports 0. That is "not
            # measured", not "flat", so it must not land in a discharge curve.
            if frame.battery_raw == 0:
                continue
            row = [frame.t.isoformat(timespec="seconds"), mac, frame.battery_raw]
            if as_volts:
                row.append(round(to_volts(frame.battery_raw, adjustment), 4))
            writer.writerow(row)


def emit_temps(frames):
    writer = csv.writer(sys.stdout)
    writer.writerow(["t", "mac", "temperature", "humidity"])
    for mac, group in sorted(frames.items(), key=lambda kv: str(kv[0])):
        for frame in group:
            for sample in frame.samples:
                writer.writerow(
                    [
                        sample.t.isoformat(timespec="seconds"),
                        mac,
                        sample.temperature,
                        sample.humidity,
                    ]
                )


def plot(frames, as_volts, adjustment, out=None, title=None):
    import matplotlib

    if out:
        # No DISPLAY on a server, and we only want the file anyway.
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    figure, axis = plt.subplots(figsize=(13, 6.5))
    temp_axis = axis.twinx()

    # Temperature first and underneath: it is context for the battery curve,
    # not the subject. Thin and pale so it cannot be mistaken for the battery.
    for mac, group in sorted(frames.items(), key=lambda kv: str(kv[0])):
        points = [(s.t, s.temperature) for f in group for s in f.samples if s.temperature is not None]
        # The DHT returns 1.00 for humidity and occasional wild temperatures on
        # a failed read; keep the plot readable without editing the archive.
        points = [(t, v) for t, v in points if -40 < v < 80]
        if not points:
            continue
        temp_axis.plot([p[0] for p in points], [p[1] for p in points], "-", linewidth=0.5, alpha=0.35, color="tab:red")
    temp_axis.set_ylabel("temperature (°C)", color="tab:red")
    temp_axis.tick_params(axis="y", labelcolor="tab:red")

    for mac, group in sorted(frames.items(), key=lambda kv: str(kv[0])):
        points = [(f.t, f.battery_raw) for f in group if f.battery_raw]
        if not points:
            continue
        times = [p[0] for p in points]
        values = [to_volts(p[1], adjustment) if as_volts else p[1] for p in points]
        axis.plot(times, values, "-", label=mac, linewidth=1.2, zorder=3)

    axis.set_ylabel("battery " + ("(V)" if as_volts else "(ADC counts)"))
    axis.set_xlabel("time")
    axis.grid(alpha=0.3)
    axis.legend(loc="upper right", fontsize="small")
    axis.set_zorder(temp_axis.get_zorder() + 1)
    axis.patch.set_visible(False)
    if title:
        axis.set_title(title)
    figure.autofmt_xdate()
    figure.tight_layout()

    if out:
        figure.savefig(out, dpi=110)
        print(f"wrote {out}", file=sys.stderr)
    else:
        plt.show()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("files", nargs="*", help=f"log files (default: {DEFAULT_GLOBS[0]})")
    parser.add_argument("--mac", help="only this device")
    parser.add_argument("--summary", action="store_true", help="one row per device")
    parser.add_argument("--temps", action="store_true", help="samples instead of battery")
    parser.add_argument("--plot", action="store_true", help="plot instead of CSV")
    parser.add_argument("--out", help="save the plot here instead of opening a window")
    parser.add_argument("--title", help="plot title")
    parser.add_argument("--volts", action="store_true", help=f"scale by {CLASSIC_DIVIDER:.6f} V/count")
    parser.add_argument("--adjust", type=float, default=0.0, help="volt offset added after scaling")
    args = parser.parse_args()

    patterns = args.files or DEFAULT_GLOBS
    paths = sorted({p for pattern in patterns for p in glob.glob(pattern)} or set(patterns))
    missing = [p for p in paths if not glob.glob(p)]
    if missing:
        sys.exit(f"no such file: {', '.join(missing)}")

    frames = collect(paths, args.mac.lower() if args.mac else None)
    if not frames:
        sys.exit("no parseable frames found")

    if args.summary:
        summary(frames)
    elif args.plot or args.out:
        plot(frames, args.volts, args.adjust, args.out, args.title)
    elif args.temps:
        emit_temps(frames)
    else:
        emit_battery(frames, args.volts, args.adjust)


if __name__ == "__main__":
    main()
