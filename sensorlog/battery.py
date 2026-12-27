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

from sensorlog_parse import (
    CLASSIC_DIVIDER,
    battery_calibration,
    read_files,
    to_volts,
    usable_battery_raw,
    usable_humidity,
    usable_temperature,
)

DEFAULT_GLOBS = ["/var/lib/sensorlog/now.log"]


def usable_battery(frame):
    """The battery reading, or None if it is not one. See usable_battery_raw."""
    return usable_battery_raw(frame.battery_raw)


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
        batteries = [b for b in (usable_battery(f) for f in group) if b is not None]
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
            value = usable_battery(frame)
            if value is None:
                continue
            row = [frame.t.isoformat(timespec="seconds"), mac, value]
            if as_volts:
                # Per-device scale, so this agrees with what sensorlog_ha
                # publishes rather than quietly using a different one.
                scale, offset = battery_calibration(mac, frame.battery_key)
                row.append(round(to_volts(value, adjustment + offset, scale), 4))
            writer.writerow(row)


def emit_temps(frames):
    """CSV of every sample. Readings that are not measurements come out empty.

    Blank rather than dropped, and per column rather than per row: one dead
    sensor on a board should not cost the reading next to it. c8:2b:96:b5:90:e0
    sends a real temperature and a stuck humidity of 1.00 in the same sample.
    """
    writer = csv.writer(sys.stdout)
    writer.writerow(["t", "mac", "temperature", "humidity"])
    for mac, group in sorted(frames.items(), key=lambda kv: str(kv[0])):
        for frame in group:
            for sample in frame.samples:
                temperature = usable_temperature(sample.temperature)
                humidity = usable_humidity(sample.humidity)
                if temperature is None and humidity is None:
                    continue
                writer.writerow(
                    [
                        sample.t.isoformat(timespec="seconds"),
                        mac,
                        "" if temperature is None else temperature,
                        "" if humidity is None else humidity,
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
        # The DHT returns occasional wild temperatures on a failed read; keep
        # the plot readable without editing the archive.
        points = [(s.t, usable_temperature(s.temperature)) for f in group for s in f.samples]
        points = [(t, v) for t, v in points if v is not None]
        if not points:
            continue
        temp_axis.plot([p[0] for p in points], [p[1] for p in points], "-", linewidth=0.5, alpha=0.35, color="tab:red")
    temp_axis.set_ylabel("temperature (°C)", color="tab:red")
    temp_axis.tick_params(axis="y", labelcolor="tab:red")

    for mac, group in sorted(frames.items(), key=lambda kv: str(kv[0])):
        points = [(f.t, usable_battery(f), f.battery_key) for f in group]
        points = [p for p in points if p[1] is not None]
        if not points:
            continue
        times = [p[0] for p in points]
        values = []
        for _, value, key in points:
            if as_volts:
                scale, offset = battery_calibration(mac, key)
                value = to_volts(value, adjustment + offset, scale)
            values.append(value)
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
    parser.add_argument(
        "--volts",
        action="store_true",
        help=f"scale to volts ({CLASSIC_DIVIDER:.6f} V/count unless the device is in DEVICE_BATTERY_CALIBRATION)",
    )
    parser.add_argument("--adjust", type=float, default=0.0, help="volt offset added after scaling")
    args = parser.parse_args()

    patterns = args.files or DEFAULT_GLOBS
    # Check every pattern individually and refuse to run if any matched nothing.
    # Folding them into one set first means a moved or mistyped file contributes
    # no paths, no error, and a quietly smaller dataset -- which in a discharge
    # curve looks like a real gap rather than a mistake.
    paths, unmatched = [], []
    for pattern in patterns:
        hits = sorted(glob.glob(pattern))
        paths.extend(hits) if hits else unmatched.append(pattern)
    if unmatched:
        sys.exit(f"matched no files: {', '.join(unmatched)}")
    paths = list(dict.fromkeys(paths))  # de-duplicate, keep order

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
