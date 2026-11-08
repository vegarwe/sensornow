#!/usr/bin/env python3
"""Read sensorlog files -- and every older log format on record -- into frames.

All interpretation lives here rather than in the service, so the archive stays
raw and a mistake in this file is always fixable by rerunning it.

Line shape, all years:

    <timestamp> <topic> <payload>

Payload shapes seen so far, oldest first:

    {"temperature":24.90,"humidity":39.80,"battery_voltage":1918,"millis":2085}
    {"b":2279,"m":"c4:dd:57:8c:e8:20","d":[[24.30,35.20],...]}
    {"b":2735,"s":300,"d":[[19.90,1.00],...]}
    {"batt":0,"sleep_s":60,"temp_humidity":[[26.90,34.90],...]}

Sample timestamps
-----------------
`s` / `sleep_s` is the sleep between samples in seconds. The sensor takes the
*last* sample immediately before transmitting, so with N samples in the array
and the frame received at t:

    sample i  ->  t - s * (N - 1 - i)

so sample N-1 lands on t itself. (The 2022 data.py got this off by one, putting
the last sample at t - s and the first at t - s*N.)

This ignores the ~2.2 s the board is awake per cycle, so the true spacing is
s + 2.2 s and the oldest sample in a 10-deep frame is really ~20 s further back
than computed. That is under 4% of a 600 s window and the firmware sends no
per-sample clock, so it cannot be recovered -- it is noted, not corrected.
"""

import json
import re
from dataclasses import dataclass, field
from datetime import datetime, timedelta

# The oldest logs predate the `s` field. data.py assumed 2 minutes; keep that so
# old numbers reproduce rather than silently shifting.
DEFAULT_INTERVAL_S = 2 * 60

# ADC counts -> volts for the classic EZSBC divider: two equal resistors into a
# 12-bit ADC at 3.3V full scale. Deliberately NOT applied by default -- see
# README, at least one logged device does not match this scale.
CLASSIC_DIVIDER = 2 * 3.3 / 4095

_TOPIC_MAC = re.compile(r"([0-9a-fA-F]{2}(?::[0-9a-fA-F]{2}){5})")


@dataclass
class Sample:
    t: datetime
    temperature: float
    humidity: float


@dataclass
class Frame:
    """One received message: a battery reading plus a burst of samples."""

    t: datetime
    topic: str
    mac: str | None
    battery_raw: int | None
    interval_s: int
    samples: list[Sample] = field(default_factory=list)
    raw: str = ""


def _parse_timestamp(text):
    """ISO8601, with or without offset, 'T' or space separated."""
    try:
        stamp = datetime.fromisoformat(text)
    except ValueError:
        return None
    if stamp.tzinfo is None:
        # Old logs are naive local time (Europe/Oslo when they were written).
        # Attach the reader's local zone so aware and naive never get compared.
        stamp = stamp.astimezone()
    return stamp


def _split_line(line):
    """-> (timestamp_text, topic, payload_text) or None."""
    parts = line.split(" ", 3)
    if len(parts) < 3:
        return None

    # '2022-03-19 22:52:35.000000 topic {...}' has a space in the timestamp;
    # '2026-11-08T21:14:03+01:00 topic {...}' does not.
    if re.match(r"^\d{4}-\d{2}-\d{2}$", parts[0]):
        if len(parts) < 4:
            return None
        return f"{parts[0]} {parts[1]}", parts[2], parts[3]
    return parts[0], parts[1], " ".join(parts[2:])


def _clean_payload(text):
    """Undo the wrappers various old loggers put around the JSON."""
    text = text.strip()
    # The 2022 python logger wrote bytes repr: b'{"b":2298,...}'
    if text.startswith("b'") and text.endswith("'"):
        text = text[2:-1]
    elif text.startswith('b"') and text.endswith('"'):
        text = text[2:-1]
    # The gateway's own log prefixes a hex dump: (0x7b22...) {"batt":0,...}
    if text.startswith("(0x"):
        close = text.find(")")
        if close != -1:
            text = text[close + 1 :].strip()
    return text


def parse_line(line):
    """One log line -> Frame, or None if it is blank or unparseable."""
    line = line.strip()
    if not line:
        return None

    split = _split_line(line)
    if not split:
        return None
    stamp_text, topic, payload_text = split

    t = _parse_timestamp(stamp_text)
    if t is None:
        return None

    payload_text = _clean_payload(payload_text)
    # Unrecoverable frames were stored as 0x<hex> by the service; decode back.
    if payload_text.startswith("0x"):
        try:
            payload_text = bytes.fromhex(payload_text[2:]).decode("utf-8")
        except (ValueError, UnicodeDecodeError):
            return None

    try:
        data = json.loads(payload_text)
    except json.JSONDecodeError:
        return None
    if not isinstance(data, dict):
        return None

    # The MAC is in the topic for every format except the very oldest, which
    # published everything to /sensor_now/data and carried "m" in the payload.
    match = _TOPIC_MAC.search(topic)
    mac = match.group(1).lower() if match else data.get("m")

    battery = data.get("b", data.get("batt", data.get("battery_voltage")))
    battery_raw = int(battery) if battery is not None else None

    interval_s = int(data.get("s", data.get("sleep_s", DEFAULT_INTERVAL_S)))

    rows = data.get("d", data.get("temp_humidity"))
    if rows is None and "temperature" in data:
        # Oldest shape: a single reading at top level, taken at send time.
        rows = [[data.get("temperature"), data.get("humidity")]]
    rows = rows or []

    count = len(rows)
    samples = []
    for index, row in enumerate(rows):
        temperature = row[0] if len(row) > 0 else None
        humidity = row[1] if len(row) > 1 else None
        samples.append(
            Sample(
                # Last sample is "now"; walk backwards from there.
                t=t - timedelta(seconds=interval_s * (count - 1 - index)),
                temperature=temperature,
                humidity=humidity,
            )
        )

    return Frame(
        t=t,
        topic=topic,
        mac=mac,
        battery_raw=battery_raw,
        interval_s=interval_s,
        samples=samples,
        raw=payload_text,
    )


def read_files(paths):
    """Yield Frames from each path in order, skipping lines that will not parse."""
    for path in paths:
        with open(path, encoding="utf-8", errors="replace") as handle:
            for line in handle:
                frame = parse_line(line)
                if frame is not None:
                    yield frame


def to_volts(battery_raw, adjustment=0.0, scale=CLASSIC_DIVIDER):
    """Opt-in ADC -> volts. Verify the scale per device before trusting it."""
    return adjustment + battery_raw * scale
