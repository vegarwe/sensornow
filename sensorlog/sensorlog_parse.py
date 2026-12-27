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
than computed. (The ULP build, whose frames carry "ulp_err", samples on its own
timer instead: 59.7 s measured for s=60.) That is under 4% of a frame's window
and the firmware sends no per-sample clock, so it cannot be recovered -- it is
noted, not corrected.
"""

import json
import re
from dataclasses import dataclass, field
from datetime import datetime, timedelta

# The oldest logs predate the `s` field. data.py assumed 2 minutes; keep that so
# old numbers reproduce rather than silently shifting.
DEFAULT_INTERVAL_S = 2 * 60

# The sensor buffers at most this many samples before it has to transmit
# (`readings[10]` in src/main.cpp), so the longest a healthy device can stay
# quiet is MAX_BUFFERED * interval_s.
MAX_BUFFERED = 10

# ADC counts -> volts for the classic EZSBC divider: two equal resistors into a
# 12-bit ADC at 3.3V full scale. Deliberately NOT applied by default -- see
# README, at least one logged device does not match this scale.
CLASSIC_DIVIDER = 2 * 3.3 / 4095

# Per-device counts -> volts, for boards the classic divider gets wrong.
#
# c8:2b:96:b5:90:e0 reads ~2735 on a cell that was recently charged and is
# sitting at about 4.2V. The classic divider turns that into 4.41V, some 5%
# high, which is ordinary error for an uncalibrated ESP32 ADC. So: anchored on
# 4.20V at 2735 counts (2026-11-09).
#
# Two years of archive agree. Over 38350 frames from 2024-05 to 2026-04 the
# device ranges 1912..2737 counts, which this scale maps to 2.94..4.20V -- a
# li-ion cell from full charge down to its protection cutoff, with both ends
# landing where they should. The classic divider makes the same span 3.08..4.41V,
# and nothing on a single cell reaches 4.41V off the charger.
#
# Note it is anchored on a *known* voltage, not on the highest count on record:
# a reading taken while charging sits above any resting cell voltage, so using a
# maximum as the full-charge point biases the whole scale low. That is also why
# --summary's batt_max is the wrong number to calibrate from.
#
# The firmware rewrite changed that. From 2026-12-27 the same board, same
# divider, runs Arduino core 3.x firmware that sends "batt" instead of "b", and
# reads about 13% fewer counts for the same voltage: 2380 on a cell just off
# the charger (~4.2V), ~2725 on USB power (VIN ~4.75V behind the input diode).
# The owner's 2022 formula (sensor_data/data.py), classic divider + 0.36V,
# fits both. So the scale depends on the payload format as well as the device.
#
# mac -> {payload key of the battery field: (volts per count, offset volts)}
DEVICE_BATTERY_CALIBRATION = {
    "c8:2b:96:b5:90:e0": {
        "b": (4.20 / 2735, 0.0),
        "batt": (CLASSIC_DIVIDER, 0.36),
    },
}

# The ADC is 12-bit, so a count outside this is not a measurement.
ADC_MAX = 4095

# Plausibility windows for a reading.
#
# A sensor that is wired up but dead reports something in range for the data
# type and nonsense for the world: c8:2b:96:b5:90:e0 has sent humidity 1.00 in
# every frame on record. These bounds are deliberately wide. The job is to
# reject a sensor that is not measuring, not to second-guess one that is -- so
# nothing here names a device, and the day that board gets a new sensor its
# readings start passing on their own.
TEMPERATURE_MIN_C = -40.0  # BME280 and DHT22 both spec'd from here
TEMPERATURE_MAX_C = 85.0  # BME280 ceiling (DHT22 stops at 80)
HUMIDITY_MIN_PCT = 2.0  # does not happen in a heated house
HUMIDITY_MAX_PCT = 100.0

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
    # Which payload key the battery came from ("b", "batt", "battery_voltage"):
    # firmware generations differ in ADC scale, see DEVICE_BATTERY_CALIBRATION.
    battery_key: str | None = None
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

    return parse_payload(t, topic, payload_text)


def parse_payload(t, topic, payload_text):
    """One payload received at `t` on `topic` -> Frame, or None if unparseable.

    Split out of parse_line so the service can decode a message it just
    received without first rendering it as a log line and parsing that back.
    Live and archived frames therefore go through exactly the same code.
    """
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
    # Lowercased either way: it is a dict key here and a topic segment in
    # sensorlog_ha, so one device must not be able to appear as two.
    match = _TOPIC_MAC.search(topic)
    mac = match.group(1) if match else data.get("m")
    mac = mac.lower() if isinstance(mac, str) else None

    battery_key = next((k for k in ("b", "batt", "battery_voltage") if k in data), None)
    battery = data.get(battery_key) if battery_key else None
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
        battery_key=battery_key,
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


def _finite(value):
    """-> float, or None for anything that is not a real number.

    The firmware prints unread channels with %.2f of NAN, so a frame can carry
    a literal nan. Python's json accepts NaN, which then poisons every
    comparison it touches -- NaN passes no bounds check, but it also fails
    every one, so it has to be caught before the windows below.
    """
    if value is None or isinstance(value, bool):
        return None
    try:
        value = float(value)
    except (TypeError, ValueError):
        return None
    if value != value or value in (float("inf"), float("-inf")):
        return None
    return value


def usable_temperature(value):
    """The temperature, or None if it is not a measurement."""
    value = _finite(value)
    if value is None or not TEMPERATURE_MIN_C <= value <= TEMPERATURE_MAX_C:
        return None
    return value


def usable_humidity(value):
    """The humidity, or None if it is not a measurement.

    This is what rejects the flat 1.00 c8:2b:96:b5:90:e0 reports: a dead or
    disconnected sensor pinned at its floor, not 1% air.
    """
    value = _finite(value)
    if value is None or not HUMIDITY_MIN_PCT <= value <= HUMIDITY_MAX_PCT:
        return None
    return value


def usable_battery_raw(value):
    """The battery count, or None if it is not a measurement.

    Two values get dropped, and both are reported rather than measured:

    0      a board with no voltage divider (the feather_ezsbc env) always
           sends 0. That means "not measured", not "flat", so letting it
           through would draw a cliff to zero in a discharge curve.
    >4095  above full scale for a 12-bit ADC. Old frames from
           c4:dd:57:8c:ec:e0 carry b=115819724, which would flatten the
           y-axis of any plot it appears in.
    """
    if value is None or isinstance(value, bool):
        return None
    try:
        value = int(value)
    except (TypeError, ValueError):
        return None
    if value <= 0 or value > ADC_MAX:
        return None
    return value


def battery_calibration(mac, battery_key=None):
    """(volts per count, offset volts) for one device and payload format.

    The classic divider with no offset unless the device is corrected."""
    per_format = DEVICE_BATTERY_CALIBRATION.get((mac or "").lower(), {})
    return per_format.get(battery_key, (CLASSIC_DIVIDER, 0.0))


def battery_volts(mac, battery_raw, battery_key=None):
    """Battery volts for one device, or None if there is no measurement."""
    raw = usable_battery_raw(battery_raw)
    if raw is None:
        return None
    scale, offset = battery_calibration(mac, battery_key)
    return round(offset + raw * scale, 3)
