#!/usr/bin/env python3
"""sensorlog -- append every ESP-NOW sensor frame to a flat file, forever.

Subscribes to the gateway's verbatim ESP-NOW forward (`now/#`) and appends one
line per message:

    2026-11-08T21:14:03.123456+01:00 now/c8:2b:96:b5:90:e0 {"b":2735,"s":300,"d":[[19.90,1.00]]}

timestamp, topic, raw payload -- space separated, newline terminated.

The payload is stored exactly as it arrived and is never re-serialised, because
this file is the archive. A parser bug found a year from now must not be able to
have already destroyed the data it was supposed to read. All interpretation
lives in sensorlog_parse.py, which runs over this file after the fact.

The line format deliberately matches the ad-hoc logs in sensor_data/ from 2022,
so one reader covers every year on record.

It also publishes each frame's newest sample to Home Assistant over MQTT
discovery (sensorlog_ha.py). That happens strictly after the archive write, and
a failure in it is logged rather than fatal: the archive is the thing worth
dying over, surfacing a value in a dashboard is not.
"""

import os
import signal
import ssl
import sys
import time
from datetime import datetime, timezone

import paho.mqtt.client as mqtt
from paho.mqtt.enums import CallbackAPIVersion

from sensorlog_ha import HomeAssistant

HOST = os.environ.get("SENSORLOG_HOST", "mqtt.hfgt47")
PORT = int(os.environ.get("SENSORLOG_PORT", "8883"))
CAFILE = os.environ.get("SENSORLOG_CAFILE", "/etc/mosquitto/ca_certificates/ca.crt")
USERNAME = os.environ.get("SENSORLOG_USER", "sensorlog")
OUTFILE = os.environ.get("SENSORLOG_FILE", "/var/lib/sensorlog/now.log")
TOPICS = os.environ.get("SENSORLOG_TOPICS", "now/#").split()
CLIENT_ID = os.environ.get("SENSORLOG_CLIENT_ID", "sensorlog")

# Home Assistant publishing. Set SENSORLOG_HA=0 to archive only -- which also
# makes this credential need nothing but 'topic read now/#' again.
HA_ENABLED = os.environ.get("SENSORLOG_HA", "1").lower() not in ("0", "no", "off", "")
HA_PREFIX = os.environ.get("SENSORLOG_HA_PREFIX", "homeassistant")
HA_STATE_PREFIX = os.environ.get("SENSORLOG_HA_STATE_PREFIX", "sensorlog")


def log(msg):
    """Status goes to stdout, i.e. journald. Never into the data file."""
    print(msg, flush=True)


def read_password():
    path = os.environ.get("SENSORLOG_PASSWORD_FILE")
    if not path:
        sys.exit("SENSORLOG_PASSWORD_FILE is not set")
    with open(path) as handle:
        return handle.read().strip()


def now():
    """Receive time, as an aware datetime in the local zone."""
    return datetime.now(timezone.utc).astimezone()


def timestamp(t):
    """Local time with offset, microseconds: 2026-11-08T21:14:03.123456+01:00."""
    return t.isoformat(timespec="microseconds")


def encode_payload(payload):
    """Render the payload as one safe line.

    UTF-8 text is kept verbatim -- that is what the sensors send and what makes
    the file greppable. Anything else is stored as 0x<hex> rather than being
    mangled by a lossy decode, so a malformed frame is still recoverable later.
    Newlines are the one thing that cannot survive as-is, since they would split
    one message across two records.
    """
    try:
        text = payload.decode("utf-8")
    except UnicodeDecodeError:
        return "0x" + payload.hex()
    if "\n" in text or "\r" in text:
        text = text.replace("\r", "\\r").replace("\n", "\\n")
    return text


class Logger:
    def __init__(self, path):
        self.path = path
        os.makedirs(os.path.dirname(path), exist_ok=True)
        # Append only. Never truncate, never rewrite: every restart since 2022
        # should still be in here.
        self.handle = open(path, "a", encoding="utf-8")
        self.count = 0

    def write(self, topic, text, t):
        self.handle.write(f"{timestamp(t)} {topic} {text}\n")
        # flush + fsync on every frame. At a few hundred messages a day the cost
        # is irrelevant, and it means an unclean shutdown of the container cannot
        # lose readings that were already acknowledged to the broker.
        self.handle.flush()
        os.fsync(self.handle.fileno())
        self.count += 1

    def close(self):
        self.handle.close()


def main():
    logger = Logger(OUTFILE)
    log(f"sensorlog: writing to {OUTFILE}, topics {' '.join(TOPICS)}")

    def on_connect(client, userdata, flags, reason_code, properties=None):
        if reason_code != 0:
            # Bad credentials land here on every retry. Say so loudly; the
            # broker itself logs a denial only in its own log.
            log(f"sensorlog: connect refused: {reason_code}")
            return
        for topic in TOPICS:
            client.subscribe(topic, qos=1)
        if ha is not None:
            # Re-announce discovery on this connection; see HomeAssistant.reset.
            ha.reset()
        log(f"sensorlog: connected to {HOST}:{PORT}, subscribed {' '.join(TOPICS)}")

    def on_disconnect(client, userdata, flags, reason_code, properties=None):
        # paho reconnects on its own from loop_forever(); this is just a marker
        # in the journal so a gap in the data file can be explained later.
        log(f"sensorlog: disconnected ({reason_code}), {logger.count} frames logged, retrying")

    def on_message(client, userdata, message):
        received = now()
        text = encode_payload(message.payload)
        try:
            logger.write(message.topic, text, received)
        except OSError as exc:
            # Out of disk, or the data volume vanished. Exiting non-zero lets
            # systemd restart us, and losing the frame is better than looping
            # silently on a write that cannot succeed.
            log(f"sensorlog: write failed: {exc}")
            os._exit(1)

        if ha is None:
            return
        try:
            # Deliberately fed the same text that went into the file, so what
            # Home Assistant shows and what the archive holds cannot diverge.
            ha.handle(received, message.topic, text)
        except Exception as exc:
            # The frame is already on disk. Nothing about a dashboard value is
            # worth dropping the next frame over, so a bug in here -- or a
            # payload shape nobody has seen yet -- gets logged and skipped.
            log(f"sensorlog: home assistant publish failed: {exc!r}")

    client = mqtt.Client(
        CallbackAPIVersion.VERSION2,
        client_id=CLIENT_ID,
        # A clean session would silently drop whatever arrived while we were
        # restarting. Persistent + qos 1 means the broker keeps those frames
        # queued and delivers them when we come back.
        clean_session=False,
        protocol=mqtt.MQTTv311,
    )
    # Same connection as the subscription, so there is one credential, one TLS
    # session and one thing to keep alive. Assigned before connect() so the
    # callbacks above can never see it half-built.
    ha = HomeAssistant(client, HA_PREFIX, HA_STATE_PREFIX, log) if HA_ENABLED else None
    if ha is None:
        log("sensorlog: SENSORLOG_HA is off, archiving only")
    else:
        log(f"sensorlog: home assistant discovery under {HA_PREFIX}/, state under {HA_STATE_PREFIX}/")

    client.username_pw_set(USERNAME, read_password())
    client.tls_set(ca_certs=CAFILE, tls_version=ssl.PROTOCOL_TLSv1_2)
    client.on_connect = on_connect
    client.on_disconnect = on_disconnect
    client.on_message = on_message
    client.reconnect_delay_set(min_delay=1, max_delay=60)

    def shutdown(signum, frame):
        log(f"sensorlog: signal {signum}, {logger.count} frames logged this run")
        client.disconnect()

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)

    while True:
        try:
            client.connect(HOST, PORT, keepalive=60)
            break
        except OSError as exc:
            # The broker is on this same host, so this is almost always "booted
            # faster than mosquitto". Keep trying rather than dying.
            log(f"sensorlog: {HOST}:{PORT} unreachable ({exc}), retrying in 10s")
            time.sleep(10)

    try:
        client.loop_forever()
    finally:
        logger.close()


if __name__ == "__main__":
    main()
