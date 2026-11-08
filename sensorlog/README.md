# sensorlog

A service on **murverket** that appends every ESP-NOW sensor frame to one
append-only file, so a battery discharge curve can be read off years later.

It subscribes to `now/#` — the topic both `TempSensorGateway` and `AmsDisplay`
republish raw ESP-NOW frames to — and writes one line per message:

```
2026-11-08T21:14:03.123456+01:00 now/c8:2b:96:b5:90:e0 {"b":2735,"s":300,"d":[[19.90,1.00]]}
```

timestamp, topic, raw payload. The payload is stored **exactly as it arrived**
and never re-serialised. This file is the archive: a parser bug found next year
must not be able to have already destroyed the data it was meant to read. All
interpretation lives in `sensorlog_parse.py` and runs after the fact.

The line format matches the ad-hoc 2022 logs in `sensor_data/`, so one reader
covers every year on record.

## Reading it

```sh
./battery.py --summary                      # what's in the file, per device
./battery.py                                # CSV: t, mac, battery_raw
./battery.py --mac c8:2b:96:b5:90:e0        # one device
./battery.py --temps                        # CSV: t, mac, temperature, humidity
./battery.py --plot                         # needs matplotlib
```

All of these take file arguments, so the old archives mix straight in:

```sh
./battery.py --summary /var/lib/sensorlog/now.log ../sensor_data/*.txt
```

### Payload shapes handled

| Shape | Era |
|---|---|
| `{"temperature":…,"humidity":…,"battery_voltage":…}` | oldest, topic `/sensor_now/data`, no MAC |
| `{"b":…,"m":"c4:dd:…","d":[[t,h],…]}` | MAC in payload |
| `{"b":…,"s":300,"d":[[t,h],…]}` | MAC in topic |
| `{"batt":…,"sleep_s":60,"temp_humidity":[[t,h],…]}` | current `sensor_now` |

Also unwrapped automatically: the `b'…'` Python bytes-repr the 2022 logger
wrote, and the `(0x7b22…)` hex prefix the gateway puts in its own log.

### Sample timestamps

`s` / `sleep_s` is the sleep between samples. The sensor takes the **last**
sample immediately before transmitting, so for N samples received at `t`:

```
sample i  ->  t - s * (N - 1 - i)
```

which puts sample `N-1` on `t` itself. The 2022 `data.py` had this off by one —
it put the last sample at `t - s` and the first at `t - s*N`.

Known limitation: the board is awake ~2.2 s per cycle, so true spacing is
`s + 2.2 s` and the oldest sample in a 10-deep frame is really ~20 s further
back than computed. That is under 4% of a 600 s window, and the firmware sends
no per-sample clock, so it cannot be recovered. Noted, not corrected.

### Battery scaling — read this before plotting volts

Default output is the **raw ADC count**, because that is what the sensor
measured. `--volts` applies the classic EZSBC divider (`raw * 2 * 3.3 / 4095`,
two equal resistors into a 12-bit ADC at 3.3 V full scale), and `--adjust`
adds the fudge factor the 2022 analysis used (`0.21` for `ezsbc_feather001`).

**That scale is wrong for at least one logged device.** `c8:2b:96:b5:90:e0`
reports `b` around 2735–2846, which the classic divider turns into 4.41–4.59 V
— impossible for a single li-ion cell. Either it has a different divider ratio
or a different pack. Work out the ratio per device against a multimeter before
trusting any voltage number; the raw counts are always comparable to themselves.

Two kinds of reading are dropped, because both are *reported* rather than
measured:

- **`0`** — a board with no divider (the `feather_ezsbc` env) always sends 0.
  That means "not measured", not "flat", so letting it through would draw a
  cliff to zero in a discharge curve.
- **`>4095`** — above full scale for a 12-bit ADC. Old `c4:dd:57:8c:ec:e0`
  frames carry `b=115819724`, which flattens the y-axis of any plot it lands in.

Every file argument must match something; `battery.py` exits rather than run on
a subset. A moved or mistyped filename otherwise produces a quietly smaller
dataset, which in a discharge curve is indistinguishable from a real gap.

## Install / deploy

The code is a checkout of this repo at `/opt/sensor_now`, pushed from the
laptop, with the unit symlinked out of `deploy/`:

```sh
git push murverket master                                    # from the laptop
ssh root@murverket.hfgt47 /opt/sensor_now/sensorlog/deploy/install.sh
```

`install.sh` pulls, creates the `sensorlog` system user if missing, fixes
ownership, refreshes the unit symlink and restarts. It is idempotent, and it
never touches `/var/lib/sensorlog` — that is years of data, and a deploy script
has no business writing there.

Needs once, as root:

```sh
apt install python3-paho-mqtt

# The CA must live where Debian puts CA certs, not next to the server key:
# /etc/mosquitto/certs is drwxr-x--- root:mosquitto (it holds murverket.key),
# so ca.crt's own 644 is irrelevant from there. ca_certificates/ is drwxr-xr-x
# for exactly this reason -- a CA cert is public material.
cp -a /etc/mosquitto/certs/ca.crt /etc/mosquitto/ca_certificates/ca.crt
chown root:root /etc/mosquitto/ca_certificates/ca.crt
chmod 644 /etc/mosquitto/ca_certificates/ca.crt

install -d -m 700 /etc/sensorlog
openssl rand -hex 24 > /etc/sensorlog/mqtt.passwd
chmod 600 /etc/sensorlog/mqtt.passwd
mosquitto_passwd -b /etc/mosquitto/passwd sensorlog "$(cat /etc/sensorlog/mqtt.passwd)"
# plus 'user sensorlog / topic read now/#' in /etc/mosquitto/aclfile
systemctl reload mosquitto   # reload, not restart: SIGHUP rereads passwd and
                             # aclfile without dropping the relay's connection
```

The broker grant is **read-only on `now/#` and nothing else**, the same shape as
`garage-probe`: this credential cannot publish anywhere, so it is safe to hand
to an analysis script.

## Ops

```sh
systemctl status sensorlog
journalctl -u sensorlog -f            # connects, disconnects, write errors
wc -l /var/lib/sensorlog/now.log
```

- **Data**: `/var/lib/sensorlog/now.log`, append-only, never rotated. At roughly
  144 frames/day/device and ~110 bytes a line, a handful of sensors come to tens
  of MB a year. Deliberately not under logrotate, which would compress and
  eventually delete the thing we are trying to keep.
- Every frame is `flush()` + `fsync()`ed. At this rate the cost is irrelevant,
  and an unclean container shutdown cannot lose a reading the broker already
  considered delivered.
- The subscription is **qos 1 with a persistent session**, so frames that arrive
  during a restart are queued by the broker and delivered on reconnect instead
  of being lost. A gap in the file therefore means the broker was down or the
  sensor was silent — and `journalctl` says which.
