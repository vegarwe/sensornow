# sensorlog

A service on **murverket** that does two things with every ESP-NOW sensor frame:

1. **Archives it** to one append-only file, so a battery discharge curve can be
   read off years later.
2. **Publishes its newest sample to Home Assistant** over MQTT discovery, so the
   sensors show up as ordinary entities.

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

The Home Assistant side (`sensorlog_ha.py`) runs **after** the archive write, and
a failure in it is logged rather than fatal. The archive is worth dying over;
surfacing a value on a dashboard is not.

## Home Assistant

Each device becomes one HA device with up to three entities, announced by MQTT
discovery:

| Topic | Payload |
|---|---|
| `homeassistant/sensor/<mac_>/<measurement>/config` | discovery, **retained** |
| `sensorlog/<mac>/<measurement>` | the value, a bare number |
| `sensorlog/<mac>/attributes` | `{"interval_s":300,"samples":10}` |

```sh
mosquitto_sub -t 'sensorlog/#' -t 'homeassistant/sensor/#' -v   # watch it work
```

One topic per measurement, each carrying a bare number — no `value_template`, no
Jinja. That is what makes "publish nothing for this measurement" mean exactly one
thing: a frame whose humidity is dead simply does not write the humidity topic.
Packing all three into one JSON object instead would leave the template resolving
a missing key, and what that produces depends on the HA version.

### Only the newest sample

Of the up-to-ten buffered samples in a frame, HA gets the **last** one — the
reading the sensor took immediately before transmitting. The rest are dropped
here on purpose.

HA stamps every state with the moment it arrives and gives MQTT no way to
backdate one, so replaying the older samples would record ten readings at the
same second: worse than not having them. The history lives in the archive, which
keeps all of them with the timestamps computed below.

### Entities appear when the data earns them

An entity is announced the first time a device sends a **valid** value for it, so
nothing in the code names a device or lists which board has which sensor:

- `c4:dd:57:8c:e8:20` sends `batt:0` — no divider fitted — so it gets no battery
  entity, rather than one reading a permanent 0 V.
- `c8:2b:96:b5:90:e0` sends humidity `1.00` — a dead sensor pinned at its floor —
  so it gets no humidity entity. **Fit a working sensor and the entity appears by
  itself**, with no code change and no redeploy.

What counts as valid (`sensorlog_parse.py`, shared with `battery.py` so the
archive tools and HA never disagree):

| Measurement | Accepted | Why that bound |
|---|---|---|
| temperature | −40 … 85 °C | BME280 spec range; rejects failed-read garbage |
| humidity | 2 … 100 % | below 2 % RH does not happen in a heated house |
| battery | 1 … 4095 counts | `0` is "not measured", `>4095` is past full scale |

Bounds deliberately wide: the job is to reject a sensor that is not measuring,
not to second-guess one that is. If a measurement was valid before and goes bad,
nothing is published and `expire_after` takes the entity unavailable — so both
directions are self-healing.

### Staleness

`expire_after` is `1.5 × 10 × interval_s` — 15 min for the 60 s sensor, 75 min
for the 300 s one.

It cannot be tighter. A sensor only transmits once its buffer is full or the
temperature has moved more than 1 °C (`src/main.cpp`), and the buffer is
`readings[10]`, so a perfectly healthy device at `sleep_s=300` may legitimately
say nothing for 50 minutes. The 1.5× on top covers a few lost ESP-NOW sends — a
failed delivery costs one interval, not a whole batch, because the firmware
resets `reading_count` straight after `esp_now_send` whatever the result.

And it cannot be absent, or a sensor with a flat battery would show the last
temperature it ever read, forever.

Values are published **non-retained**. A retained state is redelivered on
reconnect with no indication of its age, so `expire_after` would treat a reading
from last week as current — exactly the failure it exists to prevent. The cost is
up to one sleep interval of "unavailable" after an HA restart.

### Naming

Entities come out as `sensor.sensorlog_<mac_>_temperature`. Rename the *device*
in the HA UI and all of its entities follow; `unique_id` is what ties an entity
to its history and never contains the name. `DEVICE_NAMES` in `sensorlog_ha.py`
sets the initial name if you would rather have it in git.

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
| `{"batt":…,"sleep_s":120,"ulp_err":0,"temp_humidity":[[t,h],…]}` | `sensor_now` ULP build; `ulp_err` is ignored here |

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

Known limitation: the main-core builds are awake ~2.2 s per cycle, so true
spacing is `s + 2.2 s` (61.9 s measured for `s=60`) and the oldest sample in a
10-deep frame is really ~20 s further back than computed. The ULP build
(`ulp_err` present) samples on the ULP timer instead and measured 59.7 s for
`s=60`, so its error is smaller and the other way. Either is under 4% of a
frame's window, and the firmware sends no per-sample clock, so it cannot be
recovered. Noted, not corrected.

### Battery scaling — read this before trusting a voltage

Default CSV output is the **raw ADC count**, because that is what the sensor
measured, and counts are always comparable to themselves. `--volts` scales to
volts, and `--adjust` adds the fudge factor the 2022 analysis used (`0.21` for
`ezsbc_feather001`).

Scaling is **per device and payload format**, from
`DEVICE_BATTERY_CALIBRATION` in `sensorlog_parse.py` (volts per count plus an
offset, keyed by the battery field: `"b"` for the old firmware, `"batt"` for
the current one).
Anything not listed there gets the classic EZSBC divider
(`raw * 2 * 3.3 / 4095`: two equal resistors into a 12-bit ADC at 3.3 V full
scale). HA publishes through the same table, so a voltage in HA and a voltage
from `battery.py --volts` cannot disagree.

**`c8:2b:96:b5:90:e0` does not match the classic divider.** It reads ~2735 on a
cell that was recently charged and is sitting at about 4.2 V; the classic
divider calls that 4.41 V, some 5 % high, which is ordinary error for an
uncalibrated ESP32 ADC. So its entry is anchored on **4.20 V at 2735 counts**
(2026-11-09).

Two years of archive agree. Over 38 350 frames from 2024-05 to 2026-04 that
device ranges 1912–2737 counts:

| Scale | That range becomes |
|---|---|
| anchored, `4.20 / 2735` | **2.94 – 4.20 V** — a li-ion cell from full charge to cutoff |
| classic divider | 3.08 – 4.41 V — nothing on a single cell reaches 4.41 V off the charger |

Both ends land where they should, which is more than the anchor was asked to do.

Note it is anchored on a *known voltage*, not on the highest count on record. A
reading taken while charging sits above any resting cell voltage, so calibrating
against a maximum biases the whole scale low — which is why `--summary`'s
`batt_max` is the wrong number for this job.

Still an assumption, not a calibration. To do it properly, meter a device and put
the real ratio in the table.

**The current firmware reads that board differently.** Since 2026-12-27
`c8:2b:96:b5:90:e0` (Kjeller) runs firmware built on Arduino core 3.x, sending
`"batt"`, and reads about 13 % fewer counts for the same voltage: 2380 on a
cell just off the charger (~4.2 V on a meter), ~2725 on USB power (VIN
~4.75 V). The owner's 2022 formula from `sensor_data/data.py`, classic divider
**+ 0.36 V**, fits both, so `"batt"` frames from that board use it. Old `"b"`
frames keep the 4.20/2735 anchor.

Two kinds of reading are dropped, because both are *reported* rather than
measured:

- **`0`** — a board with no divider (the Feathers) always sends 0.
  That means "not measured", not "flat", so letting it through would draw a
  cliff to zero in a discharge curve.
- **`>4095`** — above full scale for a 12-bit ADC. Old `c4:dd:57:8c:ec:e0`
  frames carry `b=115819724`, which flattens the y-axis of any plot it lands in.

`--temps` applies the same plausibility windows as the HA side, per column
rather than per row: a stuck humidity comes out as an **empty cell** next to a
perfectly good temperature, instead of costing the whole sample.

Every file argument must match something; `battery.py` exits rather than run on
a subset. A moved or mistyped filename otherwise produces a quietly smaller
dataset, which in a discharge curve is indistinguishable from a real gap.

## Install / deploy

The code is a checkout of this repo at `/opt/sensor_now`, pushed from the
laptop, with the unit symlinked out of `deploy/`:

```sh
git push murverket main                                      # from the laptop
ssh root@murverket.hfgt47 /opt/sensor_now/sensorlog/deploy/install.sh
```

`install.sh` creates the `sensorlog` system user if missing, fixes ownership,
refreshes the unit symlink and restarts. It is idempotent, and it never touches
`/var/lib/sensorlog` — that is years of data, and a deploy script has no
business writing there.

The **push** is what moves the code; `install.sh` fetches nothing. That works
because `/opt/sensor_now` is a non-bare repo configured to update its own
working tree when pushed to:

```sh
# one-time, on murverket
cd /opt/sensor_now && git init -b main
git config receive.denyCurrentBranch updateInstead
```

The pushed branch must be the one checked out there. The repo's branch was
renamed `master` → `main` on 2026-11-26; a box still on `master` needs
`git branch -m master main` in `/opt/sensor_now` once.

```sh
# one-time, on the laptop
git remote add murverket root@murverket.hfgt47:/opt/sensor_now
```

`updateInstead` refuses a push when the worktree on murverket is dirty, so a
hand-edit there stops deploys rather than being silently overwritten —
`install.sh` warns when it sees one. To recover, `git checkout -- .` on the box.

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
systemctl reload mosquitto   # reload, not restart: SIGHUP rereads passwd and
                             # aclfile without dropping the relay's connection
```

plus, in `/etc/mosquitto/aclfile`:

```
user sensorlog
topic read  now/#
topic write sensorlog/#
topic write homeassistant/sensor/#
topic read  sensorlog/#
topic read  homeassistant/sensor/#

user homeassistant
topic read  sensorlog/#          # <- add to the existing block
```

The writes are what the HA side needs; `now/#` stays read-only, so this
credential still cannot touch the topic it archives from. The two reads on its
own output exist so you can check what HA is being told — the same reason
`afs-bridge` has them.

**The `homeassistant` grant is not optional.** Without `read sensorlog/#` HA
receives the retained discovery configs, creates every entity, and then never
gets a single value — the entities just sit at "unknown" until `expire_after`
makes them unavailable. mosquitto grants a SUBSCRIBE liberally and enforces
reads per message at delivery, so there is no error anywhere: not in HA, not in
the broker log. Test by publishing and watching what arrives.

If you set `SENSORLOG_HA=0`, drop the writes and both `sensorlog/#` reads, and
the grant goes back to read-only on `now/#` and nothing else.

## Ops

```sh
systemctl status sensorlog
journalctl -u sensorlog -f            # connects, disconnects, write errors,
                                      # and every entity as it is announced
wc -l /var/lib/sensorlog/now.log
mosquitto_sub -t 'sensorlog/#' -v     # what HA is being told
```

A new sensor logs one `announced <mac> <measurement>` line per entity the first
time it is heard on each connection. Nothing at all in the journal after a
connect means no frames are arriving — check the gateway, not this.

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
