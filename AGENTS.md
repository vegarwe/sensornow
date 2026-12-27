# AGENTS.md

Working notes for coding agents. What the project *is* lives in
[README.md](README.md) (firmware, ULP build, power numbers) and
[sensorlog/README.md](sensorlog/README.md) (the MQTT archive service). Read
those first; this file is how to work on it without tripping.

## Layout

| Path | What |
|---|---|
| `src/main.cpp` | Firmware: wake, read/drain, send over ESP-NOW, deep sleep |
| `src/ulp_dht22.{cpp,h}` | ULP program (macro assembler) that reads the DHT22 |
| `git_rev.py` | PlatformIO pre-script, puts `git describe` in the boot banner |
| `platformio.ini` | Envs; `feather_ezsbc_ulp` is the one on the bench |
| `sensorlog/` | Python service on murverket; has its own README |
| `power_analysis/` | PPK2 captures, **untracked** (hundreds of MB) |
| `sensor_data/` | Old logs and notes, **untracked** |

## Tools on this machine

- `pio` is `~/.local/bin/pio`. Build: `pio run -e <env>`.
- `pyserial` exists only in PlatformIO's venv: `~/.platformio/penv/bin/python`.
  System `python3` has neither `serial` nor `numpy`.
- `gh` is authenticated for the GitHub remote.

## The bench

- The ezSBC Feather is on **`/dev/ttyUSB1`**. DHT22: VCC GPIO14, GND GPIO15,
  data **GPIO32**.
- **Opening the serial port resets the board** (RTS/DTR). Fine for checking a
  boot; never do it during a capture.
- **During a power capture USB is unplugged**, and the port is gone or busy.
  Do not retry a failed flash; say so and wait. Flash only when the user says
  USB is connected.
- Power experiments: work on a branch, build every env, and hand over. The
  user runs the PPK2 and drops a `.ppk2` into `power_analysis/`.

To verify a flash, reset and read ~10 s of serial; the banner names the commit
and the ULP build reports `ULP: N samples, M failed reads` on each wake:

```sh
timeout 12 ~/.platformio/penv/bin/python -c "
import serial,time
s=serial.Serial('/dev/ttyUSB1',115200,timeout=0.5)
s.dtr=False; s.rts=True; time.sleep(0.1); s.rts=False
t=time.time()
while time.time()-t<10:
    l=s.readline()
    if l: print('%5.2f %s'%(time.time()-t, l.decode(errors='replace').rstrip()))
"
```

## Analysing a capture

Read the `.ppk2`, not the CSV (same data, 15× larger). `session.raw` inside
the zip is `<fH` records at 100 kHz: float32 µA plus digital bits. Pure
Python is fine; `struct.iter_unpack` over a 10-minute capture takes a few
minutes. Bin to 1 ms, then segment by level: < 300 µA floor, < 5 mA sensor
or light sleep, above that the CPU, > 100 mA the radio.

- Exclude the cold boot (first ~3 s, includes ~0.5 s held in reset at 3.3 mA).
- Report per-phase charge (mAs), the floor, the interval between samples, and
  the average over whole send cycles. README.md has the reference numbers.
- Wakes that only sample never show on MQTT or serial; the trace is the only
  witness.

## ULP program

- 124 of 128 instructions used (512 bytes reserved by the precompiled Arduino
  libs). Count real instructions before adding any: `M_LABEL` is free,
  `M_BSEQ`/`M_BSGT` are two. Loading fails at runtime, not compile time, and
  the firmware then prints `ERR: could not load the ULP program`.
- ALU ops set flags; branch on them immediately. Compare 16-bit values by
  subtracting and testing for `>= 0x8000` rather than trusting the overflow
  flag.
- Every RTC pin you drive: `rtc_gpio_pullup_dis` / `pulldown_dis` first.

## Commits and branches

- Default branch is `main`. Subjects are prefixed by area: `firmware:`,
  `sensorlog:`, `docs:`. Bodies say why, with the measurement behind it.
- Leave the user's unrelated working-tree edits (`.gitignore`, `.travis.yml`
  at the time of writing) out of commits.
- Deploying sensorlog is `git push murverket main` + `install.sh`; see
  sensorlog/README.md. Do not push there unasked.

## Open threads (2026-11-26)

- **ULP timer at half speed.** `ULP_TIMER_SLOWDOWN 2` compensates a measured
  1.99× (capture 044). The cause is unknown; `ulp_set_wakeup_period()`'s maths
  and the clock config look standard. Worth checking against the TRM or an
  IDF issue before relying on other periods.
- **120 s not yet measured.** Expected ~31 µA; needs a ~21-minute capture of
  `feather_ezsbc_ulp` at `45d7ff7` or later.
- **SHT41 sensors ordered** to replace the DHT22 (about half the remaining
  budget). Plan: bit-banged I²C on the ULP over RTC GPIOs, power the breakout
  from a GPIO (it may carry an LED and pull-ups), main cores check the CRC.
  Program space will need the DHT code gone or a bigger reservation.
- **Placement** near the Denon remote: nothing there receives ESP-NOW, so
  confirm the TempSensorGateway is in range (a cold boot must reach
  `now/<MAC>`).

## Boards

Names match `DEVICE_NAMES` in `sensorlog/sensorlog_ha.py`.

| Name | MAC | Firmware (2026-11-26) | Notes |
|---|---|---|---|
| **Ambulerende** ("movable") | `c4:dd:57:8c:e8:20` | `feather_ezsbc_ulp` @ `45d7ff7` | ezSBC Feather + DHT22, data on GPIO32, `batt:0` (no divider). The PPK2 bench board: captures 041–046 are this one |
| **18650** | `c4:dd:57:8c:fd:a4` | `feather_ezsbc_sht41_ulp` @ `d1fb74c` (2026-12-27) | ezSBC Feather + SHT4x breakout (VIN 14, GND 15, SDA 32, SCL 33), on an 18650 cell, outdoors. The 2022 "window sill" sensor. Capture 050 is this one |
| **Kjeller** ("basement") | `c8:2b:96:b5:90:e0` | `ezsbc_sht41_ulp` @ `c8ff5f0`+SDA/SCL fix (2026-12-27) | ezSBC **ESP32-01** (ESP32_Dev board, not the Feather) + SHT4x: VIN 14, GND 15, **SDA 4, SCL 13**. Self-added divider on GPIO35, battery divider on GPIO35 (scale 4.20 V / 2735 counts), 18650 cell. Ran pre-2025 DHT22 firmware (`"b"`/`"s":300`) with a dead humidity element; silent since 2026-11-20 because it sent on the gateway's old channel |
