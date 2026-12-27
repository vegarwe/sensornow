# sensor_now

Battery-powered ESP32 temperature/humidity sensors that buffer samples in RTC
memory and send them over ESP-NOW to a gateway, which republishes each frame
to MQTT as `now/<sensor MAC>`. The archive and Home Assistant side live in
[`sensorlog/`](sensorlog/README.md).

## Where it sends

Each board sends to one gateway, picked in its env in `platformio.ini`
(`${gateways.…}`; `default` unless the board overrides it). All receivers,
with MACs and channels, are listed once in the `[gateways]` section and in
[BOARDS.md](BOARDS.md). The current default is **AMS garage**
(`30:AE:A4:1A:68:C0`, channel 1), the AmsToMqtt reader on the garage power
meter.

The channel must match the gateway's; its boot log prints the pair it expects.
A wrong channel shows as `Delivery Fail` on serial. Undelivered frames are
dropped, not retried. Sensor frames are republished on MQTT as `now/<MAC>`;
`tempgw/…` topics are the TempSensorGateway's *own* status.

## Builds

There is one env per physical board, named after it; [BOARDS.md](BOARDS.md)
says which is which:

```sh
pio run                                              # build every board
pio run -e kjeller -t upload --upload-port /dev/ttyUSB0
```

An env combines a hardware type (`[hw_feather]`, `[hw_breakout]`), a sensor
(`[sensor_sht41_ulp]`, `[sensor_dht22_ulp]`, `[sensor_sht41]`,
`[sensor_dht22]`), and the board's own settings:

| Flag | Default | Meaning |
|---|---|---|
| `SENSOR_POW`, `SENSOR_GND` | 14, 15 | GPIOs that power and ground the sensor between samples |
| `SHT_SDA`, `SHT_SCL` | 32, 33 | SHT4x I²C pins (RTC GPIOs for the ULP; not 12) |
| `BATT_VOLT_DIV`, `BATT_PIN` | off, 35 | Battery divider tap (an ADC1 pin) |
| `BATT_PROTECTION` | off | Raw count below which the board sleeps for good |
| `SLEEP_TIME_S` | 60 | Seconds between samples |
| `BOARD_NAME`, `BOARD_MAC` | — | Shown in the boot banner; a MAC mismatch prints `WARNING: built for …` |
| `GATEWAY_MAC`, `GATEWAY_CHANNEL` | from `[gateways]` | Where frames go |

Defaults live in `src/board_config.h`. The DHT22's ULP build needs its data on
GPIO32. Adding a board: copy a board env, then add it to BOARDS.md and
`DEVICE_NAMES` in `sensorlog/sensorlog_ha.py`.

Generic bench builds, not tied to a MAC: `feather_sht41` (SHT4x on the main
cores, prints an I²C scan), `feather_sht41_ulp_20s` (fast cycle for power
captures), `feather_dht22` (the pre-ULP firmware), `feather_simulator`.

Every build prints its revision in the boot banner, e.g.
`esp_now sensor 3a380f363c for Kjeller` (`git_rev.py` bakes in `git describe
--always --dirty`). `-dirty` means the checkout had uncommitted changes to
tracked files, not necessarily to the firmware.

## Payload

```json
{"batt":0,"sleep_s":120,"ulp_err":0,"temp_humidity":[[24.30,32.70],...]}
```

- `batt` — mean raw ADC battery count over the wakes since the last send; `0`
  on boards without a divider (the Feather).
- `sleep_s` — seconds between samples.
- `ulp_err` — ULP builds only: DHT22 reads that failed (timeout or checksum)
  since the last send. Non-zero and rising means the bit-banging is losing
  frames.
- `temp_humidity` — up to 10 `[°C, %RH]` pairs, oldest first; the last was
  taken just before sending.

A frame goes out when the buffer holds 10 samples, when the temperature has
moved ≥ 1.0 °C from the first buffered sample, or on the first sample after a
cold boot. Blowing on the sensor is a quick way to force a send.

## ULP builds

The main cores only wake to send. Everything else runs on the ESP32's ULP FSM
coprocessor (`src/ulp_dht22.cpp`):

1. **State 0** — raise GPIO14, enable the data pull-up, sleep the 2.1 s warm-up
   (ULP timer period 0).
2. **State 1** — pull the data line low 2 ms, decode the 40-bit frame, cut the
   power, check the checksum, buffer the raw words in RTC slow memory. Wake the
   main cores if the send rule above says so, otherwise sleep the rest of the
   period (timer period 1).
3. **State 2** — set by the main cores when they restart the ULP after a send:
   sleep a full period before sampling again.

Bits are decoded against a threshold measured from the sensor's own 80 µs
response pulse, so neither the RC clock's tolerance nor the loop's exact cycle
count matters. The main cores convert the raw tenths to floats, send, and
restart the ULP. A timer wakeup at 15 periods is a fallback in case the ULP
hangs or every read fails.

### Constraints and gotchas

- **Only RTC GPIOs reach the ULP.** That is why the data line moved from GPIO21
  (not an RTC pin) to GPIO32. GPIO14/15 already were.
- **Program space is tight.** The precompiled Arduino libs reserve 512 bytes
  (128 instructions) for ULP code; the program is 124. The shared data lives in
  an `RTC_DATA_ATTR` array past that reservation, so it costs no program space.
  More room means building the framework with a different sdkconfig.
- **`rtc_gpio_init()` keeps the pad's pulls.** GPIO14/15 come out of reset with
  their pull-ups enabled; held low through deep sleep they drew ~75 µA each
  (floor 160 µA instead of 10). The non-ULP build never hit this because
  Arduino's `pinMode(OUTPUT)` clears the pulls. Disable pulls explicitly on
  every RTC pin you drive.
- **No data-line pull-up while the sensor is off.** It would feed the
  unpowered DHT22 through its data pin. The ULP enables the GPIO32 pull-up only
  while GPIO14 is high.
- **The ULP timer runs at half speed.** Both periods measured 1.99× what
  `ulp_set_wakeup_period()` was given (4.18 s for 2.1 s, 115 s for 57.9 s),
  while the main cores' RTC timer on the same board is on time.
  `ULP_TIMER_SLOWDOWN` compensates; the cause is not known yet. With it, 60 s
  measures 59.7 s.
- **`ulp_run()` starts the program immediately**, not after a period. Hence
  state 2; without it every send was followed by a near-duplicate sample ~2 s
  later.
- **Wake only when the SoC is asleep.** The ULP polls
  `RTC_CNTL_RDY_FOR_WAKEUP` before `WAKE`, then stops its own timer so it
  cannot touch the buffer while the main cores drain it.

## Power

Measured on the ezSBC Feather + DHT22 with a Nordic PPK2 (captures in
`power_analysis/`, not committed), USB **disconnected** — a
connected USB-serial bridge ruins the numbers.

| | Old firmware, 60 s (043) | ULP, 60 s (045/046) |
|---|---|---|
| Deep-sleep floor | 8.8 µA | 9.9 µA |
| Per sample | 8.6 mAs: 94 ms awake at 44 mA + 2.1 s light sleep at 2.1 mA | 1.71 mAs: DHT22 power-up 1.33 mA × 1.23 s, then ~54 µA standby |
| Per send | 13.8 mAs | 8–9 mAs |
| Sample interval | 61.9 s | 59.7 s |
| **Average, 10-sample cycle** | **155 µA** | **~52 µA** |

At 120 s the ULP build should average ~31 µA (14 µA sampling + 7 µA sends +
10 µA floor), about 5× the old firmware's battery life; not yet captured.

With the main cores out of the way, the DHT22's own power-up draw is about half
the budget, and it cannot be shortened much (its standby tail is only
0.05 mAs). An SHT41 needs ~1 ms to power up and a few µAs per measurement, which
would leave ~25 µA, almost all of it sends and floor. Reading it from the ULP
means bit-banged I²C (the RTC I²C peripheral only does register reads), and
the CRC is easier checked on the main cores.

### Taking a capture

- Reset the board with its button or by power cycling, not by opening the
  serial port (that also resets it, but you need USB unplugged).
- Capture at least one full cycle: ~11 min at 60 s, ~21 min at 120 s. A cold
  boot is not representative (350 ms awake vs ~100 ms), so analyse from the
  first send onwards.
- Save the `.ppk2` only. Its `session.raw` is 6 bytes per sample at 100 kHz:
  little-endian float32 current in µA, then 16 bits of digital channels.

```python
import struct, zipfile
raw = zipfile.ZipFile("capture.ppk2").read("session.raw")
ua = [v for v, _ in struct.iter_unpack("<fH", raw)]   # 100 000 per second
```

### Host setup (Fedora)

- nRF Connect for Desktop: the AppImage from Nordic's GitHub releases needs
  `fuse-libs` (`libfuse.so.2`); install the Power Profiler app from inside it.
- Nordic's udev rules (`71-nrf.rules`, `99-mm-nrf-blacklist.rules` from
  [nrf-udev](https://github.com/NordicSemiconductor/nrf-udev), copied into
  `/etc/udev/rules.d/`) open the PPK2 to users and keep ModemManager off it.
  They only act on *add*, so replug after installing.
- SEGGER J-Link (≥ 8.18) from segger.com, as an RPM; nRF Connect asks for it.
