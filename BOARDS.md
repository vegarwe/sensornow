# Boards

Every ESP32 in the system, sensors and gateways, by MAC. Keep this current
whenever a board is flashed, renamed, rewired or moved. Sensor names must
match `DEVICE_NAMES` in [`sensorlog/sensorlog_ha.py`](sensorlog/sensorlog_ha.py),
which is what Home Assistant shows.

## Sensors

They publish as `now/<MAC>` (via a gateway). "Last seen" is from the archive
on murverket, `/var/lib/sensorlog/now.log`.

| Name | MAC | Hardware | Sensor wiring | Env (running build) | Where | Last seen |
|---|---|---|---|---|---|---|
| **Ambulerende** ("movable") | `c4:dd:57:8c:e8:20` | ezSBC ESP32 Feather; on-board divider (switched by GPIO2, tap on GPIO35); the `ambulerende` env reads it, the firmware running now does not (`batt:0`). Reported a battery in 2022 (`b`≈2270). Called "tiny battery" in 2025 notes | DHT22: VCC 14, GND 15, data 32 | `ambulerende` (runs `feather_ezsbc_ulp` @ `45d7ff7`, sends to TempSensorGateway) | PPK2 bench board; captures 041–046 | 2026-12-27 |
| **18650** | `c4:dd:57:8c:fd:a4` | ezSBC ESP32 Feather, 18650 cell; on-board divider; the `18650` env reads it, the firmware running now does not (`batt:0`) | SHT4x: VIN 14, GND 15, SDA 32, SCL 33 | `18650` (runs `feather_ezsbc_sht41_ulp` @ `d1fb74c`) | Outdoors (2026-12-27). "Window sill" in 2022; capture 050 | 2026-12-27 |
| **Kjeller** ("basement") | `c8:2b:96:b5:90:e0` | ezSBC ESP32 Breakout (ESP32_Dev, a.k.a. ESP32-01, USB name `EzSBC_ESP32_2`), 40 MHz crystal, 18650 cell on VIN, hand-added divider on GPIO35 (4.20 V ≈ 2735 counts) | SHT4x: VIN 14, GND 15, **SDA 4, SCL 13** | `kjeller` @ `f1bcac8`+ (sends to AMS basement) | Basement | 2026-12-27 |
| *(unnamed)* Feather V2 | `e8:9f:6d:24:07:58` | Adafruit ESP32 Feather V2 (ESP32-PICO-V3-02, 40 MHz, PSRAM, CH9102 on `/dev/ttyACM0`); always-on divider on GPIO35 | SHT41 (serial `0cae6ccc`, not a clone) on the I²C header: SDA 22, SCL 20, power via GPIO2 (STEMMA QT power switch). Not RTC pins, so main-core reads only | `feather_v2` @ `9948134`+ | Bench | 2026-12-28 |
| *solar* | `c4:dd:57:8c:ec:e0` | ezSBC board with a solar supply (2025 notes); sent a nonsense `b` in 2022 | DHT22? | unknown, old | unknown | not since the archive began (2026-11-08) |

Kjeller history: until 2026-12-27 it ran pre-2025 DHT22 firmware (`"b"`,
`"s":300`, `"d"` payload) with a dead humidity element (1.00, then 99.90),
and went silent on 2026-11-20 when the gateway moved to channel 1.

## Gateways and other ESP-NOW receivers

Every board tries all of the named ones, in this order, starting at the one
that took its last frame; the list is `src/gateways.h` (peer MAC and channel;
both must match the gateway's boot log). Frames carry `"gw"`, the name of the
gateway they were sent to.

| Name | MAC (ESP-NOW peer) | Channel | Status |
|---|---|---|---|
| **AMS garage** (`ams_garage`) | `30:AE:A4:1A:68:C0` | 1 | First in the list. AmsToMqtt reading the garage power meter. Probably the same board as the old "Feather ESP Now GW", whose entry used `…68:C1` (an ESP32's AP-interface MAC is its station MAC + 1) |
| **AMS basement** (`ams_basement`) | `A4:CF:12:17:C0:98` | **6** | AmsToMqtt reading the basement power meter. In range of Kjeller |
| TempSensorGateway (`tempsensorgw`) | `40:4C:CA:49:8D:64` | 1 (was 11 until ~2026-11-20) | Previous target; publishes its own status as `tempgw/40:4C:CA:49:8D:64/...` |
| AMS Display (`ams_display`) | `24:6F:28:60:37:29` (base MAC `24:6f:28:60:37:28`) | 10 | Old target. On `/dev/ttyUSB1` on the bench (CP2104 bridge) |
| Feather ESP Now GW | `30:AE:A4:1A:68:C1` | 6 | Old; see AMS garage |
| Walter modem (`walter_modem`) | `4A:27:E2:8A:BE:8C` | 1 | Old target |

## SHT4x breakouts

Generic purple "SHT4X" modules (662K LDO, 10k pull-up array, level shifter,
no LED), address 0x44. The two read so far both report serial number
`150dcf56`, which a genuine Sensirion part would not; treat them as clones of
unknown accuracy.
