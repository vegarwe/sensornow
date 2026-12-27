# Power captures

What each capture in this folder is: which board, which firmware, and what it
showed. Board names and MACs are in [../BOARDS.md](../BOARDS.md); how to take
and analyse a capture is in [../README.md](../README.md#power) and
[../AGENTS.md](../AGENTS.md#analysing-a-capture). The captures themselves are
not committed (hundreds of MB); only this file is.

Numbers are from 1 ms bins: *floor* is deep sleep between wakes, *per sample*
and *per send* are the charge of one wake. Anything marked **?** is a guess
from the file name, date or commit history, not something recorded at the
time.

## 2025 and earlier: text logs from another meter

Plain-text logs at 10 Hz from a meter that is not the PPK2 (columns `time,
vsupply, curr (mA), pwr (mW), cum cur, …`), supply 3.85 V (4.15 V for 020).
File dates are when they were copied here (2026-11-16), not when they were
taken. `ez` is an ezSBC board **?**; what `ee203` refers to is not known.

| Capture | Board | Firmware | What | Result |
|---|---|---|---|---|
| 001 | ? | ? | First power graph | — |
| 002, 003 | ezSBC **?** | ? | 1-minute sampling | — |
| 004 | ezSBC **?** | ? | 3-minute sampling, pins floating | — |
| 005–008 | ezSBC **?** | ? | 3-minute, floating, logic analyser connected; 005/006 have Saleae traces of a brownout (`*_serial_brownout.sal`) | — |
| 009 | ezSBC **?** | ? | As 005–008, not sending | — |
| 010 | `ee203` | ? | 3 minutes, not sending, light sleep | — |
| 020 | `ee203` | ? | 2 s period, not sending, light sleep, with a Saleae trace (`020_analog_serial.sal`) | `020_data.txt`: sending very often, 2–5.4 mA |
| 021 | `ee203` | ? | Sampling every minute, sending every 10 | `021_data.txt`: **0.29–0.36 mA** average |

## 2025-11-24: PPK2, ezSBC Feather + DHT22

| Capture | Board | Firmware | What | Result |
|---|---|---|---|---|
| 030 | EzSBC Feather + DHT22 (which one **?**, probably Ambulerende) | 2025-11-23 firmware (`4151722`), DHT22 on the main cores, 60 s | 10 minutes | — |
| 031 | same | `0283b30`, "set the sensor pins into known states on deep sleep" **?** (same day) | 10 minutes after fixing pin states | From the file name: **242 µA** average, **10 µA** deep sleep |

## 2026-11-26: Ambulerende, DHT22, old firmware vs the ULP

All on **Ambulerende** (`c4:dd:57:8c:e8:20`, ezSBC Feather + DHT22, no
divider read), PPK2 as the supply, USB unplugged. 040–043 ran the old
firmware (DHT22 read by the main cores, 60 s); 044–046 the first ULP builds.

| Capture | Firmware | What | Result |
|---|---|---|---|
| 040 (+csv) | old, main cores | Startup | — |
| 041 (+csv) | old, main cores | One cold boot and its send | Baseline for a cold boot; ~0.5 s held in reset at 3.3 mA |
| 042 (+csv) | old, main cores | Startup plus one sample wake | — |
| 043 | old, main cores (`feather_ezsbc`) | Full 10-sample cycle | **Baseline: 155 µA** average. Floor 8.8 µA, per sample 8.6 mAs (94 ms awake + 2.1 s light sleep), per send 13.8 mAs, interval 61.9 s |
| 044 | first ULP build (`9ea9153` + `ceaf402`) | Full cycle | **Floor 160 µA**: GPIO14/15 kept their reset pull-ups (fixed in `7e57a86`). ULP timer ran 1.99× slow: 4.18 s warm-up, 115 s rest |
| 045 | ULP, pull-ups and timer fixed (`a797f60`) | Cycle, cut short by blowing on the sensor | Floor 9.9 µA, per sample 1.71 mAs (DHT22 power-up 1.33 mA × 1.23 s), per send 8–9 mAs |
| 046 | ULP, plus a full period after each send (`0691ee2`) | Full cycle at 60 s | **~52 µA** average; interval 59.7 s; no extra sample after each send |

## 2026-11-29: 18650, SHT41 on the ULP

| Capture | Board | Firmware | What | Result |
|---|---|---|---|---|
| 050 | **18650** (`c4:dd:57:8c:fd:a4`, ezSBC Feather + SHT4x on 32/33) | SHT41 ULP, 120 s (`d76b02e`; banner says `7f39f21-dirty`) | 12 minutes from a cold boot. Sends at 240 s and 717 s were early (temperature moved ≥ 1 °C), so no 10-sample cycle | Floor **9.9 µA**, per sample **0.007 mAs** (14 ms, ~1 mA peak), per send **18–19 mAs**, interval 119.1–119.4 s. Projected **~26 µA** at 120 s with 10-sample sends |

## 2026-12-27: Kjeller, SHT41 on the ULP

| Capture | Board | Firmware | What | Result |
|---|---|---|---|---|
| 060 | **Kjeller** (`c8:2b:96:b5:90:e0`, ezSBC ESP32 Breakout + SHT4x on SDA 4 / SCL 13, hand-added divider on GPIO35) | `kjeller` env, 300 s, to AMS basement (`1acd370`) | Manual reset, cold boot and first send, then 23 s of sleep | Held in reset ~40 ms at 2.84 mA. Cold boot + send 626 ms, **26.6 mAs**. Floor **19.3 µA**, twice the Feathers'; the always-on battery divider is the likely difference. Projected **~26 µA** at 300 s |
