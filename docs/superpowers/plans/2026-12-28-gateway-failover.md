# Gateway Failover Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Each send walks the full gateway list, starting at the last one that ACKed, until one ACKs.

**Architecture:** A static table in `src/gateways.h`; `main.cpp` sends from `setup()` in a loop, waiting on a flag set by the send callback (no sends from the WiFi task). Last good index in RTC memory.

**Tech Stack:** Arduino-ESP32 3.3 / IDF 5.5 (`espressif32@8.0.0`), ESP-NOW.

**Spec:** `docs/superpowers/specs/2026-12-28-gateway-failover-design.md`

## Global Constraints

- Gateway order: ams_garage, ams_basement, tempsensorgw, ams_display, walter_modem (MACs/channels from the old `[gateways]`).
- No per-board preferred gateway; cold boot starts at index 0.
- Payload gains `"gw":"<name>"` as its first key; stays <= `ESP_NOW_MAX_DATA_LEN` (250).
- No flash (NVS) writes.

## Review Focus

- Gateway down: next one tried in the same wake; serial shows each attempt.
- All gateways down: one pass only, then sleep with "Delivery Fail on all gateways"; the 15 s give-up task must not fire first (wait per attempt <= 500 ms).
- Callback never fires: per-attempt timeout counts as a fail.
- 10 negative-temperature readings + longest gw name still fit in 250 bytes.
- Remembered gateway later fails: walk continues from it, wrapping.

---

### Task 1: Gateway table and failover send

**Files:**
- Create: `src/gateways.h`
- Modify: `src/main.cpp` (globals ~68, `OnDataSent` ~145, send block ~472-520), `src/board_config.h` (drop GATEWAY_* checks), `platformio.ini` (drop `[gateways]` and its uses), README.md / BOARDS.md / AGENTS.md mentions.

**Interfaces:**
- Produces: `struct gateway { const char* name; uint8_t mac[6]; uint8_t channel; }; static const gateway GATEWAYS[]; GATEWAY_COUNT`; `RTC_DATA_ATTR uint8_t gw_last`.

- [ ] Step 1: `pio run` for all envs builds (before: baseline).
- [ ] Step 2: Implement; callback only sets `volatile int8_t send_status` (-1 pending, 0 ok, 1 fail).
- [ ] Step 3: Build all envs: SUCCESS.
- [ ] Step 4: On hardware (Feather V2 bench build, or Kjeller when on USB): serial shows attempt per gateway, success via a reachable one, and the next wake starts there. Archive frame has `gw`.
- [ ] Step 5: Commit `firmware: fail over across all gateways, remember the last good one`, push.
