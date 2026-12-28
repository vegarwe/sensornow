# Gateway failover and memory

## Intent

A board sends to one hard-coded gateway today. If that gateway is down or out
of reach the frame is lost (`reading_count` is cleared on "Delivery Fail"),
and a board that moves (Ambulerende) has to be rebuilt for another gateway.
Every board should know every gateway, fail over when one does not answer,
and remember which one worked.

## Approaches

1. **Fail over within the same wake** (picked): on "Delivery Fail", switch to
   the next gateway's channel and resend the same frame, until one ACKs or all
   have been tried. Costs tens of ms of radio per failed try.
2. Next gateway on the next wake: simpler, but the failed frame is lost and
   finding a working gateway can take several periods.
3. Broadcast: no ACK, and the gateways are on different channels. Rejected.

## Design

- `src/gateways.h`: one table of every gateway (name, MAC, channel), in the
  order of the old `[gateways]` section. It replaces `GATEWAY_MAC` /
  `GATEWAY_CHANNEL`; no per-board preferred gateway (user's call): a cold
  boot starts at the first entry.
- `RTC_DATA_ATTR` index of the last gateway that ACKed; each send starts
  there and walks the list once, wrapping. Lost on power loss/reset; no flash
  writes.
- The frame carries `"gw":"<name>"` of the gateway it is sent to (rebuilt per
  attempt), so failovers show in the archive. sensorlog must accept the key.
- Serial prints each attempt and its result.

## Non-goals

- Keeping readings when every gateway fails (dropped, as today).
- Ranking gateways by signal (needs gateway replies; later).
- Finding a gateway that changed channel.

A lost ACK can make the next gateway forward a duplicate frame; rare and
harmless.
