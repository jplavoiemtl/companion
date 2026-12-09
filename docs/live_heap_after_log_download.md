# Live memory after a log download

2026-12-09, branch `fix/live-heap-after-log-download`. Status: **analysed, no code change
needed.** Follows OTA bench test 9 (`docs/wifi_ota_plan.md` section 12).

## Question

Test 9 measured the lowest internal largest free block during 60 s remote Live feeds
(`[PROBE] window=live largest_min`, caps `INTERNAL|8BIT`) against the 20,480-byte floor:

| Case | `main` (no OTA) | OTA build |
|---|---|---|
| No log download before | 19,444 / 21,492 | 19,444 / 19,444 |
| Live started soon after a log download | 17,396 | 15,348 |

Does the iPhone log download leave the heap damaged, and does the floor miss need a fix?

## Findings

**1. The download's effect is temporary.** The minute `HEALTH` records of OTA test 8 (boot 190)
show the largest internal block around a download:

| Time | Event | `internal_largest` | `internal_free` |
|---|---|---|---|
| 15:28-15:32 | idle | 51,188 | 98.3-98.9 KB |
| 15:32:36-15:33:45 | log download (2 MB archive + `current.log`) | 42,996-45,044 | 84.8-88.0 KB |
| 15:34:21, 15:35:21 | 1-2 min after | 45,044 | 97.7 KB |
| 15:36:21 on | 2.5 min after | 51,188 | 98.2-98.5 KB |

Free memory returns at once; the largest block returns within about 2 minutes. That delay matches
closed TCP connections held in TIME_WAIT (2 x MSL, about 120 s in lwIP). How much they cut the
largest block depends on where those small allocations land: on boot 191 the largest block was
already back at 51,188 eighteen seconds after a download.

**2. Confirmed by measurement (same session, OTA build 2026.12-ota1 13:10:09):**

| Run | Conditions | `largest_min` | fps | Frame |
|---|---|---|---|---|
| Live A | no download before | 19,444 | 2.7 | 18.9 KB |
| Live B | log download, then 3 min wait | **19,444** | 2.5 | 18.8 KB |

After the wait, Live B is identical to Live A. The lower test 9 values (15,348 and 17,396) came
from feeds started inside the 2-minute window.

**3. The 19.4 KB low without a download comes from the feed itself**: network buffers in flight
while 19-20 KB frames arrive. It is the same in `main` and the OTA build. The September reference
of 24,564 was measured with older builds and smaller frames; larger frames give a deeper dip.

**4. The floor protects a case that cannot happen during Live.** The 20,480-byte floor is a margin
for new TLS allocations. An MQTT reconnect cannot start its TLS handshake during a feed: the MQTT
worker needs a lease, and `netMainTick()` grants it only when no media is active
(`mqttowner::arbitrate(... !videoStreamActive() ...)`); a feed is refused while MQTT holds the
lease (`LIVE_REFUSED reason=mqtt_reconnecting`). The remaining case is the feed's own keep-alive
connection dropping and handshaking again mid-feed; 19.4 KB still holds the roughly 16 KB block
that needs, with less spare room. No feed failed in any of these runs.

**5. Side note.** After the first download of a boot, the largest DMA-capable internal block
(`dma_largest`) fell from 47-51 KB to 31,732 and stayed there until the next restart. Nothing in
companion allocates DMA blocks that large after boot; noted only.

## Conclusion

- No leak and no lasting fragmentation from the log download; its effect clears in about
  2 minutes.
- During Live the 20,480 floor is a margin, not a hard limit, because MQTT cannot open a TLS
  connection then. The Live probe's 19.4 KB low with 19-20 KB frames is normal for today's builds.
- No code change. If a fix were ever wanted, the cheapest would be to delay Live for 2 minutes
  after a download, which costs more in use than it protects.

## Possible later work (not planned)

- Watch field logs for `LIVE_END` failures in the TLS or connection phase after a mid-feed
  reconnect; that would be the first sign the margin matters.
