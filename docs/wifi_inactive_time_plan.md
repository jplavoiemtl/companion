# WiFi beacon timeout: riding through hotspot gaps with wireless CarPlay on

Version 3, 2026-12-09. Author: Claude, for JP. Status: implemented; design and code reviewed by
Codex and Neon (`wifi_inactive_time_review_*.md`, `wifi_inactive_time_code_review_*.md`); JP's
decisions in section 7. Released as `v1.2` (commit `33509a7`, tag `v1.2-car`) and in the car by
OTA (section 9).

## 1. Goal

JP wants to keep using the wireless CarPlay module. With it on, the companion loses the iPhone
hotspot about 5 times per driving hour. With it off, about 0.5 times. The goal is fewer WiFi
disconnects **with wireless CarPlay on**, by a firmware change on the companion alone. Changing the
CarPlay dongle's settings and using wired CarPlay are out of scope (JP, 2026-12-09).

## 2. Evidence

Field journal entry F013 (`docs/car_testing/field_journal.md`) and Neon's independent analysis
(`docs/wifi_disconnect_carplay_analysis_Neon.md`). Same firmware throughout (`v1.0-car`). The two
analyses count slightly different populations; both are given.

| | F013 (USB power, all sessions) | Neon (USB power, driving sessions) |
|---|---|---|
| CarPlay on | 78 episodes in 955 min, 4.9 per hour | 73 outages in 876 min, 5.0 per hour |
| CarPlay off | 1 episode in 111 min, 0.5 per hour | 1 outage in 108 min, 0.55 per hour |

- **First reason, driving with CarPlay on (Neon, 73 outages):** 70 `beacon_timeout`, 2
  `auth_expired`, 1 `assoc_leave`. F013's "75 `beacon_timeout`, 15 `auth_expired`" counts all 92
  first disconnects, including those after USB removal (parking); most of the `auth_expired` are
  from parking, not driving.
- **Signal:** the beacon timeouts happen at strong signal (median about -25 dBm). Weak signal is
  not the cause.
- **Recovery (F013, 78 episodes):** 45 regain an IP in about 3.5 s, 13 in about 13 s, 12 in
  18-83 s, and 8 in between. Neon: 51 of 72 re-associate within 3 s.

**Reading.** The board drops the link when it hears no beacon for its inactive time (companion
leaves the ESP-IDF default of 6 s), then probes the hotspot 5 times at 500 ms intervals (2.5 s,
from the reviews of the IDF 5.5 driver) before declaring `beacon_timeout`. In the short episodes
the hotspot answered the first reconnect scan, about 2.5 s later. That is **consistent with**
silent gaps of roughly 8.5 to 11 s, just past the limit. It is an inference: the log does not
timestamp the last and the first beacon. The likely cause is the iPhone's single WiFi radio
serving the CarPlay link and the 2.4 GHz hotspot in turns; also an inference.

## 3. Change

### 3.1 Raise the station inactive time to 15 s

- `WIFI_STA_INACTIVE_S` in a new module `src/net/wifi_tuning.*`, default **15**, overridable at
  build time (`-DWIFI_STA_INACTIVE_S=6` for the control build). A `static_assert` requires at least
  3 (the driver rejects less).
- **Always set explicitly, never skip.** The IDF 5.5 driver saves the value in WiFi NVS
  (`sta.ina_time`, Arduino keeps WiFi storage in flash by default) and reloads it at boot, despite
  the header saying otherwise (Neon F3). The control build therefore sets **6**, not "nothing".
- To limit flash writes, the function reads the current value first and writes only when it
  differs (normally once, the first time a build with a new value runs).
- Why 15: it covers the short-gap group (about 8.5-11 s) with margin, while a real loss is still
  detected within about 17.5 s (15 s plus the 2.5 s probes). 20 s would catch a few more of the
  long gaps and make real loss detection slower.

### 3.2 Apply it after every WiFi start

`esp_wifi_set_inactive_time()` needs WiFi started. In core 3.3.11:

- `WiFi.begin()` calls `STA.begin()`, which enables STA, waits for `ESP_NETIF_STARTED_BIT` (up to
  1 s), then calls `esp_wifi_connect()`. On success, WiFi is started when `WiFi.begin()` returns.
- `WiFi.disconnect(true)` calls `STA.end()`: `esp_wifi_stop()` and `esp_wifi_deinit()`. A later
  `WiFi.begin()` starts a fresh driver (which reloads the NVS value).
- The driver's own reconnect after a beacon timeout (`esp_wifi_connect()` from the core's handler)
  keeps the driver and the value.
- The first `scanForSSID()` (`scanNetworks(true)`) also starts STA, before the first join; the
  explicit join follows (Codex). Nothing else starts or stops WiFi: the OTA and log-download
  port 80 handoff only opens and closes servers.

`wifiTuningApply(const char* source)` is called on the main task right after each of the four
`WiFi.begin()` calls in `companion.ino` (`trySecondSSID()`, setup primary, late retry primary and
secondary). It reads the value, sets it if different, reads it back, and logs one record:

```text
event=WIFI_INACTIVE target=15 before=6 result=ok readback=15 ps=none apply_us=180 source=setup
```

`result` is the `esp_err_t` name of the first failing call (get, set, readback), handled
separately; `ps` is the power-save mode (`esp_wifi_get_ps()`, see 3.4). If WiFi did not start
(`WiFi.begin()` can fail its 1 s start wait), the record says `result=ESP_ERR_WIFI_NOT_STARTED`
and the recheck below covers the next association.

**Recheck on association.** The existing `ARDUINO_EVENT_WIFI_STA_GOT_IP` hook in `net_module.cpp`
sets an atomic flag (no driver call in the callback). `netMainTick()` consumes it only while
`WiFi.status() == WL_CONNECTED`, reads the value, and if it differs from the target, sets it again
(`WIFI_INACTIVE ... source=recheck`). It then retries the beacon counter registration if it is
missing, and logs one record per association with the values actually in effect (code review: the
`ps` sampled right after `WiFi.begin()` can precede the core applying it):

```text
event=WIFI_LINK_CHECK inactive=15 result=ok ps=none bcn_handler=ok
```

A flag left from a dropped link is overwritten by the next `GOT_IP`.

Alternative considered: apply from `ARDUINO_EVENT_WIFI_STA_START`. Rejected: companion's rule is
no driver calls in WiFi callbacks, and the four call sites are known.

### 3.3 Count beacon-timeout events

`WIFI_EVENT_STA_BEACON_TIMEOUT` (not forwarded by the Arduino core) fires when the full inactive
time has passed without a beacon, right before the 2.5 s probe phase (both reviews). So it does
**not** show gaps shorter than 15 s; it counts gaps that reach 15 s, including those rescued by a
probe (15-17.5 s).

- Registered once with `esp_event_handler_instance_register()` from `wifiTuningApply()`, the first
  time WiFi has started (the default event loop exists only then), and retried once per
  association while missing. The result is logged (`WIFI_BCN_EVENT result=ok`) separately from the
  inactive time result.
- The handler only increments an atomic counter. No logging, driver call or allocation.
- `NET_HEALTH` gets `bcn_timeouts=<cumulative count>`. Analysis pairs it with `WIFI_DISCONNECT`
  records by time; no per-event outcome classification in the firmware.

Gaps shorter than 15 s that the board rides through leave no trace in the firmware: MQTT data
arrives only about every 40 s, too sparse to show a 10 s pause. The field test therefore measures
the effect as fewer short `beacon_timeout` disconnects against the baseline (section 5.2), and the
bench test shows the mechanism directly (section 5.1).

### 3.4 WiFi power save off on every boot

`WiFi.setSleep(false)` is called only in `connectToWiFi()`, after a successful setup connection.
When the hotspot is missing at boot and the late retry in `loop()` connects, it is never called,
and the core applies its default `WIFI_PS_MIN_MODEM` at STA start: those drives run with modem
sleep on (Neon F6). Fix: call `WiFi.setSleep(false)` once in `setup()` before `initWiFi()`. With STA
not started yet, the core stores `WIFI_PS_NONE` and applies it at every STA start. The existing call
in `connectToWiFi()` stays. The `ps=` field of `WIFI_INACTIVE` shows the mode at every start.

### 3.5 What does not change

- **MQTT keepalive stays at 15 s** (JP's decision, section 7). The MQTT worker uses a 5 s socket
  and operation timeout in normal operation and 10 s during CONNECT (`net_worker.h`,
  `net_worker.cpp`), not 15 s as version 1 said. So a gap that WiFi rides through can still drop
  MQTT: a partial packet read hits 5 s, or the broker's 22.5 s keepalive limit (1.5 x 15 s) falls
  inside the gap. That is never worse than today, where the same gap drops WiFi and MQTT together.
  The field test counts MQTT losses while WiFi stays associated; if they appear, keepalive 30 s is
  the next step.
- Auto reconnect, retry policy (P005/P007), media and OTA timeouts unchanged.

## 4. Expected effect and costs

- **Fewer disconnects:** the short-gap group (45 of 78 episodes in F013) should stop disconnecting.
  Not helped: the long gaps (hotspot silent beyond 17.5 s) and phone-side `auth_expired`.
- **Offline time:** the short episodes are about 160 of the 797 s logged after a disconnect. Part of
  any drop in that metric only moves to the silent time before a disconnect is declared, so it
  overstates the service gain. The real gain is each avoided reconnect: DHCP plus an MQTT TLS
  handshake (about 8 s in the boot 516 example) out of a tight internal heap.
- **The gap itself remains:** no data flows while the hotspot is silent.
- **Slower detection of a real loss:** about 17.5 s instead of 8.5 s. Shutdown follows USB power,
  not WiFi.
- **During Live, a still, OTA or a log download:** those have their own 5-15 s timeouts, so a long
  enough gap still ends them, with or without WiFi dropping.
- **Rollback:** going back to `v1.1-car` by OTA keeps 15 s (NVS). To return to 6 s, flash a build
  with `WIFI_STA_INACTIVE_S=6` once, or erase the WiFi NVS.
- **Scope:** HOME builds get the same change (both networks). A HOME smoke test is enough.
- **Unknown:** whether the iPhone keeps the board associated while its hotspot is silent. If not,
  `auth_expired` (or similar) replaces `beacon_timeout` and the change gains little.

## 5. Tests

### 5.1 Bench (USB serial, bench board, JP marks the times)

Serial shows `[WIFI]` lines; the other records (`WIFI_BCN_EVENT`, `WIFI_LINK_CHECK`, disconnects,
MQTT, `NET_HEALTH` with `bcn_timeouts`) are in the SD log, read over USB with
`tools/usb_log_get.ps1` after each test (allow up to 60 s for the next `NET_HEALTH`).

1. Boot on the 15 s build: `WIFI_INACTIVE target=15 ... readback=15 source=setup`,
   `WIFI_BCN_EVENT result=ok`, `WIFI_LINK_CHECK inactive=15 ps=none bcn_handler=ok`. Restart:
   `before=15` (NVS kept it), no write.
2. Hotspot off at boot, on after a minute (late retry): `WIFI_INACTIVE ... source=late_retry`,
   then `WIFI_LINK_CHECK ... ps=none`.
3. **Real loss, both builds.** Hide the iPhone for 40 s in a closed metal box or a switched-off
   microwave oven. Control build (6): `beacon_timeout` about 8.5 s after hiding. Trial build (15):
   about 17.5 s, with `bcn_timeouts` +1. This checks the effective timing on the first association;
   repeat once after an automatic reconnect.
4. **Short gap, trial build.** Hide for about 10 s on an established session: no
   `WIFI_DISCONNECT`, no new `WIFI_GOT_IP`, and on serial MQTT still connected with messages arriving
   afterwards (no `MQTT_LOST`, no new `MQTT_CONNECTED`). Same gap on the control build: disconnect
   and reconnect. Repeat a few times: an occasional `MQTT_LOST` alone is the keepalive or 5 s
   timeout case of 3.5.
5. Live and a still during a 10 s gap: they stall or time out cleanly, no reset.
6. Control build after the trial build: `before=15 ... readback=6` (the NVS value is overwritten).
7. Usual checks: stack, internal heap minimum and largest block in `HEALTH`, `LOOP_GAP` records,
   `apply_us`.

### 5.2 Car (JP, wireless CarPlay on)

- Send the trial build by OTA. Drive with CarPlay **on** for at least **4-5 hours over 3 days or
  more** (10-15 trips). No EVOBD2 comparison (it has no SD logging yet).
- Per trip: USB-on driving time after the first IP, and:
  1. WiFi episodes per hour, by first reason (baseline 4.9-5.0 per hour);
  2. **short `beacon_timeout` episodes** (IP back within about 4 s) per hour: baseline 2.8 per hour
     (45 in 955 min); this is the group the change targets and should fall close to zero;
  3. `auth_expired` episodes and **MQTT losses while WiFi stays associated** (phone-side drops, or
     the keepalive case of 3.5);
  4. `bcn_timeouts` and the `WIFI_INACTIVE` records (every boot at 15, `ps=none`).
- Read as provisional: the old rate is historical context from other days, and day-to-day spread is
  large (about 2.4 to 14 per hour).

## 6. Review questions (version 1) and answers

Both reviews answered the seven questions of version 1; this version includes their corrections:
the beacon event timing (3.3), event registration timing (3.3), NVS persistence (3.1, 4), MQTT
timeouts (3.5), evidence populations (2), power save on late-retry boots (3.4), range check and safe
recheck (3.1, 3.2), and a longer car test (5.2).

## 7. JP's decisions (2026-12-09)

- Keep MQTT keepalive at 15 s for this trial; count MQTT losses while associated; raise to 30 s
  only if they appear.
- Car test as in 5.2: one trial build, CarPlay on, 4-5 hours over 3 days or more; no EVOBD2.
- Include the `WiFi.setSleep(false)` fix (3.4), with the power-save mode logged.

## 8. Bench results (2026-12-10, bench board)

Tested `v1.2-test1` (`amoled-1-8-core-3-3-11`, CAR build, 15 s trial and 6 s control) on the bench
board over USB with JP's iPhone hotspot.

| Test (5.1)                                | Boot     | Result  | Evidence from SD log                                                                                                                                                                                                    |
| ----------------------------------------- | -------- | ------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 1a. First boot on 15 s build              | 213      | Pass    | `WIFI_INACTIVE target=15 before=6 result=ok readback=15 ps=none apply_us=884 source=setup`; `WIFI_BCN_EVENT result=ok`; `WIFI_LINK_CHECK inactive=15 result=ok ps=none bcn_handler=ok`                                  |
| 1b. Restart NVS persistence & reconnect   | 214, 215 | Pass    | `WIFI_INACTIVE target=15 before=15 result=ok readback=15 ps=none apply_us=278-720` (no write); `WIFI_LINK_CHECK inactive=15 result=ok ps=none bcn_handler=ok` after reconnects                                          |
| 2. Late retry (hotspot off at boot)       | 219      | Pass    | Exhausted 5 setup retries (`209 s`), then `WIFI_INACTIVE target=15 before=15 result=ok readback=15 ps=none apply_us=280 source=late_retry`, `WIFI_BCN_EVENT result=ok`, `WIFI_LINK_CHECK inactive=15 result=ok ps=none` |
| 3 & 4. Real loss / short gap RF shielding | 213-215  | Partial | Kitchen shielding did not produce a clean 0-beacon blackout (see notes below); MQTT timeout (`state=-4` at 20 s) and recovery at `-95 dBm` worked cleanly                                                               |
| 6. Control build (6 s) after 15 s         | 221      | Pass    | `WIFI_INACTIVE target=6 before=15 result=ok readback=6 ps=none apply_us=3149 source=setup`; `WIFI_LINK_CHECK inactive=6 result=ok ps=none bcn_handler=ok`                                                               |
| 7. Health, memory, stack, loop gaps       | 213-221  | Pass    | Idle boots: `internal_min=87740-90276`, `largest=49140-57332`, `stack_min=2776-3560`, `loop_gaps=0`, `drops=0`, `bcn_timeouts=0`                                                                                        |

**RF shielding notes (tests 3 and 4):**

- Switched-off microwave next to board (phone inside): RSSI fell from `-27` to `-57 dBm`; MQTT kept
  arriving.
- Presto pot alone (3 m away): rubber lid gasket leaked (`-64` to `-65 dBm`).
- iPhone wrapped in foil inside the Presto pot: blocked cellular too, causing iOS to tear down
  Personal Hotspot (`WIFI_DISCONNECT reason=2 auth_expired` at 11.1 s, `no_ap_found` until 9.5 s
  after unwrapping).
- Bench board + power bank in foil/pot (3 m away): RSSI fell from `-41` to `-73 dBm` (no drop; foil
  triggered capacitive touch events).
- Bench board + power bank in switched-off microwave upstairs with iPhone downstairs (60 s): RSSI
  reached `-95 dBm`; two-way traffic stalled and MQTT timed out at 20 s (`MQTT_LOST state=-4`,
  orange), while the ESP32 still heard occasional 1 Mbps beacons (`bcn_timeouts=0`). Opening the
  door triggered `reason=7` (*Class 3 frame from non-associated STA*) followed by clean recovery in
  3.5 s.

Because all code paths, NVS persistence/reset, `late_retry` power-save off, and `WIFI_BCN_EVENT`
registration passed on the bench, JP accepted moving directly to the car field test (section 5.2)
with `v1.2-test1` (15 s) by OTA.

## 9. Car results and release (2026-12-10 to 12-20)

- **Car trial, `v1.2-test1`, CarPlay on:** 23 sessions, about 8.6 hours on USB power, no
  beacon-timeout loss (field journal F014). On the December 17 morning drive, EVOBD2 (still 6 s)
  dropped 6 times on beacon gaps while the companion stayed connected; the companion lost MQTT once
  with WiFi up and was back in 11 s (F015).
- **Release:** JP chose 15 s as the release value. `FW_VERSION` became `v1.2`, `main` was
  fast-forwarded to `33509a7` and tagged `v1.2-car` (2026-12-16). Build tag
  `v1.2 Dec 16 2026 09:12:08`.
- **In the car:** JP sent `v1.2` by OTA on 2026-12-20 at about 10:15. To confirm in the next
  SD log: `OTA_BUILD version="v1.2 Dec 16 2026 09:12:08"`, `OTA_VERIFY state=valid`, and
  `WIFI_INACTIVE before=15 readback=15` (no write, the value is already in WiFi NVS).
