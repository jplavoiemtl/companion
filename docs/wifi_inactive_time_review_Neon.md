# Design review: WiFi beacon timeout (inactive time)

Reviewer: Neon
Model: gemini-4-neon
Reasoning effort: high

Review of `docs/wifi_inactive_time_plan.md` (Version 1, 2026-12-09) against the companion codebase on branch `fix/wifi-inactive-time`, ESP32 Arduino Core 3.3.11 (`WiFi`, `Network`, `WebServer`), and ESP-IDF 5.5 headers and compiled Wi-Fi library (`libnet80211.a`).

## Summary

The core idea — raising the ESP32-S3 station inactive time via `esp_wifi_set_inactive_time(WIFI_IF_STA, ...)` to ride through short wireless-CarPlay hotspot beacon pauses — is sound and safe for memory, stack, and loop timing. However, inspecting the compiled IDF 5.5 Wi-Fi binary (`libnet80211.a`), Core 3.3.11 startup order, and the MQTT worker uncovered **three critical design bugs** that would break the diagnostic counter, break the control build / rollback path, and invalidate Bench Test 3, plus **one high-severity MQTT timer mismatch** and several evidence/test-design issues that need to be fixed in the plan before implementation.

## Findings

### F1 (Critical): `WIFI_EVENT_STA_BEACON_TIMEOUT` fires only after the full `inactive_time` (15 s), not when beacons start missing

- **Where:** Plan Sections 3.3 (lines 85–102), 5.1 Test 3 (lines 139–143), 5.1 Test 4 (lines 144–145), and 5.2 (line 153).
- **Confidence:** Confirmed by reading IDF 5.5 binary (`libnet80211.a`: `sta_reset_beacon_timeout`, `sta_recv_mgmt`, `cnx_sta_associated`, `cnx_beacon_timeout_process`, `send_ap_probe`, `mgd_probe_send_timeout_process`).
- **What is wrong:** The plan assumes IDF 5.5 raises `WIFI_EVENT_STA_BEACON_TIMEOUT` early when beacons begin to drop, so that 6–14 s gaps ridden through under a 15 s inactive time will be logged as `WIFI_BEACON_LOSS ... outcome=rode_through`. In the actual IDF 5.5 binary linked by Core 3.3.11:
  1. On association (`cnx_sta_associated`) and on every received beacon (`sta_recv_mgmt`), the driver re-arms the beacon timer to `sta_cb->inactive_time * 1000 ms` (15,000 ms when `WIFI_STA_INACTIVE_S = 15`).
  2. `cnx_beacon_timeout_process()` runs **only when that full 15,000 ms timer expires** with zero beacons received. At that instant it calls `wifi_event_post(21, 0, 0)` (`WIFI_EVENT_STA_BEACON_TIMEOUT`) and starts active probing (`send_ap_probe`).
  3. `send_ap_probe()` and `mgd_probe_send_timeout_process()` send **5 probe requests at 500 ms intervals** (`0x1f4` ms = **2.5 s** total). If any beacon or probe response arrives during that 2.5 s window, the link stays up. If all 5 probes fail, it transitions to disconnected with reason `25 << 11` (`WIFI_REASON_BEACON_TIMEOUT = 200`) at **15.0 + 2.5 = 17.5 s**.
- **Concrete failure scenario:**
  - Every short CarPlay gap (8.5–11 s) and Bench Test 3's 10 s metal-box test ends **before** 15 s, so `WIFI_EVENT_STA_BEACON_TIMEOUT` **never fires** (`WIFI_BEACON_LOSS` stays 0). Bench Test 3 will fail its stated expectation ("Expected: `WIFI_BEACON_LOSS ... outcome=rode_through`"), and the car field test (Section 5.2) will see no `WIFI_BEACON_LOSS` records for 6–14 s gaps and cannot distinguish "board rode through gaps" from "CarPlay had a quiet day".
  - Only gaps falling inside the narrow **15.0–17.5 s** probe window produce `WIFI_BEACON_LOSS` without a disconnect.
  - Because the disconnect follows `WIFI_EVENT_STA_BEACON_TIMEOUT` by only **~2.5 s** (not 15 s), Section 3.3's wait window of `WIFI_STA_INACTIVE_S + 2 s` (17 s) before declaring `outcome=rode_through` is far too long and risks misclassifying an unrelated disconnect 10–15 s later as the outcome of the earlier beacon timeout.
  - In Bench Test 4 (30 s real loss), `WIFI_DISCONNECT` will occur at **~17.5 s** (15 s + 2.5 s probes), not ~15 s.
- **Required change:** Update Sections 3.3, 5.1, and 5.2 to match actual IDF 5.5 behavior. Keep `WIFI_EVENT_STA_BEACON_TIMEOUT` logging as a diagnostic for >= 15 s events (useful to verify 15 s on the bench and catch 15.0–17.5 s probe rescues), shorten the `rode_through` resolution window to **5 s** (covering the 2.5 s probe phase with margin), and remove the expectation that `WIFI_BEACON_LOSS` fires during 10 s gaps in Test 3 or proves 6–14 s gaps in Section 5.2.

### F2 (Critical): Registering `WIFI_EVENT_STA_BEACON_TIMEOUT` next to `diagnet::init()` fails with `ESP_ERR_INVALID_STATE`

- **Where:** Plan Section 3.3 (lines 91–92); `companion.ino:2468, 2538, 2548, 2553`; Core 3.3.11 `WiFiGeneric.cpp:258–270, 602–606`, `NetworkEvents.cpp:46–94, 173–207`, `NetworkManager.cpp:19–38`; IDF 5.5 `esp_event.h:247`.
- **Confidence:** Confirmed by reading code.
- **What is wrong:** The plan specifies registering the IDF event handler with `esp_event_handler_instance_register()` "once, next to `diagnet::init()`". In `companion.ino`:
  - `WiFi.mode(WIFI_OFF)` at line 2468 returns early (`cm == m == WIFI_MODE_NULL`) without initializing networking.
  - `netInit()` (line 2538) and `diagnet::init()` (line 2548) call `WiFi.onEvent()`, which calls `NetworkEvents::onEvent()` (`NetworkEvents.cpp:173–207`). That method only appends to `_cbEventList`; it does **not** call `initNetworkEvents()` or `esp_event_loop_create_default()`.
  - Nothing in Arduino Core 3.3.11 `cores/esp32/` creates the default event loop at boot. `esp_event_loop_create_default()` is not called until `initWiFi()` (line 2553) -> `scanForSSID()` -> `WiFi.enableSTA(true)` -> `wifiLowLevelInit()` -> `Network.begin()` -> `initNetworkEvents()`.
- **Concrete failure scenario:** Calling `esp_event_handler_instance_register(WIFI_EVENT, WIFI_EVENT_STA_BEACON_TIMEOUT, ...)` next to `diagnet::init()` runs while the default event loop handle is `NULL`, fails immediately with `ESP_ERR_INVALID_STATE`, and leaves the beacon-timeout handler unregistered for the entire boot.
- **Required change:** Either call `esp_event_loop_create_default()` (treating both `ESP_OK` and `ESP_ERR_INVALID_STATE` as success, matching `NetworkEvents.cpp:72–73` — ideally after `diagnosticsStart()` at line 2552 to preserve memory-settle order) before `esp_event_handler_instance_register()`, or register idempotently on the first `netApplyWifiInactiveTime()` call (when `Network.begin()` has already run). Always check and log the `esp_err_t` result if registration fails.

### F3 (Critical): IDF 5.5 persists `sta.ina_time` to NVS flash, breaking `WIFI_STA_INACTIVE_S = 0` and OTA rollback

- **Where:** Plan Sections 3.1 (lines 41–42), 3.2 (lines 50–51, 55–56), and 5.1 Test 3 (lines 141–142); Core 3.3.11 `WiFiGeneric.cpp:299–301, 383`; IDF 5.5 `esp_wifi.h:1359` vs `libnet80211.a` (`esp_wifi_set_inactive_time_local`, `wifi_nvs_cfg_init`, `wifi_nvs_set`, `wifi_nvs_load`, `wifi_create_sta`).
- **Confidence:** Confirmed by reading Core 3.3.11 code and IDF 5.5 binary (`libnet80211.a`).
- **What is wrong:** `esp_wifi.h:1359` states that inactive time is "not stored into flash", and Plan Section 3.2 repeats this. In the actual IDF 5.5 `libnet80211.a` shipped in Core 3.3.11, that header comment is stale:
  - Arduino Core defaults `WiFiGenericClass::_persistent = true` (`WiFiGeneric.cpp:383`), and companion never calls `WiFi.persistent(false)`, so Wi-Fi storage remains `WIFI_STORAGE_FLASH` (0).
  - `esp_wifi_set_inactive_time_local()` writes `sec` into `g_ic.sta_cb + 0x23a`, into `s_wifi_nvs + 0x47a`, **and calls `wifi_nvs_set(82, sec, write_to_flash)`** with `write_to_flash = 1` whenever storage is `WIFI_STORAGE_FLASH`. Item 82 in `wifi_nvs_cfg_init` is the NVS key `"sta.ina_time"`.
  - On every subsequent boot (and after `WiFi.disconnect(true)` + `esp_wifi_init()`), `wifi_nvs_load()` loops over all 84 NVS items (`0..83`, including key 82 `"sta.ina_time"`) and restores `s_wifi_nvs + 0x47a`, which `wifi_create_sta()` copies straight into `sta_cb + 0x23a`.
- **Concrete failure scenario:**
  - In Bench Test 3, after testing the `WIFI_STA_INACTIVE_S = 15` build, JP flashes the control build with `WIFI_STA_INACTIVE_S = 0` ("keeps the IDF default and skips the call"). Because `15` was written to `"sta.ina_time"` in Wi-Fi NVS flash and USB/OTA flashes with `EraseFlash=none` preserve NVS, the control build silently boots with **inactive time = 15 s** instead of 6 s, invalidating the A/B bench test.
  - Similarly, if JP later rolls back the car board by OTA to `v1.1-car` (which never calls `esp_wifi_set_inactive_time()`), the board will **silently keep 15 s** from NVS rather than returning to 6 s.
- **Required change:**
  - Do not use "skip the call" to revert to the 6 s default. Always call `esp_wifi_set_inactive_time(WIFI_IF_STA, targetSec)` where `0` maps explicitly to `6` (or simply set `WIFI_STA_INACTIVE_S` to `6` for the control build and `15` for the test build), and log `readback=6` on the control build to prove NVS was overwritten back to 6 s.
  - Note in the rollback procedure that reverting to `v1.1-car` via OTA requires first running a `6 s` build (or erasing Wi-Fi NVS) if JP wants to restore the 6 s timeout.

### F4 (High): MQTT socket timeout is 5 s (not 15 s), and keeping keepalive at 15 s risks associated-WiFi MQTT drops during ridden-through gaps

- **Where:** Plan Sections 3.1 (lines 43–44) and 3.4 (lines 106–110); `src/net/net_worker.h:6`; `src/net/net_worker.cpp:227, 341–342, 355–359`; `src/net/mqtt_client/OwnedPubSubClient.cpp:243–244, 301–316, 407–423`; `src/net/net_module.cpp:75–101, 353–368`.
- **Confidence:** Confirmed by reading code.
- **What is wrong:**
  1. **Socket timeout is 5 s, not 15 s:** `net_worker.h:6` defines `SOCKET_MS = 5000`, `net_worker.cpp:227` sets `client.setSocketTimeout(5)`, and `net_worker.cpp:341, 356` sets `operationDeadline = nowMs() + 5000` around every `client.loop()` and `client.publish()`. Only `connectExchange()` (`net_worker.cpp:25–35`) temporarily raises it to `MQTT_MS = 10 s` and restores `5 s` on return.
  2. **Effective Wi-Fi tolerance (17.5 s) exceeds client keepalive (15 s) and threatens broker keepalive (22.5 s):**
     - `OwnedPubSubClient::connect()` sends `keepAlive = 15 s` to the broker (`OwnedPubSubClient.cpp:243–244`). Per MQTT 3.1.1 Section 3.1.2.10, standard brokers drop a client after `1.5 * keepAlive = 22.5 s` without an inbound control packet.
     - On the client side (`OwnedPubSubClient.cpp:410–422`), `loop()` sends `PINGREQ` after 15 s of inactivity (`lastInActivity` or `lastOutActivity`) and disconnects with `MQTT_CONNECTION_TIMEOUT (-4)` if no `PINGRESP` arrives within the next 15 s.
- **Concrete failure scenarios:**
  - **Broker-side keepalive drop during a 9–15 s ridden-through gap:** Suppose the last packet that reached the broker was at `t = 0` (e.g., a `PINGREQ` when `ENABLE_MOTION_MQTT` is off, or an IMU publish followed by a silent gap and lwIP TCP RTO backoff). If a 10 s silent gap starts at `t = 13 s`, companion writes `PINGREQ` at `t = 15 s` into the stalled Wi-Fi link; at `t = 22.5 s` (only **9.5 s into the gap**), the broker closes the TCP session. When the hotspot returns at `t = 23 s`, companion receives TCP RST/FIN and logs `MQTT_LOST state=-3` while WiFi stayed associated.
  - **Client-side keepalive drop during a 15–17.5 s gap:** If `PINGREQ` was sent right before a 15.5 s gap (which WiFi rides through because disconnect is at 17.5 s), `OwnedPubSubClient::loop()` hits `pingOutstanding` at 15 s and tears down MQTT with `state=-4`.
  - **5 s partial-packet read timeout:** If an inbound TLS/MQTT frame is split across TCP segments just as a > 5 s gap begins, `readPacket()` / `readByte()` hits the 5 s `socketTimeout` / `operationDeadline` and drops MQTT with `state=-4`.
  - **P007 backoff penalty on associated-WiFi MQTT drops:** When WiFi stays associated, `linkChanged` in `net_module.cpp:357–363` is `false`. If the MQTT session was online for less than `PROMPT_MIN_ONLINE_MS` (60 s — common during CarPlay clusters), `stable` is also `false`, so companion falls back to a **15 s backoff** (`policy=backoff`) instead of P007's immediate `wait_ms=0` retry.
- **Required change:** Correct the factual statement in Sections 3.1 and 3.4 (`SOCKET_MS` is 5 s, not 15 s). Decide explicitly on MQTT keepalive (see Question 6 below): raising `client.setKeepAlive(30)` (45 s broker timeout) in `src/net/net_worker.cpp` does not confound WiFi disconnect counts and prevents turning avoided WiFi drops into new associated-WiFi `MQTT_LOST` (I005) events; if JP prefers strictly one change first, add associated-WiFi `MQTT_LOST` count as a mandatory metric in Section 5.2 so keepalive-induced drops are immediately visible.

### F5 (Medium): Evidence counts and gap-duration math in Sections 2 and 4 are inconsistent with F013 and `wifi_disconnect_carplay_analysis_Neon.md`

- **Where:** Plan Section 2 (lines 23–35) and Section 4 (lines 115–120).
- **Confidence:** Confirmed by cross-checking `docs/car_testing/field_journal.md` (F013, lines 3701–3714), `docs/wifi_disconnect_carplay_analysis_Neon.md` (Sections 3.1–3.4), and IDF 5.5 `libnet80211.a`.
- **What is wrong:**
  1. **`15 auth_expired` is not from the 78 USB-on CarPlay-on episodes:** Section 2 cites "90 of 92 first disconnects ... 75 `beacon_timeout`, 15 `auth_expired`" alongside "78 episodes" on USB power, and Section 4 subtracts "the 15 `auth_expired` disconnects" as an unhelpable floor within those 78 episodes. Arithmetic proves this mixes two denominators: `75 + 15 = 90` belongs to the 92-event superset (14 more than 78, which includes post-USB-removal/shutdown disconnects where `auth_expired` is normal, as seen in F001 line 489). In `wifi_disconnect_carplay_analysis_Neon.md` Section 3.2 (35 driving sessions, 73 mid-drive USB-on outages), first-event reasons are **70 `beacon_timeout` (96%)**, only **2 `auth_expired` (2.7%)**, and **1 `assoc_leave`**. Even if all 5 extra USB-on episodes from the 6 stationary boots (`78 - 73 = 5`) were `auth_expired`, at most 7 of 78 could be `auth_expired` — at least 8 (and likely ~12–13) of the 15 are post-USB/shutdown events.
  2. **Recovery buckets omit 8 episodes:** Section 2 lists `45 + 13 + 12 = 70` of 78 episodes, leaving 8 episodes unaccounted for. Neon's analysis of the driving cohort (`n = 72` re-associations) found **51/72 (71%)** re-associating in <= 3.0 s (`median 3.57 s` to IP), 4/72 (6%) in 3–10 s, and 17/72 (24%) > 10 s.
  3. **Short silent-gap duration is ~8.5–11 s, not 6–8.5 s:** Because IDF 5.5 sends 5 probes over **2.5 s** after the 6 s `inactive_time` before disconnecting (`F1`), a short drop that re-associates after a ~2.5 s scan had a silent gap of roughly **8.5–11.0 s**, not 6–8.5 s.
  4. **Offline-time benefit understated for MQTT:** Avoiding 45–51 short disconnects saves ~160–180 s of Wi-Fi offline time *plus* ~4.5–5 s of MQTT TLS reconnect per episode (~380–430 s total MQTT downtime saved — roughly half of mid-drive MQTT offline time, provided MQTT survives the gap).
- **Concrete failure scenario:** Expecting ~15 `auth_expired` (~0.9/hr) as "normal" mid-drive background in Section 5.2 would mask a real phone-side disassociation problem (the "Unknown" in Section 4) if raising `inactive_time` actually causes the iPhone to start sending `auth_expired` during silent gaps.
- **Required change:** Reconcile the denominator in Sections 2, 4, and 5.2 so mid-drive USB-on baseline reasons (~96% `beacon_timeout`, ~3% `auth_expired`) are not mixed with post-USB shutdown disconnects, account for all 78 episodes in the recovery breakdown, and update gap estimates to include IDF's 2.5 s probe window.

### F6 (Medium): `WiFi.setSleep(false)` is skipped on late-retry boots, contradicting Section 3.4

- **Where:** Plan Section 3.4 (line 111); `companion.ino:853, 2639–2659`; Core 3.3.11 `STA.cpp:120–124`, `WiFiGeneric.cpp:388, 779–797`.
- **Confidence:** Confirmed by reading code.
- **What is wrong:** Section 3.4 states *"WiFi sleep stays off (`WiFi.setSleep(false)`)"*. In `companion.ino`, `WiFi.setSleep(false)` is called **only inside `connectToWiFi()` at line 853**, which is called only during `setup()`. When the hotspot is absent at boot (e.g., F012 boot 176), `attemptWiFiConnection()` returns `false` and `loop()` later connects via `WiFi.begin()` at lines 2649/2654 without ever calling `connectToWiFi()` or `WiFi.setSleep(false)`. On `ARDUINO_EVENT_WIFI_STA_START`, `STA.cpp:122` applies `WiFi.getSleep()`, which defaults to `WIFI_PS_MIN_MODEM` (`WiFiGeneric.cpp:388`).
- **Concrete failure scenario:** Any car trip where the board boots before the iPhone hotspot is discoverable runs the entire drive with **Wi-Fi modem sleep enabled (`WIFI_PS_MIN_MODEM`)**, increasing missed-beacon sensitivity and contaminating field-test results.
- **Required change:** Call `WiFi.setSleep(false)` once during `setup()` before `initWiFi()` (look at `WiFiGeneric.cpp:784–786`: calling it before STA starts sets `_sleepEnabled = WIFI_PS_NONE`, which `STA.cpp:122` then automatically applies on every `ARDUINO_EVENT_WIFI_STA_START`, including after `WiFi.disconnect(true)` and on late-retry boots). Note this explicitly in the plan if included, or track it as an immediate follow-up.

### F7 (Medium): Section 5.2 car field test (2 hours) is underpowered against day-to-day variance and clustering

- **Where:** Plan Section 5.2 (lines 149–156).
- **Confidence:** Confirmed by analyzing daily rates and drive clustering in `docs/wifi_disconnect_carplay_analysis_Neon.md` Sections 3.2–3.3 and `field_journal.md` F013.
- **What is wrong:** Daily CarPlay-on rates span **0.0 to 14.1/hr** (e.g., Nov 30 was 2.40/hr across 2.91 hr; Dec 5 was 14.07/hr) and drops arrive in bursts (up to 7 in 3.3 min). In 2 hours:
  - **False positive risk:** On a 2.4/hr day with zero real fix, <= 4 episodes in 2 hours happens ~48% of the time — and because of `F1`, `WIFI_BEACON_LOSS` will **not** confirm that 6–14 s gaps actually occurred during those 2 hours.
  - **False negative risk:** If the fix cuts the rate by 70% (from 5.0/hr to ~1.5/hr, expected 3.0 in 2 hr), even an unclustered Poisson model gives an ~18.5% chance of >= 5 episodes, and one burst of long stalls can easily exceed 4.
- **Concrete failure scenario:** A 2-hour test either declares success on a naturally quiet day or rejects a working fix after a single unlucky burst of long stalls.
- **Required change:** Expand the decision gate in Section 5.2 to **at least 4–5 driving hours across >= 3 days** (10–15 drives) and evaluate **three paired metrics** instead of raw count alone: (a) total mid-drive USB-on rate, (b) **short-recovery (<= 3.5 s) `beacon_timeout` rate** (baseline ~3.5/hr; should collapse toward 0/hr if the fix works), and (c) **mid-drive `auth_expired` + associated-WiFi `MQTT_LOST` rates** (to detect phone-side drop or keepalive drop). If EVOBD2 still runs in the car at 6 s on the same hotspot, noting whether EVOBD2 still drops on those drives also provides a free same-trip control.

### F8 (Low): Implementation details to pin down before coding

- **Where:** Plan Sections 3.1, 3.2, and 3.3; `src/diagnostics/sd_diagnostics.h:6–28`; `src/diagnostics/sd_diagnostics.cpp:847–888`; `src/net/net_module.cpp:211–220`; `esp_wifi.h:1368`.
- **Confidence:** Confirmed by reading code.
- **Details:**
  1. **`NET_HEALTH`, not `HEALTH`:** Put `beacon_loss=<n>` in `NET_HEALTH` (`sd_diagnostics.cpp:872–884`), which already holds `wifi_suppressed` and has ample headroom inside `fields[704]`, rather than the crowded `HEALTH` line.
  2. **Compile-time range guard:** `esp_wifi_set_inactive_time(WIFI_IF_STA, sec)` rejects `sec < 3` with `ESP_ERR_INVALID_ARG` (`esp_wifi.h:1368`, confirmed in `libnet80211.a`). Add a `static_assert(WIFI_STA_INACTIVE_S == 0 || WIFI_STA_INACTIVE_S >= 3, ...)`.
  3. **Safe `WIFI_GOT_IP` recheck & `WiFi.begin()` failure edge:** Set a pending flag in `net_module.cpp`'s `ARDUINO_EVENT_WIFI_STA_GOT_IP` callback and consume it in `netMainTick()` only when `WiFi.status() == WL_CONNECTED && !otaActive()`. If `esp_wifi_get_inactive_time()` returns `ESP_ERR_WIFI_NOT_STARTED` (e.g., Wi-Fi disconnected before `netMainTick()` ran, or `STA.begin()` timed out in `WiFi.begin()`), handle cleanly without spamming error records.
  4. **Atomic counter + timestamp in `sys_evt` handler:** Use a `portMUX_TYPE` spinlock (matching `diagnostics_network.cpp:18`) and `esp_timer_get_time() / 1000` (avoiding 49-day `millis()` wrap) to publish `(count, lastAtMs)` from the `sys_evt` task to the main loop without torn reads.

## Verification of Plan Claims Against Code and Core 3.3.11

| Plan claim                                                       | Verified?                     | Evidence                                                                                                                                                                                                                                                                                                                                |
| ---------------------------------------------------------------- | ----------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Four `WiFi.begin()` call sites in `companion.ino`                | **Yes**                       | Confirmed by full-repo search: `companion.ino:947` (`trySecondSSID`), `1015` (setup primary), `2649` (late retry primary), `2654` (late retry secondary). No other `WiFi.begin()` or `esp_wifi_start()` calls exist in `companion.ino` or `src/`.                                                                                       |
| `WiFi.disconnect(true)` stops and deinitializes the driver       | **Yes (when STA is started)** | `WiFiSTA.cpp:134–141` -> `STA.disconnect()` -> `STA.end()` -> `WiFi.enableSTA(false)` -> `WiFi.mode(WIFI_MODE_NULL)` -> `espWiFiStop()` (`WiFiGeneric.cpp:364–377`) -> `esp_wifi_stop()` + `wifiLowLevelDeinit()` -> `esp_wifi_deinit()`. Minor edge: if STA was not started, `STA.disconnect()` returns `false` and skips `STA.end()`. |
| WiFi is started when `WiFi.begin()` returns                      | **Yes (on success)**          | `WiFiSTA.cpp:85–95` calls `STA.begin()` (`STA.cpp:310–323`), which calls `WiFi.enableSTA(true)` (`esp_wifi_start()`) and waits up to 1000 ms for `ESP_NETIF_STARTED_BIT`, then calls `STA.connect()` (`esp_wifi_connect()`). Edge: if `STA.begin()` times out and returns `WL_CONNECT_FAILED`, WiFi is not started.                     |
| Driver auto-reconnect keeps the driver                           | **Yes**                       | `STA.cpp:164–173` calls `_sta_network_if->disconnect()` (`esp_wifi_disconnect()`) and `_sta_network_if->connect()` (`esp_wifi_get_config`, `esp_wifi_set_config`, `esp_wifi_connect()`). Neither stops nor deinitializes the driver.                                                                                                    |
| Inactive time is not stored in flash                             | **No (F3)**                   | `esp_wifi.h:1359` is stale for IDF 5.5 `libnet80211.a`: with Arduino's default `WIFI_STORAGE_FLASH`, `esp_wifi_set_inactive_time_local()` writes key 82 (`"sta.ina_time"`) to Wi-Fi NVS flash and `wifi_nvs_load()` restores it on boot.                                                                                                |
| `WIFI_EVENT_STA_BEACON_TIMEOUT` fires when beacons start missing | **No (F1)**                   | `libnet80211.a` `cnx_beacon_timeout_process()` posts event 21 (`WIFI_EVENT_STA_BEACON_TIMEOUT`) only after the full `inactive_time` (15 s) with zero beacons, right before the 2.5 s probe window.                                                                                                                                      |
| MQTT socket timeout is 15 s                                      | **No (F4)**                   | `src/net/net_worker.h:6` sets `SOCKET_MS = 5000` (5 s), applied at `net_worker.cpp:227, 341, 356`.                                                                                                                                                                                                                                      |
| WiFi sleep stays off (`WiFi.setSleep(false)`)                    | **Partial (F6)**              | True when boot setup connects (`companion.ino:853`), false when boot WiFi fails and `loop()` late retry connects (`companion.ino:2649, 2654`).                                                                                                                                                                                          |

## Answers to Plan Section 6 Questions

### 1. Are the four `WiFi.begin()` sites plus `WIFI_GOT_IP` recheck enough, or is a path missed? Is `STA_START` better?

- **Coverage:** No Wi-Fi start path is missed in `companion.ino` or `src/`. `WiFi.scanNetworks(true)` (`companion.ino:883`) calls `WiFi.enableSTA(true)` before `WiFi.begin()`, which is followed immediately by `WiFi.begin()` (or `WiFi.disconnect(true)`). `goToShutdown()` (`companion.ino:1924–1925`) turns Wi-Fi off before PMIC power-down. Port 80 handoff between OTA (`src/ota/ota_update.cpp`) and log download (`src/diagnostics/diagnostics_retrieval.cpp`, `diagnostics_http.cpp`) only opens/closes TCP servers and never touches the Wi-Fi driver or mode (`diagnostics_http.cpp:500` only calls `esp_wifi_get_mode()`).
- **Main task vs `ARDUINO_EVENT_WIFI_STA_START`:** Calling `esp_wifi_set_inactive_time()` from `ARDUINO_EVENT_WIFI_STA_START` would technically work (Core 3.3.11 itself calls `esp_wifi_set_ps()` there in `STA.cpp:122`, on the `arduino_events` task), **but** keeping the plan's approach (main task after the four `WiFi.begin()` calls + main-task `WIFI_GOT_IP` recheck) is better here: it preserves companion's strict rule against driver/IPC calls in Wi-Fi callbacks (`diagnostics_network.cpp:76`), keeps `arduino_events`'s 4 KB stack untouched, and logs cleanly from the main task. Just fix `F3` (explicitly apply `6` on control builds) and `F8` (guard the recheck on `WL_CONNECTED && !otaActive()`).

### 2. Does `esp_wifi_set_inactive_time()` take effect on a connection already in progress, or only on the next association?

- **Confirmed from `libnet80211.a`:** It takes effect **immediately on the current/in-progress connection**, not only on the next association:
  - `esp_wifi_set_inactive_time_local()` writes `sec` directly into `g_ic.sta_cb + 0x23a` (the live STA control block) via synchronous IPC into the Wi-Fi task.
  - Because `WiFi.begin()` only starts an asynchronous scan+connect, `esp_wifi_set_inactive_time()` almost always updates `sta_cb + 0x23a` *before* association completes and `cnx_sta_associated` arms the initial beacon timer (`beacon_interval * sta_cb->inactive_time * 10`).
  - Even if association already completed before the call (as on the `WIFI_GOT_IP` recheck), `sta_recv_mgmt` reads `sta_cb + 0x23a` on **every incoming beacon** (~100 ms later) and re-arms the timer with the new `inactive_time * 1000 ms` value.

### 3. When does IDF 5.5 raise `WIFI_EVENT_STA_BEACON_TIMEOUT`, does it fire once per gap at 15 s, and is registering on the default event loop safe?

- **When it fires (`F1`):** Confirmed from `libnet80211.a` (`cnx_beacon_timeout_process` / `send_ap_probe` / `mgd_probe_send_timeout_process`): IDF 5.5 posts `WIFI_EVENT_STA_BEACON_TIMEOUT` (event ID 21) **only after the full `inactive_time` (15 s) passes with zero beacons**, at the exact start of the 5-probe (2.5 s) phase. It fires **zero times** for any gap shorter than 15 s, and **once** at 15 s for any gap >= 15 s (if a probe succeeds between 15.0 and 17.5 s, the probe state clears and the next 15 s timer starts fresh; if all 5 probes fail, `WIFI_EVENT_STA_DISCONNECTED` reason `200` follows ~2.5 s later).
- **Safety on the default event loop:** Registering a separate `WIFI_EVENT` / `WIFI_EVENT_STA_BEACON_TIMEOUT` handler via `esp_event_handler_instance_register()` alongside Arduino's `ESP_EVENT_ANY_ID` handlers (`STA.cpp:279`, `WiFiGeneric.cpp:182`) is **safe** — ESP-IDF's default event loop explicitly supports multiple handlers for the same base/ID, and Arduino's `STA.cpp:304` and `WiFiGeneric.cpp:205` unregister by exact `(base, ESP_EVENT_ANY_ID, callback_ptr)`, so `WiFi.disconnect(true)` / `deinitWiFiEvents()` will **not** remove companion's handler. **However**, registration MUST happen after `esp_event_loop_create_default()` (`F2`), and the handler runs on `sys_evt` so keeping it to a spinlock-protected counter + `esp_timer_get_time()` is completely safe.

### 4. Is 15 s the right value against the evidence, or would 10 or 20 s be better?

- **15 s is the right value** (giving an effective **17.5 s** tolerance once IDF's 2.5 s probe window is included):
  - **Why not 10 s (12.5 s effective):** Because the short CarPlay gaps were ~8.5–11.0 s (`F5`), 10 s leaves only ~1.5 s of margin and would miss slightly longer short gaps (~12–15 s).
  - **Why not 20 s (22.5 s effective):** 22.5 s hits the MQTT broker's 1.5x keepalive ceiling (even if keepalive stays 15 s) and delays real-loss detection to 22.5 s without catching the long stalls (many are 25–83 s).
  - **15 s (17.5 s effective)** clears the entire ~8.5–11 s short-gap cluster with ~6.5 s of margin plus any 11–17 s intermediate gaps, while keeping real-loss detection reasonable (~17.5 s).

### 5. Are there application timers shorter than 15 s (or 17.5 s) that will fire during a silent gap?

Yes — several timers are shorter than 15–17.5 s. Here is every module checked:

| Module / path                                                 | Timer                                  | Value                      | Behavior during a 6–17.5 s silent gap while WiFi stays `WL_CONNECTED`                                                                                                                          |
| ------------------------------------------------------------- | -------------------------------------- | -------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| MQTT online read (`net_worker.cpp:227, 341`)                  | `SOCKET_MS` / `operationDeadline`      | **5 s**                    | Tears down MQTT (`state=-4`) if a partial inbound TLS/MQTT packet stalls > 5 s mid-frame (`F4`).                                                                                               |
| MQTT online keepalive (`OwnedPubSubClient.cpp:410`)           | Client `keepAlive` / broker `1.5x`     | **15 s** / **22.5 s**      | Client drops at 15 s if `PINGREQ` sent just before a 15–17.5 s gap; broker drops at 22.5 s total silence (~9 s into gap if last TX was 13.5 s earlier) (`F4`).                                 |
| MQTT connect attempt (`net_worker.h:6`, `net_module.cpp:94`)  | `TCP` / `MQTT` / `SUB` / `DNS` / `TLS` | **5 / 10 / 2 / 15 / 15 s** | Previously cancelled by `WIFI_DISCONNECT` at 8.5 s (granting P007 `wait_ms=0` retry); now fails as a genuine error -> **15 s backoff** (and counts toward `MAX_INITIAL_FAILURES = 5` at boot). |
| P005 / P007 loss adoption (`net_module.cpp:53, 357–363`)      | `PROMPT_MIN_ONLINE_MS`                 | **60 s**                   | If MQTT drops while WiFi stays associated on a session < 60 s old, `linkChanged=0` and `stable=0` -> **15 s backoff** instead of prompt retry.                                                 |
| Live connect (`video_stream.cpp:352–353`)                     | TCP / TLS connect                      | **5 s / 5 s**              | Blocks main up to ~10 s + DNS and fails cleanly (same as before; window where `WiFi.status()` still looks up widens from 8.5 s to 17.5 s).                                                     |
| Live active frame (`video_stream.cpp:120, 486`)               | `HTTP_TIMEOUT_MS`                      | **15 s**                   | **Improved:** 6–14 s gaps pause frames then resume on the same TLS keep-alive socket instead of dying at 8.5 s. Gaps of 15–17.5 s end cleanly with `LIVE_END reason=timeout`.                  |
| Still image fetch (`image_fetcher.cpp:43–46`)                 | TCP / TLS / `GET()` socket / total     | **5 / 5 / 8 / 15 s**       | `GET()` headers stall -> times out cleanly at 5–8 s (blocking main, same as before). Body receive (`HTTP_RECEIVING`) rides through up to 15 s non-blocking.                                    |
| WiFi OTA upload (`WebServer.h:66–67`, `ota_update.cpp:500`)   | `HTTP_MAX_POST_WAIT`                   | **5 s**                    | Active upload aborts cleanly at 5 s (`upload_aborted` -> safe restart on same slot, same as before). Armed pre-upload window now rides through gaps up to 17.5 s instead of aborting at 8.5 s. |
| Log download HTTP (`diagnostics_http.cpp:28, 95–133, 364`)    | `IO_MS`                                | **5 s**                    | Active download aborts cleanly at 5 s (`stalled` / `body_send_failed`), closes reader, resumes SD appends (same as before).                                                                    |

None of these cause crashes, resets, or leaked resources; the main functional impact is on **MQTT keepalive and P007 backoff**.

### 6. Any reason to change the MQTT keepalive after all?

- **Yes (`F4`).** With `WIFI_STA_INACTIVE_S = 15`, the board can now ride through silent gaps up to **17.5 s** (15 s + 2.5 s probes). Leaving MQTT keepalive at `15 s` means:
  1. The broker's `1.5 * 15 = 22.5 s` timeout can drop MQTT during a **9–15 s** ridden-through gap (depending on phase relative to the last outbound packet and lwIP TCP RTO backoff).
  2. Client-side `pingOutstanding` (15 s) is shorter than the 17.5 s Wi-Fi disconnect time.
  3. Any resulting associated-WiFi MQTT drop on a < 60 s session incurs a 15 s P007 backoff instead of prompt retry.
- **Recommendation:** Raise `client.setKeepAlive(30)` in `src/net/net_worker.cpp` (giving a 30 s client ping and 45 s broker timeout) while keeping `SOCKET_MS = 5000` unchanged. Because MQTT keepalive operates above Wi-Fi, raising it **cannot confound the Layer-2 Wi-Fi disconnect rate** and ensures that riding through a 10–15 s beacon gap actually preserves the MQTT session instead of converting Wi-Fi drops into I005 associated-WiFi MQTT drops. (If JP still prefers changing strictly one parameter first, keep keepalive at 15 s for Trial 1, explicitly measure associated-WiFi `MQTT_LOST` in Section 5.2, and raise keepalive to 30 s if I005 rises.)

### 7. Is the field test in Section 5.2 able to show the effect, given the variance?

- **Not reliably at 2 hours with raw count alone (`F7`).** Because daily CarPlay-on rates range from 0 to 14.1/hr with burst clustering, and because `WIFI_EVENT_STA_BEACON_TIMEOUT` will not fire on 6–14 s gaps (`F1`), a 2-hour window carries high false-positive risk on a quiet day (~48% on a 2.4/hr day) and ~18%+ false-negative risk if one burst of long stalls occurs.
- **Recommended adjustment to Section 5.2:**
  1. Collect **at least 4–5 driving hours across >= 3 days** (10–15 drives).
  2. Measure **breakdown by episode type**, not just total count:
     - Short-recovery (<= 3.5 s) mid-drive `beacon_timeout` rate (baseline ~3.5/hr; should drop near 0/hr).
     - Long-stall (> 10 s) mid-drive `beacon_timeout` rate (baseline ~1.2/hr; expected roughly unchanged).
     - Mid-drive `auth_expired` rate (baseline ~0.14/hr, **not** 0.9/hr; a jump here reveals phone-side disassociation).
     - Associated-WiFi `MQTT_LOST` rate (to catch keepalive drops if keepalive stays at 15 s).
     - Share of clean drives (baseline 6%; expected ~40–60% if short drops disappear).
  3. If JP still runs EVOBD2 on the same iPhone hotspot at its 6 s default, check whether EVOBD2 still drops on those same drives as a same-trip check that CarPlay gaps were active.

## Verdict

**Ready with changes.** Do not implement until the plan is updated for the items below:

1. **Fix `WIFI_EVENT_STA_BEACON_TIMEOUT` design and tests (`F1`):** Recognize that IDF 5.5 fires it only after the full `inactive_time` (15 s) right before the 2.5 s probe window; shorten `rode_through` wait to 5 s; fix Bench Test 3 (expect zero `WIFI_BEACON_LOSS` at 10 s, add a ~16 s probe-window check if testing `rode_through`) and Bench Test 4 (disconnect at ~17.5 s); stop relying on `WIFI_BEACON_LOSS` in Section 5.2 to prove 6–14 s gaps occurred.
2. **Fix default event loop registration order (`F2`):** Ensure `esp_event_loop_create_default()` has run before `esp_event_handler_instance_register()` (do not register unconditionally next to `diagnet::init()` before `initWiFi()`), and check/log registration errors.
3. **Fix NVS persistence for the control build and rollback (`F3`):** Do not skip `esp_wifi_set_inactive_time()` on `0`; explicitly apply `6` on control/revert builds and verify `readback=6` so `"sta.ina_time"` in Wi-Fi NVS flash is actually reset.
4. **Fix MQTT documentation and decide keepalive (`F4`):** Correct `SOCKET_MS` (5 s, not 15 s) in Sections 3.1/3.4, and either raise MQTT keepalive to `30 s` in `net_worker.cpp` now (recommended) or explicitly monitor associated-WiFi `MQTT_LOST` in Section 5.2.
5. **Fix Section 2/4 evidence counts and strengthen Section 5.2 (`F5`, `F7`):** Separate the 15 `auth_expired` (92-event superset) from the 78 USB-on episodes (~2–7 mid-drive `auth_expired`), account for all 78 recovery times, update gap estimates for the 2.5 s probe phase, and expand the car test to 4–5 hours across >= 3 days with episode-type breakdown.
6. **Clean up minor items (`F6`, `F8`):** Consider moving `WiFi.setSleep(false)` into `setup()` before `initWiFi()` so late-retry boots do not run in modem sleep; place `beacon_loss` in `NET_HEALTH`; add a `static_assert` for `>= 3`; guard the `WIFI_GOT_IP` recheck in `netMainTick()`; use `portMUX_TYPE` + `esp_timer_get_time()` in the `sys_evt` handler.
