# Code review: WiFi beacon timeout (inactive time)

Reviewer: Neon
Model: gemini-4-neon
Reasoning effort: high

Review of the uncommitted diff (`git diff`) plus `src/net/wifi_tuning.h` and `src/net/wifi_tuning.cpp` on branch `fix/wifi-inactive-time`, against `docs/wifi_inactive_time_plan.md` (Version 2), ESP32 Arduino Core 3.3.11, and ESP-IDF 5.5 headers.

## Summary

The implementation is small, clean, and closely follows Plan Version 2. The core behavior — reading before writing to avoid repeated NVS flash writes, calling `wifiTuningApply()` after all four `WiFi.begin()` call sites, setting `WiFi.setSleep(false)` before `initWiFi()`, rechecking safely on `GOT_IP` from `netMainTick()` with an `!otaActive()` guard, using a minimal lock-free `WIFI_EVENT_STA_BEACON_TIMEOUT` counter, and adding `bcn_timeouts` to `NET_HEALTH` — is sound and safe for stack, heap, flash wear, and loop latency.

There are **two minor functional/logging findings** worth fixing before flashing (one exact log-format mismatch against Plan 3.3 / Bench 5.1, and one missed retry path for beacon-handler registration in `wifiTuningTick()`), plus one low-risk async-ordering observation on `ps=` logging.

## Findings

### F1 (Low): `WIFI_BCN_EVENT` logs `result=ESP_OK` instead of `result=ok`

- **Location:** `src/net/wifi_tuning.cpp:41`.
- **Confidence:** Confirmed by reading code (`wifi_tuning.cpp:41` vs `wifi_tuning.cpp:71` and `esp_err.h:22, 58`).
- **What is wrong:** `registerBeaconHandler()` formats the registration result directly with `esp_err_to_name(err)`:

  ```cpp
  diagnet::event("WIFI_BCN_EVENT", "result=%s", esp_err_to_name(err));
  ```

  For `ESP_OK`, `esp_err_to_name(ESP_OK)` returns `"ESP_OK"`, not `"ok"`. Plan Section 3.3 (line 103) and Bench Test 5.1 step 1 (line 157) specify `WIFI_BCN_EVENT result=ok`, and `WIFI_INACTIVE` in the same file (`src/net/wifi_tuning.cpp:71`) uses `result == ESP_OK ? "ok" : esp_err_to_name(result)`.
- **Concrete failure scenario:** Bench Test 5.1 step 1 or any log-analysis script filtering for `WIFI_BCN_EVENT` with `result=ok` (matching `WIFI_INACTIVE`, `NET_END`, `OTA_LISTEN`, etc.) will not match `result=ESP_OK` and may flag registration as failed or missing.
- **Suggested fix:** Use `err == ESP_OK ? "ok" : esp_err_to_name(err)` on line 41 (and optionally mirror `WIFI_BCN_EVENT` to `USBSerial` if JP wants to see it live during Bench Test 5.1 step 1 without pulling the SD log first).

### F2 (Low): `wifiTuningTick()` does not retry `registerBeaconHandler()` when `current == TARGET_S`

- **Location:** `src/net/wifi_tuning.cpp:83-96` (especially line 95).
- **Confidence:** Confirmed by reading code.
- **What is wrong:** `wifiTuningApply()` skips `registerBeaconHandler()` when `esp_wifi_get_inactive_time()` returns `ESP_ERR_WIFI_NOT_INIT` or `ESP_ERR_WIFI_NOT_STARTED` (`wifi_tuning.cpp:78`), or leaves `handlerRegistered = false` if `esp_event_handler_instance_register()` fails (e.g., transient `ESP_ERR_NO_MEM`). On a subsequent `ARDUINO_EVENT_WIFI_STA_GOT_IP`, `wifiTuningTick()` reads `current` and only calls `wifiTuningApply("recheck")` when `current != TARGET_S`.
- **Concrete failure scenario:** On any boot after the first (where NVS `"sta.ina_time"` already stores `15`), if the initial `wifiTuningApply()` fails to register the handler (e.g., transient `ESP_ERR_NO_MEM` or a missed/delayed start path where association still completes), `wifiTuningTick()` later sees `current == 15 == TARGET_S` and returns early without retrying `registerBeaconHandler()`. Because core auto-reconnect never calls `WiFi.begin()` again, `bcn_timeouts` silently stays `0` for the entire boot.
- **Suggested fix:** In `wifiTuningTick()`, right after confirming `err == ESP_OK` (so WiFi and the default event loop are definitely active) and before the `current != TARGET_S` check, call `if (!handlerRegistered) registerBeaconHandler();` (or `registerBeaconHandler();` directly since it returns immediately when already registered).

### F3 (Low): `esp_wifi_get_ps()` in `wifiTuningApply("explicit_retry")` can theoretically race with Core 3.3.11's async `ARDUINO_EVENT_WIFI_STA_START` handler

- **Location:** `companion.ino:944-949`, `src/net/wifi_tuning.cpp:65-66`, Core 3.3.11 `STA.cpp:120-124, 193-196, 233-235, 310-323`.
- **Confidence:** Plausible (ordering confirmed in Core 3.3.11 sources; window depends on task timing).
- **What is wrong:** `WiFi.setSleep(false)` sets `_sleepEnabled = WIFI_PS_NONE`, which Core 3.3.11 applies asynchronously inside `_onStaArduinoEvent()` (`STA.cpp:122`) on the `arduino_events` task when it handles `ARDUINO_EVENT_WIFI_STA_START`. However, `STAClass::_onStaEvent()` (`STA.cpp:196, 234`, running on `sys_evt` on Core 0) sets `ESP_NETIF_STARTED_BIT` — unblocking `STA.begin()` on `loopTask` — *before* posting `ARDUINO_EVENT_WIFI_STA_START` to `arduino_events`. In `trySecondSSID()` (`companion.ino:944-949`), `WiFi.disconnect(true)` calls `esp_wifi_deinit()` (resetting IDF's power-save mode to `WIFI_PS_MIN_MODEM`), and `WiFi.begin()` starts STA fresh immediately before `wifiTuningApply("explicit_retry")` calls `esp_wifi_get_ps(&ps)`.
- **Concrete failure scenario:** Usually `arduino_events` (Core 1, priority 19) preempts `loopTask` (Core 1, priority 1) during `STA.connect()`'s WiFi IPC calls (`esp_wifi_set_config` / `esp_wifi_connect`) and finishes `esp_wifi_set_ps(WIFI_PS_NONE)` before `wifiTuningApply()` runs. However, if `STA.connect()` returns early on an error or `arduino_events` is blocked waiting on the WiFi task while `loopTask` runs `esp_wifi_get_ps(&ps)`, `WIFI_INACTIVE ... source=explicit_retry` can transiently log `ps=min_modem` even though `WIFI_PS_NONE` is applied moments later (and `connectToWiFi()` also calls `WiFi.setSleep(false)` on connect).
- **Suggested action:** No code change required if accepted as a known logging edge case on `explicit_retry` (note that `setup` and `late_retry` do not hit this because `scanForSSID()` already started STA seconds earlier). If strict accuracy of `ps=` on `explicit_retry` is desired, `wifiTuningApply()` could skip no work and simply keep in mind that `ps=min_modem` on an error/fresh-start `explicit_retry` does not necessarily mean `setSleep(false)` failed.

## Answers to Review Questions

### 1. Does the code match plan version 2 (sections 3.1-3.5)? Anything missing or different?

Mostly yes, with two small differences and two deliberate minor additions:

| Plan section                                                             | Status         | Notes                                                                                                                                                                                    |
| ------------------------------------------------------------------------ | -------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 3.1 (`WIFI_STA_INACTIVE_S`, default 15, explicit set, read-before-write) | Matches        | `src/net/wifi_tuning.h:8-12` adds an upper bound `<= 60` in the `static_assert` alongside `>= 3` (good guard).                                                                           |
| 3.2 (4 `WiFi.begin()` sites, `WIFI_INACTIVE`, `GOT_IP` recheck)          | Matches        | All four sites (`companion.ino:949, 1018, 2656, 2662`) covered; `WIFI_INACTIVE` adds a helpful `step=` field (`get`, `set`, `readback`, `mismatch`, `none`).                             |
| 3.3 (beacon-timeout event handler & `bcn_timeouts`)                      | Minor mismatch | `WIFI_BCN_EVENT` logs `result=ESP_OK` instead of `result=ok` (F1); `wifiTuningTick()` does not retry registration when `current == TARGET_S` (F2). Counter and `NET_HEALTH` match.       |
| 3.4 (`WiFi.setSleep(false)` before `initWiFi()`)                         | Matches        | Placed at `companion.ino:2558`, existing call at `companion.ino:854` kept, `ps=` logged in `WIFI_INACTIVE`.                                                                              |
| 3.5 (what does not change)                                               | Matches        | MQTT keepalive, auto-reconnect, P005/P007 retry policy, media and OTA timeouts are untouched. `FW_VERSION` in `src/ota/ota_update.h:23` is bumped to `"v1.2-test1"`.                     |

### 2. `wifiTuningApply()`: get, set-if-different, readback, error paths, `WiFi.begin()` failing its start wait, and beacon handler registration safety

- **Get / set-if-different / readback / error paths:** All paths in `src/net/wifi_tuning.cpp:45-79` are right.
  - `get` fails -> skips `set` and `readback`, logs `before=-1 readback=-1 step=get result=<err>`.
  - `get` returns `TARGET_S` -> skips `esp_wifi_set_inactive_time()` (no NVS write), performs `readback`, logs `result=ok step=none`.
  - `get` differs -> calls `esp_wifi_set_inactive_time()`; on error skips `readback`, logs `before=<n> readback=-1 step=set result=<err>`.
  - `readback` fails -> logs `step=readback result=<err> readback=-1`; if `readback != TARGET_S`, sets `step="mismatch"` and `result=ESP_FAIL`.
  - `esp_wifi_get_ps()` is independent of inactive-time errors (`ps=unknown` on error) and `apply_us` measures only the driver calls, excluding SD/serial formatting.
- **`WiFi.begin()` failing its 1 s start wait (`STA.cpp:315-318`):**
  - If `WiFi.enableSTA(true)` failed before init/start, `esp_wifi_get_inactive_time()` returns `ESP_ERR_WIFI_NOT_INIT` or `ESP_ERR_WIFI_NOT_STARTED`, `WIFI_INACTIVE` logs that exact error, and line 78 skips `registerBeaconHandler()`.
  - If `esp_wifi_start()` actually succeeded and only the 1 s `ESP_NETIF_STARTED_BIT` wait timed out, WiFi and the default event loop are already initialized/started, so `wifiTuningApply()` applies safely and registers the handler.
- **Beacon handler registration safety:**
  - **Default event loop present:** Confirmed. In Core 3.3.11 (`WiFiGeneric.cpp:267-289`, `NetworkManager.cpp:35`, `NetworkEvents.cpp:72`), `wifiLowLevelInit()` runs `Network.begin()` -> `esp_event_loop_create_default()` *before* `esp_wifi_init()`. Therefore, whenever `esp_wifi_get_inactive_time()` returns anything other than `ESP_ERR_WIFI_NOT_INIT` / `ESP_ERR_WIFI_NOT_STARTED`, the default event loop has already been created (and even in a pathological OOM case, `esp_event_handler_instance_register()` safely returns `ESP_ERR_INVALID_STATE`).
  - **Registered once and persistent across `WiFi.disconnect(true)`:** `handlerRegistered` (main-task only) prevents duplicate registration. `WiFi.disconnect(true)` (`STA.cpp:304`, `WiFiGeneric.cpp:205, 319-342`) neither deletes the default event loop nor unregisters `WIFI_EVENT_STA_BEACON_TIMEOUT` / `&onBeaconTimeout`.
  - **Retried after failure:** Retried on the next `wifiTuningApply()`, **but not** in `wifiTuningTick()` when `current == TARGET_S` (see F2).

### 3. The `GOT_IP` flag and `wifiTuningTick()` in `netMainTick()`: race, missed recheck, repeated logging, `otaActive()` guard, setup WiFi waits

- **Race / missed recheck:** Safe on this build.
  - `STA.cpp:290` registers `_onStaArduinoEvent` with `Network.onSysEvent()` (head of `_cbEventList`), while `net_module.cpp:212` registers its callback with `WiFi.onEvent()` (tail). Thus `_setStatus(WL_CONNECTED)` (`STA.cpp:183`) always runs before `wifiTuningNoteGotIp()` (`net_module.cpp:218`), and both `arduino_events` and `loopTask` run on Core 1 (`LoopCore=1, EventsCore=1` in `sketch.yaml`). (Using `memory_order_release`/`acquire` and `gotIpPending.exchange(false, std::memory_order_acq_rel)` would be cleaner defensively if `EventsCore` ever moved to Core 0, though not broken today.)
  - Clearing `gotIpPending` at `wifi_tuning.cpp:87` *before* calling `esp_wifi_get_inactive_time()` ensures a new `GOT_IP` arriving afterward is not lost.
  - If the link drops before `netMainTick()` runs, `WiFi.status() != WL_CONNECTED` leaves the flag pending until the next `ARDUINO_EVENT_WIFI_STA_GOT_IP` (the only place `_setStatus(WL_CONNECTED)` is called, `STA.cpp:183`), which overwrites it to `true` and triggers one check on the new link.
- **Repeated logging:** None. `gotIpPending` is cleared before `esp_wifi_get_inactive_time()`, so both a `recheck_get` failure and a failing `wifiTuningApply("recheck")` log at most once per `GOT_IP`.
- **`otaActive()` guard (`src/net/net_module.cpp:293`):** Right and safe. Before `otaInit()`, `state` is `State::Off`, so `otaActive()` returns `false` (`src/ota/ota_update.cpp:61, 535-537`). During `Armed`/`Receiving`/`Restarting`, it prevents a DHCP lease renewal (`GOT_IP`) from triggering a WiFi NVS write while OTA is active, and every exit from `Armed` restarts the board anyway (`ota_update.cpp:69`).
- **Does `netMainTick()` run during setup's WiFi waits?** Yes. `netInit()` runs at `companion.ino:2541` before `initWiFi()` at `2559`. `runBackgroundTick()` (`companion.ino:719`) calls `netMainTick()` inside `scanForSSID()` (`894`), `connectToWiFi()` (`813`), the setup retry delay (`1085`), `initWiFi()`'s 2 s stabilization loop (`2327`), and `initMQTT()` (`2356, 2375`).

### 4. The beacon timeout handler: anything unsafe for the default event loop task?

No. `onBeaconTimeout()` (`src/net/wifi_tuning.cpp:21-23`) performs only `beaconTimeouts.fetch_add(1, std::memory_order_relaxed)` on a `std::atomic<uint32_t>` (hardware lock-free via Xtensa LX7 `s32c1i` on ESP32-S3). There is no logging, heap allocation, driver IPC, mutex, or blocking, and negligible stack use on `sys_evt` (4608 B stack with `CONFIG_LWIP_TCPIP_CORE_LOCKING`).

### 5. `WiFi.setSleep(false)` before `initWiFi()`: does it reach every STA start in Core 3.3.11, including after `WiFi.disconnect(true)` and the late retry?

Yes.

- At `companion.ino:2558`, no code has started STA yet (`WiFi.STA.started() == false`), so `WiFiGenericClass::setSleep(false)` (`WiFiGeneric.cpp:770-787`) sets static `_sleepEnabled = WIFI_PS_NONE`.
- Searching Core 3.3.11's `libraries/WiFi/src` and the entire `companion` repo confirms nothing else ever writes `_sleepEnabled` back to `WIFI_PS_MIN_MODEM`.
- Every STA start — initial `scanForSSID()`, `trySecondSSID()` after `WiFi.disconnect(true)` (`companion.ino:944`), setup retry iterations after `WiFi.disconnect(true)` (`companion.ino:1099`), and `late_retry` in `loop()` (`companion.ino:2655, 2661`, where STA either remained started from setup retry 5 or restarts cleanly) — triggers `STA.onEnable()` and `ARDUINO_EVENT_WIFI_STA_START` -> `esp_wifi_set_ps(WiFi.getSleep())` = `WIFI_PS_NONE` (`STA.cpp:120-124`).
- The only caveat is the theoretical `ps=` logging race on `explicit_retry` noted in F3.

### 6. `NET_HEALTH`: format and arguments match, buffer size enough, no truncation risk?

- **Format and arguments:** Confirmed exact match across all 17 specifiers and 17 arguments in `src/diagnostics/sd_diagnostics.cpp:872-885` (`bcn_timeouts=%lu` matches `static_cast<unsigned long>(s.health.wifiBeaconTimeouts)`).
- **Buffer size / truncation:** Zero truncation risk.
  - Static text of `NET_HEALTH` `fields` is 228 bytes; even if every numeric field hit its full 64-bit/32-bit/16-bit maximum and `mqttWorkerPhase` filled all 15 chars, the total is **425 bytes** (+ NUL = 426 bytes) inside `char fields[704]` (`sd_diagnostics.cpp:849`), leaving **278 bytes** of worst-case headroom (typical runtime length ~275 bytes).
  - In `formatLine()` (`sd_diagnostics.cpp:595`, `LINE_CAPACITY = 1024`), the complete line with timestamp/metadata prefix and optional `clock_source=test` is at most ~590 bytes, well under 1024 bytes.
- `WIFI_INACTIVE` (max ~150 bytes) and `WIFI_BCN_EVENT` (max ~45 bytes) are also well inside `diagnet::event()`'s `char fields[456]` and `Event::event[24]`.

### 7. Log records: fields useful for the bench and car tests in plan section 5? Serial output fine?

- **Bench & car test coverage:** `WIFI_INACTIVE` provides every field needed (`target`, `before`, `result`, `step`, `readback`, `ps`, `apply_us`, `source`) for Bench 5.1 (steps 1, 2, 6, 7) and Car 5.2 (metric 4), and `NET_HEALTH` provides cumulative `bcn_timeouts` every 60 s.
- **Minor observations (non-blocking except F1):**
  1. `WIFI_BCN_EVENT` currently logs `result=ESP_OK` instead of `result=ok` (F1).
  2. `WIFI_BCN_EVENT` is logged only to SD (no `USBSerial` line), and `bcn_timeouts` is only in `NET_HEALTH` (not in the serial `status` command). During Bench Test 5.1 steps 1 and 3, JP will see `[WIFI] inactive time ...` live on serial, and will verify `WIFI_BCN_EVENT`, `apply_us`, and `bcn_timeouts` from the SD log (`log get current`). That is fine and matches companion's SD-first diagnostic pattern, though printing `[WIFI] beacon event handler result=...` on `USBSerial` (once at boot) would make step 1 directly visible on serial too.
  3. On a `recheck_get` error (`src/net/wifi_tuning.cpp:91`), `WIFI_INACTIVE` emits `target`, `result`, `step`, `source` without `before`, `readback`, `ps`, `apply_us`. Fine for human inspection; any parser should treat those four fields as optional on `step=recheck_get`.
  4. `FW_VERSION` (`src/ota/ota_update.h:23`) is `"v1.2-test1"` for both the 15 s trial and `-DWIFI_STA_INACTIVE_S=6` control build. They remain distinguishable in the SD log by `WIFI_INACTIVE target=6` vs `target=15` and the compile timestamp in `OTA_BUILD`, though `/` and `[BUILD]` will show the same version prefix.
- **Serial output safety:** `USBSerial.printf` runs only once per `WiFi.begin()` (next to existing `USBSerial.println` prints) and on `recheck` mismatches, never in callbacks or tight loops. No new serial-blocking risk.

### 8. Anything that could hurt the board: stack, heap, loop gaps, flash writes, HOME builds, other profiles

- **Stack:** `wifiTuningApply()` adds ~48 bytes of locals plus `diagnet::event()`'s existing `char fields[456]` on `loopTask` (8 KB stack). `onBeaconTimeout()` uses ~16 bytes on `sys_evt`. `writeHealth()` already allocated `char fields[704]` on the 8 KB PSRAM writer stack. Safe.
- **Heap:** Zero dynamic allocations in `wifi_tuning.cpp`; one IDF event-handler node (~32-48 bytes once per boot). `DiagnosticsHealth` grows by 4 bytes. No impact on mbedTLS's contiguous internal heap budget.
- **Loop gaps:** In steady state (`before == TARGET_S`), `wifiTuningApply()` runs only after `WiFi.begin()` (at setup, or every 30 s in `late_retry` while offline) and does two `esp_wifi_get_inactive_time()` reads + one `esp_wifi_get_ps()` read (< 1 ms, verified by `apply_us`). `wifiTuningTick()` is a single relaxed atomic bool load on normal ticks, and one `esp_wifi_get_inactive_time()` read once per `GOT_IP`. Safe.
- **Flash writes (WiFi NVS):** Guarded by `if (before != TARGET_S)` (`src/net/wifi_tuning.cpp:54`), so `esp_wifi_set_inactive_time()` writes `"sta.ina_time"` to flash only when the target actually changes (once when flashing 15 s over 6 s, or 6 s over 15 s) — never on normal reboots, reconnects, or 30 s `late_retry` cycles. No flash-wear concern.
- **HOME builds:** Both CAR and HOME builds share the exact same `WiFi.begin()` paths and `WiFi.setSleep(false)` call, so HOME gets the same 15 s inactive time and logging as intended by Plan Section 4.
- **Other profiles (`amoled-1-8`, `amoled-1-8-no-bat` on Core 3.1.3):** Those profiles already do not compile this branch because `src/ota/ota_update.cpp` requires `ElegantOTA.h` (`AGENTS.md:372`). `src/net/wifi_tuning.cpp` itself uses only standard ESP-IDF APIs present in both IDF 5.3 (Core 3.1.3, verified in `esp_wifi.h:1322, 1336` and `esp_wifi_types_generic.h:884`) and IDF 5.5 (Core 3.3.11), so it introduces no new profile break.

## Verdict

**Ready with changes** (two small fixes in `src/net/wifi_tuning.cpp`):

1. **Fix F1 (`src/net/wifi_tuning.cpp:41`):** Log `err == ESP_OK ? "ok" : esp_err_to_name(err)` in `WIFI_BCN_EVENT` so success logs `result=ok` matching Plan 3.3, Bench Test 5.1 step 1, and `WIFI_INACTIVE`.
2. **Fix F2 (`src/net/wifi_tuning.cpp:89-96`):** Call `registerBeaconHandler()` in `wifiTuningTick()` after `err == ESP_OK` (even when `current == TARGET_S`) so a skipped or failed registration during `wifiTuningApply()` still recovers on association.
