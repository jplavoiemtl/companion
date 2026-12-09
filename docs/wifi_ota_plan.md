# companion WiFi OTA Plan: Firmware Update from the iPhone

Version 6, 2026-12-07. Status: **implemented, code review fixes applied, bench tests in progress** (section 12) on branch `feature/wifi-ota`.

- v2: updates on USB power only (JP).
- v3: JP's answers to Q1-Q4: IP next to the battery voltage (3.9), port 80, OTA paused during a
  calibration (3.10), branch `feature/wifi-ota`; ElegantOTA 4.0.0 trial as a later step (3.12, 4).
- v4: design review by Codex (`wifi_ota_review_codex.md`) and Neon (`wifi_ota_review_Neon.md`).
  JP accepted all of Claude's recommendations (section 9): both update routes owned by companion,
  commit after the complete request, USB power checked through the whole session, a level-based
  listener with a checked port 80 handoff, `calibrationBusy()`, display rotation, full set of gates,
  memory trough measurement, clean deadlines, label at x 160, rollback check (3.11). Corrected: the
  `otadata` trap does not apply to core 3.3.11 USB uploads (section 2).
- v5: second look by Codex (`wifi_ota_review2_codex.md`) and Neon (`wifi_ota_review2_Neon.md`), run
  as T3 Code child threads. JP accepted findings A-L and the partial answer to M (section 10):
  listener kept open through the session, MQTT release defined for idle workers, upload handler
  details, calibration failure state and both countdowns, USB log export refusal, `extern "C"`
  rollback hook with a recovery guard for hangs, rollback history read once at boot.
- v6: code review by Codex (`wifi_ota_code_review_codex.md`) and Neon (`wifi_ota_code_review_Neon.md`)
  of commit `fd7bfe3`. JP accepted all 18 items (section 11) and asked Claude to flash the bench
  board.

## 1. Why (JP, 2026-12-06)

The car board is installed with its USB-C cable in place. To update it today, JP has to take the
module out or unplug the cable to bring it to a PC. With this feature, JP puts the `.bin` file in the
iPhone's Files app, opens the board's web page in Safari on the same iPhone (the board is on its
hotspot), chooses the file, and the board updates and restarts.

companion_large already does this (its S6 step, `../ESP32-S3-Touch-LCD-3.5/doc/Companion_Large_S6_Plan.md`
3.4, 3.5, 7 and 8, code in `companion_large/src/maint/maintenance.cpp`). It uses the same ESP32-S3
chip, the same core 3.3 family and the same iPhone hotspot, and JP tested it in October 2026: OTA from
the iPhone twice in a row, invalid file, abandoned upload. This plan ports **only its OTA part**, and
the v4 review found weaknesses in it that companion fixes (section 9; companion_large shares some of
them, noted for later).

**Not ported from companion_large:**

- **No UI button** (JP): the OTA server listens in normal operation on USB power. Nothing in `ui/`
  changes.
- **No WiFiManager portal.** companion keeps its own `ssid1`/`ssid2` setup in `secrets_private.h`.
  So no portal states, no PWR long press and no stored WiFi record.

## 2. What we found (research, 2026-12-06)

| Topic | companion today | Consequence |
|-------|-----------------|-------------|
| Partition table | Profile `amoled-1-8-core-3-3-11` already uses `app3M_fat9M_16MB`: `otadata`, `app0` and `app1` of 3 MB each, `ffat` and no SPIFFS | No partition change, no full-image flash, NVS kept. Filesystem updates are refused (3.2) |
| Firmware size | `companion.ino.bin` 2.29 MB (73 % of a 3 MB slot) | Room for ElegantOTA and the `WebServer` (companion_large: 1.99 MB) |
| Library | ElegantOTA 3.1.7 in companion_large's profile; **4.0.0** in the shared `Documents\Arduino\libraries` | Pin **ElegantOTA (3.1.7)** for the first tests; companion owns both update routes, so it only serves the `/update` page (3.2). Try 4.0.0 afterwards (3.12) |
| Port 80 | The SD log download server (`src/diagnostics/diagnostics_http.cpp`, `esp_http_server`) uses `HTTPD_DEFAULT_CONFIG()`, so port 80; its lifecycle worker task starts and stops it asynchronously | One server owns port 80 at a time, with a checked handoff (3.5) |
| Loop watchdog | companion does not enable the loop watchdog | No watchdog pause needed; deadlines and a safety timer (3.4) |
| Media gates | Image fetcher and live feed refuse during a log retrieval (`logRetrievalActive()`) | OTA adds the same refusal everywhere, plus a still cancel (3.6) |
| Planned stops | `goToDeepSleep()` and `goToShutdown()` call `netShutdown()` and `diagnosticsClose()` | The OTA restart does the same before `ESP.restart()` (3.4) |
| USB power | `updatePowerStatus()` polls the AXP2101 (`pmic.isVbusIn()`, under the I2C mutex) into `vbusPresent`; `initBattery()` sets it before the OTA module starts | Level-based: listen whenever on USB power (3.3, 3.5) |
| Sleep | Allowed only on battery (`allowSleep`) | Sleep cannot start during an update; a USB loss aborts the update first (3.3) |
| IP address | The status line shows "MQTT Remote" without the IP | Shown next to the battery voltage (3.9) |
| USB uploads after an OTA | **Corrected in v4:** core 3.3.11's `tools/flasher.py` lists `boot_app0.bin` in `_ALWAYS_FLASH`, so every USB upload rewrites `otadata` (0xe000) even when the VS Code extension skips unchanged files | The `otadata` trap of `../AGENTS.md` should not apply to companion on 3.3.11. Test 11 confirms it on JP's setup |
| Rollback | **Found in v4:** core 3.3.11's ESP32-S3 libraries set `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE 1`. `initArduino()` marks a new image valid at once unless the sketch overrides `verifyRollbackLater()` | A new firmware can be confirmed only after it runs normally (3.11) |
| Calibration | `calibGetState()` stays `CALIB_DONE` or `CALIB_ERROR` after a calibration; the buttons start a 1 s countdown before sampling. `calibrationBusy()` (`diagnostics_retrieval_ui.cpp`) already tests the sampling states for the log download | Reuse it, plus the countdown (3.10) |
| Memory margin | During Live with MQTT, the internal largest block went down to 24,564 bytes, 4,084 above the 20,480 gate (`docs/sd_iphone_log_download_bench.md`). `[MEM]` lines do not print the largest block | Measure the trough (3.7) |

## 3. Design

### 3.1 States

A new module `src/ota/` (header `ota_update.h`), following companion's module pattern. Everything
runs on the main (loop) task, except the safety timer callback.

| State | What runs |
|-------|-----------|
| **Off** | Listener closed: battery, no WiFi, log retrieval active or stopping, sleep or shutdown pending, secrets not set, or a bind failure (retried, 3.5) |
| **Listening** | `WebServer` on port 80, bind confirmed: `/` status page, `/update` page (ElegantOTA), `/ota/start` and `/ota/upload` (ours). Not serviced during a calibration (3.10) |
| **Armed** | `/ota/start` accepted: media and MQTT stopped and released, `Update.begin()` done, waiting for the upload |
| **Receiving** | Inside the upload request (`handleClient()` blocks the loop) |
| **Restarting** | Result shown, listener closed, SD log closed, then `ESP.restart()` |

`otaActive()` is true in Armed, Receiving and Restarting. From Armed on, **every exit is a restart**;
there is no way back to Listening, so no resume logic.

### 3.2 Update routes: companion owns `/ota/start` and `/ota/upload`

Both reviewers confirmed in the sources that ElegantOTA 3.1.7 cannot be trusted with either route:
its `onStart` callback cannot refuse a start, it calls `Update.setMD5()` before `Update.begin()`,
which clears the digest (so the MD5 check never runs), and in filesystem mode it stops nothing
cleanly before failing on this partition table. companion registers its own two routes **once in
`otaInit()`, before `ElegantOTA.begin()`** (the WebServer uses the first matching handler).
ElegantOTA then only serves its `/update` page and login, with `setAutoReboot(false)`.
`ElegantOTA.loop()` is not called.

**`/ota/start`** (GET, from the page before the upload). In this order, refusing with an HTTP error
before any side effect:

1. Basic login (`OTA_USERNAME`, `OTA_PASSWORD`).
2. State is Listening, no calibration busy (3.10), safety timer available (created at boot), the
   running image is not still pending verification (3.11), no USB log export reserved
   (`diagnosticsUsbBusy()`, v5 H), and the MQTT worker is not faulted (v5 D).
3. A fresh VBUS reading says **present** (3.3).
4. `mode` must be firmware (`fr`); filesystem (`fs`) is refused (no SPIFFS partition here).
5. ~~Any MD5 given is 32 hex characters.~~ The `hash` parameter is ignored since the bench test of
   2026-12-07 (section 11, item 19): 3.1.7's page sends the same wrong MD5 for every file.

Then: start the safety timer and **check that it started** (a failed start refuses, nothing stopped
yet, v5 J), latch Armed, show "Preparing update" on the dashboard (3.8), stop the producers and wait
for their release (3.6), `Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)` and check its result, then
~~`Update.setMD5()` after it~~ (dropped, item 19). Event `OTA_BEGIN` in the SD log. If anything fails after Armed:
Restarting ("Update failed, restarting"), never a stranded board.

**`/ota/upload`** (POST multipart), as companion_large's review C2, made stricter:

- Not a file upload: refused at once. The core calls the upload function for a raw POST too, and
  `server.upload()` then dereferences a null pointer (confirmed in core 3.3.11, `WebServer.h:180`).
  The check is a `hasUpload()` accessor on the `WebServer` subclass (the upload object exists only
  for multipart requests); `Content-Type` cannot be read because the core does not keep it unless
  asked (v5 E). The same latent crash exists in companion_large.
- Admission at `UPLOAD_FILE_START`: logged in, state Armed, `Update` running, exactly one file per
  session. Not admitted: no data is ever written. **A second file part in an admitted upload is a
  terminal failure** (v5 E).
- **After `handleClient()` returns**, an admitted upload whose completion handler did not run is a
  terminal failure (`upload_incomplete`): the core parses the whole request inside one call, and a
  parser exit without the handler means the request was cut or malformed (v5 M).
- Each `UPLOAD_FILE_WRITE`: VBUS check (3.3) and deadline check (3.4) before `Update.write()`; a
  short write is terminal.
- `UPLOAD_FILE_END` only marks the file complete. **The commit is in the POST completion handler**,
  after the whole request was parsed: reject 0 bytes received (an empty file would reach
  `Update.end()` with a null header buffer), final deadline and VBUS check, then `Update.end(true)`.
  The core's parser fires the file end before it finishes the request; committing there could switch
  the boot slot without the final handler ever running.
- **On any terminal failure** (USB lost, deadline, write error, `UPLOAD_FILE_ABORTED`): latch the
  first reason (a later callback never overwrites it), save `Update.getError()` and its text
  **before** `Update.abort()` (abort overwrites it with "Aborted", v5 E), close the client so the
  parser stops reading at once, and go to Restarting as soon as `handleClient()` returns. An aborted
  upload never reaches the completion handler, so this does not wait for the 3-minute deadline.
  When the completion handler does run, the reply is sent **before** the client is closed (v5 L).
- Success: "Update complete, restarting", HTTP 200 with `Connection: close`. Failure: "Update failed:
  <reason>, restarting". Only a successful `Update.end(true)` switches the boot slot; otherwise the
  old firmware boots again. NVS (screen memory, IMU calibration) is untouched.

### 3.3 USB power only (JP, 2026-12-06)

Updates are allowed **only on USB power**, never on battery.

- **Listener tied to USB power** through the level-based rule in 3.5: on battery the port is closed
  and Safari cannot reach the page. Booting on USB opens it (the v3 rising-edge rule would not have).
- **Checked reading.** `pmic.isVbusIn()` combines two register reads and hides I2C errors. The OTA
  module uses a reading that returns present, absent or **unknown** (mutex timeout or bus error).
  Unknown refuses a start and a commit; during the upload one bounded retry is allowed before
  aborting. A mutex timeout is not treated as a USB loss on its own.
- **Checked through the whole session:** at `/ota/start`, at file admission, before writes (at most
  every 500 ms), and just before the commit. **Limit (v5 J):** the last check is just before
  `Update.end(true)`; a cable loss during the final flash write and boot slot switch (a few
  milliseconds) is not seen. The boot slot only changes if that write completes, and a power loss
  there leaves either the old or the new, verified image. Between the start and the upload request the loop runs:
  a USB loss there is a session failure (restart), never a return to Off with MQTT stopped.
- On USB loss: "USB power lost, update cancelled", restart on the old firmware, `OTA_END
  result=usb_power_lost`. The message and orderly restart need the battery to carry the board
  through the cable loss; test 13 uses a charged battery. A bench board with no battery simply loses
  power, and the old firmware boots (the boot slot only changes at the commit).
- All `i2c_mutex` users run on the main task, so contention during the upload is not expected
  (both reviewers checked). The mutex is released before any display refresh or flash call.

### 3.4 Time limits and restarts

- **Session deadline: 3 minutes** from `/ota/start` to the commit. Checked in the loop while Armed,
  **and in the upload write callback**, so a trickling upload ends cleanly with the SD log closed.
- **Safety timer: 4 minutes**, `esp_timer` one-shot armed at `/ota/start`, the last resort for a
  parser blocked inside `handleClient()`. Its callback only calls `esp_restart()`: no serial print, no
  logger, no LVGL, no I2C, no `Update`. An unclean SD close is accepted there. It is created at boot;
  without it, starts are refused.
- **Before a session exists**, a client that sends headers or a body very slowly could hold
  `handleClient()`. **Known limit, accepted by JP (v5 M):** the WebServer's waits are per read and
  restart with each byte, so a deliberately slow client on JP's own hotspot could hold the loop
  longer; companion does not write its own HTTP parser for this. Only JP's devices reach the port
  (hotspot or home WiFi, never forwarded). Measured in test 6. A truncated firmware is still
  rejected: the image carries a SHA-256 that the core checks at `Update.end()` (the page's MD5 is
  not used, item 19).
- **Restart path:** queue `OTA_END result=...` first, close and stop the listener (no more requests
  serviced while Restarting), show the result about 1.5 s, `diagnosticsClose()` (bounded, its result
  logged on serial), `ESP.restart()`.

### 3.5 Listener and port 80 handoff with the log download

**One level-based rule** decides whether the OTA server should listen, evaluated in `otaLoop()` (Neon
idea 2):

```text
listen = otaActive()                      // Armed, Receiving, Restarting: stays open
         || (secrets set && USB power present && WiFi connected && !logRetrievalActive()
             && !sleepOrShutdownPending)
```

v4 wrote "state is Off or Listening", which would have closed port 80 between `/ota/start` and the
upload POST (Codex R1). In a session, a USB loss or WiFi loss is a session failure handled by 3.3 and
3.4 (restart), never a silent close. Restarting closes the listener itself (3.4).

- `otaInit()` registers all routes once and calls `enableDelay(false)` (the WebServer otherwise adds
  `delay(1)` to every idle `handleClient()`, on top of the loop's own).
- **Opening:** `begin()`, then confirm the bind through a three-line `WebServer` subclass exposing the
  underlying `NetworkServer`'s listening state (`begin()` returns `void` and a failed bind leaves the
  object silently closed). Failure: close, log, retry every 5 s. The IP is shown only once the bind
  is confirmed (3.9).
- **Closing:** stop the accepted client first (`WebServer::stop()` only closes the listener), then
  `stop()`.
- **OTA to log download:** log retrieval entry first runs all its refusal checks (new reason
  `ota_busy` while `otaActive()`), then, on the main task, closes the OTA listener and client
  **before** `diaghttp::start()` wakes the worker. If the start fails synchronously, retrieval
  returns to Off and the rule reopens the listener.
- **Log download to OTA:** `logRetrievalActive()` stays true through Starting, Running and Stopping,
  and becomes false only after the worker reports `httpd_stop()` done. Only then does the rule
  reopen the listener; a failed stop keeps retrieval in its stuck state, and OTA stays closed. The
  bind check above covers a port still held.
- companion_large restarts after its log download instead; companion keeps its retrieval without a
  restart and uses this checked reopen.

### 3.6 Stopping the producers before an update

At `/ota/start`, after Armed is latched (so nothing restarts in between):

- **Live:** `videoStreamStop()`.
- **Stills:** a new `imageFetcherCancel()` (main task) that closes the still transport and clears the
  queued request, the motion trigger and the display/handover state. Today the cleanup is private
  (`cleanupImageRequest()`), with no public cancel.
- **MQTT:** `netShutdown()`, then a **bounded wait for the worker to report released** before
  `Update.begin()`; the call itself only requests the stop. **Released (v5 D)** = not busy, no lease,
  not connected, and phase Idle **or** Stopped: a worker that never started or sits idle stays in
  Idle and never reaches Stopped. A faulted worker refuses the start up front (3.2). The wait is
  **18 s**, longer than the 15 s TLS handshake allowance (`TLS_MS`), with the main tick and LVGL
  serviced and "Preparing update" on screen. Timeout: Restarting. DNS slots are static and their
  late callbacks touch no heap the update needs.
- **Gated on `otaActive()`** (refuse or skip): `requestLatestImage()`, Back, `videoStreamStart()`,
  queued image work, MQTT lease grants and main-task RX dispatch, `configureMqttFromJoinedWifi()`,
  `netCheckMqtt()`, the late WiFi retry in `loop()`, `updateConnectionStatusUI()`,
  `screenMemoryUpdate()` (no NVS write), browser and USB log retrieval (`diagnosticsUsbCommand()`),
  sleep and shutdown (both `allowSleep` branches, including `TEST_POWER`), and new calibration
  starts. `goToDeepSleep()` and `goToShutdown()` may run during `setup()` before `otaInit()`, so the
  OTA module's stop is a safe no-op then. OTA service is never placed in `runBackgroundTick()`, which
  setup's WiFi loops also call.

### 3.7 Memory

The internal heap is the tight resource. The measured Live trough with MQTT is 24,564 bytes largest
block, only 4,084 above the 20,480 gate (section 2).

- `printMemoryStats()` gains the internal largest free block
  (`heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)`) and the internal
  minimum.
- The `/` page is built in a fixed `char` buffer with `snprintf`, not concatenated `String`s.
- **Gate (test 9):** the minimum largest internal block **during** a remote Live feed stays at or
  above 20,480 bytes, measured three ways: listener off (reference), listener idle, and after opening
  `/` and `/update` in Safari plus one log download handoff. **Scored with the existing Live probe
  window** (`diagnostics_probes.cpp`), which records the trough with the same heap capabilities as
  the MQTT gate (v5 K), plus one run with Safari loading `/` **during** Live. Frame rate as before,
  no TLS failure.

### 3.8 Screen during an update

- `/ota/start` loads the dashboard (`ui_Screen1`) before the overlay, so Screen 2's unload handler
  restores the 90-degree rotation that Live and stills switch off. The overlay size comes from
  `lv_disp_get_hor_res()` and `lv_disp_get_ver_res()`.
- The overlay is a full-screen clickable layer on `lv_layer_top()` with a centered card, so taps
  behind it reach nothing. `lv_obj_move_foreground()` keeps it above the MQTT reconnect notice
  (v5 L). Refreshed with `lv_refr_now()` from the main task. First text: "Preparing update" (while
  the producers stop), then "Updating firmware" with the received size.

### 3.9 IP on screen, next to the battery voltage (JP, Q1)

The IP goes in the battery voltage label at the top of the dashboard, for example
`4.11V - 172.20.10.2`. **No SquareLine change.**

**The label** (`ui_Screen1.c` at the repository root, SquareLine-generated, read only):
`ui_labelBatteryVoltage`, Montserrat 20, width `LV_SIZE_CONTENT`, aligned `LV_ALIGN_CENTER` at x -20,
y -167, on the 448 x 368 rotated UI. Neighbours: the percent label ends at about x 145 with `100%`;
the motion icon (Montserrat 24 at runtime) starts at about x 402-406.

**Widths** (Codex, with LVGL's kerning and rounding): `4.11V` 46 px, `100%` 50 px,
`4.11V - 172.20.10.14` (longest hotspot address) 172 px, `4.11V - 192.168.xx.199` (longest home address, 14 characters) 195 px. The worst
possible dotted address with a wide voltage reaches about 231 px.

- **Re-anchored at x 160** (v3 said 180): after `ui_init()`,
  `lv_obj_align(ui_labelBatteryVoltage, LV_ALIGN_LEFT_MID, 160, -167)`. 15 px after the percent
  label; the worst case ends at about 391 px, before the motion icon. The voltage moves 20 px left of
  where it is today. A runtime style change in our code; `ui/` is not edited, and the screen is never
  recreated, so it persists.
- **One composer** writes the label from battery presence, voltage, IP and listener state:
  `4.11V - <IP>` while the listener is confirmed (3.5), `4.11V` otherwise, the IP alone without a
  battery. It runs on voltage changes (as today) and on IP or listener changes, outside
  `updateBatteryInfoUI()`'s early return (v5 L: the function name). **IP visible = update page available**; it is hidden during a
  calibration pause (3.10).
- Only on the dashboard. Bench check: test 14.

### 3.10 No OTA during an IMU calibration (JP, Q3)

The listener stays bound but is **not serviced** while a calibration is busy, and the IP is hidden.
"Busy" (v3's `calibGetState() != CALIB_IDLE` would have paused OTA forever after the first finished
or failed calibration):

- `calibrationBusy()`, already used by the log download (sampling gravity, sampling forward, or
  ready to compute), moved to `calibration.cpp`;
- **plus** the 1 s countdown timers started by the two calibration buttons. Gravity and forward each
  have their own timer and flag (`companion.ino`), so `calibrationCountdownPending()` tests both
  (v5 G).
- **Failed computation (v5 F):** `calibComputeRotation()` has four failure returns that left the
  state at "ready to compute", so "busy" stayed true forever (this also blocked the log download
  today). Each failure now sets `CALIB_ERROR`; the screen keeps "Computation Failed".

Evaluated after LVGL and `updateCalibration()` ran in the loop. Safari may time out while waiting;
JP reloads once the calibration is done (test 15). New calibration starts are refused while
`otaActive()`.

### 3.11 Rollback check (JP, 2026-12-06)

Core 3.3.11 builds the bootloader with app rollback enabled (section 2). After a successful update,
the new firmware boots in the "pending verify" state; **if any reset happens before it is marked
valid** (crash, watchdog, brownout, power cut), the bootloader returns to the previous firmware.

- companion overrides the weak `verifyRollbackLater()` to return `true`, so `initArduino()` no longer
  marks the image valid at once. **It must be declared `extern "C"`** (v5 A): the core defines it in
  a C file with no header, so a plain C++ definition gets a different symbol name, compiles and links
  silently, and rollback never happens. Test 2 checks the `OTA_VERIFY state=pending` line.
- **Local health only, never WiFi or MQTT** (both reviewers: a boot with the hotspot off must not undo
  a good update). The image is marked valid with `esp_ota_mark_app_valid_cancel_rollback()` once the
  loop has run for **60 s** after `setup()` with real health flags: `pmic.init()` and `gfx->begin()`
  results (today `initPMIC()` and `initDisplay()` only print them, v5 B) and `initIMU()` returned (it
  halts on failure). The mark's result is checked and logged. Unhealthy at 60 s: `OTA_VERIFY
  state=unhealthy`, restart, and the bootloader returns to the previous firmware.
- **Recovery guard for hangs (v5 B):** a hang does not reset the board, so the bootloader would never
  roll back. On a pending boot only, an `esp_timer` guard is armed first thing in `setup()`. It is
  pushed back 90 s by every `runBackgroundTick()` and every `loop()` turn, so a freeze anywhere
  (setup or loop) restarts the board within 90 s; an absolute cap of **15 minutes** from boot covers a
  firmware that keeps ticking but never reaches a healthy loop (the slowest normal setup on USB with
  no hotspot and no MQTT is about 9 minutes). The guard's callback only calls `esp_restart()`. It is
  deleted when the image is marked valid. The normal path confirms at setup end + 60 s, with or
  without the hotspot.
- **No new update while the running image is still pending** (the first 60 s after an update):
  `/ota/start` refuses with "firmware not confirmed yet, retry in a minute". Otherwise a second update
  would write over the only confirmed firmware.
- Only images in `ESP_OTA_IMG_PENDING_VERIFY` are affected; a USB upload is not, and later boots of a
  confirmed image are not.
- Boot log and SD log: `OTA_VERIFY state=pending|valid|unhealthy|rolled_back`, and the `/` page shows
  "rolled back from <slot>". **History (v5 I):** `esp_ota_get_last_invalid_partition()` checks the
  whole image (over 100 ms) and keeps answering on later boots, until the next update or USB flash.
  It is read **once at boot**, cached, and reported as history ("last rollback: from app1"). A
  rollback is reported as new only on the first boot after an update that did not come up: a
  successful commit writes the expected slot to NVS (namespace `"ota"`), and the next boot compares
  it with the running slot, then clears it. (`esp_ota_get_boot_partition()` cannot tell: after a
  rollback it skips the aborted entry and names the running slot.)
- **First-OTA fallback test (v5 B, Codex R7):** after a USB flash, `app0` may never have been marked
  in `otadata`. Test 16 runs once from a fresh USB-flashed baseline on the bench before rollback is
  relied on in the car.
- Consequence for JP: in the car, a power cut **in the first minute** after an update brings back the
  old firmware; the status page says so, and the update can be sent again.

### 3.12 ElegantOTA 4.0.0 (later step, JP)

Once companion's OTA is accepted on 3.1.7, a separate step tries **4.0.0**. From both reviews:

- 4.0.0 fixes the MD5 order (check that its page computes the MD5 of the file bytes, unlike 3.1.7,
  item 19, before using it), but its synchronous upload still writes data after a refused start, so
  companion keeps its own routes (3.2), and 4.0.0 only serves the page.
- Its new `/ota/metadata` route has no login, exposes chip and firmware details, and computes the
  sketch size by reading the whole image on each request: companion overrides it (with the login, or
  a cached answer) before `ElegantOTA.begin()`.
- Profile change, Codex and Neon code review, tests 1-4, 6 and 13 again. If anything is worse, stay on
  3.1.7.

### 3.13 Secrets, build tag, builds

- `secrets_private.h`: `OTA_USERNAME`, `OTA_PASSWORD` (JP enters the values). OTA stays off, with a
  serial message, while either is empty or still the template placeholder (an empty one would
  silently disable ElegantOTA's login). Never printed to serial or the SD log.
- Build tag: `FW_VERSION` plus `__DATE__ __TIME__`, in the boot log, the SD log and the `/` page with
  the running slot. `DIAG_BUILD_TAG` stays the SD log format tag (it is `"stage3-context"`, not a
  firmware version).
- `/` page: build tag, CAR or HOME build, running slot, USB power, rollback state, link to `/update`.
  Nothing else (no SSIDs, servers or credentials). `Cache-Control: no-store` and `Connection: close`,
  so a stale page cannot pass the after-restart check.
- `sketch.yaml` (gitignored): `ElegantOTA (3.1.7)` added to the profile. AGENTS.md notes it.
- HTTP Basic over plain HTTP, as in companion_large and home_panel: acceptable on JP's own hotspot
  and home WiFi, never forwarded through the Synology.
- Both builds (CAR and HOME) get OTA. CAR: Safari on the iPhone hosting the hotspot. HOME: also the
  PC browser on the home WiFi.

## 4. Steps

1. ~~JP's OK, Codex and Neon design review~~ (done, section 9). ~~Second look by Codex and Neon on
   v4~~ (done, section 10).
2. **Branch** `feature/wifi-ota`.
3. **Code:** `src/ota/`, hooks in `companion.ino`, `imageFetcherCancel()`, MQTT release check,
   gates (3.6), shared `calibrationBusy()` and countdown flags, calibration failure state, label
   composer, memory log, rollback hook and recovery guard, build tag. JP adds `OTA_USERNAME` and
   `OTA_PASSWORD` to `secrets_private.h` (Claude does not open it). ElegantOTA pinned at 3.1.7. Build
   CAR and HOME. Codex and Neon code review, JP decides.
4. **Bench tests by JP** (section 5) on the bench module, first by USB, then only by OTA.
5. **Car:** JP flashes the car board once by USB with this firmware, then the next update by OTA from
   the iPhone.
6. Merge to `main`, update AGENTS.md (OTA procedure, `otadata` finding) and the field journal.
7. **Later:** ElegantOTA 4.0.0 trial (3.12); companion_large's same latent issues (raw POST crash,
   MD5 order, filesystem mode), for JP to decide there.

## 5. Tests (JP)

| # | Test | Expected |
|---|------|----------|
| 1 | Phone gate: bench board on the iPhone hotspot, Safari on that iPhone opens `/` then `/update` | Build tag, build type, slot shown; login asked |
| 2 | OTA from the iPhone; wait for `OTA_VERIFY valid` (60 s), then a second OTA | Overlay, restart, new build tag; `OTA_VERIFY state=pending` at boot then `valid` after 60 s; slots alternate `app0`/`app1`. A second OTA inside the first 60 s is refused ("firmware not confirmed yet") |
| 3 | Invalid file (random bytes named `.bin`) | Refused at the first block with the real reason (magic byte), restart on the same firmware |
| 4 | a) start then Safari closed before the upload; b) Safari closed mid-file; c) deadline with a temporary short value | a) deadline restart; b) restart within seconds; c) clean restart, SD log closed; same firmware and slot each time |
| 5 | Safety timer with a temporary short value (bench build) | Restart from the timer (seen as an unclean SD close) |
| 6 | Wrong password at the page, at the start and at the upload; an MD5 mismatch; a raw (non-multipart) POST | Refused, board keeps running (MD5: failed update, restart, same firmware) |
| 7 | OTA started during a live feed, during a still, and during an MQTT reconnect | Producers stop, dashboard shown upright, update succeeds |
| 8 | Log download then OTA, three times in a row; once with a failed log server start | Port 80 handed over both ways; IP hidden while the log download runs |
| 9 | Remote live feed: listener off, idle, and after Safari plus one log download | Minimum largest internal block during Live at or above 20,480 bytes in all three (3.7); frame rate as before |
| 10 | HOME build: OTA from the PC browser on the home WiFi | OK |
| 11 | USB upload after an OTA that ended on `app1` | The USB firmware boots (otadata rewritten, section 2) |
| 12 | Boot on USB; then unplug and replug USB | Listener open at boot; closed on battery (page unreachable, IP hidden), open again on USB |
| 13 | Unplug USB in the middle of an upload (charged battery) | "USB power lost, update cancelled", restart on the same firmware and slot |
| 14 | Dashboard top row on USB power: hotspot address, and HOME build at home; motion icon visible; WiFi reconnect at a steady voltage | `4.11V - <IP>` fits between the percent and the motion icon and follows the reconnect; plain voltage on battery |
| 15 | Calibration: open `/update` during sampling, during the 1 s countdown, and after a success and a failure | Waits (or reload needed) while busy; loads normally afterwards |
| 16 | Rollback, from a fresh USB-flashed baseline: bench build that crashes 10 s after boot, sent by OTA | Old firmware back after the crash, "rolled back" on `/` and in the logs; next normal boot shows it as history only |
| 17 | Power cut within the first minute after an OTA | Old firmware boots (expected consequence, 3.11) |
| 18 | Hang: bench build that freezes in `setup()` (temporary test flag), sent by OTA | Recovery guard restarts within 90 s, old firmware back |
| 19 | OTA start while a USB log export runs; while MQTT is offline (hotspot without internet) | Export: refused. MQTT offline: update succeeds (idle worker counts as released) |

## 6. Open questions for JP

None.

## 7. Decisions (JP)

| # | Decision |
|---|----------|
| D1 | No UI button: open the board's URL in Safari (2026-12-06) |
| D2 | **Firmware update only on USB power**, never on battery (2026-12-06, 3.3) |
| D3 | IP shown next to the battery voltage on the dashboard: `4.11V - <IP>` (2026-12-06, 3.9) |
| D4 | Port 80, handed over to the log download while it runs (2026-12-06, 3.5) |
| D5 | No OTA during an IMU calibration (2026-12-06, 3.10) |
| D6 | Branch `feature/wifi-ota` (2026-12-06) |
| D7 | ElegantOTA 3.1.7 for the first tests, then a trial of 4.0.0 (2026-12-06, 3.12) |
| D8 | OTA is built on core 3.3.11 (current profile). The move to core 3.3.12 or newer is a separate later step (2026-12-06, section 8) |
| D9 | Review findings: all of Claude's recommendations accepted (2026-12-06, section 9) |
| D10 | Rollback check in this step, local health only (2026-12-06, 3.11) |
| D11 | Second look on v4 by Codex and Neon through T3 Code child threads (2026-12-06) |
| D12 | Second-look findings A-L accepted (2026-12-06, section 10) |
| D13 | M: no custom HTTP parser; slow-client limit documented, admitted parse failure is terminal (2026-12-06, 3.2, 3.4) |
| D14 | No third design review; the code review checks the v5 details (2026-12-06) |

## 8. Not in this step

- **Core 3.3.12 or newer** (JP, 2026-12-06: later, after OTA). companion cannot simply switch: core
  3.3.12+ includes Espressif's `esp_new_jpeg` with the same function names as the ESP32_JPEG library,
  and Live crashes with both linked (AGENTS.md). The move needs `decodeFrame()` ported to the core
  decoder first, as home_panel did (commit `a0266c8` there). Its own plan, reviews and Live tests;
  once OTA works, that firmware can itself be installed over WiFi.
- A firmware that boots, passes the 60 s health check and then cannot reach WiFi still needs USB (the
  rollback check deliberately ignores WiFi, 3.11).
- mDNS name (`companion.local`): not needed with the IP on screen.

## 9. Design review answers (v3, 2026-12-06)

Reviews: `docs/wifi_ota_review_codex.md` (Codex, GPT-6.2 sol, high) and `docs/wifi_ota_review_Neon.md`
(Neon, Gemini 4 Neon, high). Each finding was checked by Claude against the companion code, ElegantOTA
3.1.7 and 4.0.0, core 3.3.11 and LVGL. JP accepted every recommendation (D9).

| # | Finding | Who | Checked | Decision |
|---|---------|-----|---------|----------|
| 1 | ElegantOTA's `/ota/start` cannot refuse, clears the MD5 before `Update.begin()`, and strands the board in filesystem mode | Codex F1, Neon F1 | Confirmed (ElegantOTA 3.1.7 line 64, Updater `begin()` clears `_target_md5`) | Own `/ota/start` (3.2) |
| 2 | A raw POST to `/ota/upload` dereferences a null upload; a 0-byte upload reaches `Update.end()` with a null buffer | Neon F2 | Raw POST confirmed (`RequestHandlersImpl.h` `raw()` calls the upload function, `WebServer.h:180`); 0-byte plausible | Refuse non-multipart and empty uploads (3.2) |
| 3 | Commit at `UPLOAD_FILE_END` happens before the request is parsed; an aborted upload never reaches the completion handler | Codex F2, Neon F8 | Confirmed (`Parsing.cpp` file end then trailer read; abort returns false, no handler) | Commit in the completion handler; fail fast on abort (3.2) |
| 4 | USB power must be checked through the whole session; close the client on loss; unknown readings | Codex F3, Neon F3 | Confirmed | 3.3 |
| 5 | Port 80 handoff races the asynchronous log server stop; `stop()` keeps the client; silent bind failure; routes registered on every start | Codex F4, Neon F4 | Confirmed (`WebServer::close()`, `NetworkServer::begin()` returns void, retrieval Stopping) | Level-based listener, routes once, bind check (3.5) |
| 6 | A rising-edge VBUS start never fires on a USB boot | Neon F9 | Confirmed (`initBattery()` sets `vbusPresent` first) | Level-based rule (3.5) |
| 7 | `calibGetState() != CALIB_IDLE` pauses forever after a calibration; the 1 s countdown is missed | Codex F6, Neon F5 | Confirmed (`CALIB_DONE`/`CALIB_ERROR` persist) | `calibrationBusy()` plus countdown flag (3.10) |
| 8 | OTA during Live leaves the display in portrait; overlay drawn sideways | Neon F6 | Confirmed (`videoStreamStop()` does not restore rotation) | Load the dashboard first (3.8) |
| 9 | No public still cancel; MQTT release not acknowledged; many paths not gated; touches behind the overlay | Codex F5, Neon F7 | Confirmed | 3.6, 3.8 |
| 10 | Memory gate misses the Live trough; `[MEM]` lacks the largest block | Codex Q5, Neon F10 | Confirmed (4,084-byte margin, `printMemoryStats()`) | 3.7 |
| 11 | Safety restart can lose the SD log end and must not print; clean 3-minute deadline inside the upload | Codex F7, Neon F8 | Confirmed (`diagnosticsClose()` bounded) | 3.4 |
| 12 | Worst-case label touches the motion icon; label must refresh on IP changes | Codex F8, Neon F11 | Confirmed | x 160, one composer (3.9) |
| 13 | `enableDelay(false)`, empty passwords, minimal non-cached status page | Neon F9, F12; Codex Q9 | Confirmed | 3.5, 3.13 |
| 14 | Reuse `DIAG_BUILD_TAG` as the firmware version | Neon F12 | It is the SD log format tag | Not taken: `FW_VERSION`, also logged (3.13) |
| — | `otadata` trap | Neon F12 (plan section 2 was wrong) | Confirmed (`flasher.py` `_ALWAYS_FLASH`) | Section 2 corrected, test 11 kept |
| — | Rollback | Both: unverified or off | Claude found it enabled in core 3.3.11's ESP32-S3 `sdkconfig.h` | Rollback check (3.11, D10) |

## 10. Second look answers (v4, 2026-12-06)

Reviews: `docs/wifi_ota_review2_codex.md` (Codex, GPT-6.2 sol, high) and `docs/wifi_ota_review2_Neon.md`
(Neon, Gemini 4 Neon, high), both run as T3 Code child threads. Verdicts: Codex "revise before
coding", Neon "one quick revision, then ready". Each finding was checked by Claude in the code and
core 3.3.11. JP accepted A-L and the partial answer to M (D12, D13).

| # | Finding | Who | Checked | Decision |
|---|---------|-----|---------|----------|
| A | `verifyRollbackLater()` must be `extern "C"`, or rollback is silently off | Neon R1 | No header declares it (`esp32-hal-misc.c`) | 3.11 |
| B | A hang never resets, so no rollback; real health flags; mark result; first-OTA fallback test | Codex R7, Neon R6 | Confirmed (`initPMIC()`, `initDisplay()` return nothing) | Recovery guard, flags, test 16 and 18 (3.11) |
| C | Listener rule closed port 80 between start and upload | Codex R1 | Confirmed (v4 "Off or Listening") | 3.5 |
| D | Idle or never-started MQTT worker never reaches Stopped; TLS can hold 15 s | Codex R5, Neon R3 | Confirmed (`net_worker.cpp` sets Stopped only at operation end, `TLS_MS` 15 s) | Released predicate, 18 s, faulted refusal (3.6) |
| E | Content-Type not collected; error lost at abort; second file part | Neon R5, Codex R2/R3 | Confirmed (`collectHeaders` not used; `Update.abort()` sets Aborted) | `hasUpload()`, error saved first, second part terminal (3.2) |
| F | Failed rotation computation leaves calibration busy forever | Neon R2 | Confirmed (4 failure returns without a state change) | `CALIB_ERROR` (3.10) |
| G | Two countdown timers | Codex R9 | Confirmed (`companion.ino` gravity and forward handlers) | 3.10 |
| H | Refuse while a USB log export is reserved | Codex R6, Neon R6 | Confirmed (`diagnosticsUsbBusy()`) | 3.2 |
| I | Rollback history persists and is slow to read | Codex R8, Neon R4 | Consistent with ESP-IDF | Read once at boot, NVS expected slot (3.11) |
| J | Safety timer start must be checked; state the VBUS limit at commit | Codex R4 | Confirmed (`esp_timer_start_once` result unused in v4) | 3.2, 3.3 |
| K | Score test 9 with the Live probe window, plus Safari during Live | Codex R10 | Probe exists | 3.7 |
| L | Test 2 timing, reply before close, overlay on top, function name | Neon R6 | Confirmed | 3.2, 3.8, 3.9, test 2 |
| M | Slow client before login; parser exits not verified | Codex R2/R3 | Confirmed in the core | Partial: no custom parser, documented limit, admitted parse failure terminal (3.2, 3.4) |

## 11. Code review answers (v6, 2026-12-06)

Reviews: `docs/wifi_ota_code_review_codex.md` (Codex, GPT-6.2 sol, high, 12 findings) and
`docs/wifi_ota_code_review_Neon.md` (Neon, Gemini 4 Neon, high, 8 findings), run as T3 Code child
threads. Both: revise before flashing, design sound. Claude checked each finding in the code and
core 3.3.11. JP accepted all items (C = Codex, N = Neon).

| # | Finding | Who | Change |
|---|---------|-----|--------|
| 1 | Pending image deleted the expected-slot key on its own first boot, so a later rollback was not reported | C F4, N F1 | Key kept while pending and matching; cleared on confirmation or by the image that booted instead; rollback reported only with a bootloader invalid entry; NVS errors logged (3.11) |
| 2 | No fresh VBUS after the MQTT wait or at file admission | C F1, N F2 | Both added (3.3) |
| 3 | 1-15 byte file underflows `Updater.cpp` | C F2, N F4 | Files under 4 KB refused (`file_too_small`) |
| 4 | Default `U_AES_DECRYPT_AUTO` turns a bad magic byte into "Decryption error" | N F3 | `setCryptMode(U_AES_DECRYPT_NONE)` after `begin()` |
| 5 | Core multipart parser can loop forever on a dropped client; nothing recovers it outside a session | C F3 | A second 240 s one-shot (`ota_parse`) runs around each `handleClient()` while Listening |
| 6 | Recovery guard armed late; cap could stretch to 16.5 min | C F5 | `otaVerifyArmGuard()` first in `setup()`; every renewal clamped to the 15-minute cap |
| 7 | Battery sleep or shutdown during the 60 s check discards a healthy image | C F6 | Inactivity sleep, shutdown and the battery WiFi-failure shutdown wait while `otaVerifyPending()` |
| 8 | WiFi loss in Armed waited the full 3 minutes | C F7 | `wifi_lost` session failure |
| 9 | Live heap probe used `MALLOC_CAP_INTERNAL` alone | C F8 | Same mask as the MQTT gate (`INTERNAL | 8BIT`) |
| 10 | Build date and time from two translation units | C F10 | `FW_BUILD` expanded only in `companion.ino`, passed in `OtaConfig`; `OTA_BUILD` SD event logged even when OTA is disabled |
| 11 | Missing `mode` accepted | C F11 | `mode=fr` required |
| 12 | `String` per IP refresh; 0.0.0.0 shown | N F5 | Octets formatted into the buffer; zero hides the IP |
| 13 | 5 s bind throttle after a clean close | N F6 | Throttled only after a failed bind |
| 14 | Loop stack margin unknown | N F7 | `stack_min` (bytes, since boot) in `OTA_END`; measured in tests 2 and 7 |
| 15 | Small items | N, C | MD5 refusal logged, serial flushed before the unhealthy restart, duplicate `Connection: close` removed, dead `prevUiVoltage` removed, `closeListener()` only when Listening |
| 16 | Safari shows a generic "upload failed" on a start refusal; the bundled page also offers the filesystem choice | C F9 | **Documented limit.** The reason is in the serial and SD logs (`OTA_REFUSED`); the status page `/` shows "Firmware state: pending" during the first minute. Revisit with the ElegantOTA 4.0.0 trial (3.12) |
| 17 | Credential check rejected any value containing "your" or "change" | C F12, N F8 | Rejected only when empty, starting with "your" or "change", or containing `<` or `>` |
| 18 | Label width not checked against LVGL 8.4 (the prompt named the 9.6 folder) | C | Bench check: "4.11V - IP" must fit beside the icons (test 1) |
| 19 | **Found on the bench, 2026-12-07** (first iPhone update): every update failed "MD5 Check Failed" after all 2,349,072 bytes arrived. ElegantOTA 3.1.7's page passes an `ArrayBuffer` to the `md5` package, which hashes the same bytes for any file (`441018525208457705bf09a8ee3c1093` for both the firmware and "hello world", reproduced with the page's own code in Node). companion_large never saw it: 3.1.7 calls `setMD5()` before `begin()`, which clears it | Bench | The `hash` parameter is ignored. Integrity is still checked by `esp_ota_set_boot_partition()` at `Update.end()` (image checksum and SHA-256). The failed attempt itself showed the failure path works: overlay, SD log closed, restart on the old firmware, loop stack minimum 4,072 bytes free |

## 12. Bench results (2026-12-07)

Bench module on USB (COM4), iPhone hotspot, Safari on the iPhone. Serial watched by Claude; the SD
log downloaded over USB with `tools/usb_log_get.ps1` (`log get current`, size and CRC-32 checked).

| Test | Result |
|------|--------|
| 1, 14 | **Pass.** USB flash, IP on the dashboard label, "4.11V - IP" fits (JP) |
| 2 (first part) | **Pass** after item 19: app0 to app1, `pending`, then `valid` after 60 s; loop stack minimum 4,216 bytes free, largest internal block about 39 KB during the session |
| 16 | **Pass.** Fresh USB flash of `2026.12-ota1 Dec 7 2026 13:10:09` (boot 183, app0, `last_invalid=none`). OTA of the `-DOTA_TEST_CRASH=1` build `2026.12-ota1-TEST16-crash` (2,348,784 bytes, stack minimum 3,992). Boot 184: app1 `pending`, guard armed, `abort()` 10 s after setup. Boot 185 (`reset=panic`, about 21 s later): app0 `valid`, `last_invalid=app1`, `OTA_VERIFY state=rolled_back slot=app0 from=app1`; `/` showed "Last rollback: from app1 (this boot)". After a power cycle: `rolled_back_now=0`, `/` shows "from app1" without "(this boot)". The never-confirmed USB slot works as the fallback (Codex's first-OTA question) |
| 18 | **Pass.** OTA of the `-DOTA_TEST_HANG=1` build `2026.12-ota1-TEST18-hang` (1,653,632 bytes: the linker drops everything after the endless loop in `setup()`; stack minimum 3,992). App1 booted `pending`, guard armed, then froze. The guard restarted the board (`rst:0xc RTC_SW_CPU_RST`, SD `reset=software`) about 91 s after the update restart (SD `SESSION_END` 15:25:48.3, next `BOOT` 15:27:19.5). App0 came back with `last_invalid=app1 rolled_back_now=1`, `OTA_VERIFY state=rolled_back slot=app0 from=app1`, and "Last rollback: from app1 (this boot)" on `/`. The frozen boot wrote nothing to the SD log (it hung before the logger starts; boot number 189 was used but has no records). **During the hang the screen keeps showing "Update complete, restarting..."**: the display is not set up again before the freeze, so the panel holds the last image for up to 90 s. Expected, not a fault |
| 8 | **Pass** (shortened with JP: handovers repeated within one boot instead of three full rounds; the failed log server start case not run, it needs a special build). Boot 190: two log downloads from the iPhone (archive 2 MB + `current.log`, then `current.log`), each `OTA_LISTEN closed reason=log_download` on entry and `OTA_LISTEN result=open` 20-60 ms after the exit; then an OTA to app1. Boot 191: one more download, then an OTA back to app0 (so test 2's second OTA passed too). All transfers CRC ok. Internal free memory back to about 98 KB after each download (no leak); largest block during transfers 42,996 (40,948 on boot 191); internal minimum 69,792 during a download. The IP label could not be watched (the download screen covers screen 1); the closed/open listener events show it was hidden |
| 3 | **Pass** (2026-12-09). 64 KB of random bytes named `.bin` (first byte not 0xE9). Start and upload accepted, then refused on the first block: `session failed: write_failed / Wrong Magic Byte` after 2,872 bytes, SD log closed, restart on the same firmware and slot (app1, `valid`, no rollback). Safari showed "upload failed" |
| 2 (refusal) | **Pass** (2026-12-09, by accident). A file sent 49 s after an update restart, 11 s before `OTA_VERIFY state=valid`, was refused at the start: `OTA_REFUSED stage=start reason="Firmware not confirmed yet, retry in a minute"` (SD log only; serial shows nothing for a start refusal) |
| 6 | **Pass** (2026-12-09), with two parts not run. Wrong password on the `/update` page from Safari (JP): refused. From the PC on the hotspot with `curl`: `/ota/start` with a wrong login 401; a multipart POST to `/ota/upload` with a wrong login and no session 401; a raw (non-multipart) POST 400 "Not a file upload" (SD: `OTA_REFUSED stage=upload reason=no_session`, then `reason=not_multipart`); `/` still 200 and no restart on serial. Not run: a wrong login at the upload inside a real session (needs the real login for the start; same `authenticate()` call as the session-less case). The MD5 mismatch case is dropped: the hash is ignored since item 19 |
| 12 | **Pass** (2026-12-09). USB unplugged with a charged battery: `OTA_LISTEN result=closed reason=usb_power` at the same moment as `POWER_USB present=0`; IP gone from the label and the page unreachable from Safari (JP). Replugged 14 s later: `OTA_LISTEN result=open` with `POWER_USB present=1`, IP back and the page loads again. The serial watch was stopped first (the port vanishes on unplug and reopening it can restart the board); checked with the SD log |
| 11 | **Pass** (2026-12-09). Board running from app1 after the test 3 OTAs; USB upload by Claude (`arduino-cli upload`, same 13:10:09 build). The upload wrote `boot_app0.bin` at 0xE000 (`otadata`) and only verified app0 (unchanged). The board booted app0: `/` shows "Running slot: app0, Firmware state: valid, Last rollback: none". Confirms section 2: core 3.3.11 USB uploads rewrite `otadata` |
| 13 | **Pass** (2026-12-09). Normal build sent from Safari, USB unplugged by JP during the upload (charged battery). `OTA_END result=usb_power_lost bytes=528448 stack_min=4024`; screen "USB power lost / Update cancelled / Restarting..." (JP); `SESSION_END` 1.7 s later, then a software restart on battery. Boot 201: same build, app0, `valid`, no rollback; USB replugged 3 s after the boot and the listener opened. (Boot 202 is the restart from opening COM4 for the log download.) |
| 4 | **Pass** a and b (2026-12-09), c not run. Requests sent by Claude with `curl` from the PC on the hotspot (Safari always sends the start and the upload together; the OTA login came from JP through a private secret prompt, never shown). a) `/ota/start` with no upload: `OTA_END result=deadline bytes=0` exactly 180.0 s after the start, SD closed, restart on the same build and slot (app0, `valid`). b) start, then an upload cut by `curl --max-time` after 430 KB: `OTA_END result=upload_aborted bytes=429364` within 1 s of the cut, restart, same build and slot. c) (short deadline in a bench build) not run: a) already exercises the deadline at its real value |
| 19 | **Pass** (2026-12-09). Export: Claude started `log get 8` (2 MB archive) over USB serial and sent `/ota/start` with `curl` while it ran: 409 "USB log export in progress"; the export finished normally (CRC ok). MQTT offline: the serial bench command `off` pointed MQTT at an unreachable test broker (WiFi up, `tcp_setup_failed` every 15 s); JP sent the normal build from Safari: `OTA_END success`, app1 `pending`, then `valid`; MQTT back on the real broker after the restart. A first try with a full `curl` upload ended `upload_aborted` at 590 KB: the PC dropped off the hotspot (it was disconnected minutes later and the hotspot was no longer visible), so that try is void; the board handled it correctly (SD closed, restart, same slot) |
| 5, 7, 10, 15, 17 | **Skipped by JP's decision** (2026-12-09). 5: the 4-minute safety timer is a last resort for a parser stuck inside `handleClient()` and needs a special build; the 3-minute deadline it backs up passed in test 4a. 7: JP does not start an update during a live feed or a still; `stopProducers()` stops both at the start and the loop is blocked during the upload; MQTT down was covered by test 19. 10: no OTA on the HOME build (JP); the HOME build must still compile. 15: JP avoids updates during a calibration; `startRefusal()` refuses them. 17: same mechanism as test 16 (an unconfirmed image followed by a reset rolls back) |
| 9 | **Gate not met, but not caused by OTA** (2026-12-09, same-session A/B with `main` 9127ca1, no OTA, flashed by USB; Live probe `largest_min` during 60 s remote feeds, gate 20,480). OTA build: listener idle 19,444; after an OTA restart 19,444; after Safari plus a log download 15,348. `main`: 19,444 and 21,492; after a log download 17,396. Same 2.7-2.8 fps (frames 19-20 KB, 104-112 KB/s) and no TLS failure in either build. Static RAM +960 bytes with OTA; free heap after a feed about 2.5-4.5 KB lower (51.7-53.7 KB against 55.6-56.3 KB); the largest block is unchanged. So the 20,480 margin was already gone before OTA under today's conditions (the 24,564 reference is from September, older builds and smaller frames), and a log download lowers it further in both builds for about 2 minutes (closed connections in TIME_WAIT; a feed started 3 minutes after a download measured the same 19,444 as without one, `docs/live_heap_after_log_download.md`). Below the gate, a new TLS connection during Live (an MQTT reconnect) could fail until the feed ends; the feed itself keeps its open connection. Recorded as a separate issue, outside OTA. Also seen: JP started an update during a feed (Live 3): the start stopped the feed and the update succeeded, the design behaviour (`stopProducers()`); loop stack minimum 2,756 bytes free, the lowest measured (others 3,992-4,216; 8 KB loop stack) |

Test builds: `OTA_TEST_CRASH` (test 16) and `OTA_TEST_HANG` (test 18) default to 0 in
`ota_update.h` and are set only with
`--build-property "compiler.cpp.extra_flags=-DOTA_TEST_CRASH=1"` (or `-DOTA_TEST_HANG=1`). Each
renames `FW_VERSION` (`-TEST16-crash`, `-TEST18-hang`) so a test build cannot pass for a normal one.

Note: the `compiled=` field of the SD `BOOT` line is the compile time of the logging file, not of the
firmware, and can be older; `OTA_BUILD` carries the real build.
