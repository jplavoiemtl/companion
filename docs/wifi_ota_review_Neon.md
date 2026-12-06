# companion WiFi OTA Plan Design Review

Reviewer: Neon
Model: gemini-4-neon-high
Reasoning effort: high

## Findings

### F1 — High: ElegantOTA 3.1.7 `/ota/start` cannot veto `Update.begin()`, wipes MD5 verification, and strands the board on `mode=fs` or failed `Update.begin()`

- **Where:** Plan 3.2, 3.3, 3.4; `ElegantOTA.cpp` (3.1.7) lines 131–219; `libraries/Update/src/Updater.cpp:195–198, 242–248, 785–790`; `tools/partitions/app3M_fat9M_16MB.csv:6`.
- **Confidence:** **confirmed** by reading code.
- **What is wrong:** Leaving `/ota/start` to ElegantOTA 3.1.7 creates three separate defects on core 3.3.11:
  1. **MD5 verification is silently disabled in 3.1.7.** `ElegantOTA.cpp:154` calls `Update.setMD5(hash.c_str())` *before* calling `Update.begin(...)` at lines 185–194. Inside `Update.begin()`, `Updater.cpp:197` calls `_reset()`, which unconditionally executes `_target_md5 = emptyString` (`Updater.cpp:245`). Every upload therefore skips the MD5 check completely (ElegantOTA 4.0.0 explicitly fixed this ordering at its lines 236–243).
  2. **`onStart` cannot refuse an update.** `preUpdateCallback` (`ElegantOTA.cpp:166`) returns `void` and runs before `Update.begin()`. Plan 3.4 states *"It [the safety timer] is created at boot and checked; without it, OTA is refused"*, and a late `/ota/start` arriving while already in `Updating` or `Restarting`, or after USB drops before `updatePowerStatus()` notices, cannot be refused from `onStart`.
  3. **Filesystem mode (`mode=fs`) or any `Update.begin()` failure strands the board for 3 minutes.** `app3M_fat9M_16MB.csv` defines `ffat` (`data, fat`), with no SPIFFS partition. If JP accidentally taps "Filesystem" in the ElegantOTA web UI, `/ota/start?mode=fs` runs `onStart` first — stopping media, calling terminal `netShutdown()`, displaying the overlay, and entering `Updating` — and only then calls `Update.begin(UPDATE_SIZE_UNKNOWN, U_SPIFFS)` (`ElegantOTA.cpp:181`), which fails with `UPDATE_ERROR_NO_PARTITION` and returns HTTP 400. The browser never posts `/ota/upload`, leaving the board stuck on the overlay with MQTT permanently dead until the 3-minute deadline restarts it.
- **Concrete failure scenario on the device:** On the iPhone in the car, JP selects Filesystem by mistake (or a corrupted/truncated upload passes a bad MD5 that should have been rejected). In the `mode=fs` case, the screen locks on "Updating firmware" for 3 minutes with MQTT dead before rebooting; in the corrupted-MD5 case, core 3.3.11 never verifies the browser-supplied MD5 hash because `Update.begin()` erased `_target_md5`.
- **Fix:** Register companion's own `/ota/start` handler before `ElegantOTA.begin()` (alongside `/ota/upload`): check HTTP Basic auth, require `state == Listening`, reject `mode != "fr"` with HTTP 400 before touching MQTT or UI, verify the safety timer exists and re-read live VBUS under `i2c_mutex`, validate any non-empty MD5 as 32 hex chars, stop media and call `netShutdown()`, enter `Updating` + show overlay + arm the 4-minute safety timer, call `Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)`, then call `Update.setMD5()` *after* `Update.begin()` succeeds. If `Update.begin()` or `Update.setMD5()` fails after `netShutdown()`, enter `Restarting` immediately instead of stranding the board.

### F2 — High: Non-multipart `POST /ota/upload` crashes via null `_currentUpload`, and a 0-byte upload crashes in `Update.end(true)` via null `_skipBuffer`

- **Where:** Plan 3.2; `libraries/WebServer/src/Parsing.cpp:186–194`; `libraries/WebServer/src/detail/RequestHandlersImpl.h:99–106, 124–129`; `libraries/WebServer/src/WebServer.h:179–181`; `libraries/Update/src/Updater.cpp:79, 636–653, 730, 766–782`.
- **Confidence:** **confirmed** by reading code.
- **What is wrong:**
  1. In core 3.3.11 `WebServer`, `server.on("/ota/upload", HTTP_POST, doneFn, uploadFn)` creates a `FunctionRequestHandler` whose `canRaw()` returns `true` (`RequestHandlersImpl.h:103`) and whose `raw()` invokes `_ufn` (`uploadFn`, line 128). When a client sends `POST /ota/upload` *without* `Content-Type: multipart/form-data` (for example `application/octet-stream` or empty body, even unauthenticated), `Parsing.cpp:186–194` allocates `_currentRaw` instead of `_currentUpload` (`_currentUpload` stays `nullptr`) and calls `raw()`. Calling `server.upload()` inside `uploadFn` executes `return *_currentUpload;` (`WebServer.h:180`), which is an immediate null-pointer dereference (`LoadProhibited` panic).
  2. If an admitted multipart upload sends 0 bytes of file data, `otaUploadDone()` calls `Update.end(true)` with `_progress == 0` and `_skipBuffer == nullptr`. `Updater.cpp:636–653` skips writing the header, then calls `_enablePartition()` (`Updater.cpp:79`), which passes `_skipBuffer` (`nullptr`) into `ESP.partitionWrite(...)` / flash write, causing a crash or corrupt partition header.
- **Concrete failure scenario on the device:** A stray `curl -X POST` or malformed browser retry to `/ota/upload` without multipart headers immediately panics the ESP32-S3, even without valid credentials. Uploading an empty 0-byte `.bin` file after `/ota/start` crashes inside `Update.end(true)`.
- **Fix:** Either register `/ota/upload` with a small custom `RequestHandler` subclass whose `canRaw()` returns `false`, or call `server.collectHeaders({"Content-Type"})` once at init and immediately bail out of `otaUploadData()` when `server.header("Content-Type")` does not start with `"multipart/"`. In `otaUploadDone()`, reject `otaBytes == 0` before calling `Update.end(true)` (abort and restart as a failed update).

### F3 — High: USB power loss during an upload does not stop `WebServer::_parseForm()` promptly, and USB loss between `/ota/start` and `/ota/upload` strands MQTT

- **Where:** Plan 3.3; `libraries/WebServer/src/Parsing.cpp:368–410, 513–554, 620–626`; `companion.ino:1503–1530`; `src/net/net_worker.cpp:376–420`.
- **Confidence:** **confirmed** by reading code.
- **What is wrong:**
  1. During a multipart upload, `WebServer::_parseForm()` loops reading every byte of the HTTP body (`Parsing.cpp:513–554`) and has no return value from `_uploadFn` to signal early termination. Calling `Update.abort()` alone inside the progress check leaves `_parseForm()` draining the rest of the 2.3 MB Safari upload (or blocking up to `HTTP_MAX_POST_WAIT` = 5 s on `_uploadReadByte()`, `Parsing.cpp:620–626`) before `handleClient()` returns. When the socket eventually closes or finishes, `_parseForm()` fires `UPLOAD_FILE_ABORTED` or `UPLOAD_FILE_END` -> `otaUploadDone()`, which can overwrite the `"USB power lost, update cancelled"` message and log `OTA_END result=failed` instead of `usb_power_lost`.
  2. Between `/ota/start` (which already called terminal `netShutdown()`) and the arrival of `/ota/upload`, `loop()` is still running `updatePowerStatus()` every 200 ms (`companion.ino:1503`). If USB is unplugged in that gap and the VBUS handler simply transitions `Listening/Updating -> Paused` (stopping the server without restarting), the board stays running on battery with MQTT permanently dead for the rest of the session because `netShutdown()` is one-way (`net_worker.cpp:376–420`).
- **Concrete failure scenario on the device:** JP unplugs the USB cable mid-upload (Test 13). Without closing the client socket, Safari keeps pushing megabytes over WiFi for several seconds while the board drains the body before aborting, and the final overlay/SD log records a generic failure instead of `usb_power_lost`. If USB drops right after `/ota/start`, stopping the server into `Paused` leaves the dashboard permanently offline until manual reset.
- **Fix:** When USB loss is detected inside `otaUploadData()`, latch an abort reason (`usb_power_lost`), call `Update.abort()`, and immediately call `otaServer.client().stop()` so `_uploadReadByte()` sees `!client.connected()` on the next byte and exits `_parseForm()` immediately. Never allow later callbacks (`UPLOAD_FILE_ABORTED` / `otaUploadDone()`) to overwrite a latched abort reason. In `Updating`, a VBUS drop in `updatePowerStatus()` must trigger the same `usb_power_lost` abort + `Restarting` transition, never `Paused`.

### F4 — High: Port 80 handoff races asynchronous `logRetrievalExit()`, `WebServer::stop()` leaks `_currentClient`, `NetworkServer::begin()` fails silently, and repeatable `start()` leaks routes

- **Where:** Plan 3.3, 3.5; `src/diagnostics/diagnostics_retrieval.cpp:60–89, 123–126`; `src/diagnostics/diagnostics_http.cpp:474–495, 502–532`; `libraries/WebServer/src/WebServer.cpp:329, 505–515`; `libraries/Network/src/NetworkServer.cpp:78–131, 163–175`.
- **Confidence:** **confirmed** by reading code.
- **What is wrong:** Four distinct lifecycle bugs appear when starting and stopping `WebServer` repeatedly on port 80 (unlike `companion_large`, which always reboots after log download and never stops/restarts `WebServer`):
  1. **Port 80 race on retrieval exit:** `logRetrievalExit()` (`diagnostics_retrieval.cpp:123–126`) is asynchronous — it sets `mode = Mode::Stopping`, notifies the `log_http_ctl` worker task, and returns immediately while `esp_http_server` still owns port 80. `httpd_stop()` runs on the worker task and only completes when `diaghttp::stopped()` becomes true (`diagnostics_http.cpp:493`) and `logRetrievalLoop()` transitions `mode` to `Mode::Off` (`diagnostics_retrieval.cpp:89`). Restarting the OTA `WebServer` inside `logRetrievalExit()` races `httpd_stop()` and fails with `EADDRINUSE`. Also, if `httpd_stop()` fails (`Phase::Failed`), `mode` remains `Stopping` and OTA must stay paused.
  2. **Silent `bind()` failure and FD leak in `NetworkServer::begin()`:** `NetworkServer::begin()` (`NetworkServer.cpp:78–131`) sets `SO_REUSEADDR`, binds, and listens, but returns `void` and never closes `sockfd` on `bind()`/`listen()` failure (`NetworkServer.cpp:121–126`). `WebServer::begin()` propagates no error. If `bind()` fails (for example due to a race), companion would still think OTA is `Listening` and display the IP on Screen 1, breaking the *"IP visible = update page available"* invariant.
  3. **`WebServer::stop()` does not close `_currentClient`:** `WebServer::close()` (`WebServer.cpp:505–515`) only calls `_server.close()` (closing the listening socket) and leaves `_currentClient` open. An idle Safari keep-alive socket survives port-80 handoff or battery pause, holding an lwIP socket slot.
  4. **Duplicate route allocation on restart:** Registering `server.on(...)` / `ElegantOTA.begin(...)` inside a repeatable `startOtaServer()` (as `companion_large` did in a one-shot init) allocates new `FunctionRequestHandler` nodes on the heap every USB plug/unplug or log-download cycle (`WebServer.cpp:329`), leaking heap permanently.
  5. **Early start failure in log retrieval:** If `diaghttp::start()` fails synchronously at `diagnostics_retrieval.cpp:70`, `mode` returns to `Off` without ever calling `logRetrievalExit()`. An edge-only callback from `logRetrievalExit()` would leave OTA permanently stopped.
- **Concrete failure scenario on the device:** JP exits log download (Test 8). If OTA restarts inside `logRetrievalExit()`, `NetworkServer::begin()` hits `EADDRINUSE` before `log_http_ctl` finishes `httpd_stop()`, leaks a socket FD, silently fails to listen, and displays the IP on Screen 1 while Safari gets "Connection refused" until reboot.
- **Fix:**
  - Register all routes (`/` status page, `/ota/start`, `/ota/upload`, `ElegantOTA.begin(...)`) **once** in `otaInit()`.
  - Before `otaServer.stop()`, explicitly call `otaServer.client().stop()` to release any accepted socket.
  - Drive server start/stop from a single **level-based** reconciler `otaSyncServer()` called from `otaLoop()` (and `otaInit()`): run `WebServer` if and only if `secretsValid && vbusPresent && WiFi.status() == WL_CONNECTED && !logRetrievalActive() && !sleepOrShutdownPending && state != Updating && state != Restarting`. Because `logRetrievalActive()` stays true through `Starting`, `Running`, and `Stopping` and only turns false after `diaghttp::stopped()` completes (or `start()` fails back to `Off`), the handoff is strictly serialized after `httpd_stop()` returns `ESP_OK`.
  - After `otaServer.begin()`, inspect whether the server actually bound (or add a small check via `bool(otaServer)` if wrapped, or verify a non-negative listen state; note `NetworkServer::operator bool()` checks `_listening`, `NetworkServer.h:61`, which is only set `true` after `bind()` and `listen()` both succeed at `NetworkServer.cpp:128` — `WebServer` does not expose `_server`, so subclassing `WebServer` with a 3-line `bool isListening() const { return (bool)_server; }` detects `bind()` failure cleanly without touching the core!).

### F5 — High: Calibration pause condition `calibGetState() != CALIB_IDLE` permanently disables OTA after the first calibration or error, and misses the 1-second stabilization delay

- **Where:** Plan 3.10, Test 15; `calibration.h:13–20`; `calibration.cpp:492, 519, 533, 592, 708`; `companion.ino:1109–1193`; `src/diagnostics/diagnostics_retrieval_ui.cpp:49–52`.
- **Confidence:** **confirmed** by reading code.
- **What is wrong:**
  1. `calibComputeRotation()` sets `g_state = CALIB_DONE` (`calibration.cpp:708`) and calibration errors set `g_state = CALIB_ERROR` (`calibration.cpp:492, 519, 533, 592`). Neither state ever resets to `CALIB_IDLE` when JP leaves `ui_calibrationScreen`. Checking `calibGetState() != CALIB_IDLE` therefore pauses OTA *forever* after the first calibration (or any failed calibration) until the board reboots.
  2. When JP taps Calibrate Gravity or Calibrate Forward, `companion.ino:1109–1193` first starts a 1-second stabilization `lv_timer` (`isStabilizing` / static timer pointers) before calling `calibStartGravity()` / `calibStartForward()`. During that 1-second window, `calibGetState()` is still `CALIB_IDLE` (or `CALIB_GRAVITY_DONE`).
- **Concrete failure scenario on the device:** In Test 15, JP runs a calibration, sees it finish, and opens `/update` in Safari. Because `calibGetState()` stays `CALIB_DONE` even after returning to Screen 1, `otaLoop()` never services `handleClient()` again and `/update` hangs indefinitely until power cycle.
- **Fix:** Match the exact predicate already used by log retrieval in `diagnostics_retrieval_ui.cpp:49–52`: treat calibration as active when `state == CALIB_GRAVITY_SAMPLING || state == CALIB_FORWARD_SAMPLING || state == CALIB_READY_TO_COMPUTE`, **plus** expose a small `calibrationStabilizing()` helper for the 1-second stabilization timers in `companion.ino:1111, 1161`. Decide explicitly whether merely having `ui_calibrationScreen` open (without sampling) also pauses OTA: if yes, note it in Test 15 so JP knows to tap Back before expecting `/update` to load.

### F6 — Medium: Display stays in portrait `LV_DISP_ROT_NONE` (368×448) if OTA starts during Live or a displayed still on `ui_Screen2`

- **Where:** Plan 3.2, Test 7; `companion.ino:2054`; `src/video/video_stream.cpp:679, 850–877`; `src/image/image_fetcher.cpp:588`; `companion_large/src/maint/maintenance.cpp:110`.
- **Confidence:** **confirmed** by reading code.
- **What is wrong:** Both `video_stream.cpp:679` and `image_fetcher.cpp:588` switch the display to portrait (`LV_DISP_ROT_NONE`, 368×448) while showing camera frames on `ui_Screen2`. Calling `videoStreamStop()` (`video_stream.cpp:850–877`) stops fetching and frees buffers, but does **not** restore `LV_DISP_ROT_90` or switch away from `ui_Screen2` (rotation is normally restored only by the Screen 2 unload handler in `companion.ino:2054`). If the OTA overlay is created directly on `lv_layer_top()` while rotation is still `LV_DISP_ROT_NONE`, it draws sideways in portrait, and a fixed landscape width (like `companion_large`'s 420 px) overflows the 368 px portrait width.
- **Concrete failure scenario on the device:** In Test 7, JP triggers OTA during a live camera feed. The feed stops, then the "Updating firmware" banner renders rotated 90 degrees and clipped on the left/right edges over the frozen camera screen.
- **Fix:** In the OTA start path, after stopping Live and cancelling any still, explicitly call `lv_disp_set_rotation(lv_disp_get_default(), LV_DISP_ROT_90)` (or switch to `ui_Screen1` via `lv_scr_load(ui_Screen1)` so Screen 2's unload handler runs cleanly) before building the overlay, and derive overlay dimensions from `lv_disp_get_hor_res(NULL)` / `lv_disp_get_ver_res(NULL)`.

### F7 — Medium: Missing still-image cancel API and incomplete `otaActive()` gates across `companion.ino` and `src/`

- **Where:** Plan 3.1, 3.2; `src/image/image_fetcher.h:20–45`; `src/image/image_fetcher.cpp:174–204, 285–353, 711–726`; `companion.ino:1503–1530, 1684–1734, 2513, 2534–2581, 2598–2645`; `src/net/net_module.cpp:285`; `src/diagnostics/diagnostics_usb.h:16`.
- **Confidence:** **confirmed** by reading code.
- **What is wrong:** Several concrete code paths in companion are not covered by simply mirroring `logRetrievalActive()` checks:
  1. **No public cancel API for in-flight stills:** `image_fetcher.h` has no cancel function (`cleanupImageRequest()` at `image_fetcher.cpp:174` is `static`). If a still fetch is in flight when `/ota/start` arrives, there is no way to abort its HTTP/TLS session on the shared `httpsClient` or clear `motionTriggered` / `requestPending` before OTA starts.
  2. **Late WiFi retry loop in `companion.ino:2534–2555`:** `!g_wifiUpAtBoot` stays `true` for the entire session even after late WiFi connects. If WiFi hiccups between `/ota/start` and `/ota/upload`, `companion.ino:2534` runs `WiFi.disconnect()` and calls `WiFi.begin(...)` on an alternate SSID, dropping the active OTA session.
  3. **MQTT and connection-status UI in `companion.ino:2557–2567` and `1684–1734`:** `configureMqttFromJoinedWifi()`, `netCheckMqtt()`, and `mqttowner::arbitrate()` (`net_module.cpp:285`) are not gated on `otaActive()`. Worse, `updateConnectionStatusUI()` runs every 1 s (`companion.ino:1684`) and will overwrite connection status labels after `netShutdown()` unless gated.
  4. **NVS write during `Updating`:** `screenMemoryUpdate()` (`companion.ino:2580`) writes to NVS after a 30 s debounce; it should be skipped while `otaActive()` so no concurrent NVS flash write occurs during OTA preparation/restart.
  5. **Touch input behind the overlay:** Between `/ota/start` and `/ota/upload`, and during the `Restarting` delay, `loop()` still calls `lv_timer_handler()`. `companion_large`'s `showOverlay()` creates only a centered card (`maintenance.cpp:110`), not a full-screen clickable modal scrim, so tapping outside the card still hits buttons on Screen 1/2 (for example, Back, Camera, or Calibration).
  6. **Other gates:** `diagnosticsUsbCommand()` (USB `log get` streaming over Serial during OTA), `buttonBack_event_handler()` / `requestLatestImage()` / `prepareForRequest()`, and the `#else` (`TEST_POWER`) branch of Task 10 sleep/shutdown (`companion.ino:2634`) all need `otaActive()` checks. Also, `goToDeepSleep()` and `goToShutdown()` must call `otaStop()` safely even when called from `attemptWiFiConnection()` during `setup()` *before* `otaInit()` has run (`companion.ino:1786, 1829, 2497`).
- **Concrete failure scenario on the device:** On a boot where WiFi joined late (`!g_wifiUpAtBoot == true`), a brief hotspot glitch between `/ota/start` and `/ota/upload` triggers `companion.ino:2534` to tear down WiFi and scan for the other SSID mid-OTA. Or JP taps the screen while the overlay is up and triggers Screen 1's Camera button or Screen 2's Back handler.
- **Fix:** Add `imageFetcherCancel()` in `image_fetcher.h/.cpp` (calling `cleanupImageRequest()`, clearing `requestPending`/`motionTriggered`, closing `httpsClient`). Gate all of the paths listed above on `otaActive()`. Make the `lv_layer_top()` overlay a full-screen (`LV_PCT(100) × LV_PCT(100)`) `LV_OBJ_FLAG_CLICKABLE` scrim containing the centered status card. Make `otaStop()` a safe no-op before `otaInit()`.

### F8 — Medium: `UPLOAD_FILE_ABORTED` strands the board for 3 minutes, `Restarting` keeps servicing clients, and `esp_timer` safety callback must not call `USBSerial`

- **Where:** Plan 3.2, 3.4; `libraries/WebServer/src/Parsing.cpp:517, 620–626`; `libraries/WebServer/src/WebServer.cpp:447`; `companion_large/src/maint/maintenance.cpp:238–241, 484–487, 824`; `companion.ino:2351`; `src/diagnostics/sd_diagnostics.cpp:1356–1360`.
- **Confidence:** **confirmed** by reading code.
- **What is wrong:** Porting three details from `companion_large` directly into companion introduces subtle failure modes:
  1. **Abandoned upload hangs for 3 minutes instead of failing promptly:** When Safari closes mid-upload, `_parseForm()` fires `UPLOAD_FILE_ABORTED` and returns `false` (`Parsing.cpp:517, 624`), so `WebServer` never invokes `otaUploadDone()` (`WebServer.cpp:447`). In `companion_large` (`maintenance.cpp:484–487`), `UPLOAD_FILE_ABORTED` calls `Update.abort()` and marks `otaError = true`, but does **not** call `onOtaEnd(false)` — leaving the board stuck in `Updating` until the 3-minute deadline fires.
  2. **Servicing `handleClient()` in `Restarting`:** `companion_large` keeps calling `server.handleClient()` during `Restarting` (`maintenance.cpp:824`). In companion, `otaUploadDone()` already sends the HTTP response with `Connection: close` before entering `Restarting`; continuing to call `handleClient()` can accept a fresh `/ota/start` or `/` request during the restart delay.
  3. **`USBSerial` from `esp_timer` (core 0):** `companion_large`'s `safetyFire()` prints via `USBSerial.println()` from the `esp_timer` task on core 0 (`maintenance.cpp:238–241`). Companion configures `USBSerial.setTxTimeoutMs(1)` (`companion.ino:2351`) and intentionally avoids cross-core `USBSerial` writes from background tasks (matching `sd_diagnostics.cpp` / `net_worker.cpp`). Also, checking the 3-minute deadline only in `otaLoop()` means a trickling upload hits the unclean 4-minute `esp_timer` reset (skipping `diagnosticsClose()`) rather than a clean 3-minute abort.
- **Concrete failure scenario on the device:** In Test 4 (Safari closed midway), the board sits frozen on "Updating firmware" for 3 full minutes before restarting instead of restarting cleanly within ~5 seconds of socket loss. In Test 5 (safety timer), cross-core `USBSerial` access from `esp_timer` risks garbling or stalling USB CDC if the loop task was mid-print.
- **Fix:** Call `onOtaEnd(false, "aborted")` directly on `UPLOAD_FILE_ABORTED` (unless an earlier reason like `usb_power_lost` is already latched). Stop calling `handleClient()` once in `Restarting` (close the client and stop the server before the short visual delay + `diagnosticsClose()` + `ESP.restart()`). Inside `otaUploadData()`, also enforce the 3-minute session deadline (via `Update.abort()` + `client().stop()`) so a trickling upload exits cleanly with `diagnosticsClose()`, reserving the 4-minute `esp_timer` callback strictly for true hangs where `safetyFire()` calls `esp_restart()` directly without touching `USBSerial`.

### F9 — Medium: Booting on USB misses a rising-edge-only VBUS start, and `WebServer`'s default `_nullDelay = true` adds 1 ms to every idle `loop()`

- **Where:** Plan 3.2, 3.3; `companion.ino:1504, 2465, 2647`; `libraries/WebServer/src/WebServer.h:297`; `libraries/WebServer/src/WebServer.cpp:423–425`.
- **Confidence:** **confirmed** by reading code.
- **What is wrong:**
  1. Plan 3.3 says *"The OTA server starts when `vbusPresent` becomes true and stops when it becomes false."* In `companion.ino:2465`, `initBattery()` runs **before** `otaInit()` and already latches `vbusPresent = true` and `prevVbusPresent = true` when booted on USB power. A rising-edge-only hook in `updatePowerStatus()` will never fire on a USB boot.
  2. `WebServer` defaults `_nullDelay = true` (`WebServer.h:297`), causing `WebServer::handleClient()` to execute `delay(1)` on every call when no client is connected (`WebServer.cpp:423–425`). Because `companion.ino:2647` already executes `delay(1)` at the end of `loop()`, leaving `_nullDelay` enabled adds an extra 1 ms per loop iteration — noticeable on companion where the IMU/UI loop already runs near its ~42–50 Hz budget.
- **Concrete failure scenario on the device:** The car board boots on USB power as normal, `vbusPresent` is already true before `otaInit()`, and the OTA server never starts until JP unplugs and replugs the USB cable. Once listening, idle loop cadence drops noticeably due to the extra `delay(1)` per iteration.
- **Fix:** Use the level-based `otaSyncServer()` recommended in F4 so `otaInit()` immediately starts the server if `vbusPresent && WiFi.status() == WL_CONNECTED`, and call `otaServer.enableDelay(false)` once in `otaInit()`.

### F10 — Medium: Memory gate in plan 3.6 does not measure the in-flight TLS largest-block trough (only ~4 KB headroom today)

- **Where:** Plan 3.6, Test 9; `companion.ino:255–261`; `src/net/net_worker.cpp:23`; `docs/sd_iphone_log_download_bench.md:224`.
- **Confidence:** **confirmed** by reading code.
- **What is wrong:**
  1. `printMemoryStats()` (`companion.ino:255–261`) logs `ESP.getFreeHeap()` and PSRAM free bytes, but does **not** print `heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL)`.
  2. Plan 3.6 proposes logging internal free heap and largest block *"before and after"* a Live feed. Measuring before and after misses the actual failure window — *during* Live, when both the MQTT TLS session (core 0) and the Live HTTPS/TLS session (core 1) are open simultaneously. `docs/sd_iphone_log_download_bench.md:224` already recorded an in-flight trough of `largest_internal = 24,564 B`, only **4,084 B** above companion's `INTERNAL_GATE = 20,480 B` (`net_worker.cpp:23`). A `WebServer` plus its `String` route/header buffers or a fragmented post-Safari connection can easily erode a 4 KB margin if not measured at the trough.
- **Concrete failure scenario on the device:** Before-and-after `MEM` lines look comfortable (~32 KB largest block), so Test 9 passes, yet in the car a Live feed triggered right after checking `/` in Safari fails with mbedTLS `"SSL - Memory allocation failed"` or triggers MQTT's 20 KB gate (`net_worker.cpp:23`).
- **Fix:** Add `heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL)` to `printMemoryStats()` (or log it in the Live periodic stats) and make the Test 9 gate explicitly check the **minimum in-flight largest internal block during Live** (`>= 20,480 B`) both right after boot with OTA listening and *after* opening `/` and `/update` in Safari plus one log-download handoff cycle.

### F11 — Low: Top-row IP label can collide with `ui_labelMotionIcon` on worst-case wide digits at `x = 180`, skips updates when voltage is absent/static, and `ui_Screen1.c` is at repo root

- **Where:** Plan 3.9, Test 14; `ui_Screen1.c:89–142`; `companion.ino:1607–1672, 2133–2135`; `lv_font_montserrat_20.c:2553–2615`; `lv_obj_pos.c:366–371, 862–888`.
- **Confidence:** **confirmed** by reading code.
- **What is wrong:**
  1. Plan 3.9's glyph math is accurate for its specific examples (using `lv_font_montserrat_20.c` `adv_w / 16` rounded: `4.11V` ≈ 47 px, `100%` ≈ 51 px ending at `x ≈ 145`, 12-char hotspot IP example ≈ 176 px, 14-char home IP example ≈ 200 px). However, `4.11V` happens to contain two narrow `1` glyphs (7 px each vs 13 px for `0`, `4`, `8`). With `4.08V` (58 px) and a worst-case 15-character IPv4 of wide digits (`NNN.NNN.NNN.NNN`, up to ~149 px) plus `" - "` (22 px), total width reaches **~229 px**. Anchored at `x = 180`, it ends at `x = 409`, overlapping `ui_labelMotionIcon` (24 px `LV_SYMBOL_CHARGE` centered at `x = 414`, left edge `~402–405`).
  2. `updateBatteryInfoUI()` (`companion.ino:1612–1618`) returns early when `!uiShouldUpdate` (voltage changed by `< 0.02 V` or `batteryConnected == false` so voltage stays `0.0`). If the IP composer lives inside `updateBatteryInfoUI()`, USB/WiFi/OTA listening state changes or no-battery mode will not refresh the label promptly.
  3. Minor path note: `ui_Screen1.c` (and the other SquareLine-generated files) live at the repository root (`ui_Screen1.c`), not inside `ui/ui_Screen1.c` as written in Plan 3.9.
- **Concrete failure scenario on the device:** On a bench or home network with a 15-character IPv4 and voltage `4.08V`, the last digit of the IP overlaps the charging/motion icon on the right. On a no-battery bench board, the IP never appears until a forced refresh occurs.
- **Fix:** Anchor `ui_labelBatteryVoltage` at `x = 160` instead of `180` (`lv_obj_align(ui_labelBatteryVoltage, LV_ALIGN_LEFT_MID, 160, -167)`). That still leaves 15 px of clear gap after `100%` (which ends at `x = 145`) and keeps even the 229 px worst case ending at `x = 389`, cleanly left of `ui_labelMotionIcon` (`~402`). Place the label formatter in a dedicated `refreshBatteryAndIpLabel()` called from `updateBatteryInfoUI()` *and* directly on any OTA listening-state or IP change (bypassing `uiShouldUpdate`).

### F12 — Low: Empty OTA credentials silently disable login, core 3.3.11's `flasher.py` does rewrite `otadata`, and `FW_VERSION` duplicates `DIAG_BUILD_TAG`

- **Where:** Plan 2, 3.7, Test 11; `ElegantOTA.cpp:339`; `tools/flasher.py:59–67, 84–86`; `src/diagnostics/diagnostics_config.h:26`.
- **Confidence:** **confirmed** by reading code.
- **What is wrong:**
  1. `ElegantOTA::setAuth()` (`ElegantOTA.cpp:339`) sets `_authenticate = !(_username.isEmpty() || _password.isEmpty())`. If `secretsSet()` only checks for the placeholder string (e.g. `"<fill in>"`) and not empty strings `""`, accidentally leaving one empty silently exposes `/update` with **no authentication**.
  2. Plan section 2 states that core 3.3.11's VS Code flasher probably skips `boot_app0.bin` (`otadata`). In core 3.3.11's `tools/flasher.py:59–67, 84–86`, `boot_app0.bin` is explicitly listed in `_ALWAYS_FLASH`, so `upload.pattern` passes `skip` for diffing it and *does* rewrite `0xe000` on a standard `arduino-cli` upload. Still, keeping Test 11 is worthwhile to verify VS Code's actual upload path on JP's machine.
  3. Companion already defines `DIAG_BUILD_TAG` in `src/diagnostics/diagnostics_config.h:26`. Adding a second `FW_VERSION` macro creates two version tags that can drift.
- **Concrete failure scenario on the device:** An empty `OTA_PASSWORD` in `secrets_private.h` disables HTTP Basic Auth without warning; or the `/` page and SD log report different build tags.
- **Fix:** Make `secretsSet()` reject both empty strings and the placeholder token (and print a clear warning on Serial when OTA is disabled). Reuse `DIAG_BUILD_TAG` (plus `__DATE__ __TIME__`) as the single build tag on `/` and in boot/SD logs.

---

## Answers to Questions 1–11

### Q1. ElegantOTA 3.1.7 with our own upload handler (Plan 3.2)

Covered in **F1**, **F2**, and **F8**. Summary of what the code requires on core 3.3.11:

- Own **both** `/ota/start` and `/ota/upload` (registered before `ElegantOTA.begin()`), leaving ElegantOTA 3.1.7 to serve only the `/update` HTML/JS asset.
- That single change fixes 3.1.7's broken MD5 ordering (`Update.setMD5()` *after* `Update.begin()`), lets companion cleanly refuse `mode=fs`, non-`Listening` states, missing safety timer, or missing VBUS *before* calling `netShutdown()`, prevents the non-multipart `_currentUpload` crash and 0-byte `_skipBuffer` crash, and eliminates `ElegantOTA.loop()` completely (since ElegantOTA's reboot flag is never set).

### Q2. USB power only (Plan 3.3)

- **Stopping/restarting `WebServer` on VBUS transitions:** Safe **only** with the fixes in **F4** and **F9**: register routes once in `otaInit()`, close `otaServer.client().stop()` before `otaServer.stop()`, drive start/stop from a level-based reconciler (so booting on USB starts the server), and verify the listening socket actually bound (`(bool)_server`).
- **Reading VBUS over I2C from the upload progress callback (`i2c_mutex`):** **Confirmed safe from deadlock, with one caveat.** Searching `companion.ino` and `src/` shows every `i2c_mutex` acquisition (`updatePowerStatus`, `updateBatteryInfo`, `imuRead`, touch read, PMIC/RTC init) runs on the **Arduino `loopTask` (core 1)** — neither core 0's `net_worker`, `sd_diag_writer`, nor `log_http_ctl` touches `i2c_mutex`. During `handleClient()`, `loopTask` is inside the upload callback and is not holding `i2c_mutex`, so `xSemaphoreTake(i2c_mutex, pdMS_TO_TICKS(50))` will always succeed immediately. Even so, if `xSemaphoreTake` ever fails (defensive check), do **not** treat a mutex timeout as USB loss — log once and retry on the next 500 ms tick, rather than aborting a healthy upload.
- **Aborting with `Update.abort()` and restarting:** Correct once paired with **F3** (`otaServer.client().stop()` so `_parseForm()` exits right away, latched `usb_power_lost` reason, and restarting rather than pausing if VBUS drops between `/ota/start` and `/ota/upload`).

### Q3. Port 80 handoff (Plan 3.5)

Covered in **F4**. As written, starting the OTA server on `logRetrievalExit()` **is not race-free** because `logRetrievalExit()` only signals `log_http_ctl` (`Mode::Stopping`) and returns before `httpd_stop()` releases port 80. Switching to a level-based `otaSyncServer()` gated on `!logRetrievalActive()` makes the handoff race-free in both directions:

- **OTA -> Log retrieval:** `otaPauseForLogRetrieval()` calls `otaServer.client().stop()` and `otaServer.stop()` synchronously on core 1 *before* `logRetrievalEnter()` notifies `log_http_ctl` to run `httpd_start()`, so port 80 is already closed when `httpd_start()` runs.
- **Log retrieval -> OTA:** `logRetrievalActive()` remains true until `logRetrievalLoop()` observes `diaghttp::stopped()` (set strictly *after* `httpd_stop()` returns `ESP_OK` at `diagnostics_http.cpp:493`) and transitions to `Mode::Off`. Only then does `otaSyncServer()` call `otaServer.begin()`. If `httpd_stop()` fails (`Phase::Failed`), `logRetrievalActive()` stays true and OTA stays safely paused.

### Q4. Time limits, restarts, `netShutdown()`, core 0 tasks (Plan 3.4, 3.2)

Partially covered in **F8**. Remaining points verified from source:

- **Coverage of upload hangs:** Combining (a) the 3-minute deadline checked in **both** `otaLoop()` and `otaUploadData()` (which catches both idle-after-`/ota/start` and trickling uploads cleanly with `diagnosticsClose()`), (b) `UPLOAD_FILE_ABORTED` immediately calling `onOtaEnd(false)` (catches dropped Safari sockets in ~5 s), and (c) the 4-minute `esp_timer` one-shot calling `esp_restart()` directly (catches any lower-level lwIP/flash wedge) covers every hang mode.
- **Unclean SD close on the 4-minute `esp_timer` last resort:** Acceptable as a true last-resort watchdog because `sd_diagnostics` flushes per event/periodically and handles unclosed files on next boot — *provided* normal trickling timeouts are caught cleanly at 3 minutes in `otaUploadData()` so the 4-minute timer only ever fires on a genuine hang. Do not call `diagnosticsClose()` or `USBSerial` from the `esp_timer` callback.
- **Calling `netShutdown()` inside `/ota/start`:** Verified safe in `src/net/net_worker.cpp:376–420`. `netShutdown()` signals the MQTT worker task on core 0 to close its TLS/TCP socket and stop, and waits briefly for confirmation before returning. Once it returns, the MQTT worker is stopped and cannot contend with flash writes or cache disable.
- **SD writer task (`sd_diag_writer` on core 0) during flash writes:** `sd_diagnostics.cpp` uses SPI SD access on core 0 and buffers events asynchronously. Flash writes via `Update.write()` momentarily disable flash cache (blocking tasks executing from flash); `ESP-IDF` SPI flash APIs handle cross-core cache disable safely, and `sd_diag_writer` is idle during the upload as long as we do **not** emit per-chunk SD log events during `otaUploadData()`. Only emit `OTA_BEGIN` before `Update.begin()` and `OTA_END` after `Update.end()` / `Update.abort()`, then call `diagnosticsClose()` before `ESP.restart()`.

### Q5. Memory (Plan 3.6)

Covered in **F10**, with exact figures from source:

- **Listening `WebServer` cost:** On internal DRAM, the `WebServer` object itself plus 4–5 small route handlers (`FunctionRequestHandler` with `Uri` strings) and `NetworkServer` is roughly ~1.5–2.5 KB static/heap, plus 1 lwIP listening TCP PCB (`~200–300 B`) and 1 lwIP socket slot. `CONFIG_LWIP_MAX_SOCKETS` on ESP32 Arduino 3.3 is typically 10–16; companion idle uses 1 socket for MQTT TLS + 1 transient socket for Live/still HTTPS, so 1 listening socket plus 1 transient Safari socket fits comfortably in the socket table.
- **Why the risk is fragmentation, not total bytes:** During an active `/` or `/update` hit, `WebServer` allocates temporary `String` buffers for headers and response body, and `WiFiClient` allocates an RX buffer (`~1.4 KB`). Because companion's in-flight dual-TLS trough is already `24,564 B` largest contiguous block (`docs/sd_iphone_log_download_bench.md:224`) against `INTERNAL_GATE = 20,480 B`, even 4 KB of internal heap fragmentation caused by opening `/` in Safari right before starting a Live feed could push the largest block under 20 KB. Sending the `/` response from a fixed stack `char buf[512]` with `snprintf` (instead of building concatenated `String`s) and running Test 9's trough measurement *after* Safari hits `/` and `/update` directly tests this risk.

### Q6. IP label (Plan 3.9)

Covered in **F11**, with full coordinate verification from `ui_Screen1.c:89–142`, `lv_font_montserrat_20.c:2553–2615`, and `lv_obj_pos.c:366–371, 862–888`:

- **Rotated coordinates & `lv_obj_align` math:** The rotated screen is `448 × 368`. In `ui_Screen1.c:127–132`, `ui_labelBatteryVoltage` is a direct child of `ui_Screen1`, width/height `LV_SIZE_CONTENT`, aligned `LV_ALIGN_CENTER` at `(-20, -167)`. In LVGL 8.4 (`lv_obj_pos.c:366–371, 862–888`), calling `lv_obj_align(ui_labelBatteryVoltage, LV_ALIGN_LEFT_MID, x_ofs, -167)` clears the previous center alignment, places the left edge at `x = x_ofs`, and computes `y = (368 - h)/2 - 167`, matching the exact vertical position of `LV_ALIGN_CENTER` at `y = -167`.
- **Neighbours:** `ui_labelBatteryPercent` is centered at `x = 448/2 - 105 = 119`; `100%` is ~51 px wide (`1`=7, `0`=13, `0`=13, `%`=18), so it ends at `x ≈ 145`. `ui_labelMotionIcon` (`LV_SYMBOL_CHARGE`, Montserrat 24) is centered at `x = 448/2 + 190 = 414`, starting around `x ≈ 402–405`.
- **Re-anchoring at `x = 160` instead of `180`:** Leaves 15 px clear of `100%` and fits even the worst-case wide-digit voltage + 15-char IPv4 (`~229 px`, ending at `x = 389`, 13+ px clear of `ui_labelMotionIcon`).
- **Does anything else reposition or rewrite `ui_labelBatteryVoltage`?** Verified across `companion.ino` and `ui_helpers.c`: `_ui_screen_change` (`ui_helpers.c:52–57`) never destroys or recreates `ui_Screen1` (`ui_Screen1` is kept alive in RAM), so the one-time `lv_obj_align` after `ui_init()` persists across all screen transitions. Only `updateBatteryInfoUI()` (`companion.ino:1647, 1669`) writes its text, so routing both battery updates and OTA/IP state changes through one helper covers every writer.

### Q7. Calibration pause (Plan 3.10)

Covered in **F5**. "Not serviced while a calibration runs" is a good approach — it avoids closing/reopening port 80 during a brief calibration while ensuring no upload can start and stall the IMU loop — **provided** the active-calibration check uses the active sampling states (`CALIB_GRAVITY_SAMPLING || CALIB_FORWARD_SAMPLING || CALIB_READY_TO_COMPUTE`) plus the 1-second stabilization timer flag, rather than `calibGetState() != CALIB_IDLE`. One small caveat: because the TCP listen socket stays open, Safari's SYN completes in lwIP and Safari sits spinning waiting for HTTP headers (which matches Test 15's *"Page waits until the calibration ends, then loads"*). If a calibration takes longer than Safari's connect/load wait, JP may simply tap reload once done, which is harmless.

### Q8. Gates and states (Plan 3.1)

Covered in **F6** and **F7**. Complete checklist of paths to gate on `otaActive()`:

1. `imageFetcherLoop()`, `requestLatestImage()`, `prepareForRequest()` (`image_fetcher.cpp`) + new `imageFetcherCancel()` called on OTA start.
2. `videoStreamLoop()`, `videoStreamStart()` (`video_stream.cpp`) + `videoStreamStop()` and `LV_DISP_ROT_90` restore on OTA start.
3. `companion.ino:2534` late WiFi reconnect (`!g_wifiUpAtBoot`), `configureMqttFromJoinedWifi()` (`2557`), `netCheckMqtt()` (`2566`), `mqttowner::arbitrate()` (`net_module.cpp:285`).
4. `logRetrievalEnter()` (returns refusal `ota_busy`), `logRetrievalLoop()`.
5. `goToDeepSleep()`, `goToShutdown()`, Task 10 battery-sleep check (`companion.ino:2602`) **and** `#else TEST_POWER` branch (`companion.ino:2634`).
6. `updateConnectionStatusUI()` (`companion.ino:1684`), `screenMemoryUpdate()` (`companion.ino:2580`), `diagnosticsUsbCommand()` (`companion.ino:2513`), and touches behind the `lv_layer_top()` overlay (make it a full-screen clickable scrim).

### Q9. Missing or risky items

- **App rollback (`CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`):**
  - *Honest verification status:* In `cores/esp32/esp32-hal-misc.c:24, 237–289, 314–329`, core 3.3.11 includes rollback support under `#ifdef CONFIG_APP_ROLLBACK_ENABLE`, and by default `initArduino()` automatically marks the running image valid *before* `setup()` runs unless the sketch overrides the weak `bool verifyRollbackLater()` function to return `true` and later calls `esp_ota_mark_app_valid_cancel_rollback()`. However, in this review environment `sdkconfig.h` under both `C:/Users/photo/AppData/Local/Arduino15/internal/esp32_esp32s3-libs_3.3.11_fec7679470869412/...` and `C:/Users/photo/AppData/Local/Arduino15/packages/esp32/tools/esp32s3-libs/3.3.11/...` could not be opened (file not found from `read_file`), so I **did not directly verify** whether `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE` is enabled in the prebuilt 3.3.11 bootloader/sdkconfig. JP should check that single line locally before relying on rollback.
  - *Is it worth using on companion?* **Not in this step, and be careful even later:** if you only mark the app valid after WiFi joins, a normal car boot when JP's iPhone hotspot is off (or slow to associate) would reboot-loop and roll back a perfectly good firmware! If rollback is ever added later, the validity check should require only local health (display + PMIC + IMU init + reaching `loop()`), not WiFi.
- **`otadata` trap (Plan section 2):** As noted in **F12**, core 3.3.11's `tools/flasher.py` puts `boot_app0.bin` in `_ALWAYS_FLASH`, so standard `arduino-cli` uploads *do* rewrite `otadata` (`0xe000`). Keeping Test 11 on JP's VS Code setup is still smart to confirm the VS Code extension does not bypass `flasher.py`.
- **HTTP Basic Auth and unauthenticated `/`:** On JP's private iPhone hotspot and home LAN (never port-forwarded via Synology), HTTP Basic over plain HTTP is acceptable and matches `companion_large` and `home_panel`. Keep `/` minimal and read-only: firmware build tag, running slot (`app0`/`app1`), USB power status, and a link to `/update` — no credentials, no SSIDs, no broker addresses, and no state-changing actions. Avoid printing `OTA_PASSWORD` to Serial or SD logs.
- **First car-test gotchas:**
  1. **iPhone hotspot IP changes / Safari caching:** Safari can reuse a stale keep-alive socket or cached HTTP Basic prompt across reboots; sending `Connection: close` on OTA responses and on `/` avoids stale keep-alive stalls after restart.
  2. **iPhone screen auto-lock during upload:** A 2.3 MB upload over hotspot takes ~15–30 s; if JP's iPhone auto-locks mid-upload, iOS Safari suspends the tab and stalls or drops the TCP connection. Fixing **F8** (`UPLOAD_FILE_ABORTED` fast restart) and reminding JP in the procedure to keep Safari in the foreground prevents an unexpected 3-minute wait.
  3. **Files app `.bin` selection:** In iOS Safari, `<input type="file" accept=".bin">` occasionally greys out `.bin` files depending on iOS UTI recognition (though JP already proved ElegantOTA 3.1.7 from iPhone Files on `companion_large` in October 2026, so the same 3.1.7 UI is already known-good on JP's iPhone).

### Q10. ElegantOTA 4.0.0 (Plan 3.11)

Verified directly from `Documents\Arduino\libraries\ElegantOTA\src\ElegantOTA.h` and `ElegantOTA.cpp` (4.0.0):

1. **C2 is STILL NOT FIXED in 4.0.0.** Lines 317–348 in 4.0.0's synchronous `/ota/upload` handler still check `requestAuthentication()` only at `UPLOAD_FILE_START` and still write `UPLOAD_FILE_WRITE` / call `Update.end()` without latching admission or `/ota/start`. Companion **cannot** drop its own `/ota/upload` handler when moving to 4.0.0.
2. **MD5 ordering IS fixed in 4.0.0** (lines 217–243 validate 32-hex MD5 and call `Update.setMD5()` *after* `Update.begin()`), and 4.0.0 rejects non-hex MD5 strings.
3. **`/ota/metadata` (lines 191–195, 125–144) has NO `EOTA_GUARD()` (unauthenticated!)** and calls `ESP.getSketchSize()` (`cores/esp32/Esp.cpp:204–225`), which synchronously executes `esp_image_verify()` over the entire ~2.3 MB flash image on **every** HTTP GET to `/ota/metadata`. On an unauthenticated endpoint, that is both an unnecessary info leak (chip/SDK/sketch metadata) and a ~100+ ms blocking flash read per hit.
4. **What changes the design now:** Because owning **both** `/ota/start` and `/ota/upload` is already needed on 3.1.7 (F1, F2) *and* still needed on 4.0.0 (C2 unfixed), building that clean boundary now makes companion immediately safe on 3.1.7 and nearly drop-in compatible with 4.0.0 later (when testing 4.0.0, just also register an authenticated or cached override for `/ota/metadata` before `ElegantOTA.begin()`).

### Q11. Simplifications

See **Ideas and simplifications** below.

---

## Ideas and Simplifications

1. **Own `/ota/start` + `/ota/upload` and drop `ElegantOTA.loop()` entirely:** ElegantOTA 3.1.7 is then reduced purely to serving the `/update` static web UI and login prompt. You delete the fragile `onStart` / `onProgress` / `onEnd` callback indirection, fix MD5 verification, cleanly refuse `mode=fs` and non-`Listening` states *before* calling `netShutdown()`, and stay immune to ElegantOTA 3.1.7 vs 4.0.0 internals.
2. **Replace separate edge triggers with one level-based `otaSyncServer()`:** Instead of scattering `otaStart()` / `otaStop()` across boot, VBUS rising/falling edges, WiFi reconnect, and log-retrieval entry/exit (which caused F4 and F9), compute a single boolean `shouldListen` in `otaLoop()` (plus explicit synchronous `otaPauseForLogRetrieval()` before `logRetrievalEnter()` starts `esp_http_server`). Every edge case — USB boot, late WiFi join, failed `diaghttp::start()`, async `httpd_stop()` — works automatically with zero state drift.
3. **Skip servicing `handleClient()` during `Restarting`:** Once `otaUploadDone()` sends the final response with `Connection: close` (or an abort happens), close the client and stop `otaServer` immediately, wait ~1–1.5 s so JP can read the overlay message, call `diagnosticsClose()`, and call `ESP.restart()`.
4. **Use a 5-line `WebServer` subclass for `isListening()` and `canRaw() == false`:** Exposing `bool isListening() const { return (bool)_server; }` lets companion detect silent `bind()` failures (F4) without modifying core 3.3.11, and a small `RequestHandler` subclass for `/ota/upload` with `canRaw() { return false; }` eliminates the non-multipart null-dereference crash (F2) structurally.
5. **Unify `FW_VERSION` with `DIAG_BUILD_TAG`:** Keep a single build identifier in `src/diagnostics/diagnostics_config.h` so the `/` status page, serial boot banner, and SD diagnostics log always agree.
6. **Build `/` into a stack `char` buffer (`snprintf`):** Avoids Arduino `String` heap churn on internal DRAM right where companion's dual-TLS headroom is only ~4 KB (F10).

---

## Verdict

The overall architecture of `docs/wifi_ota_plan.md` (USB-only OTA on port 80, shared with log retrieval, pinned on ElegantOTA 3.1.7, IP shown next to battery voltage, no SquareLine edits, restart on every end) is well-scoped for JP's car workflow, but **it is not ready to code as written without resolving the five high-severity issues (F1–F5)** — most importantly owning `/ota/start` alongside `/ota/upload` (fixing 3.1.7's broken MD5 verification, `mode=fs` lockup, and non-multipart/0-byte crashes), serializing the port-80 handoff after `logRetrievalActive()` clears (plus closing `_currentClient` and registering routes only once), actively closing the upload socket on USB loss, and fixing the `calibGetState() != CALIB_IDLE` permanent-pause bug. Incorporating F1–F12 and the level-based `otaSyncServer()` simplification will make the implementation smaller, safer against heap fragmentation during Live, and cleanly prepared for the later ElegantOTA 4.0.0 trial.
