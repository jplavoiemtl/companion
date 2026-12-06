# companion Wi-Fi OTA design review

Reviewer: Codex  
Model: gpt-6.2-sol  
Reasoning effort: high

Reviewed plan v3 against `companion` `main` at `9127ca1`, the companion_large implementation and reviews, and the relevant library sources. This was a static review. The local ElegantOTA 3.1.7 and core 3.3.11 source paths were inaccessible, so I checked their upstream tags. The shared LVGL installation reports 9.6.0, so I used the tagged 8.4.0 sources for layout verification. The generated dashboard source is tracked at `ui_Screen1.c` in the repository root. The installed bootloader configuration and on-device timing and memory remain unverified.

## Findings

### F1 — High — Own the start route as well as the upload route

**Location** — Plan §§3.2–3.4, lines 63–105. ElegantOTA 3.1.7 `ElegantOTA.cpp:124–206`. Arduino-ESP32 3.3.11 `Updater.cpp:173–186, 227–232, 266–278, 703–743`.

ElegantOTA calls the void `onStart` callback before `Update.begin()`. Returning from the callback cannot veto the library’s start. It also calls `Update.setMD5()` **before** `begin()`, which clears the expected digest. If Safari retries a start while an update is already open, `begin()` can return `false` with no new error, while the route decides whether to send success from `Update.hasError()`. The same response problem can occur if the flash buffer allocation fails.

Keep ElegantOTA’s page and own both update routes. Before any side effects, authenticate, require an eligible board and a fresh VBUS reading, reject a duplicate start and filesystem mode, and check that the safety timer can actually arm. Preserve the page’s firmware-mode request and digest format. Validate any supplied digest, then check `Update.begin(..., U_FLASH)` directly and install the expected MD5 **after** it succeeds. The stock filesystem mode selects `U_SPIFFS`. The specified partition table has FAT and no SPIFFS, so explicitly refusing it also avoids a misleading start and reboot on this profile.

**Confidence** — **Confirmed** from the pinned library and core control flow.

### F2 — High — Commit only after the complete upload request and enforce the deadline before committing

**Location** — Plan §§3.2 and 3.4, lines 69–77 and 98–105. Core `Parsing.cpp:347–381, 513–559`, `WebServer.cpp:388–425`. Reference `companion_large/src/maint/maintenance.cpp:470–495, 808–835`.

`UPLOAD_FILE_END` means the parser reached a file-part boundary. It fires before the parser finishes the multipart request. If the handler calls `Update.end(true)` there, a disconnect after that boundary can prevent the final HTTP handler from running even though the next boot slot has already changed. A second issue is the timing window between three and four minutes. The loop cannot check the three-minute deadline inside `handleClient()`, so an upload that completes in that window can still commit.

Latch admission for exactly one authenticated file. Write only admitted chunks and treat a short write or parser abort as terminal. Let file end mark the file complete, then finalize in the POST completion handler after parsing succeeds, with a final deadline and VBUS check. Check the deadline in the write callback as well. On a terminal failure, close the current client if the parser still owns it, abort an open update on the main task, and take the restart path after `handleClient()` returns. Send the success response in that same handler and skip further request servicing during the restart delay.

The four-minute guard covers a blocked **admitted session** while the timer task can run. Headers and request bodies can also block the synchronous parser **before** a session exists. Authentication in the route handler comes after parsing. Bound that pre-session work as well, for example by covering `handleClient()` with an independent deadline when idle. Keep the session guard tied to the original start time.

**Confidence** — **Confirmed** parser ordering and deadline gaps. The exact timing of a disconnect on Safari is **plausible**.

### F3 — High — Check USB power across both requests and treat failed reads explicitly

**Location** — Plan §3.3, lines 83–96. `companion.ino:730–735, 1503–1529, 2380–2383`. XPowersLib 0.2.6 `XPowersAXP2101.tpp:249–251, 304–306`, `XPowersCommon.tpp:391–398`.

The normal power poll is periodic. JP can unplug USB after the browser’s start request and before its upload request, or while the parser waits for more data. A progress callback only runs when the parser delivers data. If the implementation just stops the listener on the next power transition, it can also leave an armed session and terminal MQTT shutdown waiting for the safety reset.

Check VBUS at start, at file admission before the first write, periodically **before** writes, and immediately before committing. Process power loss between requests as an active-session failure. The mutex wait and the Wire transaction have separate time limits. Use a checked PMIC read that distinguishes present, absent and unknown. `pmic.isVbusIn()` combines two Boolean bit reads that discard I²C errors. An unknown reading should refuse admission or commit. During streaming, allow only a bounded recheck before aborting further writes. `Update.abort()` on the main task is appropriate before the boot slot changes.

The cancellation message and orderly restart depend on the battery carrying the board through cable loss. The current sketch supports operation with USB power and no battery. Qualify that expectation in test 13 and use a charged battery for the controlled abort case.

**Confidence** — **Confirmed** poll, callback and SDK behavior. Battery hold-up and real I²C fault timing are **plausible** until measured.

### F4 — Medium — Make port 80 handoff part of retrieval entry and verify the bind on return

**Location** — Plan §3.5, lines 110–118. `src/diagnostics/diagnostics_retrieval.cpp:45–76, 81–85, 115–127`, `src/diagnostics/diagnostics_http.cpp:440–459, 475–519`. Core `WebServer.cpp:63–71, 470–480`, `NetworkServer.cpp:69–124, 154–169`.

`diaghttp::start()` notifies the lifecycle worker before returning. If the OTA module observes `Starting` on the next loop tick, the worker can already have attempted `httpd_start()` while OTA still owns the socket. In the reverse direction, entry into retrieval `Stopping` only requests cancellation. Retrieval `Off` already means the worker has completed teardown and the reader is idle.

After all entry refusal checks pass, reserve retrieval on the main task, close OTA’s accepted client and listener, then call `diaghttp::start()`. Restore OTA eligibility if startup fails synchronously. Otherwise wait for retrieval `Off`, then recheck power, network and calibration before reopening. Register routes once. Both network servers request `SO_REUSEADDR`, but that cannot resolve competing live listeners. Arduino `WebServer::begin()` returns `void`, and its `stop()` closes the listener without explicitly stopping the accepted client. Check the underlying `NetworkServer` listening state, clean up a failed bind, and retry at a bounded cadence. Tie the dashboard IP to a confirmed, serviceable listener.

**Confidence** — **Confirmed** worker ordering and socket behavior. A bind failure on a particular handoff remains a timing-dependent outcome.

### F5 — Medium — Establish that media and MQTT have released their resources

**Location** — Plan §§3.1–3.2 and 3.6. `src/net/net_module.cpp:230–252, 281–286`, `src/net/net_worker.cpp:71–75, 318–348`. `src/image/image_fetcher.cpp:174–203, 285–308, 754–776`, `src/video/video_stream.cpp:850–876`.

`netShutdown()` is safe to call on main from the HTTP handler. It invalidates the MQTT epoch and requests a terminal stop. The worker can still own a DNS, TCP or TLS operation and its allocations when the call returns. Likewise, the still fetcher has no public cancellation API. Its private cleanup closes transport and frees buffers, but leaves some queued or display state to its callers. If JP starts OTA during a remote reconnect or a still fetch, `Update.begin()` and the HTTP parser can allocate while the resources the plan counts as released are still live.

Latch OTA ownership before stopping producers. Use a main-task still cancellation operation that clears the queued endpoint and display or handover state and releases the still transport. Stop Live through `videoStreamStop()` and restore normal rotation if the overlay remains on the video screen. Require a bounded worker cleanup acknowledgement before opening the updater or accepting upload data. If cleanup fails after terminal shutdown was requested, use the controlled restart path. Keep the existing test 7 expectation explicit about whether the browser waits or JP must retry.

**Confidence** — **Confirmed** ownership and cleanup behavior. Allocation failure on this board is **plausible**.

### F6 — Medium — Calibration has a pending phase and terminal states

**Location** — Plan §3.10, lines 186–191. `companion.ino:1090–1249, 2523–2524`, `calibration.h:13–20`, `calibration.cpp:422–429, 514–519, 613, 708`.

Both calibration buttons schedule a one-second timer before sampling starts. JP can leave the screen during that second, leaving the screen check false and the state still idle while a calibration is queued. Conversely, `CALIB_DONE` and `CALIB_ERROR` can persist after leaving the screen. The proposed `state != CALIB_IDLE` check can therefore leave OTA paused indefinitely after a finished or failed calibration.

Evaluate the gate after the main task has processed LVGL and `updateCalibration()`. Include pending timer state, gravity sampling, forward sampling, and an outstanding compute/save operation. Clear the pending state when a timer fires or is cancelled, and distinguish a completed computation failure from one still awaiting handling. Include the calibration screen itself if OTA should also wait there between steps. During OTA’s start-to-upload gap, prevent new calibration taps or timer starts. The blocking upload only protects the time spent inside that request.

**Confidence** — **Confirmed** from the timer and state transitions.

### F7 — Medium — A restart can occur before the SD log is durable

**Location** — Plan §§3.2 and 3.4. `src/diagnostics/sd_diagnostics.h:38`, `src/diagnostics/sd_diagnostics.cpp:1187–1217, 1304–1322, 1571–1598`.

`diagnosticsClose(false)` is a bounded request and can return `false` after 500 ms. The writer still needs to drain the queue, write `SESSION_END`, and close the file. A slow card can lose the final OTA record on an ordinary restart. A forced reset from the timer task can interrupt an append or filesystem update.

On ordinary exits, queue the terminal OTA event before requesting close and record the close result. Keep the safety timer callback minimal and avoid waiting on the logger or touching LVGL, I²C, or `Update` from that task. A forced reset is a reasonable last resort for a blocked parser. If retaining the cause matters, capture a small reset marker for the next boot and use it to distinguish an interrupted upload from a reset after slot selection.

**Confidence** — **Confirmed** close semantics. The amount of SD data lost in a forced reset is **plausible**.

### F8 — Low — The two address examples fit, but the row has a finite width

**Location** — Plan §3.9, lines 145–184. `ui_Screen1.c:89–105, 116–141`, `companion.ino:1576–1657, 2049–2055, 2132–2135`. LVGL 8.4.0 `lv_obj_pos.c`, `lv_font_fmt_txt.c` and `lv_font_montserrat_20.c`.

With zero letter spacing, LVGL’s kerning and per-glyph rounding give **46 px** for `4.11V`, **50 px** for `100%`, and **172 px** and **195 px** for the two address examples. The plan’s figures are rounded sums of raw advances. The examples end near x=352 and x=375 after re-anchoring, both clear of the motion icon. The icon is centered at x=414 and y=29. The sketch switches it to Montserrat 24 at runtime, and its charge glyph reaches left to about x=406. The battery row is centered at y=17, so the glyphs can overlap vertically. Across all dotted-quad strings, the measured font calculation can reach **231 px** with the example voltage prefix, ending at x=411.

Use the actual available width and retain the complete IP if a combined string is too wide. Compose the label from battery presence, voltage, IP and listener availability. The current early return and voltage-only write gate would otherwise skip an IP change at steady voltage.

**Confidence** — **Confirmed** positions and font calculations. Actual rendered spacing and the addresses JP receives remain bench checks.

## Answers to the review questions

1. **ElegantOTA flow** — Registering the application route first works on core 3.3.11. `Parsing.cpp:120–127` picks the first matching handler. The separate multipart admission latch is required because parsing precedes the final HTTP handler, including server middleware. `Update.end(true)` is appropriate for an unknown-length firmware transfer after the accepted request completes. The core calls `esp_ota_set_boot_partition()` only during successful firmware finalization, and ESP-IDF verifies the image there. Keep completion tied to the admitted request and the explicit finalization result. With both application routes taking precedence, ElegantOTA’s reboot flag has no setter on this flow. `setAutoReboot(false)` makes ownership explicit.

2. **USB and I²C** — `stop()` followed by `begin()` can reuse the same server and route list, subject to F4. The tracked touch, IMU and PMIC mutex users execute on the sketch task in the paths reviewed. MQTT and the SD writer do not take that mutex. Normal contention from those users while `handleClient()` owns the main task is therefore unlikely. Mutex failure and bus faults still need the bounded behavior in F3. Release the mutex before display refresh or flash operations.

3. **Log retrieval handoff** — The main task can guarantee the order by closing OTA before it notifies the worker and reopening only after retrieval `Off`. A stop failure leaves retrieval in its existing exclusion state. The corresponding companion_large S10d path closes OTA before its phased download entry and leaves the mode by rebooting. Companion needs the extra checked reopen path.

4. **Timers, workers and logging** — Start the guard before operations that can block and keep it armed through response/restart handling. The independent `esp_timer` task can recover a parser or main-task stall while the scheduler and timer task are healthy. It cannot guarantee recovery from a system-level or flash/cache stall. The core coordinates flash operations across cores. The evidence supports normal coexistence with the SD writer, whose storage I/O uses SDMMC and whose PSRAM stack must stay out of flash-writing calls. The MQTT concern is resource overlap, and the SD concern is restart durability. Use `lv_refr_now()` on main for progress display so touch processing cannot re-enter application actions.

5. **Memory and sockets** — Idle listening adds one lwIP listening socket and persistent route, header and authentication state, without a separate WebServer task. A browser connection adds an accepted socket, TCP buffers and request allocations. Uploading also adds the multipart state and a 4 KiB updater buffer, among other transient allocations. ESP-IDF 5.5.5 defaults to ten lwIP sockets. The board’s effective limit and heap delta remain unverified. Extend test 9 to compare listener off, idle listening and active page use during remote Live. Capture internal byte-addressable free, minimum and largest block around TLS connection and first frame, and compare frame gaps, TLS failures and memory after repeated port handoffs. The plan’s before/after readings alone can miss a low point during a handshake.

6. **Dashboard label** — `LV_ALIGN_LEFT_MID` keeps the vertical center at y=17 and places the left edge at x=180 relative to the parent content area. At the example voltage the old centered label starts around x=181. Normal screen changes keep the objects alive, and the tracked Screen1 load callback records screen memory without setting this label. Apply the alignment after `ui_init()`. Existing voltage writes at `companion.ino:1653–1655` should go through the same composer as IP and listener changes.

7. **Calibration pause** — Skipping service on the main task is sufficient to prevent a new OTA start during a correctly detected calibration. Safari may time out while waiting, so test 15 should expect recovery on a fresh request after the pause. If the listener stays bound, hide the IP during the pause to preserve the plan’s meaning of a visible IP.

8. **Gates and states** — Gate both `requestLatestImage()` and Back, queued image work and delayed display/handover, `videoStreamStart()`, MQTT lease grants and main-task RX dispatch, browser log retrieval, and sleep/shutdown **before** setting `shutdownInitiated`. The bench USB reader has a separate admission path at `diagnostics_usb.cpp:323–332`, so include it if it can run during the OTA session. Use a maintenance-only loop branch between start and upload and while restarting, with the OTA deadline and power checks still running. Setup’s Wi-Fi scan, association and retry loops call `runBackgroundTick()` before `otaInit()`. Keep OTA service out of that shared helper. The post-setup late retry and MQTT configuration paths at `companion.ino:2534–2577` should be bypassed once OTA owns the board. Leave normal Wi-Fi stack servicing available for the upload.

9. **Rollback, recovery and HTTP exposure** — ESP-IDF 5.5.5 defaults `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE` to off. The Arduino library builder’s `release/v5.5` common and ESP32-S3 defaults contain no enabling override, which points to rollback being disabled for the standard build. I could not verify the installed bootloader image. Even with rollback compiled in, core 3.3.11 `esp32-hal-misc.c:220–304` normally marks a pending image valid early in `initArduino()`. A useful later rollback feature would defer verification, check application health, and have a bounded failure policy that accounts for the hotspot being temporarily unavailable.

   The tagged partition CSV confirms two 3 MiB app slots and `otadata` at `0xe000`, length `0x2000`, separate from NVS. The stock core USB recipe includes `boot_app0.bin`. The VS Code extension’s skip behavior is unverified, so test 11 should establish what it actually writes and which slot boots. For the first car upload, identify the image by board, CAR/HOME build and version, and use only the sketch app binary. A valid ESP32-S3 image can still be the wrong build. After reboot, verify the intended build and slot and confirm Safari can reach it again on the same hotspot.

   HTTP Basic sends reusable credentials without application-layer encryption. Treat the hotspot and HOME network as trusted local access, use unique nonempty OTA credentials, and keep the endpoint off forwarded or proxied networks. Both ElegantOTA versions disable their built-in auth if either credential is empty. The public status page exposes firmware identity and availability. Keep it minimal if JP wants unauthenticated reachability, or put build and slot behind the same login. Use `Cache-Control: no-store` so a stale page cannot pass the post-reboot check.

10. **ElegantOTA 4.0.0** — The installed source validates MD5 before opening the target and sets the expected digest after `Update.begin()`. It also checks the begin result directly. The synchronous upload still returns from a failed authentication check at file start and can reach later write/end callbacks without a latched admission check (`ElegantOTA.cpp:198–245, 299–349`). Keep both application-owned routes in the trial. `/ota/metadata` has no authentication guard and exposes chip family, auto-reboot state, firmware and filesystem capacity, and current sketch size (`ElegantOTA.cpp:125–143, 190–195`). Review or protect it before migration. This gives no reason to change the initial pin.

11. **Simplifications** — Keep one main-task OTA module and one port-availability decision shared by the listener and label. Use ElegantOTA for the browser page and give one application-owned transition responsibility for reporting the result and restarting. `ElegantOTA.loop()` is redundant on that path. Reuse the existing media stop and diagnostics close mechanisms, and add only the acknowledgement and cancellation operations the current owners lack.

## Ideas and simplifications

- Extend the existing acceptance tests around the gaps that happy-path uploads miss. Test 4 should distinguish start-only abandonment, interruption mid-file, and an upload that reaches the deadline. Test 6 should cover a rejected start, a rejected upload, and a digest mismatch. Test 8 should exercise repeated handoffs, including recovery after retrieval startup fails.
- For test 14, have the motion icon visible and verify the label after a Wi-Fi reconnect while voltage is steady. For test 15, include leaving the calibration screen during the one-second countdown and reopening Safari after both success and failure.

## Verdict

Revise v3 before implementation. The same-iPhone workflow, USB-only availability, port 80 handoff, dashboard IP and initial 3.1.7 pin are feasible. The first implementation needs ownership of both update routes, a commit point after complete request parsing, verified USB power and bounded deadlines, resource-release acknowledgement, and a synchronous handoff into log retrieval. Once those are specified, the most informative first bench gate is Safari reachability followed by two app-only uploads that show the intended build and alternating running slots.