# Companion WiFi OTA code review
Reviewer: Codex
Model: gpt-6.2-sol
Reasoning effort: high

Static review of `633eedd..fd7bfe3` on `feature/wifi-ota` against plan v5. Findings marked confirmed follow from the source. Device behavior and timing were not measured.

## Findings

### F1 — High — File admission can write before checking USB power

**Location:** `src/ota/ota_update.cpp:307, 328, 338, 367, 381–387`.

**Confirmed.** Plan 3.3 requires a fresh power reading at file admission. The callback enters Receiving after checking state, updater and login. It only reads VBUS before a write when 500 ms have elapsed since the previous reading. If JP disconnects USB with a charged battery just after a successful poll, the next upload can start writing to flash before the next poll. A USB loss during the MQTT release wait can also leave the device showing that it accepted a start before it notices the loss. The final check still protects the boot-slot switch if USB stays absent.

**Fix.** After producer release, recheck VBUS before starting the updater. At authenticated file admission, check the deadline and take the required fresh VBUS reading before permitting writes. Apply the session's bounded retry to an unknown admission reading, and start the periodic interval from the admission check.

### F2 — High — A short, nonempty file can reach an invalid length in the core updater

**Location:** `src/ota/ota_update.cpp:424–429` and core 3.3.11 `libraries/Update/src/Updater.cpp:636–674, 777–782`.

**Confirmed** for the length arithmetic. The application rejects zero bytes, but the updater can enter its first-block write with fewer bytes than the 16 it reserves at the front of the image. Its subtraction of those 16 bytes can underflow before image validation. A very short truncated firmware file can therefore encounter an invalid buffer length during finalization instead of receiving a normal failed-update result. The flash wrapper's rejection or a fault on the board was not exercised.

**Fix.** Reject uploads smaller than an ESP application image header before calling `Update.end(true)`. Preserve the core's full image validation for longer files.

### F3 — Medium — The multipart parser can stay blocked after the browser has disconnected

**Location:** `src/ota/ota_update.cpp:379–408, 448–450` and core 3.3.11 `libraries/WebServer/src/Parsing.cpp:430–436, 471–481, 552–562`.

**Confirmed.** The receive callback covers loss during the file byte stream. Some multipart loops outside that byte stream continue reading lines without checking for EOF or enforcing an overall deadline. If a request drops during multipart framing, the parser can stay inside `handleClient()` after the peer is gone. The post-call fallback never gets control. An armed session can freeze the panel until the four-minute restart and lose the orderly result and SD close. Before a session, the same parser has no application safety timer. Plan 3.4 accepted extended waits for a slowly sending peer. A disconnected peer can leave these loops with no path to progress.

**Fix.** Use a WebServer version or narrowly scoped core fix that exits its multipart loops on EOF or a bounded parser timeout, preserving the application's post-call abort. If retaining the stock parser for the first trial, document both behaviors and the pre-session recovery limit.

### F4 — Medium — The pending boot consumes the marker needed to report its rollback

**Location:** `src/ota/ota_verify.cpp:60–80, 126–145, 164–168` and `src/ota/ota_update.cpp:433–437`.

**Confirmed.** The new image reads its own expected slot and removes the key before verifying its health. When it crashes, hangs or declares itself unhealthy later in that boot, the fallback firmware sees the bootloader's invalid-slot history but has lost the evidence that makes this rollback new. The first-boot event and status-page indicator expected by plan test 16 are missing. The write, read and removal results also go unchecked. A failed read can be interpreted as a slot mismatch, and a failed removal can repeat a one-time event.

**Fix.** Keep the marker when the running slot matches and is pending. Clear it after successful confirmation or on the first boot of the fallback image after reading a valid mismatch. Cross-check a mismatch against the invalid-slot history when available. Report NVS failures and the window between selecting the next slot and recording it.

### F5 — Medium — The recovery timer starts late and extends past its cap

**Location:** `companion.ino:2414–2433` and `src/ota/ota_verify.cpp:55–89, 103–110`.

**Confirmed.** Pending detection is followed by last-invalid image lookup and NVS operations before the timer is armed. Earlier setup work includes diagnostics initialization. A hang in those steps can leave the pending image running with no software rollback timer. If arm fails, setup proceeds with only a warning. During normal kicking, a kick just before minute 15 sets another full 90-second timeout, making the cap nearly 16 minutes 30 seconds. The restart API's status is also ignored.

**Fix.** Detect the pending state and arm the guard before diagnostic history, NVS or other setup work. Define a pending-boot policy for timer failure, such as restarting to the previous image if the timer cannot be armed. Clamp the initial timeout and every renewal to the remaining time until the absolute deadline, and handle renewal failure.

### F6 — Medium — Battery inactivity can interrupt a healthy pending boot

**Location:** `companion.ino:2398, 2579, 2608, 2687–2727` and `src/ota/ota_verify.cpp:117–129`.

**Plausible** on the board. Verification starts its 60-second clock after the inactivity clock has started. Sleep and shutdown only check for an active upload, which has ended by the time the updated image is running. If JP disconnects USB after reboot and the battery keeps the device powered, the idle and USB grace timers can permit a stationary device to shut down before the first eligible confirmation. On the next power-up, the bootloader can discard a healthy image. That differs from loss of all power during the window.

**Fix.** Defer inactivity-triggered sleep and shutdown during pending verification in both loop branches. Decide explicitly how the earlier battery-only WiFi setup shutdown should behave on a pending boot. It currently has its own shutdown path when the hotspot is unavailable.

### F7 — Medium — WiFi loss leaves an Armed session waiting for the full deadline

**Location:** `src/ota/ota_update.cpp:486–505`.

**Confirmed.** The active branch polls the deadline and VBUS, then calls the HTTP server. It returns before reading WiFi status. If the hotspot drops after the start reply and stays unavailable, the board keeps MQTT stopped and shows the update overlay for up to three minutes, then reports a deadline. Plan 3.5 treats WiFi loss as a terminal session failure. A disconnect inside the file stream normally takes the separate upload-abort path.

**Fix.** Apply the active-session WiFi policy in the Armed loop and route handler-observable link loss through the same orderly restart path. Keep the parser safety timer for waits the loop cannot service.

### F8 — Medium — The Live heap probe scores a different memory capability

**Location:** `src/diagnostics/diagnostics_probes.cpp:62, 102, 122–123`, `src/net/net_worker.cpp:261, 431–432` and `companion.ino:274–275`.

**Confirmed.** Plan 3.7 scores test 9 using the Live window and the same capabilities as the MQTT gate. The probe still samples `MALLOC_CAP_INTERNAL` alone. MQTT and the new memory print use `MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT`. A larger block that meets only the broader filter could score a pass while the byte-addressable block needed by TLS falls below 20,480 bytes.

**Fix.** Use the MQTT capability mask at the start, periodic samples and end of the Live window. Score the threshold from that minimum and identify the mask in the measurement output.

### F9 — Medium — Safari does not display the start refusal reason

**Location:** `src/ota/ota_update.cpp:290–324, 476` and the page embedded in ElegantOTA 3.1.7 `src/elop.cpp`.

**Confirmed** from the decompressed bundled page. The start fetch throws a generic error on a non-OK status before reading the firmware's response text. During the pending minute, Safari displays a generic upload failure instead of telling JP to wait. The same happens for a busy USB export or MQTT fault. The page still offers a filesystem choice that the firmware refuses. Filesystem writes remain disabled in the handler.

**Fix.** Use a firmware-only page or a small maintained variant of the bundled page that displays the start response text and retains the firmware upload flow. Keep the specific server replies for diagnosis.

### F10 — Low — Firmware build tags can diverge with incremental compilation

**Location:** `companion.ino:2420–2421` and `src/ota/ota_update.cpp:283, 479–481`.

**Plausible** with the normal incremental workflow. The sketch and OTA module expand `__DATE__` and `__TIME__` independently. An update built after changing another source file can reuse the OTA object, so the browser and SD OTA record still show the previous tag after a successful install. The serial build banner may disagree. The SD OTA build event also only runs when credentials enable OTA.

**Fix.** Use one firmware build identifier that changes per released image. Have the boot banner, SD boot record and status page read that identifier from a single source, with the SD build event independent of listener enablement.

### F11 — Low — Start accepts a missing firmware mode

**Location:** `src/ota/ota_update.cpp:312–320`.

**Confirmed.** An authenticated caller that omits the mode can arm a firmware update and stop the producers. Plan 3.2 requires firmware mode. The bundled page supplies it explicitly, so the omission is unlikely during normal Safari use.

**Fix.** Require explicit firmware mode or record the firmware default in the plan.

### F12 — Low — Placeholder detection rejects some usable credentials

**Location:** `src/ota/ota_update.cpp:86–99, 457–461`.

**Confirmed.** The heuristic rejects any value containing either of two broad substrings. JP can enter a real credential and still get a disabled listener, with no working update page on USB.

**Fix.** Detect empty values and agreed exact placeholder values through a shared convention.

## Answers to the 12 review questions

1. **Plan conformance.** Sections 3.1–3.2 use the intended single-session state machine. Armed is latched before teardown so the producer gates take effect while preparing. Start checks Basic login, Listening, both calibration conditions, timer handle, pending boot, USB export, log retrieval and MQTT fault before reading fresh VBUS, then checks mode and optional MD5. The extra log-retrieval check is redundant under the listen rule. Timer start must succeed before Armed. The updater begins before receiving the digest because the core clears it at begin. A second admitted file is terminal. The scheduler checks admitted-but-incomplete after `handleClient()` when it returns. The first fail reason and available updater error are captured before application abort. When the completion handler can reply, that reply precedes explicit listener shutdown. F1–F3, F7, F9 and F11 cover deviations for 3.2–3.5. The status page uses the planned fields and cache policy. Sections 3.6–3.11 are covered below. The 4.0.0 trial in 3.12 is future work. Section 3.13's private profile and credential setup were outside the allowed reads. The prompt reports a CAR compile and no HOME compile. F10 covers build-tag differences.
2. **WebServer and ElegantOTA.** Core `Parsing.cpp:133–139` selects the first matching handler and this implementation registers its routes before ElegantOTA. The core delivers START, WRITE and END during parsing, then calls the POST handler after parser success. It can call ABORTED during file read failure and skip the POST handler. No-file requests and raw bodies that finish parsing reach the no-upload refusal. The raw callback itself returns safely because the raw and multipart objects are separate. Both upload pointers reset with the client at the end of the call. The custom client stop leaves the current upload object alive until the core cleans up. The troublesome EOF cases are in F3. `WebServer.cpp:68–72, 505–515` preserves routes through stop and begin. The underlying NetworkServer clears listening state and closes its descriptor, including on cleanup of a failed bind.
3. **State and restart.** An authenticated start arms the four-minute one-shot before changing state. While the loop can run, a session times out at three minutes or exits earlier on an application failure. There is one call site for `Update.end(true)`; END only marks the file complete. Once the POST handler runs it sets Restarting, and there is no path back to Receiving. Normal restart queues the result, shows the overlay, calls bounded `diagnosticsClose(false)` and restarts. The safety callback intentionally stays armed until reset and may preempt that sequence when the timer expires. Its task-dispatched callback calls only `esp_restart()`. Coverage depends on the timer task still being scheduled. On some file-write failures the peer sees the connection close rather than the textual reason, which the device overlay and log carry.
4. **MQTT and media.** `net_worker.cpp:67–74, 302–347, 389–421` supports the release predicate. Online invalidation keeps phase or busy as a blocker until the owner tears down its transports. Unadopted success still holds a lease. Cleanup releases transports before publishing Idle or Stopped. A worker that never connected can genuinely be Idle. Shutdown latches stop, invalidates the epoch and clears queues, so an in-flight worker can finish a call and release but cannot reconnect or publish after release. The main wait services owner acknowledgments and LVGL. OTA and media run on the same task, so cancellation cannot interrupt a still while it is executing synchronous TLS. After that call returns, cancellation stops the transport, frees still buffers and clears queued and motion-display state. Stopping Live first releases the same shared client without deleting it. The dashboard load and explicit rotation restore the intended overlay orientation.
5. **Rollback.** Core `esp32-hal-misc.c:285–321` uses the weak C hook, which the sketch overrides with the correct linkage. The installed 3.3.11 ESP32-S3 SDK config enables app rollback, and the prompt reports a strong symbol in the CAR build. The running partition's explicit PENDING_VERIFY state selects the path. The guard uses task dispatch, and the callback performs the same minimal restart as the upload timer. See F4–F6 for reporting, guard coverage and a healthy image that may fail to reach confirmation. Health checks are init results plus elapsed loop time. A peripheral that initializes and then ceases to produce usable data can still pass. For example, `src/imu/imu_module.cpp:338–351` quietly returns on unavailable samples and supplies no failure to the verification loop. A bounded check for successful local samples would strengthen verification if functional runtime health is required. WiFi and MQTT are absent from the health predicate. A USB-flashed image with no pending record skips this check. Core `flasher.py:59–66` forces a supplied `boot_app0.bin` to be written. That behavior still depends on the active upload recipe supplying it. The fresh-USB first-OTA fallback and the exact device's boot selector remain bench checks.
6. **I2C and power.** The fresh read takes a recursive mutex with a 20 ms semaphore wait and releases it before doing flash or LVGL work. Touch and IMU run on the main task. I found no lock cycle. The sketch separately configures a 50 ms Wire timeout, so 20 ms is only a lock-wait bound. At commit, an unknown reading gets one immediate retry if the unknown streak has room. Absence is terminal and two consecutive unknown readings abort. A present reading resets the streak. F1 covers the missing admission check. The final read precedes `Update.end(true)`, which can flush flash and validate the image before slot selection. The source establishes the unchecked interval, while its duration on the board remains unmeasured. The named inputs do not include the PMIC library source, so the direct-read contract was assessed from sketch usage and the documented register interpretation.
7. **Port 80.** `diagnostics_retrieval.cpp:45–84, 119–129` refuses OTA before handoff, closes the listener and accepted client on the main task, then starts the log worker. The active mode includes Starting and Stopping. Reopen follows actual worker completion, including `httpd_stop()`, and a failed bind is closed and retried. A synchronous start failure restores Off and permits reopening. A recent bind can defer reopen until the five-second retry interval expires. An asynchronous stop failure retains exclusion as planned.
8. **Calibration.** The busy predicate covers both sampling states and Ready to Compute. The independent timer flags preserve one-second countdown exclusion for OTA. The helper wraps all four computation failures into CALIB_ERROR. Re-reading state preserves the specific computation error message and prevents the next pass from replacing it. Success still persists the rotation. I found no regression in the normal flow. The two separate buttons still have the pre-existing possibility of overlapping countdowns when their prerequisites allow it.
9. **Voltage label.** The generated label has an initial empty string. The sketch has one runtime writer at `companion.ino:1623` and one post-creation alignment at `companion.ino:2212`. I found no second writer or normal screen recreation. The status is composed before the old UI early return, so a steady voltage does not hide IP changes. Listener visibility reaches the label on the next battery UI refresh, after the listener's one-second IP refresh cadence where applicable. The named local LVGL directory identifies itself as 9.6.0 in `library.properties`, so I could not use it to verify the pinned 8.4.0 geometry. The persistence conclusion comes from the tracked call sites and generated UI. Fit on the rotated dashboard remains a bench check.
10. **Gates.** Regular WiFi retry, late MQTT configuration, lease arbitration, screen-memory writes, image actions, Live start, USB export, log mode entry, new calibration and both loop power branches are gated. RX dispatch is gated indirectly by the stopped owner, queue invalidation and epoch checks in `takeRx()`. Existing DNS completion can retire a static slot. WiFi driver activity and normal diagnostic logging can continue in the background. Before an upload request blocks the loop, test-only diagnostic commands and an active NVS stress run can still proceed with `DIAG_TEST_HOOKS=1`; USB fixture commands also precede the general export gate with `DIAG_USB_TEST_FIXTURE=1`. Both flags default to zero. Keep them off for ordinary OTA or extend the gate if testing those builds with OTA.
11. **Resources and concurrency.** The stock 3.3.11 ESP32-S3 loop stack is 8 KiB. The status page uses a 768-byte local buffer, and the start handler nests WebServer, MQTT and LVGL calls. No stack margin follows from static inspection. Sample the loop task's stack watermark with start during MQTT cleanup, progress draw and result draw. The updater takes a 4 KiB sector buffer, while parser strings, the upload buffer and the overlay also allocate. The Live probe correction in F8 is required to compare against the TLS threshold. Normal HTTP processing shares the UI task, including page serving during Live. Blocking can delay frame service even when available heap passes. A verbose Arduino core log build can expose authorization headers through `Parsing.cpp:286`; the named SDK defaults to error level and the active private profile was outside scope. Keep WebServer verbose header logging disabled where OTA credentials are configured.
12. **Simplifications.** See below.

## Simplifications

- Use the core's existing `Connection: close` from `WebServer.cpp:668`. Both application response helpers currently add a second copy.
- In the POST admission path, represent request progress with one phase or outcome instead of parallel admission, file-complete and completion flags. Preserve the distinction between rejection before admission and a terminal failure after admission.
- Make the final VBUS retry explicit in a helper that returns a fresh present result or terminal failure. Keep the upload's periodic unknown streak separate from the decision to commit if the policies diverge.
- Use the named countdown flags directly in their event handlers and share `calibrationBusy()` for the sampling-state check. Retain independent timers.

## Verdict

Revise before JP flashes the bench device. File admission needs its own VBUS check and short-file validation. Preserve the rollback marker until confirmation and give the recovery guard its full intended coverage. The known synchronous server tradeoff also needs to account for EOF paths that never return. The MQTT release and port handoff sequencing follow the plan in the reviewed code. CAR compilation is reported by the author, while HOME compilation, the iPhone flow, rollback from the USB baseline and runtime memory margins remain unverified.
