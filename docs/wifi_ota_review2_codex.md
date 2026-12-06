# companion WiFi OTA v4 design review

Reviewer: Codex
Model: gpt-6.2-sol
Reasoning effort: high

Static review of plan v4 against `main` at `9127ca1`, the first-round reviews, the tracked companion and companion_large sources, and the installed core and libraries. The pinned ElegantOTA 3.1.7 page sends firmware mode `fr` and the MD5 to `/ota/start`, then posts a multipart field named `file` to `/ota/upload`. The stock page can therefore use the two companion-owned routes. Bench behavior, including timing, power loss, and measured memory headroom, remains unverified.

## First-round findings

| §9 | Finding                                   | Status          | Second-look assessment                                                                                                                             |
| -- | ----------------------------------------- | --------------- | -------------------------------------------------------------------------------------------------------------------------------------------------- |
| 1  | Own the start route                       | Partly resolved | Route ownership, firmware mode, and MD5 order are correct. Require successful timer arming before stopping producers (R4).                         |
| 2  | Raw and empty uploads                     | Partly resolved | The zero-byte guard is specified. Raw rejection must occur before the upload accessor and must bound body handling (R2).                           |
| 3  | Complete request and aborted upload       | Partly resolved | Commit belongs in POST completion. Core completion alone gives a weaker guarantee than §3.2 claims (R3).                                           |
| 4  | USB power throughout                      | Resolved        | Checked reads, bounded unknown handling, and cancellation between requests cover the original cases. Clarify the observation limit at commit (R4). |
| 5  | Port 80 handoff and bind                  | Partly resolved | The worker handoff, bind check, and one-time registration are sound. The listener predicate conflicts with Armed (R1).                             |
| 6  | Listener on USB boot                      | Resolved        | Level-based startup covers an already-powered boot. Test 12 checks the observed behavior.                                                          |
| 7  | Calibration busy and countdown            | Partly resolved | Active states exclude terminal states. The two current countdowns need shared ownership or separate flags (R9).                                    |
| 8  | Overlay rotation                          | Resolved        | Screen 2 unload restores rotation. Load the dashboard synchronously before measuring the overlay.                                                  |
| 9  | Producer release and interaction gates    | Partly resolved | The still cancel and modal overlay are specified. MQTT quiescence and a previously reserved USB reader need explicit handling (R5–R6).             |
| 10 | Live memory trough                        | Partly resolved | The threshold now applies during Live. The measurement needs the existing probe window and matching heap caps (R10).                               |
| 11 | Deadlines, forced restart, and SD close   | Partly resolved | The restart sequence is sound. Header and trailer parsing can bypass the clean deadline, and the timer start result needs a check (R2–R4).         |
| 12 | Label placement and refresh               | Resolved        | The x=160 anchor and the composer outside the battery early return address the reported cases.                                                     |
| 13 | Idle delay, credentials, and page caching | Resolved        | Disable the idle delay, require two populated credentials, and serve a minimal fresh status page.                                                  |
| 14 | Firmware build identity                   | Resolved        | Keep one firmware build identity across views. The existing diagnostics tag describes the log format.                                              |
| —  | USB boot selector                         | Resolved        | The standard upload recipe supplies the stock selector, and the flasher always writes it. Test 11 verifies JP’s VS Code path.                      |
| —  | Rollback                                  | Partly resolved | The installed core supports the intended state transition. Bound pending boot and report rollback history accurately (R7–R8).                      |

## Second-look findings

### R1 — High — Keep the listener open across the two OTA requests

**Confirmed —** Plan §§3.1–3.2 and 3.5. The stock page waits for the GET response before it sends the POST. The level rule permits listening only in Off or Listening, but the start route changes state to Armed. If reconciliation closes the listener on that transition, Safari can get a successful start response followed by a refused upload connection. MQTT has already been stopped and the board will wait for its session deadline.

Use the level rule to open and close the idle listener. Once Armed, retain the bound listener and service the upload POST until the active session exits. Refuse duplicate starts and define how observed USB or WiFi loss ends the active session. Stop accepting clients on entry to Restarting, after submitting any final response.

### R2 — High — Bound request parsing before login and during upload

**Confirmed —** Plan §§3.2 and 3.4. Core `Parsing.cpp:44–73, 139–243, 412–493`, `RequestHandlersImpl.h:91–129`, `WebServer.cpp:443–459`, and `Stream.cpp:31–41`. Header parsing precedes application authentication, per-read waits can keep renewing, and multipart field parsing ignores the declared length. The default raw callback also shares the file callback. Disabling raw handling alone sends a non-multipart body down a different path that buffers it before route completion.

A slow or interrupted request outside a file part can hold the sketch task, including IMU updates, VBUS polling and LVGL. The four-minute timer is absent before an admitted session, and a file-write deadline cannot interrupt a parser stalled outside that callback. Choose an HTTP admission and parsing path with a total time and size bound for headers and body, an early raw refusal before the upload accessor, and cancellation outside file writes. A pre-session timeout should release the connection and let the board continue normal operation. Keep the forced restart as the active-session fallback.

### R3 — High — Require verified request completion and account for parser exits

**Confirmed —** Plan §3.2. Core `Parsing.cpp:412–424, 488–494, 543–589, 620–626` and `WebServer.cpp:443–459, 493–498`. The final handler runs after the parser accepts a closing boundary, but the parser disregards multipart Content-Length and does not verify the closing line terminator. Some parse failures return before either the file-abort callback or POST completion runs. A dropped request can therefore leave an Armed session waiting for the full timeout, and handler entry alone cannot establish that the entire declared body arrived.

Tie commit to one authenticated, nonempty file in the same request with validated body framing. Track the admitted request through the parser return, explicitly reject a second file, and treat an admitted parse failure as terminal even when neither callback runs. Add bench cases for a disconnect before file admission and around final framing. The selected slot should stay unchanged on both failures.

### R4 — Medium — Check the timer start and specify the VBUS observation limit

**Confirmed —** Plan §§3.2–3.4 and core `Updater.cpp:728–740, 766–789`. A timer handle only proves creation succeeded. Confirm the one-shot was armed before terminal producer shutdown and unwind to Listening if arming fails before shutdown. Once MQTT shutdown is requested, use the same restart path for every terminal failure. Keep the original start timestamp across both HTTP requests.

The VBUS check immediately before `Update.end(true)` is the last software power observation. That call may flush the last block and validate the image before selecting the slot. With a battery present, USB can disappear inside that interval and slot selection can still succeed. Specify the policy as sampled VBUS through the last pre-commit check, or require a design with commit-time power enforcement if JP needs a hard guarantee across the flash operation. For an unknown read during receiving, hold the write until the bounded retry gives a definite present result.

### R5 — Medium — Define the MQTT shutdown acknowledgement

**Confirmed —** Plan §3.6. `src/net/net_module.cpp:249–252` and `src/net/net_worker.cpp:71–89, 109–119, 231–243, 319–347, 379–415`. A worker that is already idle can remain in Idle after stop is requested. A worker that has never connected may never have been created. A cancelled DNS wait can also leave a resolver callback outstanding after worker-side cleanup.

Waiting only for Stopped would turn a normal update with an unavailable broker into a restart before upload. Define the acknowledgement for a never-started worker, an already quiescent worker, and a worker that actually owned a socket. Require no queued or in-flight work that can reopen the transport and preserve abandoned DNS callback storage until its callback completes. If §3.6 requires the resolver itself to be drained, observe that condition separately. Test idle/no broker and active reconnect as distinct cases.

### R6 — Medium — Refuse OTA while a USB diagnostic reader is reserved

**Confirmed —** Plan §§3.2 and 3.6. `src/diagnostics/diagnostics_usb.cpp:298–357`, `src/diagnostics/diagnostics_reader.cpp:51–62`, and `src/diagnostics/diagnostics_retrieval.cpp:45–56, 79–80`. A standalone USB log command can reserve the reader while browser retrieval remains Off. Gating future commands after Armed leaves that existing reservation and its asynchronous work in place. JP could start Safari OTA during a USB export and have the restart cut off the export.

Check `diagnosticsUsbTransferActive()` at start admission, before latching Armed, and return busy while the reader is queued or active. Retain the proposed gate against new diagnostic work once Armed.

### R7 — High — Give pending firmware a recovery path through setup

**Confirmed —** Plan §3.11. Core `esp32-hal-misc.c:285–288, 314–328` uses the weak C-linkage hook. The installed S3 `sdkconfig.h:404, 1740` enables rollback under both macro names. `Updater.cpp:235–241, 728–740` selects the inactive partition and then calls `esp_ota_set_boot_partition()`. Inspection of that routine in the installed `libapp_update.a` confirms it validates the image and writes state zero into the OTA selector, which is `ESP_OTA_IMG_NEW` in `esp_flash_partitions.h:68–83`. The bootloader moves that state to PENDING_VERIFY on first boot and aborts it on the following boot if still unconfirmed. The Arduino Update path therefore supports rollback and bypasses the pending-image admission check documented for `esp_ota_begin()`. Keep the explicit pending check before any producer is stopped.

A setup hang can leave the board stuck without the reset rollback needs. Existing expander, touch, PSRAM, and IMU initialization paths can wait indefinitely, and PMIC and display setup can return after reporting an error (`companion.ino:1936–1941, 1964–1970, 2002–2025, 2416–2419`, `src/imu/imu_module.cpp:148–152`). Start an independent pending-boot deadline before those calls, require actual local init results and sustained loop progress, and handle the result of `esp_ota_mark_app_valid_cancel_rollback()` before declaring valid or reopening OTA admission. A state-query failure should have an explicit policy, including the normal USB case where no OTA state exists. Keep the healthy path within the deadline even with the hotspot off or broker unavailable. Current `setup()` waits for network startup and can take the battery shutdown path before reaching the loop (`companion.ino:2245–2265, 2284–2291, 2474–2497`).

Add a first-OTA bench case with a yielding setup hang after the standard USB baseline, an offline healthy boot, and refusal of a second update while pending. The standard USB selector seeds app0 as UNDEFINED. Verify its actual fallback on JP’s board as part of the first-OTA case, before testing fallback to a previously confirmed OTA slot.

### R8 — Medium — Report historical invalid slots as history

**Confirmed —** Plan §3.11 and `esp_ota_ops.h:386–404`. The API reports the last partition with an INVALID or ABORTED record. It does not identify what happened on the current boot. On a normal reboot after an earlier rollback, the old record can still be present and generate another `rolled_back` event. Show the last rejected slot and its state as history. Reserve a current-boot rollback event for a transition established with a prior pending-slot record or equivalent evidence.

### R9 — Medium — Track both calibration countdowns

**Confirmed —** Plan §3.10 and `companion.ino:1090–1132, 1140–1193`. Gravity and forward currently have independent timers. With a saved gravity calibration, both callbacks can schedule while the calibration state still looks idle. A shared Boolean cleared by either timer or cancellation can temporarily lose the other pending timer. Keep a single owned countdown and refuse a second, or track both and derive busy from either. Cover leaving the calibration screen during a countdown and check that the listener resumes after cancellation and after terminal states.

### R10 — Medium — Use the existing Live probe to score the memory gate

**Confirmed —** Plan §3.7. `src/diagnostics/diagnostics_probes.cpp:46–69, 97–150` already samples a window and reports the lowest sampled largest block and the sample gap. `src/video/video_stream.cpp:355–390, 786–876` opens Live and Live TLS windows. The historical probe uses INTERNAL, while the MQTT gate uses INTERNAL with 8BIT (`src/net/net_worker.cpp:260–262`). A periodic or before-and-after `[MEM]` line can miss a short TLS trough.

Score test 9 from the existing windowed measurement with the same capability mask in the reference and OTA runs. Include the sample gap and confirm remote MQTT and Live TLS are both active. Add a run with Safari loading the page during Live, since idle and after-use samples do not exercise concurrent parser allocations or the sketch task stall.

## Verdict

Revise v4 before coding. Keep port 80 open from the accepted start through the upload POST, require bounded HTTP parsing and verified completion before commit, and define how OTA waits for MQTT quiescence and excludes an existing USB log transfer. The installed core supports rollback through Arduino Update. Add a bounded recovery path through setup and verify the first fallback from a USB-flashed baseline before relying on rollback in the car.
