# Code review: companion WiFi OTA (`fd7bfe3`)

Reviewer: Neon
Model: gemini-4-neon
Reasoning effort: high

Independent code review of commit `fd7bfe3` (`git diff 633eedd fd7bfe3`) on branch `feature/wifi-ota`, checked against `docs/wifi_ota_plan.md` (v5), the companion codebase, ElegantOTA 3.1.7, ESP32 Arduino core 3.3.11, and XPowersLib.

## Summary of findings

| ID | Severity | Confidence | File and line                    | Short title                                                                  |
|----|----------|------------|----------------------------------|------------------------------------------------------------------------------|
| F1 | high     | confirmed  | `src/ota/ota_verify.cpp:71-80`   | `NVS_EXPECT` deleted on pending boot, breaking new-rollback detection        |
| F2 | medium   | confirmed  | `src/ota/ota_update.cpp:339-378` | Missing VBUS check after MQTT wait and at `UPLOAD_FILE_START`                |
| F3 | medium   | confirmed  | `src/ota/ota_update.cpp:343-351` | Default `U_AES_DECRYPT_AUTO` turns bad magic byte into "Decryption error"    |
| F4 | low      | confirmed  | `src/ota/ota_update.cpp:424`     | Short files (1-15 bytes starting with `0xE9`) underflow `Updater.cpp`        |
| F5 | low      | confirmed  | `src/ota/ota_update.cpp:144-149` | `refreshIp()` allocates a `String` every 1 s and accepts an all-zero address |
| F6 | low      | confirmed  | `src/ota/ota_update.cpp:509-511` | `BIND_RETRY_MS` delays clean listener reopens after log download/USB replug  |
| F7 | low      | plausible  | `src/ota/ota_update.cpp:301-410` | Deep `loopTask` stack (8 KB) inside `handleStart()` and `handleUploadData()` |
| F8 | low      | plausible  | `src/ota/ota_update.cpp:97-99`   | Substring placeholder check in `credentialUsable()` can miss or over-reject  |

## Findings

### F1: `NVS_EXPECT` is removed on the pending boot before verification, breaking rollback detection

- **Severity:** high
- **Confidence:** **confirmed** (by reading `src/ota/ota_verify.cpp` and `src/ota/ota_update.cpp`)
- **File and line:** `src/ota/ota_verify.cpp:71-80` (and `src/ota/ota_verify.cpp:140-146`)
- **What is wrong:** `otaVerifyEarly()` unconditionally calls `prefs.remove(NVS_EXPECT)` whenever the key `"expect"` exists in NVS namespace `"ota"`, even when `pending` is `true` and `expected` matches `runningSlot`. That erases the expected-slot record at the very start of the unconfirmed firmware's first boot.
- **Concrete failure scenario on the device:** On Test 16 (broken build that crashes 10 s after boot), Test 17 (power cut in the first minute), Test 18 (hang in `setup()` after `otaVerifyEarly()`), or an unhealthy PMIC/display reboot at 60 s:
  1. Running `app0` commits the update to `app1`, writes `ota/expect = "app1"`, and restarts.
  2. `app1` boots, enters `setup()`, and calls `otaVerifyEarly()`. Because `expected == "app1" == runningSlot`, `rolledBackNow` is `false`, and line 77 immediately deletes `ota/expect` from NVS.
  3. Ten seconds later, `app1` crashes (or loses power, or hangs until the 90 s guard restarts it). The bootloader marks `app1` aborted and rolls back to `app0`.
  4. `app0` boots and calls `otaVerifyEarly()`. Because `app1` already deleted `ota/expect`, `prefs.isKey("expect")` is `false`, `rolledBackNow` remains `false`, `OTA_VERIFY state=rolled_back` is never logged, and `/` omits `(this boot)` on the rollback boot. Test 16 fails as written.
- **Suggested fix:** Keep `NVS_EXPECT` intact while `pending && strcmp(expected, runningSlot) == 0`, and delete it only when:
  1. `strcmp(expected, runningSlot) != 0` in `otaVerifyEarly()` (setting `rolledBackNow = lastInvalid[0] != 0` so a USB flash that resets `otadata` with a stale NVS key cannot falsely report a rollback); or
  2. `!pending` in `otaVerifyEarly()` (cleans up a stale key if power was lost right after marking valid); or
  3. `esp_ota_mark_app_valid_cancel_rollback() == ESP_OK` in `otaVerifyLoop()` (normal confirmation).

### F2: Missing fresh VBUS checks after `waitMqttReleased()` and at `UPLOAD_FILE_START`

- **Severity:** medium
- **Confidence:** **confirmed** (by reading `src/ota/ota_update.cpp` against plan section 3.3)
- **File and line:** `src/ota/ota_update.cpp:339-346` and `src/ota/ota_update.cpp:361-378`
- **What is wrong:** Plan 3.3 specifies checking USB power *"at `/ota/start`, at file admission, before writes (at most every 500 ms), and just before the commit."* Two checks are missing:
  1. `handleStart()` checks VBUS at line 307, then spends up to 18 s in `waitMqttReleased()` without checking VBUS again before calling `Update.begin()` and replying `200 OK`.
  2. `handleUploadData()` does not call `sessionPowerOk()` in `UPLOAD_FILE_START`. It only checks VBUS in `UPLOAD_FILE_WRITE` once `now - lastVbusCheckMs >= 500`.
- **Concrete failure scenario on the device:** If USB power is pulled right after `/ota/start` (within 500 ms) or during a multi-second `waitMqttReleased()`, `UPLOAD_FILE_START` admits the upload without a fresh VBUS read and `UPLOAD_FILE_WRITE` erases and writes SPI flash sectors on battery for up to 500 ms (or for the entire file if a small upload finishes within 500 ms) before `UPLOAD_FILE_WRITE` or `handleUploadDone()` catches the loss.
- **Suggested fix:** Re-check `sessionPowerOk()` (and `sessionDeadlinePassed()`) after `waitMqttReleased()` before `Update.begin()` (returning HTTP 409 / `failSession`), and call `sessionPowerOk()` (plus `sessionDeadlinePassed()`) in `UPLOAD_FILE_START` right after admission, updating `lastVbusCheckMs = millis()` and calling `server.dropClient()` on failure before any flash write occurs.

### F3: `UpdateClass` defaults to `U_AES_DECRYPT_AUTO`, misreporting an invalid file as `"Decryption error"`

- **Severity:** medium
- **Confidence:** **confirmed** (by reading `src/ota/ota_update.cpp:343-351` and core 3.3.11 `libraries/Update/src/Updater.cpp:90, 497-501, 614-641`)
- **File and line:** `src/ota/ota_update.cpp:343-351`
- **What is wrong:** Core 3.3.11 compiles `Updater.cpp` without `UPDATE_NOCRYPT`, and `UpdateClass::UpdateClass()` initializes `_cryptMode = U_AES_DECRYPT_AUTO` with `_cryptKey = nullptr`. When the first 4096-byte flash block does not begin with `0xE9` (`ESP_IMAGE_HEADER_MAGIC`), `UpdateClass::_writeBuffer()` treats it as an encrypted OTA image (`Updater.cpp:616`), calls `_decryptBuffer()`, fails because `_cryptKey` is null, and aborts with `UPDATE_ERROR_DECRYPT` (`"Decryption error"`) instead of reaching `UPDATE_ERROR_MAGIC_BYTE` (`"Wrong Magic Byte"` at `Updater.cpp:638`).
- **Concrete failure scenario on the device:** In Test 3 (uploading random bytes named `.bin`), the board rejects the file at the first 4 KB block and restarts on the old firmware, but the overlay, SD log (`error=13`), and serial output report `"write_failed / Decryption error"` instead of the expected `"Wrong Magic Byte"`.
- **Suggested fix:** Call `Update.setCryptMode(U_AES_DECRYPT_NONE);` in `handleStart()` right after `Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)` succeeds (guarded with `#ifndef UPDATE_NOCRYPT` if portability is desired).

### F4: Short uploads (1-15 bytes starting with `0xE9`) hit an unsigned underflow in core `Updater.cpp`

- **Severity:** low
- **Confidence:** **confirmed** (by reading `src/ota/ota_update.cpp:424` and core 3.3.11 `libraries/Update/src/Updater.cpp:635-677, 777-780, 938-954`)
- **File and line:** `src/ota/ota_update.cpp:424`
- **What is wrong:** `handleUploadDone()` only rejects `bytesReceived == 0`. If a file of 1 to 15 bytes starts with `0xE9`, `Update.write()` buffers it without flushing, and `Update.end(true)` flushes `_buffer` with `_bufferLen < 16`. In `Updater.cpp:646, 673-674`, `skip` is `ENCRYPTED_BLOCK_SIZE` (16), so `_bufferLen - skip` underflows `size_t` to `0xFFFFFFF1..0xFFFFFFFF`. For lengths 4, 8, or 12, that wrapped length is divisible by 4, so `_chkDataInBlock()` reads past `_buffer` across memory until a crash.
- **Concrete failure scenario on the device:** Uploading a tiny corrupted or test file of 4, 8, or 12 bytes whose first byte is `0xE9` panics the board inside `Update.end(true)` instead of returning a clean `"Update failed"` restart.
- **Suggested fix:** Reject uploads smaller than an ESP32 image header (e.g., `bytesReceived < 32` or `< 4096`) in `handleUploadDone()` instead of only `bytesReceived == 0`.

### F5: `refreshIp()` allocates a `String` every second and exposes an all-zero address

- **Severity:** low
- **Confidence:** **confirmed** (by reading `src/ota/ota_update.cpp:144-149, 513, 523-526`)
- **File and line:** `src/ota/ota_update.cpp:144-149`
- **What is wrong:** While listening, `otaLoop()` calls `refreshIp()` every 1000 ms, which calls `WiFi.localIP().toString()` (allocating and freeing a heap `String` every second, including during Live video feeds where internal heap largest-block margin is ~4 KB). In addition, if `WiFi.localIP()` is all zeros during a DHCP transition, `toString()` yields a non-empty string, so `otaVisibleIp()` returns it and displays it on the dashboard.
- **Concrete failure scenario on the device:** Continuous 1 Hz heap alloc/free churn on the main task during Live video, and a brief all-zero address on `ui_labelBatteryVoltage` if `WL_CONNECTED` is observed before DHCP finishes.
- **Suggested fix:** Format the four octets of `IPAddress` directly into `ip` with `snprintf` (as `src/diagnostics/diagnostics_retrieval_ui.cpp:166-167` already does) and set `ip[0] = 0` when `static_cast<uint32_t>(addr) == 0`.

### F6: `BIND_RETRY_MS` delays clean port 80 reopens after a log download or USB replug

- **Severity:** low
- **Confidence:** **confirmed** (by reading `src/ota/ota_update.cpp:151-179, 509-512`)
- **File and line:** `src/ota/ota_update.cpp:509-511`
- **What is wrong:** `openListener()` records `lastBindTryMs = millis()` on every bind attempt, including successful ones, and `closeListener()` leaves `lastBindTryMs` unchanged. When the listener returns to `State::Off` cleanly (after a log download ends, after a synchronous `diaghttp::start()` failure, or after a brief USB unplug/replug), `otaLoop()` still enforces `millis() - lastBindTryMs >= BIND_RETRY_MS` (5 s) if the prior `openListener()` ran less than 5 s earlier.
- **Concrete failure scenario on the device:** In Test 8 (quick back-to-back log download / failed start and OTA) or Test 12 (quick USB unplug/replug right after boot), port 80 and the dashboard IP stay off for up to 5 seconds even though port 80 is free.
- **Suggested fix:** Only throttle retries after a failed bind: `if (!bindFailedReported || millis() - lastBindTryMs >= BIND_RETRY_MS) openListener();` (or reset `lastBindTryMs = 0` in `closeListener()`).

### F7: Deep `loopTask` stack usage (8 KB limit) inside `handleStart()` and `handleUploadData()`

- **Severity:** low
- **Confidence:** **plausible** (confirmed stack frame sizes from code; exact peak depends on compiler inlining and LVGL/SPI flash call depth)
- **File and line:** `src/ota/ota_update.cpp:301-410` (and `src/net/net_module.cpp:287-388`, `src/diagnostics/diagnostics_network.cpp:120-135`, `src/diagnostics/sd_diagnostics.cpp:1307-1326`)
- **What is wrong:** `loopTask` runs with core 3.3.11's default `8192`-byte stack (`CONFIG_ARDUINO_LOOP_STACK_SIZE`), and nothing measures its high-water mark. Two OTA handlers add substantial depth on top of `WebServer::handleClient()` / `_parseRequest()` / `_parseForm()`:
  1. `handleStart()` calls `waitMqttReleased()` -> `netMainTick()` (whose frame holds `mqttowner::Result`, `mqttowner::Rx` at 532 B, `char fields[456]`, and calls `diag::recordAt()` which allocates a 512 B `Event` on the stack, ~1.7 KB combined) as well as `lv_timer_handler()` / `lv_refr_now()`.
  2. `handleUploadData()` runs inside `_parseForm()` (five `String` locals plus `fastBoundary` VLA) -> `_uploadWriteByte()` -> `std::function` and calls `diagnet::event()` (~1 KB stack via `fields[456]` + `Event[512]`), `Update.write()` (SPI flash driver), and `showOverlay()` -> `lv_refr_now()`.
- **Concrete failure scenario on the device:** If `netMainTick()` processes a completion result during `waitMqttReleased()` or if `showOverlay()` / `diagnet::event()` triggers deep LVGL/GFX/flash frames during an upload, `loopTask` could approach or overflow 8192 bytes and panic with a stack canary trip.
- **Suggested fix:** Log `uxTaskGetStackHighWaterMark(nullptr)` at the end of `handleStart()` and in `handleUploadDone()` during bench Tests 2 and 7; if headroom is below ~1.5 KB, either raise `SET_LOOP_TASK_STACK_SIZE(12288)` or defer `stopProducers()`/`waitMqttReleased()` out of the HTTP handler (or log `OTA_UPLOAD` after `handleClient()`).

### F8: `credentialUsable()` substring heuristic can miss placeholders or reject valid passwords

- **Severity:** low
- **Confidence:** **plausible** (secret templates are off-limits by security rules; checked `ota_update.cpp:86-99` and `companion_large`'s `maintenance.cpp:510`)
- **File and line:** `src/ota/ota_update.cpp:97-99`
- **What is wrong:** `credentialUsable()` checks `!containsNoCase(value, "your") && !containsNoCase(value, "change")`. Unlike `companion_large` (`maintenance.cpp:510`, which checks for `"<fill in>"`), this heuristic would accept a placeholder such as `"<fill in>"` or `"TODO"`, while silently disabling OTA if JP chooses a real passphrase containing `"change"` (e.g. `"exchange"`) or `"your"`.
- **Concrete failure scenario on the device:** Either OTA stays unexpectedly disabled at boot if JP's chosen credential contains one of those substrings (visible only on serial), or a template placeholder in angle brackets is accepted as a live credential.
- **Suggested fix:** Check exact known placeholder strings (or reject `<` / `>`) rather than broad case-insensitive English word substrings.

## Answers to review questions (1-12)

### 1. Plan conformance (sections 3.1-3.13)

Most of plan v5 is implemented faithfully. Deviations found:

- **3.11 (F1):** `NVS_EXPECT` is removed in `otaVerifyEarly()` on the pending boot itself instead of on confirmation/rollback, breaking new-rollback detection.
- **3.3 (F2):** Fresh VBUS is not checked at `UPLOAD_FILE_START` (file admission) or between `waitMqttReleased()` and `Update.begin()`.
- **3.2 / Test 3 (F3):** `Update.setCryptMode(U_AES_DECRYPT_NONE)` is omitted, so bad-magic uploads report `"Decryption error"` instead of `"Wrong Magic Byte"`.
- **3.2:** Invalid MD5 in `handleStart()` (`src/ota/ota_update.cpp:319`) returns HTTP 400 without logging `OTA_REFUSED`, unlike every other refusal in `handleStart()`.
- **3.2:** `handleStart()` refusal order matches plan 3.2 (login -> state/calibration/safety timer/pending verify/USB export/log retrieval/MQTT faulted -> fresh VBUS -> `mode=fr` -> MD5 32 hex -> safety timer start checked before Armed). `hasUpload()`, second-file terminal failure, `upload_incomplete` after `handleClient()`, saving `Update.getError()` before `Update.abort()`, and sending the HTTP reply before closing the client all match plan 3.2.
- **3.11 / 3.13:** `handleRoot()` (`src/ota/ota_update.cpp:272-274`) checks `if (lastInvalid[0])`, which would display `"none"` if `rolledBackNow` were true with an empty `lastInvalid` (whereas `otaVerifyEarly()` handles that case with `"unknown"`). Fixing F1 to require `lastInvalid[0] != 0` keeps them consistent.
- **3.11:** Unhealthy restart in `otaVerifyLoop()` (`src/ota/ota_verify.cpp:128-136`) closes SD logs and restarts, but does not call `netShutdown()` or `USBSerial.flush()`.
- **HOME build:** No `#ifdef CAR`/`HOME` divergence exists in `src/ota/`; only `companion.ino:2572` passes `cfg.carBuild = false` for HOME, so HOME should compile identically to CAR.

### 2. WebServer and ElegantOTA on core 3.3.11

- **Route precedence:** Confirmed in `WebServer.cpp:379-387` and `Parsing.cpp:131-137`. `_addRequestHandler()` appends to `_firstHandler.._lastHandler` and `_parseRequest()` stops at the first handler whose `canHandle()` returns `true`. Because `otaInit()` registers `/`, `/ota/start`, and `/ota/upload` before calling `ElegantOTA.begin()`, ElegantOTA's `/ota/start` and `/ota/upload` handlers are shadowed and never execute; only ElegantOTA's `/update` handler runs (with Basic auth and `setAutoReboot(false)`; `ElegantOTA.loop()` is never called).
- **Upload handler call sequence:** Confirmed in `Parsing.cpp:496-561` and `WebServer.cpp:447-459`:
  - Normal upload: `UPLOAD_FILE_START` -> zero or more `UPLOAD_FILE_WRITE` (every 1436 B plus a final flush, which can be 0 B when file size is a multiple of 1436 or empty) -> `UPLOAD_FILE_END` -> trailer `--\r\n` -> `handleUploadDone()`.
  - Mid-upload disconnect: `_uploadReadByte()` returns `-1` -> `_parseFormUploadAborted()` fires `UPLOAD_FILE_ABORTED` -> `_parseForm()` returns `false` -> `handleUploadDone()` is skipped -> `otaLoop()` sees `State::Restarting` and calls `performRestart()`.
  - Non-multipart POST: `RequestHandlersImpl.h:124-129` invokes `handleUploadData()` via `raw()` with `_currentUpload == nullptr`. `hasUpload()` safely returns early; `handleUploadDone()` sees `!hasUpload()` and replies `400 "Not a file upload"`. (Note: unauthenticated raw POSTs receive 400 rather than 401.)
  - Multipart POST with no file part: `_parseForm()` returns `true` with `_currentUpload == nullptr`; `hasUpload()` in `handleUploadDone()` catches it safely with 400.
  - Second file part: `UPLOAD_FILE_START` sees `uploadAdmitted == true`, calls `failSession("second_file")` and `server.dropClient()`, causing the next `_uploadReadByte()` to return `-1` and abort immediately without overwriting `failReason`.
  - **Core parser caveat:** In `Parsing.cpp:430-565`, if a client sends a malformed trailer after `UPLOAD_FILE_END` (not `--`) and disconnects, the `while (1)` loop spins without checking `client.connected()`. The 4-minute `safetyTimer` is the effective backstop for this core bug.
- **`OtaWebServer` subclass:** Safe. `listening()` reads `NetworkServer::_listening`; `hasUpload()` tests `std::unique_ptr<HTTPUpload>` without dereferencing; `dropClient()` closes `_currentClient`'s fd. On failed bind, `openListener()` calls `server.stop()`, closing `NetworkServer::sockfd` so no lwIP fd is leaked.
- **`stop()` followed by `begin()`:** Confirmed in `WebServer.cpp:68-72, 505-515` and `NetworkServer.cpp:74-131, 163-179`. `WebServer::close()` keeps registered routes, `_nullDelay`, and header keys; `begin()` rebinds port 80 with `SO_REUSEADDR = 1`.
- **Duplicate header (minor):** `WebServer::_prepareHeader()` (`WebServer.cpp:668`) always adds `Connection: close`, so `sendText()` and `handleRoot()` emit two `Connection: close` headers. Harmless in browsers, easy to drop.

### 3. Session states and restart

- No code path leaves the board stuck in `Armed` or `Receiving`: `otaLoop()` enforces `SESSION_MS` (3 min) and VBUS while `Armed`/`Receiving`, `UPLOAD_FILE_WRITE` checks both during transfers, `serviceClient()` turns any admitted upload without `handleUploadDone()` into `"upload_incomplete"`, and `safetyTimer` (4 min) covers a blocked parser.
- `Update.end(true)` cannot run twice: `handleUploadDone()` runs at most once per admitted upload, transitions to `State::Restarting`, and `otaLoop()` calls `[[noreturn]] performRestart()` immediately.
- Every non-safety exit from `Armed` runs `performRestart()`, which logs `OTA_END`, stops the listener, calls `netShutdown()`, shows the result overlay for 1.5 s, calls `diagnosticsClose(false)`, flushes `USBSerial`, and calls `ESP.restart()`. Every path reaching `State::Restarting` guarantees either `committed && !failReason` or `failReason != nullptr`.
- `safetyTimer` is never stopped once armed, which is safe because `SESSION_MS` (180 s) leaves a 60 s margin before `SAFETY_US` (240 s) for `performRestart()` (~2 s) to reset the chip.

### 4. MQTT release and producers (plan 3.6)

- **`waitMqttReleased()` vs `net_worker.cpp`:** Verified across all worker states (never started, `Idle`, `Online` adopted, `Online` pre-adopt with lease held, `Dns`, `Lease`, `Tcp`, `Tls`, `Mqtt`, `Subscribe`, queued `commandReady`, post-link-loss cleanup, and `Fault`). `netShutdown()` calls `mqttowner::invalidate(true)`, which sets `status.stop = true`, increments `epoch`, clears `connected` and queues, and sets `busy = true` if `Online`. Every active phase transitions through `Cleanup` to `Stopped` with `busy = false, lease = false, connected = false`. The 18 s timeout exceeds `TLS_MS` (15 s) and `SOCKET_MS` (5 s).
- **No reconnect during OTA:** `status.stop` is latched `true` permanently until reboot (`net_worker.cpp:407` blocks `request()`, line 460 blocks `takeRx()`, and `netCheckMqtt()`/`arbitrate()` also check `!otaActive()`). Minor cosmetic detail: if `arbitrate()` trips `Phase::Fault` during `waitMqttReleased()`, `netMainTick()` shows `reconnectNotice` above `overlay` briefly until `performRestart()` brings `overlay` back to foreground.
- **`imageFetcherCancel()` and shared `WiFiClientSecure`:** Safe. Both `videoStreamStop("ota")` and `imageFetcherCancel("ota")` run on the main task (never concurrent with blocking `httpClient.GET()`). `videoStreamStop()` closes and drops `vidClient` first; `imageFetcherCancel()` ends the diagnostic span, clears `pendingEndpoint` and all display/handover flags, and calls `cleanupImageRequest()` (`httpClient.end()`, `httpsClient.stop()`, hides widget, frees PSRAM buffers, zeros `img_dsc`, sets `HTTP_IDLE`). That leaves `httpsClient` closed and its mbedTLS buffers freed.

### 5. Rollback (`ota_verify.cpp`, plan 3.11)

- **Hook:** `extern "C" bool verifyRollbackLater() { return true; }` in `ota_verify.cpp:15` matches the weak C definition in `esp32-hal-misc.c:285`, deferring `initArduino()`'s immediate `esp_ota_mark_app_valid_cancel_rollback()`.
- **`PENDING_VERIFY` and recovery guard:** Correctly detected via `esp_ota_get_state_partition()`. Arming the 90 s `esp_timer` guard at the top of `setup()`, kicking it at most once per second in `runBackgroundTick()` and `loop()` up to the 15-minute cap, and calling only `esp_restart()` in the `esp_timer` callback is safe (`CONFIG_ESP_TIMER_TASK_STACK_SIZE = 8192`). Deleting the guard on confirmation prevents any later interaction with `millis()` wraparound.
- **Health checks:** `initIOExpander()`, `initTouch()`, `initPSRAM()`, and `initIMU()` halt on failure and are caught by the 90 s guard; `initPMIC()` and `initDisplay()` record real results into `g_pmicOk` and `g_displayOk`, catching failures at setup + 60 s. WiFi and MQTT are excluded, so offline boots still confirm cleanly. Minor gap: add `USBSerial.flush()` (and optionally `netShutdown()`) before `esp_restart()` in `otaVerifyLoop()` line 135 so the `unhealthy` message is not truncated on serial.
- **NVS expected slot:** Broken by **F1** (see above).
- **USB flash (`otadata` state):** Inspected core 3.3.11's `boot_app0.bin`: sector 0 has `ota_seq = 1`, `ota_state = 0xFFFFFFFF` (`ESP_OTA_IMG_UNDEFINED`), valid CRC; sector 1 is erased. On a USB-flashed boot, `pending` is `false` and `otaVerifyStateName()` is `"valid"`. Using `esp_restart()` rather than `esp_ota_mark_app_invalid_rollback_and_reboot()` on an unhealthy pending image is actually advantageous on a first OTA after USB flash, because the ESP-IDF bootloader accepts `ESP_OTA_IMG_UNDEFINED` as a fallback target (still worth confirming on hardware in Test 16).

### 6. I2C and power

- `readVbusChecked()` (`companion.ino:1534-1543`) matches `XPowersAXP2101::isVbusIn()` (`XPowersAXP2101.tpp:251-254, 307-310`: `STATUS1` bit 5 set and `STATUS2` bit 3 clear) while propagating `-1` from `XPowersCommon::readRegister()` (`XPowersCommon.tpp:283-287`) instead of masking I2C errors.
- Every `i2c_mutex` user in `companion.ino` and `src/imu/imu_module.cpp` runs on the main task; `readVbusChecked()` releases the mutex before any LVGL or flash call, so no deadlock with IMU, PMIC, or touch is possible.
- The `-1` path refuses `/ota/start` immediately, tolerates one unknown reading during a session before failing on the second consecutive unknown, and in `handleUploadDone()` (`sessionPowerOk() && (vbusUnknownStreak == 0 || sessionPowerOk())`) guarantees a fresh `vbus == 1` with at most one retry before `Update.end(true)`. See **F2** for the missing checks after `waitMqttReleased()` and at `UPLOAD_FILE_START`.

### 7. Port 80 handoff (plan 3.5)

- The level-based rule in `otaLoop()` matches plan 3.5: closes when `!vbusPresent`, WiFi down, `logRetrievalActive()`, or `poweringDown`, and keeps port 80 open across `Armed`/`Receiving`.
- `otaReleasePort80()` is called in `logRetrievalEnter()` (`src/diagnostics/diagnostics_retrieval.cpp:70`) on the main task after all refusal checks (including `otaActive()`) and synchronously closes both `_currentClient` and `_server` before `diaghttp::start()` wakes `log_http_ctl`, so `httpd_start()` will never find port 80 still bound by `WebServer`.
- After a log download ends (or fails asynchronously), `logRetrievalActive()` remains `true` until `diaghttp::stopped()` confirms `httpd_stop()` completed, after which `otaLoop()` reopens the listener (subject to the minor delay noted in **F6**).

### 8. Calibration (plan 3.10)

- Moving `calibrationBusy()` to `calibration.cpp`, tracking both `gravityStabilizing` and `forwardStabilizing` in `calibrationCountdownPending()`, setting `CALIB_ERROR` on all failure returns of `calibComputeRotation()`, and re-reading `currentState = calibGetState()` in `updateCalibration()` (`companion.ino:1263`) work cleanly with no regression in the normal calibration flow: `"Computation Failed"` stays on screen instead of being overwritten by CASE 3, and neither OTA nor log download gets wedged after a failed computation.

### 9. Label (plan 3.9)

- `updateVoltageLabel()` (`companion.ino:1612-1625`) is the sole remaining writer to `ui_labelBatteryVoltage`. Calling it at the top of `updateBatteryInfoUI()` before the early return ensures IP, listener, and calibration-pause changes appear within 200 ms even at a steady voltage, while keeping the 0.01 V hysteresis.
- `lv_obj_align(ui_labelBatteryVoltage, LV_ALIGN_LEFT_MID, 160, -167)` in `initUIHandlers()` (`companion.ino:2212`) preserves the vertical position (`y = -167` from vertical mid matches `LV_ALIGN_CENTER` `y = -167`), aligns left at x 160, and persists for the boot because `_ui_screen_change()` passes `auto_del = false` and `ui_Screen1_screen_destroy()` is never called.

### 10. Gates

All competing paths were checked and are properly gated during `otaActive()`:

- Late WiFi retry (`companion.ino:2619`), `configureMqttFromJoinedWifi()` (`2642`), `netCheckMqtt()` (`net_module.cpp:232`), MQTT lease arbitration (`net_module.cpp:292`), MQTT RX dispatch (blocked by `status.stop = true`), and `updateConnectionStatusUI()` (`companion.ino:1745`).
- `screenMemoryUpdate()` (`companion.ino:2665`), `imageFetcherLoop()`, `prepareForRequest()`, `requestLatestImage()`, `buttonBack_event_handler()`, and `videoStreamStart()`.
- `logRetrievalEnter()` (`ota_busy`), `diagnosticsUsbCommand()` (`busy`), `gravityCalButton_event_handler()`, `forwardCalButton_event_handler()`, and both normal (`allowSleep`) and `TEST_POWER` sleep/shutdown checks (`companion.ino:2687, 2719`).
- The full-screen clickable `overlay` on `lv_layer_top()` blocks touches to underlying widgets.

### 11. Resource and concurrency issues

- **Stack:** See **F7** (8 KB `loopTask` stack during `handleStart()` and `handleUploadData()`).
- **Heap and `String` churn:** See **F5** (`refreshIp()` 1 Hz `String` allocation). `handleRoot()` builds HTML in a fixed `char page[768]`, though `server.send(200, "text/html", page)` still copies it into one temporary `String`.
- **Blocking and concurrency:** `waitMqttReleased()` blocks up to 18 s while servicing `netMainTick()` and `lv_timer_handler()`; the upload blocks inside `handleClient()` while refreshing the overlay every 500 ms and checking VBUS/deadline. No data race with Core 0 tasks (`mqtt_owner`, `log_http_ctl`, WiFi events) or with `sd_logger` (Core 1, no flash/NVS calls).

### 12. Simplifications

- **Remove dead `prevUiVoltage` in `updateBatteryInfoUI()`** (`companion.ino:1643, 1674, 1715`): `updateVoltageLabel()` already owns voltage hysteresis and redraws, so `prevUiVoltage` only defeats the early return with no visible work done.
- **Drop redundant `server.sendHeader("Connection", "close")`** (`src/ota/ota_update.cpp:183, 286`): `WebServer::_prepareHeader()` adds it automatically.
- **Use `server.send_P(200, "text/html", page, strlen(page))`** in `handleRoot()` (`src/ota/ota_update.cpp:287`) to avoid the temporary `String` copy of the 425-byte page.
- **Guard `closeListener()` on `state == State::Listening`** (`src/ota/ota_update.cpp:170-179`) so `otaReleasePort80()` / `otaPowerDown()` do not call `lwip_close(-1)` when already `State::Off`.

## Verdict

The implementation is clean, well-structured, and closely follows plan v5 across port 80 handoff, MQTT release, media/sleep/calibration gates, and `WebServer` safety, with **three concrete defects to fix before flashing**: **F1** (high) breaks rollback-this-boot detection on Tests 16-18 because `otaVerifyEarly()` deletes `NVS_EXPECT` on the pending boot before confirmation; **F2** (medium) skips the planned VBUS checks after `waitMqttReleased()` and at `UPLOAD_FILE_START`, allowing brief flash writes on battery; and **F3** (medium) leaves `UpdateClass` in `U_AES_DECRYPT_AUTO`, turning Test 3's invalid-file magic-byte failure into `"Decryption error"`. Fixing F1-F3 (plus the small cleanups F4-F6 and bench-measuring the `loopTask` stack watermark for F7) will leave the branch ready for JP's bench tests.
