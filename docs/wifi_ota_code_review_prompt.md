# Code review prompt: companion WiFi OTA

Shared prompt for both reviewers (Codex and Neon), 2026-12-06. Written by Claude for JP.

## What to review

The WiFi OTA implementation: firmware update from Safari on JP's iPhone over port 80, with
ElegantOTA 3.1.7, USB power only, and an app rollback check. It implements the accepted plan
`docs/wifi_ota_plan.md` (v5). Both design review rounds are done and their findings were resolved
in the plan (sections 9 and 10). **This is the code review:** find what would fail on the device,
where the code differs from the plan, and what is needlessly complex.

- Repository: `E:\DataJPL\arduino\arduino_maker\companion`, branch `feature/wifi-ota`. Run commands
  from there (`Set-Location E:\DataJPL\arduino\arduino_maker\companion`) or with absolute paths.
- **The code is committed** (commit `fd7bfe3`, on top of the plan commit `633eedd`). Review the code
  diff with `git diff 633eedd fd7bfe3` (or `git show fd7bfe3`). The plan and earlier reviews are in
  `633eedd` and are context, not under review.
- Read `E:\DataJPL\arduino\arduino_maker\companion\AGENTS.md` and the shared rules
  `E:\DataJPL\arduino\arduino_maker\AGENTS.md` yourself first.
- **Review only:** do not edit any project file other than your own review file, do not commit, do
  not build or flash (the build folder is shared with JP's VS Code builds).

Already checked by Claude: the CAR build compiles on core 3.3.11 with no warnings (2,348,034 bytes,
74 % of the 3 MB app slot), and `nm` on the ELF shows `T verifyRollbackLater` (strong, unmangled), so
the rollback hook overrides the core's weak one. The HOME build has not been compiled yet. Nothing
has run on a board yet.

## Security rules (mandatory)

**Never open, print, grep or list the contents of secret files, not even a few lines:**

- `secrets.h`, `secrets_private.h`, `secrets_private.cpp`, `secrets_private.example.h` (all
  gitignored; the template is gitignored too and may hold real values), and any `secrets*` file in
  `ESP32-S3-Touch-LCD-3.5`;
- the `build/` folders (compiled images and `sdkconfig` embed the credentials);
- `logs/` and any gitignored raw evidence.

Rule of thumb: open only files tracked by git (`git ls-files`), plus the library and core folders
below. What you need from the secrets is described here instead: `secrets.h` selects the build
(`#define CAR` or `HOME`), the MQTT ports and topics, and the MQTT client ID;
`secrets_private.h/.cpp` hold the WiFi credentials, server addresses, TLS certificates and the image
API token, and JP adds `OTA_USERNAME` and `OTA_PASSWORD` there (`companion.ino` defaults them to `""`
when missing). Do not quote any IP address, URL, token or password you might see anywhere; write
`<redacted>` instead.

## Files to read

New files:

- `src/ota/ota_update.h`, `src/ota/ota_update.cpp`: listener, routes, session states, power checks,
  port 80 handoff, restart.
- `src/ota/ota_verify.h`, `src/ota/ota_verify.cpp`: rollback hook, recovery guard, health window,
  NVS expected slot.

Changed files (see the diff):

- `companion.ino`: health flags (`g_pmicOk`, `g_displayOk`), `runBackgroundTick()` kick,
  calibration countdown flags and `calibrationCountdownPending()`, `readVbusChecked()`,
  `updateVoltageLabel()` and the label re-anchoring, `updateConnectionStatusUI()`,
  `goToDeepSleep()` / `goToShutdown()`, `setup()` (`otaVerifyEarly`, `otaVerifySetHealth`, `otaInit`,
  `otaVerifySetupComplete`), `loop()` (`otaVerifyKick`, `otaVerifyLoop`, `otaLoop`, and the
  `!otaActive()` gates).
- `calibration.h/.cpp` (`calibrationBusy()`, `CALIB_ERROR` on a failed computation),
  `src/net/net_module.h/.cpp` (`netMqttReleased()`, MQTT gates), `src/image/image_fetcher.h/.cpp`
  (`imageFetcherCancel()`, gates), `src/video/video_stream.cpp`,
  `src/diagnostics/diagnostics_retrieval.cpp`, `diagnostics_retrieval_ui.cpp`,
  `diagnostics_usb.cpp`.
- Context, unchanged: `src/net/net_worker.cpp` (MQTT worker on core 0, phases),
  `src/diagnostics/diagnostics_http.cpp` (log download server on port 80),
  `src/diagnostics/sd_diagnostics.cpp` (`diagnosticsClose()`), `ui/ui_Screen1.c` (read only, never
  edited).

Reference implementation (read only): companion_large in
`E:\DataJPL\arduino\arduino_maker\ESP32-S3-Touch-LCD-3.5`, `companion_large/src/maint/maintenance.cpp`.

Libraries and core (read only):

- ElegantOTA 3.1.7:
  `C:\Users\photo\AppData\Local\Arduino15\internal\ElegantOTA_3.1.7_6d870838b3b9248c\ElegantOTA\src`
- ESP32 core 3.3.11:
  `C:\Users\photo\AppData\Local\Arduino15\internal\esp32_esp32_3.3.11_b0d8b7bad2896d0b`
  (`libraries/WebServer`, `libraries/Update`, `cores/esp32`, and the prebuilt `tools/esp32-arduino-libs`
  for `esp_ota_ops.h` and the sdkconfig of `esp32s3`).
- LVGL 8.4.0: `C:\Users\photo\Documents\Arduino\libraries\lvgl`.

## Specific questions

1. **Plan conformance.** Does the code do what plan v5 sections 3.1-3.13 say, including every check
   listed in 3.2 (order of refusals in `handleStart`, fresh VBUS, `mode=fr`, MD5 format, safety timer
   start checked before Armed, `hasUpload()`, second file terminal, `upload_incomplete` after
   `handleClient`, `Update.getError()` saved before abort, reply before close)? List every
   deviation.
2. **WebServer and ElegantOTA on core 3.3.11.** Are our routes really matched before ElegantOTA's?
   Are the upload data and done handlers called in the order the code assumes, including when the
   client disconnects mid-upload, sends no file, sends two files, or sends a non-multipart POST? Is
   `OtaWebServer` (subclass exposing `_server`, `_currentUpload`, `_currentClient`) used safely?
   Does `WebServer::stop()` followed by `begin()` work for the reopen after a log download?
3. **Session states and restart.** Can any path leave the board in Armed or Receiving forever, run
   `Update.end()` twice, or restart without the result overlay and `diagnosticsClose(false)`? Is the
   safety `esp_timer` always stopped or always fatal as intended?
4. **MQTT release and producers (plan 3.6).** Is `waitMqttReleased()` correct against the worker's
   real phases in `net_worker.cpp`? Can the worker reconnect during the update despite the gates? Is
   `imageFetcherCancel()` safe when a still or a TLS request is mid-flight, and does it free the
   shared `WiFiClientSecure` correctly for the video module?
5. **Rollback (`ota_verify.cpp`, plan 3.11).** Is the hook right, is PENDING_VERIFY detected right,
   is the recovery guard (90 s kick, 15-minute cap, callback `esp_restart`) safe from an `esp_timer`
   callback, and is the NVS expected-slot method correct for detecting a rollback after the
   bootloader aborts the image? Can a healthy first boot fail to be marked valid, or an unhealthy one
   be marked valid? What happens on a board flashed by USB (otadata state)?
6. **I2C and power.** `readVbusChecked()` from the loop task during an upload: mutex use, timeouts,
   the -1 path, and the one-retry rule in the done handler. Any deadlock with the IMU, PMIC or touch
   code?
7. **Port 80 handoff (plan 3.5).** Is the listen rule applied correctly in `otaLoop()`, and is
   `otaReleasePort80()` called early enough that `httpd_start` never finds the port bound? Does the
   listener come back after the log download ends?
8. **Calibration (plan 3.10).** `calibrationBusy()` moved to `calibration.cpp`, the two countdown
   flags, `CALIB_ERROR` on a failed computation, and `updateCalibration()` re-reading the state: any
   regression in the normal calibration flow?
9. **Label (plan 3.9).** `updateVoltageLabel()` with 0.01 V hysteresis and the IP suffix: any path
   that still overwrites `ui_labelBatteryVoltage`, and is the re-anchoring
   `lv_obj_align(ui_labelBatteryVoltage, LV_ALIGN_LEFT_MID, 160, -167)` applied once and kept?
10. **Gates.** Any path that starts network, media, NVS or sleep work during an update that the
    gates miss (WiFi reconnect loops, screen memory, image fetcher Back/Latest, video, MQTT callback,
    USB log commands)?
11. **Resource and concurrency issues:** stack use in the HTTP handlers (`handleStart` runs LVGL and
    the MQTT wait inside the handler), heap, String churn, blocking calls on the loop task, races
    with the core 0 tasks.
12. **Simplifications:** anything that could be removed or written more simply without losing
    safety.

You may run read-only commands and small Python or Node scripts. Do not build.

## Output

Start the review with a title, then exactly these lines (use your real model and effort):

```text
Reviewer: <Codex or Neon>
Model: <model>
Reasoning effort: <effort>
```

Then, for each finding: an ID (F1, F2, ...), severity (high, medium, low), the file and line, what
is wrong, the concrete failure scenario on the device, a suggested fix, and how sure you are
(**confirmed** by reading code, or **plausible**). Then answers to questions 1-12 that are not
already covered by a finding, then simplifications, then a one-paragraph verdict.

Output files (each reviewer writes only its own):

- Codex: `docs/wifi_ota_code_review_codex.md`
- Neon: `docs/wifi_ota_code_review_Neon.md`
