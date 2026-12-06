# Design review prompt: companion WiFi OTA plan

Shared prompt for both reviewers (Codex and Neon), 2026-12-06. Written by Claude for JP.

## What to review

The design plan `docs/wifi_ota_plan.md` (version 3, approved by JP for review): firmware update over
WiFi from Safari on JP's iPhone, ported from companion_large's S6 OTA step. **No code exists yet.**
Review the design against the real companion code, companion_large's tested implementation, and the
library and core sources. Find what would fail on the device, what is missing, and what is
needlessly complex.

- Repository: `E:\DataJPL\arduino\arduino_maker\companion`, branch `main` (the plan is an
  uncommitted file there). Run commands from there (`Set-Location E:\DataJPL\arduino\arduino_maker\companion`)
  or with absolute paths.
- Read `E:\DataJPL\arduino\arduino_maker\companion\AGENTS.md` and the shared rules
  `E:\DataJPL\arduino\arduino_maker\AGENTS.md` yourself first.
- **Review only:** do not edit any project file, do not commit, do not build or flash (the build
  folder is shared with JP's VS Code builds).

## Security rules (mandatory)

**Never open, print, grep or list the contents of secret files, not even a few lines:**

- `secrets.h`, `secrets_private.h`, `secrets_private.cpp`, `secrets_private.example.h` (all
  gitignored in companion; the template is gitignored too and may hold real values), and any
  `secrets*` file in `ESP32-S3-Touch-LCD-3.5`;
- the `build/` folders (compiled images and `sdkconfig` embed the credentials);
- `logs/` and any gitignored raw evidence.

Rule of thumb: in the two repositories, open only files tracked by git (`git ls-files`), plus the
two untracked files `docs/wifi_ota_plan.md` and `docs/wifi_ota_review_prompt.md`. What you need from
the secrets is described here instead: `secrets.h` selects the build (`#define CAR` or `HOME`), the
MQTT ports and topics, and the MQTT client ID; `secrets_private.h/.cpp` hold the WiFi SSIDs and
passwords (`ssid1`/`ssid2`), the server addresses and ports, the TLS certificates and the image API
token. The plan adds `OTA_USERNAME` and `OTA_PASSWORD` there. Do not quote any IP address, URL,
token or password you might see anywhere; write `<redacted>` instead.

## Files to read

companion (this repository):

- `docs/wifi_ota_plan.md`: the plan under review.
- `companion.ino`: `setConnectionStatusLabels()` (line 45), `runBackgroundTick()` (701),
  `updatePowerStatus()` (1503, VBUS polling under `i2c_mutex`), `updateBatteryInfo()` (1534, voltage
  label), `goToDeepSleep()` (1786), `goToShutdown()` (1829), `initUIHandlers()` (2097), `setup()`
  (2344), `loop()` (2503), the WiFi connection and reconnect code (about 690-1050 and 2520-2560).
- `src/diagnostics/diagnostics_http.cpp` and `diagnostics_retrieval.cpp`: the SD log download server
  (`esp_http_server` on port 80, its lifecycle worker task, entry refusals, `usb_power_lost` exit).
- `src/net/net_module.h` and `net_worker.cpp` (`netShutdown()`, MQTT worker on core 0),
  `src/image/image_fetcher.h/.cpp`, `src/video/video_stream.h/.cpp`, `calibration.h/.cpp`,
  `src/diagnostics/sd_diagnostics.h/.cpp` (SD writer task, `diagnosticsClose()`).
- `ui/ui_Screen1.c`: read only (SquareLine-generated, never edited); the top row labels for plan 3.9.

companion_large (`E:\DataJPL\arduino\arduino_maker\ESP32-S3-Touch-LCD-3.5`, read only):

- `companion_large/src/maint/maintenance.cpp` and `maintenance.h`: the tested OTA implementation.
- `doc/Companion_Large_S6_Plan.md` and its reviews `doc/Companion_Large_S6_review_codex.md`,
  `doc/Companion_Large_S6_review2_codex.md`, `doc/Companion_Large_S6_code_review_codex.md`.
- `doc/Companion_Large_S10d_Plan.md` section 3.1: the port 80 handoff to its log download.

Libraries and core (read only):

- ElegantOTA 3.1.7 (the pinned version):
  `C:\Users\photo\AppData\Local\Arduino15\internal\ElegantOTA_3.1.7_6d870838b3b9248c\ElegantOTA\src`
- ElegantOTA 4.0.0 (later trial, plan 3.11): `C:\Users\photo\Documents\Arduino\libraries\ElegantOTA\src`
- ESP32 core 3.3.11 (companion's profile):
  `C:\Users\photo\AppData\Local\Arduino15\internal\esp32_esp32_3.3.11_b0d8b7bad2896d0b`
  (`libraries/WebServer`, `libraries/Update`, `cores/esp32`).
- LVGL 8.4.0: `C:\Users\photo\Documents\Arduino\libraries\lvgl` (`lv_font_montserrat_20.c`,
  `lv_obj_pos.c` for `lv_obj_align`).

## Specific questions

1. **ElegantOTA 3.1.7 with the own upload handler (plan 3.2).** Is the flow right on core 3.3.11:
   `onStart` from `/ota/start` before `Update.begin()`, our `/ota/upload` handler registered before
   ElegantOTA's, admission at `UPLOAD_FILE_START`, `Update.end(true)`, and our own restart (plan says
   ElegantOTA's reboot flag is never set)? Anything in 3.1.7 (MD5 hash, `mode` parameter, filesystem
   mode) that our handler must still honour or refuse?
2. **USB power only (plan 3.3).** Is starting and stopping the `WebServer` on VBUS changes safe
   (`WebServer::stop()` then `begin()` again, listening socket reuse)? Reading VBUS over I2C from the
   progress callback while the loop task is inside `handleClient()`: can `i2c_mutex` be held by
   another task (IMU, PMIC, touch) so that the read blocks or fails, and what should happen then?
   Is aborting with `Update.abort()` and restarting correct here?
3. **Port 80 handoff (plan 3.5).** With the log download's `esp_http_server` started by its own
   lifecycle worker task, is "stop the WebServer, then the log server starts; on retrieval exit start
   the WebServer again" race-free? Can `httpd_start` fail because the port is still bound? Is the
   order guaranteed given that the retrieval worker runs on another task?
4. **Time limits and restarts (plan 3.4, 3.2).** Does the 3-minute deadline plus a 4-minute
   `esp_timer` safety restart cover every way an upload can hang? The timer restart cannot close the
   SD log cleanly: is that acceptable or is there a better last resort? Is calling `netShutdown()` in
   `onStart` (inside the HTTP handler) safe, and does the MQTT worker on core 0 or the SD writer task
   cause trouble during flash writes?
5. **Memory (plan 3.6).** What does a listening `WebServer` cost on the internal heap and in lwIP
   sockets on this board, and could it hurt the remote live feed's TLS (largest block needed about
   16 KB contiguous)? Is the proposed gate enough?
6. **IP label (plan 3.9).** Check the width figures against the font and `ui/ui_Screen1.c`, and the
   re-anchoring with `lv_obj_align(ui_labelBatteryVoltage, LV_ALIGN_LEFT_MID, 180, -167)` in LVGL
   8.4 (coordinates, the 448 x 368 rotated UI, the motion icon on the right). Does anything else
   reposition or rewrite this label (screen loads, other code)?
7. **Calibration pause (plan 3.10).** Is "not serviced while a calibration runs" enough, and how
   should "a calibration runs" be detected reliably in companion's code?
8. **Gates and states (plan 3.1).** Are all paths that could start network or media work during an
   update covered (image fetcher, live feed, MQTT, log retrieval, sleep, shutdown, the WiFi
   reconnect sub-loops in `companion.ino`)?
9. **Missing or risky items:** app rollback (is `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE` set in core
   3.3.11's prebuilt bootloader for this board, and is it worth using?), the `otadata` trap (plan
   section 2), security of HTTP Basic login on the hotspot and the unauthenticated `/` status page,
   and anything else that would make the first car test fail.
10. **ElegantOTA 4.0.0 (plan 3.11):** from a first reading of its source, anything that would change
    the design now (for example a fixed refusal path, or `/ota/metadata` without login)?
11. **Simplifications:** anything in the plan that could be dropped or done more simply without
    losing safety.

You may run read-only commands and small Python or Node scripts (for example to recompute the label
widths from the font file). Do not build.

## Output

Start the review with a title, then exactly these lines (use your real model and effort):

```text
Reviewer: <Codex or Neon>
Model: <model>
Reasoning effort: <effort>
```

Then, for each finding: an ID (F1, F2, ...), severity (high, medium, low), the file and line (plan
section and/or source file:line), what is wrong, the concrete failure scenario on the device, and
how sure you are (**confirmed** by reading code, or **plausible**). Then answers to questions 1-11
that are not already covered by a finding, then ideas and simplifications, then a one-paragraph
verdict.

Output files (each reviewer writes only its own):

- Codex: `docs/wifi_ota_review_codex.md`
- Neon: `docs/wifi_ota_review_Neon.md`
