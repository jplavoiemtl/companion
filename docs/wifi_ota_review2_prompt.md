# Second-look prompt: companion WiFi OTA plan v4

Shared prompt for both reviewers (Codex and Neon), 2026-12-06. Written by Claude for JP.

## What to review

`docs/wifi_ota_plan.md` **version 4**, revised after the first design review. **No code exists
yet.** This is a second look, not a full new review:

1. For each first-round finding, say whether v4 resolves it correctly: plan section 9 lists them,
   and the first reviews are `docs/wifi_ota_review_codex.md` and `docs/wifi_ota_review_Neon.md`.
2. Review what is **new in v4** for problems it introduces:
   - companion's own `/ota/start` and `/ota/upload` routes, with the commit moved to the POST
     completion handler (3.2);
   - the checked VBUS reading with an "unknown" result (3.3);
   - the deadline checked inside the upload, the restart path, and the safety timer (3.4);
   - the level-based listener rule, the bind check through a `WebServer` subclass, and the port 80
     handoff order (3.5);
   - the producer stops: `imageFetcherCancel()`, the MQTT idle acknowledgement, and the gate list
     (3.6);
   - the memory trough gate (3.7) and the dashboard load before the overlay (3.8);
   - the label at x 160 and its composer (3.9), and `calibrationBusy()` plus the countdown flag
     (3.10);
   - **the rollback check (3.11)**: `verifyRollbackLater()` returning true, marking valid after 60 s
     of local health, refusing a new update while pending, and detecting a rolled-back boot. Check it
     against core 3.3.11 (`cores/esp32/esp32-hal-misc.c` `initArduino()`), the ESP32-S3 prebuilt
     `sdkconfig.h` (`CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`), and the `Update` library: does
     `Update.end(true)` leave the new image in the state the bootloader treats as new or pending, and
     does the Arduino `Update` path (not `esp_ota_begin`) interact correctly with rollback?
3. Anything still missing that would make the first bench or car test fail.

- Repository: `E:\DataJPL\arduino\arduino_maker\companion`, branch `main` (the plan and review files
  are uncommitted there). Read `AGENTS.md` there and the shared `E:\DataJPL\arduino\arduino_maker\AGENTS.md`.
- **Review only:** do not edit any project file, do not commit, do not build or flash (the build
  folder is shared with JP's VS Code builds).

## Security rules (mandatory)

**Never open, print, grep or list the contents of secret files, not even a few lines:**

- `secrets.h`, `secrets_private.h`, `secrets_private.cpp`, `secrets_private.example.h`, and any
  `secrets*` file in `ESP32-S3-Touch-LCD-3.5`;
- the `build/` folders (compiled images and `sdkconfig` embed the credentials);
- `logs/` and any gitignored raw evidence.

In the two repositories, open only files tracked by git (`git ls-files`), plus the untracked plan,
prompt and review files under `docs/wifi_ota_*`. Do not quote any IP address, URL, token or password
you might see anywhere; write `<redacted>`. The secrets hold the WiFi credentials, server addresses,
TLS certificates, the image API token and, after this plan, `OTA_USERNAME` and `OTA_PASSWORD`.

## Sources (read only)

- companion: `companion.ino`, `calibration.h/.cpp`, `src/diagnostics/` (retrieval, HTTP server, SD
  writer, `diagnostics_retrieval_ui.cpp` for `calibrationBusy()`), `src/net/`, `src/image/`,
  `src/video/`, `ui_Screen1.c` (repository root, SquareLine-generated, never edited).
- companion_large (`E:\DataJPL\arduino\arduino_maker\ESP32-S3-Touch-LCD-3.5`):
  `companion_large/src/maint/maintenance.cpp`, `doc/Companion_Large_S6_Plan.md`.
- ElegantOTA 3.1.7:
  `C:\Users\photo\AppData\Local\Arduino15\internal\ElegantOTA_3.1.7_6d870838b3b9248c\ElegantOTA\src`
- ElegantOTA 4.0.0: `C:\Users\photo\Documents\Arduino\libraries\ElegantOTA\src`
- ESP32 core 3.3.11:
  `C:\Users\photo\AppData\Local\Arduino15\internal\esp32_esp32_3.3.11_b0d8b7bad2896d0b`
  (`cores/esp32`, `libraries/WebServer`, `libraries/Network`, `libraries/Update`, `tools/flasher.py`).
- ESP32-S3 prebuilt libraries for 3.3.11:
  `C:\Users\photo\AppData\Local\Arduino15\internal\esp32_esp32s3-libs_3.3.11_ba83f23909dcc681`
  (for example `qio_opi/include/sdkconfig.h`, and `include/` for the `esp_ota_ops.h` and bootloader
  headers).
- LVGL 8.4.0 is the version companion builds with; the shared `Documents\Arduino\libraries\lvgl` may
  be newer, so check its version before relying on it.

You may run read-only commands and small Python or Node scripts (each finishing within 60 s). Do not
build.

## Output

Start with a title, then exactly these lines (your real model and effort):

```text
Reviewer: <Codex or Neon>
Model: <model>
Reasoning effort: <effort>
```

Then:

1. A table of the first-round findings (section 9 numbering): resolved, partly resolved, or not
   resolved, with one line each.
2. New findings, IDs R1, R2, ...: severity (high, medium, low), plan section and/or source file:line,
   what is wrong, the concrete failure scenario on the device, and **confirmed** (read in code) or
   **plausible**.
3. A one-paragraph verdict: ready to code, or what must change first.

Output files (each reviewer writes only its own, and creates it):

- Codex: `docs/wifi_ota_review2_codex.md`
- Neon: `docs/wifi_ota_review2_Neon.md`
