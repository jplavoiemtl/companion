# Design review prompt: WiFi beacon timeout (inactive time)

Project: `E:\DataJPL\arduino\arduino_maker\companion`, branch `fix/wifi-inactive-time`.
This is a **design review**: no code has been written yet.

## Security rules

- Never open secret files, not even a few lines: `secrets.h`, `secrets_private.*` (including
  `secrets_private.example.h` and `secrets_private.cpp`), `shared_data.h`, `private/`, `build/`,
  `logs/`, and the raw logs under `docs/car_testing/evidence/` (gitignored).
- Write `<redacted>` for any IP address, URL, token or password you would quote.
- Review only: do not edit any other file, do not commit, do not build or flash.

## Read first

1. `AGENTS.md` (companion) and `E:\DataJPL\arduino\arduino_maker\AGENTS.md` (shared rules).
2. The plan: `docs/wifi_inactive_time_plan.md`.
3. The evidence: entry F013 at the end of `docs/car_testing/field_journal.md`, and
   `docs/wifi_disconnect_carplay_analysis_Neon.md`.
4. Code:
   - `companion.ino`: `connectToWiFi()`, `trySecondSSID()`, the setup WiFi retry loop, the late
     WiFi retry in `loop()`, `WiFi.setSleep(false)`, the shutdown path with `WiFi.mode(WIFI_OFF)`.
   - `src/net/net_module.cpp` (WiFi event hook, MQTT configure and checks), `src/net/mqtt_owner*`
     and `src/net/mqtt_client/OwnedPubSubClient.*` (keepalive and socket timeout).
   - `src/diagnostics/diagnostics_network.cpp` (WiFi event logging, its callback rules).
   - `src/image/`, `src/video/`, `src/ota/`, `src/diagnostics/diagnostics_http.cpp` for timers
     that could fire during a silent hotspot gap.
5. Core 3.3.11 WiFi library: `C:\Users\photo\AppData\Local\Arduino15\internal\esp32_esp32_3.3.11_b0d8b7bad2896d0b\libraries\WiFi\src\`
   (`STA.cpp`, `WiFiSTA.cpp`, `WiFiGeneric.cpp`). IDF 5.5 headers:
   `C:\Users\photo\AppData\Local\Arduino15\internal\esp32_esp32-arduino-libs_idf-release_v5.5-07e9bf49-v1_21c23afdf7\esp32s3\include\esp_wifi\include\`
   (`esp_wifi.h`, `esp_wifi_types_generic.h`).

## Context

JP keeps wireless CarPlay on. With it on, companion disconnects from the iPhone hotspot about 5
times per driving hour, mostly `beacon_timeout` at strong signal. With it off, about 0.5 times. The
plan raises the ESP32 station inactive time from the 6 s default to 15 s, applied after every
`WiFi.begin()`, with a recheck on each `WIFI_GOT_IP`, and logs `WIFI_EVENT_STA_BEACON_TIMEOUT` to
count gaps the board rides through. Changing the CarPlay dongle or using wired CarPlay is out of
scope (JP's decision): do not recommend them.

## Questions

Answer the seven questions in section 6 of the plan. Also:

- Check the plan's claims against the code and the core sources: the four `WiFi.begin()` call
  sites, that `WiFi.disconnect(true)` deinitializes the driver, that WiFi is started when
  `WiFi.begin()` returns, and that the driver's own reconnect keeps the driver.
- Check the plan's reading of the evidence (section 2) and the expected effect (section 4). Is any
  number or inference wrong?
- Anything else that would make the change fail, hurt the board (memory, stack, loop gaps, event
  task), or make the field test unreadable.

## Output

Write the review to `docs/wifi_inactive_time_review_<reviewer>.md` (Codex:
`docs/wifi_inactive_time_review_codex.md`; Neon: `docs/wifi_inactive_time_review_Neon.md`).

Start with the title, then these lines right after it, with your real values:

```text
Reviewer: <Codex or Neon>
Model: <model>
Reasoning effort: <effort>
```

For each finding give: the file and line (or plan section), what is wrong, the concrete failure
scenario, and how sure you are (confirmed by reading code, or plausible). Then answer each question.
End with a verdict: ready to implement, ready with changes (list them), or not ready.
