# Code review prompt: WiFi beacon timeout (inactive time)

Project: `E:\DataJPL\arduino\arduino_maker\companion`, branch `fix/wifi-inactive-time`.
This is a **code review** of the uncommitted diff (`git diff` plus the new files
`src/net/wifi_tuning.h` and `src/net/wifi_tuning.cpp`). The diff compiles with profile
`amoled-1-8-core-3-3-11` (ESP32 core 3.3.11); JP has not flashed it yet.

## Security rules

- Never open secret files, not even a few lines: `secrets.h`, `secrets_private.*` (including
  `secrets_private.example.h` and `secrets_private.cpp`), `shared_data.h`, `private/`, `build/`,
  `logs/`, and the raw logs under `docs/car_testing/evidence/` (gitignored).
- Write `<redacted>` for any IP address, URL, token or password you would quote.
- Review only: do not edit any other file, do not commit, do not build or flash. The build folder
  is shared with JP's VS Code builds.

## Read first

1. `AGENTS.md` (companion) and `E:\DataJPL\arduino\arduino_maker\AGENTS.md`.
2. The plan the code implements: `docs/wifi_inactive_time_plan.md` (version 2, with JP's decisions
   in section 7). The design reviews behind it: `docs/wifi_inactive_time_review_codex.md`,
   `docs/wifi_inactive_time_review_Neon.md`.
3. The diff, and around it: `companion.ino` (`trySecondSSID()`, setup WiFi retry loop, late retry
   in `loop()`, `setup()` around `initWiFi()`), `src/net/net_module.cpp` (`netInit()` event hook,
   `netMainTick()`, `netMqttHealth()`), `src/diagnostics/sd_diagnostics.*` (`NET_HEALTH`),
   `src/diagnostics/diagnostics_network.*` (`diagnet::event`).
4. Core 3.3.11 sources if needed:
   `C:\Users\photo\AppData\Local\Arduino15\internal\esp32_esp32_3.3.11_b0d8b7bad2896d0b\libraries\WiFi\src\`
   and IDF 5.5 headers:
   `C:\Users\photo\AppData\Local\Arduino15\internal\esp32_esp32-arduino-libs_idf-release_v5.5-07e9bf49-v1_21c23afdf7\esp32s3\include\`.

## Questions

1. Does the code match plan version 2 (sections 3.1-3.5)? Anything missing or different?
2. `wifiTuningApply()`: are the get, set-if-different, readback and error paths right, including
   `WiFi.begin()` failing its start wait? Is calling the beacon handler registration there safe
   (default event loop present, registered once, retried after failure)?
3. The GOT_IP flag and `wifiTuningTick()` in `netMainTick()`: any race, missed recheck, or repeated
   logging? Is the `otaActive()` guard right? Does `netMainTick()` run during setup's WiFi waits?
4. The beacon timeout handler: anything unsafe for the default event loop task?
5. `WiFi.setSleep(false)` before `initWiFi()`: does it reach every STA start in core 3.3.11,
   including after `WiFi.disconnect(true)` and the late retry?
6. `NET_HEALTH`: format and arguments match, buffer size enough, no truncation risk?
7. Log records: fields useful for the bench and car tests in plan section 5? Serial output fine?
8. Anything that could hurt the board: stack, heap, loop gaps, flash writes (the value is saved to
   WiFi NVS), HOME builds, other profiles.

## Output

Write the review to `docs/wifi_inactive_time_code_review_<reviewer>.md` (Codex:
`docs/wifi_inactive_time_code_review_codex.md`; Neon: `docs/wifi_inactive_time_code_review_Neon.md`).

Start with the title, then these lines right after it, with your real values:

```text
Reviewer: <Codex or Neon>
Model: <model>
Reasoning effort: <effort>
```

For each finding give: the file and line, what is wrong, the concrete failure scenario, and how sure
you are (confirmed by reading code, or plausible). Then answer the questions. End with a verdict:
ready to flash, ready with changes (list them), or not ready.
