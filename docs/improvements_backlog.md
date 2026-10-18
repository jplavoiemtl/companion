# Improvements Backlog

Possible improvements to companion found while porting it to the larger board (companion_large,
`../ESP32-S3-Touch-LCD-3.5/`). Nothing here is planned yet: JP decides when and whether to improve
companion, and each item gets its own plan and test when it does. Items fixed in companion_large
first say so, so the fix can be carried back.

Started 2026-10-14. Add items as they are found, with where they came from.

## IMU

### 1. The inclinometer does not use the gyro

- **Where:** `src/imu/imu_module.cpp`, `computeFusedAngles()` (lines 641-668 on commit `149d468`).
- **What:** step 1 integrates the gyro (`integrateGyroAngles()`), but step 4 fuses the *previous
  output angle* (`pitch_angle`, `roll_angle`) with the accelerometer angle:
  `out_pitch = alpha * pitch_angle + (1 - alpha) * pitch_accel`. The gyro-integrated angle is never
  used, so the result is a low-pass filter of the accelerometer, not a gyro/accelerometer
  complementary filter. Braking, acceleration and turns therefore still disturb the angles (the turn
  freeze in `updateInclinometerWithFreeze()` works around part of it).
- **Also to check when fixing:** the sign of the gyro integration for each axis
  (`pitch_gyro += gyro_horiz * dt`): with the inertial basis (forward, left, up) a top-away tilt gives
  a positive gyro prediction but a negative accelerometer pitch (Codex review of the companion_large
  plan, Q3).
- **Found by:** Codex design review of the companion_large plan, 2026-10-14
  (`ESP32-S3-Touch-LCD-3.5/doc/Companion_Large_review_codex.md`, Q3 caveat), confirmed by Claude.
- **Status:** companion_large ported it unchanged (JP, 2026-10-14), then **replaced it with a
  gyro-assisted filter** (companion_large S8c, 2026-10-17: real tilts 95 % in 0.9-1.5 s instead of
  7-35 s, plus a gyro gain fix through the chip's own calibration). **Backport note with everything
  needed: `docs/gyro_tilt_filter_backport.md`.**

## G-meter

### 2. The 0.4 g scale is not a circle

- **Where:** `companion.ino`, `updateGMeterDisplay()` (lines 1262-1271 on commit `149d468`).
- **What:** the lateral offset is scaled by half the screen **width** (224 px) and the longitudinal
  offset by half the screen **height** (184 px), while the circle radius is 184 px. A lateral 0.4 g
  therefore lands outside the circle: lateral readings reach the edge at about 0.33 g, longitudinal
  ones at 0.4 g, and diagonals are distorted before the radial clipping.
- **Fix idea:** use the circle radius for both axes (`dx = radius * horiz / 0.4`,
  `dy = radius * vert / 0.4`), then clip radially; generate the tick marks from the same scale.
- **Found by:** Codex design review of the companion_large plan, 2026-10-14 (finding F3),
  confirmed by Claude.
- **Status:** open in companion_large too (decided at its step S7; Claude recommends fixing).

## Code comments

### 3. Comments contradict the IMU sign conventions

- **Where:** `src/imu/imu_module.cpp` (`acc_inertial` comments: "negative = down/accel"),
  `calibration.cpp` (the stationary vector is named and commented "down" but points up in the
  accelerometer readings).
- **What:** the operations give: `vert` positive = forward acceleration (dot moves down), `horiz`
  positive = acceleration to the left (dot moves right), `up` about +1 g at rest. The comments say
  otherwise.
- **Fix idea:** correct the comments only (no behavior change).
- **Found by:** Codex design review of the companion_large plan, 2026-10-14 (Q3).

## Stills (image fetcher)

### 4. Back tap during a download can use a freed buffer

- **Where:** `src/image/image_fetcher.cpp`, `processHTTPResponse()`, receive loop (the
  `lv_timer_handler()` call every 4096 bytes) and `screen2_event_handler()` (unload).
- **What:** if the back button is tapped exactly while the image body is arriving, the click is
  handled inside the receive loop; the Screen2 unload frees `jpeg_buffer_psram` and resets the
  state, then the loop continues and reads into the freed (null) buffer or starts decoding it.
  Rare: the window is tens of ms at home, about half a second on cellular.
- **Fix:** after the `lv_timer_handler()` call, return if the request is no longer receiving or the
  buffer is gone (one line; applied in companion_large S4).
- **Found by:** Codex code review of companion_large S4, 2026-10-15 (F2), confirmed by Claude.

### 5. A queued request survives leaving Screen2

- **Where:** same file, `screen2_event_handler()` (unload) does not clear `pendingEndpoint`.
- **What:** a Latest or Back request queued while the loop is busy elsewhere (in companion_large: the
  boot WiFi waits) still runs after the user left Screen2; the hidden still then keeps
  `imageFetcherHasPendingDisplay()` true, which denies MQTT reconnect leases until restart. In normal
  running the queued request starts within milliseconds, so it needs a boot-time sequence.
- **Fix:** clear `pendingEndpoint` on unload (applied in companion_large S4).
- **Found by:** Codex code review of companion_large S4, 2026-10-15 (F3), confirmed by Claude.

## Live feed

### 6. A cancelled HTTPS still can make the next feed start fail once

- **Where:** `src/image/image_fetcher.cpp`, `screen2_event_handler()` (unload) frees the still's
  buffers but does not close the HTTP/TLS connection; `src/video/video_stream.cpp`,
  `ensureConnected()` reuses a connected shared client.
- **What:** leave a still while its HTTPS body is still arriving, then tap the camera button at
  once: the feed reuses the half-read connection, reads the leftover JPEG bytes as its response
  headers and stops with a header overflow. No crash; the failed start closes the connection, so a
  second tap works.
- **Fix idea:** on cancelling an unfinished still, `httpClient.end()` and stop the shared TLS
  client before clearing the state.
- **Found by:** Codex code review of companion_large S5, 2026-10-15 (F2). Not changed in
  companion_large (harmless, rare; proven code left as is).

### 7. A larger frame in the middle of a feed would free a buffer LVGL still shows

- **Where:** `src/video/video_stream.cpp`, `decodeFrame()` (buffer growth) and the
  `lv_timer_handler()` call before `displayFrame()`.
- **What:** if a later frame were larger than the first, the decode buffer is freed and
  reallocated while the image widget still points at the old one until the next display. Cannot
  happen with a fixed `height` request (every frame has the same size).
- **Fix idea:** detach or hide the image source before freeing, or refuse a size change.
- **Found by:** Codex code review of companion_large S5, 2026-10-15 (F3). Not changed.
