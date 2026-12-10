# Code review of WiFi station inactive time

Reviewer: Codex
Model: gpt-6.2-sol
Reasoning effort: high

Static review of the uncommitted diff and both new WiFi tuning files on
`fix/wifi-inactive-time` at `1dfab1d`. Compared with plan v2, both design reviews,
the installed Arduino core 3.3.11 and the bundled ESP-IDF 5.5 WiFi library.
The review prompt reports a successful compile for `amoled-1-8-core-3-3-11`.
Timing, memory margins and radio behavior still need bench evidence.

## Findings

### 1. Medium — The start-time power-save sample can precede the core's setting

**Location and confidence.** `src/net/wifi_tuning.cpp:65–76,83–95`,
`companion.ino:2558,2655–2662`. Confirmed ordering gap in Arduino
`STA.cpp:120–124,193–196,233,310–322` and
`NetworkEvents.cpp:96–110,123–155,233–242`. Frequency on the board is unmeasured.

The raw STA START handler sets the bit that releases `WiFi.begin()` before
posting the Arduino START event. A separate task processes that event and
calls `esp_wifi_set_ps()`. In a late join or the secondary join after a true
radio restart, the main task can sample the driver while it still reports
`min_modem`. The Arduino event task can then apply `none` before DHCP
completes. Because the GOT_IP recheck only checks inactive time and is silent
on a match, the boot's SD record can show the transient value as the only
power-save evidence. It can also miss a persistent power-save error after an
earlier successful sample. JP cannot use that record alone to accept or reject
the late-retry check in plan §5.1.

Keep the early call to `WiFi.setSleep(false)`. Record the driver power-save
mode on the first connected recheck after each STA start or join, even when
the inactive setting matches, and label the immediate post-begin sample
accordingly. The connected check can be one-shot for each start or join so
normal reconnects with matching values stay quiet. Arduino processes START
before GOT_IP on this path.

### 2. Medium — Handler registration can stay failed for an entire connected boot

**Location and confidence.** `src/net/wifi_tuning.cpp:34–42,78,83–95`.
Confirmed control flow. A transient registration or driver error is a
plausible trigger.

Registration runs from `wifiTuningApply()` and is skipped for
`ESP_ERR_WIFI_NOT_INIT` and `ESP_ERR_WIFI_NOT_STARTED`. If the first attempt
fails, the next explicit apply will retry. A boot that connects successfully
with the target already loaded has no further explicit apply, and the GOT_IP
check skips it because the current value matches. For example, a transient
allocation failure on a reboot that loaded 15 s leaves `bcn_timeouts=0`
through real beacon losses and automatic reconnects. The same gap exists if
an early apply skips registration and the next association already has the
target. The registration error record, when available, distinguishes the
failure from a valid zero.

Retry registration from the connected GOT_IP path while the handler is
unregistered, including when the setting matches. Keep it bounded to one
attempt per consumed notification, with no per-tick retries. Registration
can stay independent of the inactive-time read result because the default
loop already exists at that point.

### 3. Low — The USB bench procedure expects records produced only on SD

**Location and confidence.** `src/net/wifi_tuning.cpp:34–42,69–76,89–93`,
`src/diagnostics/diagnostics_network.cpp:104–113,120–134,204`,
`src/net/net_module.cpp:338`, `src/diagnostics/sd_diagnostics.cpp:69,872–885,1251`,
and plan §5.1 steps 1, 3, 4 and 7. Confirmed by reading the logging paths.

The new serial print shows target, before, readback, result, power save and
source. `WIFI_BCN_EVENT`, recheck read failures, `apply_us` and the periodic
`bcn_timeouts` appear in SD diagnostics. The named WiFi and MQTT transition
records in the plan also go through that logger. Successful handler
registration currently renders as `result=ESP_OK`, while the plan expects
`result=ok`. A serial-only bench capture can therefore miss a successful
registration, or fail to establish whether the counter moved and whether
MQTT actually reconnected.

Use serial for JP's interruption markers and console observations, and
collect the SD trace for the named events and counter. Allow the next periodic
`NET_HEALTH` record to be written after a test, up to about 60 s in a normal
logging session. Use the actual registration success value in the bench
expectation or normalize it to `ok`. Per-event timestamps would require
different instrumentation. With the planned cumulative counter, pair individual
disconnects only when the sampling interval and other events make the pairing
unambiguous.

## Answers to the review questions

1. **Plan v2 coverage.** The 15 s default and explicit 6 s control use the
   same get/set/readback path. The compile-time range is 3–60 s, which adds a
   conservative upper bound beyond the plan's minimum. All four credentialed
   joins call apply immediately after begin. The setup scan can start STA
   earlier, with the first explicit join applying the setting and a
   scan-only boot applying it on late retry. This matches the specified join
   coverage. Auto-reconnect keeps the running driver. The diff retains the
   MQTT keepalive, retry policy and media/OTA timeouts, and labels the
   ordinary firmware `v1.2-test1`. The two gaps are post-start power-save
   evidence and the registration fallback in findings 1 and 2.
   `companion.ino:884,948–949,1017–1018,2655–2662`,
   `src/net/wifi_tuning.h:5–12`, `src/ota/ota_update.h:18–24`.

2. **Apply and registration.** The first getter determines whether to set.
   A failed getter skips the set, a failed set preserves its error, and a
   successful readback with the wrong value is visible as `step=mismatch`.
   Unknown samples use `-1`. Ignoring the `WiFi.begin()` return for tuning is
   appropriate. A one-second START-bit wait can expire after
   `esp_wifi_start()` succeeded. It returns `WL_CONNECT_FAILED` without
   issuing that join, and the return can also indicate a later connect
   failure. The driver can already accept the tuning calls in either case.
   For an uninitialized or stopped driver, the diagnostic reports the
   actual `NOT_INIT` or `NOT_STARTED` error. A subsequent GOT_IP can
   recheck if a connection is established. Existing explicit retries
   remain responsible for issuing joins. The normal registration timing is
   valid because `Network.begin()` creates the default event loop during
   WiFi initialization. The success latch avoids duplicate registration and
   the default loop survives WiFi teardown. A failed attempt is retried at
   the next apply, with the coverage limitation in finding 2.
   `src/net/wifi_tuning.cpp:34–79`, Arduino `WiFiSTA.cpp:85–95`,
   `STA.cpp:310–323`, `WiFiGeneric.cpp:258–270,319–338,602–639`,
   `NetworkEvents.cpp:72–76`, and IDF `esp_wifi.h:1352–1384`.

3. **GOT_IP handoff and OTA.** The atomic flag carries no payload, so relaxed
   access is sufficient for a wake-up hint. The separate load and clear can
   coalesce a second GOT_IP that arrives between them. The driver read then
   runs after both signals and checks the current station-wide value. The
   main task also owns driver stop/restart in this sketch, so I found no
   missed correction of a new driver instance from that interleaving. An
   atomic exchange after the connected check would make the consume point
   explicit and retain notifications that arrive after it. The flag stays
   pending during disconnection or OTA. With a matching value the current
   implementation is silent, and a failed recheck gets one record per
   consumed notification. The Arduino system callback sets
   `WL_CONNECTED` before the application GOT_IP hook runs. Setup calls
   `netInit()` before WiFi. Its async scan polling, join waits and
   inter-retry waits all call `runBackgroundTick()` then `netMainTick()`.
   The tick cannot run inside the blocking START-bit wait itself. The
   `otaActive()` guard covers Armed, Receiving and Restarting, including
   OTA's MQTT release wait, and late explicit retry has the same guard.
   `companion.ino:717–719,811–815,891–904,1083–1095,2541,2645`,
   `src/net/net_module.cpp:210–221,289–295`,
   `src/ota/ota_update.cpp:244–251,325–337,535–537`, and
   Arduino `STA.cpp:174–185,289–291`, `NetworkEvents.cpp:233–242`.

4. **Default-loop handler.** The IDF handler only performs a relaxed
   32-bit atomic increment and does not dereference the event payload.
   No logging, allocation, additional locks or application driver calls
   appear in the callback. The main-task load safely obtains the cumulative
   count. The handler has static lifetime and can stay registered across
   STA restarts. The prior driver analysis identifies the event at the
   inactivity threshold before probing. A gap ending before the threshold
   leaves the counter unchanged. `src/net/wifi_tuning.cpp:15–23,34–42,98`.

5. **Power-save coverage.** The pre-init call saves `WIFI_PS_NONE` in the
   core's static preference. The Arduino STA START handler applies it at
   the scan's initial start and subsequent STA starts, including after a
   successful `WiFi.disconnect(true)`. The late retry inherits that
   preference whether it reuses a scan-started driver or starts it again.
   Auto-reconnect preserves the same driver. A disconnect failure can
   return before disabling STA, so the fallback does not always perform
   a full restart. The transient readback in finding 1 can precede this
   normal application of the power-save preference.
   `companion.ino:854,944,1099,2558`, Arduino `WiFiGeneric.cpp:770–797`,
   `WiFiScan.cpp:68–75`, `WiFiSTA.cpp:134–141`, and
   `STA.cpp:120–124,139–173,325–330`.

6. **NET_HEALTH capacity and format.** All 17 conversions have matching
   arguments on ESP32-S3. In particular, `bcn_timeouts=%lu` is passed an
   explicit `unsigned long`, with at most 10 decimal digits. A
   worst-case field-width count gives 424 bytes before the terminator,
   using declared numeric widths and up to 15 characters for the
   NUL-terminated worker phase. This fits in 704 bytes and also leaves
   ample room for record framing in the 1,024-byte line. The counter is
   copied in the existing locked health snapshot, and the writer uses
   that snapshot without calling WiFi.
   `src/diagnostics/sd_diagnostics.h:6–28`,
   `src/diagnostics/sd_diagnostics.cpp:44,592–602,847–885,1398–1409`,
   `src/net/net_module.cpp:280–287`.

7. **Log usefulness and serial.** The apply record identifies the requested
   value, prior value, first failing stage, readback and path. Pair
   `late_retry` with the preceding `WIFI_BEGIN` for primary or secondary.
   The SD formatter has ample room and queues these as important records,
   subject to normal logger availability and queue capacity. `apply_us`
   times the initial get, optional set, readback and power-save query. It
   excludes the preceding begin, formatting, serial output and handler
   registration. For the car, interpret a counter delta at boot or health
   interval scale and use the existing disconnect and MQTT records for
   episode analysis. A short gap with continued association is best verified
   on the bench with resumed MQTT traffic. See findings 1 and 3 for the
   power-save and bench-channel gaps.
   `src/net/wifi_tuning.cpp:45–78`,
   `src/diagnostics/diagnostics_network.cpp:120–134`,
   `src/diagnostics/sd_diagnostics.cpp:1304–1326`.

8. **Board cost, persistence and profiles.** The module adds small static
   state, one IDF registration per successful boot and no new task, TLS
   client or recurring buffer. The callback does minimal work. The driver
   getter/setter go through WiFi IPC, and a changed value can write NVS, so
   the additional main-loop latency needs measurement. The compare
   normally avoids flash writes on matching boots and reconnects. The
   bundled `libnet80211.a` setter updates the current configuration and
   calls `wifi_nvs_set` for the STA inactive time with flash storage
   enabled, despite the public header's stale persistence comment.
   The getter returns the current cached configuration. A first-boot
   readback verifies that value, and a cold restart reading the expected
   `before` value verifies the restore path. In particular, verify
   `before=6` after restarting the 6 s control following a 15 s trial.
   Rolling back to older firmware that never sets the value can retain
   the NVS setting. The setter changes the configuration without
   explicitly rearming an already-armed beacon timer, so validate real
   loss timing on the first association and after auto-reconnect.

   Serial formatting typically exceeds Arduino `Print`'s 64-byte local
   buffer and uses a small transient allocation. With the existing 1 ms
   TX timeout a full, connected USB console can also spend about 20 ms in
   consecutive TX retries on a print. The output is infrequent, but that
   time sits outside `apply_us`. Use total `LOOP_GAP` and heap telemetry
   alongside it. Diagnostic `HEALTH stack_min` samples the SD writer,
   so it cannot establish stack headroom in the main or IDF event task.
   The change is unconditional for HOME and CAR, including fallback joins,
   and applies to all build profiles. The review verifies API
   usage against 3.3.11. Other profiles and HOME runtime behavior remain
   unverified. `companion.ino:2421`,
   `src/diagnostics/sd_diagnostics.cpp:260–273,1277–1280`,
   Arduino `Print.cpp:46–69`, `HWCDC.cpp:540–621` and
   `WiFiGeneric.cpp:299–301,383`.

## Verdict

**Ready with changes.** Confirm driver power save after GOT_IP, retry
failed beacon-handler registration on the connected recheck, and align the
bench capture with the SD records and registration result. JP's bench
checks can then establish the effective timeout, persistence and loop timing
before the car trial.
