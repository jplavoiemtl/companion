# Design review of the WiFi station inactive time

Reviewer: Codex  
Model: gpt-6.2-sol  
Reasoning effort: high

Reviewed plan v1 on `fix/wifi-inactive-time` at `1dfab1d`. This is a static review
against the installed Arduino 3.3.11 sources, ESP-IDF 5.5 headers, and the two
published project evidence summaries. Timing on the exact binary and effects in the car
still need measurement.

## Findings

### 1. High — The proposed counter misses the gaps the change targets

**Location.** Plan §§3.3, 5.1 step 3, and 5.2.
**Confidence.** Documented by Espressif for ESP32-S3 on IDF 5.5. Exact timing on
the bundled driver still needs a bench measurement.

The ESP-IDF v5.5 ESP32-S3 *Wi-Fi Driver* guide, under *ESP32-S3 Wi-Fi Event
Description* and *Wi-Fi Beacon Timeout* (<redacted>), places
`WIFI_EVENT_STA_BEACON_TIMEOUT` at expiration of the configured inactivity
interval. The driver then sends five probes and disconnects if it still hears
neither a probe response nor a beacon. A scan can reset the beacon timer.
A 10 s interruption with a 15 s setting can therefore recover with zero
beacon-timeout events. Requiring a `rode_through` record would fail a successful
bench test and could reject an effective field trial. A threshold event without
an ensuing disconnect would show survival of the probe phase. Event cadence
under repeated losses and the probe-phase duration need measurement.

Remove `outcome=rode_through` from the acceptance criteria. If the raw event
is retained, name the counter for threshold events and record the configured time
with the build. Treat a deliberate 10 s gap with resumed traffic, continuous
association and no MQTT reconnect as observed ride-through. For field benefit,
measure association loss and application data interruptions separately.

### 2. Medium — Raw event registration and outcome correlation need explicit ordering

**Location.** Plan §§3.2–3.3, `companion.ino:2468,2538,2548–2553`,
`diagnostics_network.cpp:75–117,136–145`, Arduino `WiFiGeneric.cpp:267,320–337`,
`NetworkEvents.cpp:72–76,96–110,125–155,173–194`.
**Confidence.** Confirmed by reading the call paths. Registration and queue behavior
under load are unmeasured.

`diagnet::init()` runs before the first WiFi scan or join. `WiFi.onEvent()`
adds an Arduino callback and does not create the IDF default event loop.
The WiFi enable path calls `Network.begin()`, which initializes it. A raw
registration beside `diagnet::init()` can fail if the loop is absent. Register
idempotently once the loop exists, check its return value, and report failure
independently of setter success. Registering after the first started STA on
the main task also avoids needing to create a second event loop. Arduino's
normal WiFi teardown does not delete the default loop.

A single counter and latest timestamp cannot represent multiple events received
while a blocking still request or OTA parser occupies the sketch. The raw IDF
handler and Arduino WiFi callbacks also execute on different tasks. A brief
disconnect and rejoin before the next main tick can leave `WL_CONNECTED` true
and make a poll-based classifier assign the wrong outcome. For this experiment
a cumulative raw count is sufficient. If per-event correlation is retained,
capture event time and association generation together in bounded storage,
include actual disconnect/stop transitions and overflow counts, and mark
ambiguous matches as unknown. Update state before the diagnostic disconnect
rate gate, which can suppress repeat records for 5 s.

### 3. Medium — The active MQTT timeouts differ from the library defaults

**Location.** Plan §§3.1, 3.4 and 4, `net_worker.h:6–7`,
`net_worker.cpp:24–35,128–152,225–229,331–359`,
`OwnedPubSubClient.cpp:301–315,407–428,460–470,725–735`.
**Confidence.** Configured limits and cleanup paths confirmed by reading code.
MQTT survival during a silent link is unmeasured.

Keepalive is 15 s. The worker sets a 5 s protocol socket read timeout in normal
operation and a 10 s timeout for CONNECT. The online loop also gets a fresh 5 s
operation deadline each call. For example, when part of an MQTT packet arrives
before a signal gap and more bytes are needed, the operation can expire while
WiFi remains associated, then the worker closes the transport. An idle call
with no partial packet can return promptly on every iteration. The 5 s budget
therefore does not act as a five-second idle-session timeout.

The next keepalive deadline depends on when the outstanding PINGREQ went out.
A short interruption beginning late in that window can coincide with expiry.
The code checks the deadline before processing available input, so a late PINGRESP
can lose that race. Transport or broker closure can also yield state `-3`, and
the worker explicitly reports `-3` when cleanup follows link invalidation.
Same-millisecond records support a link-led interpretation for those cases.
They cannot establish that all losses came from WiFi or that the timeout change
will preserve MQTT. Track standalone `MQTT_LOST`, reconnects and resumed incoming
traffic in both builds.

### 4. Medium — The evidence supports a trial, with the size of the gain unknown

**Location.** Plan §§2, 4 and 5.2, field journal F013 at lines 3675–3678 and
3694–3719, Neon §§3.1, 3.4 and 4.
**Confidence.** Arithmetic and limits of the summary data are confirmed.
The underlying event populations and RF mechanism remain unverified.

- F013's 78 episodes in 955 min and one in 111 min give 4.90 and 0.54 per
  hour. Neon's movement-filtered 73 in 876.2 min and one in 108.2 min give
  5.00 and 0.55. Both comparisons use the old firmware and support a strong
  association with CarPlay. They are analyses of overlapping observations.
- F013 reports 90 of 92 strong-signal first disconnects and gives 75
  beacon-timeout and 15 auth-expire reasons for those 90. The summary does
  not reconcile 92 with its 78 CarPlay-on USB-on episodes. Keep populations
  explicit. Neon's matched drive population gives 70 of 73 beacon-led episodes
  and two auth-expire episodes from the daily table. Its 51 of 72 short
  re-associations use a different unit and include the off period. F013's
  three recovery buckets account for 70 of 78 episodes and do not provide
  a joint reason-by-duration table.
- Disconnect-to-association or IP recovery includes scanning, probe,
  authentication and IP setup. It does not timestamp the last good beacon
  or the first returning beacon. The short recovery group is consistent with
  brief interruptions but cannot establish a 6–8.5 s RF gap, that the AP was
  found on the first scan, or that 45 episodes will disappear. Neon's short
  re-associations often include a `no_ap_found` record. Long recoveries also
  cannot establish that the hotspot was absent for at least 16 s.
- F013's 797 s is total logged post-disconnect time. `45 × 3.5 s ≈ 158 s`
  describes the approximate short-group contribution to that measure.
  Extending detection moves time before the first disconnect log and can make
  that metric fall without reducing an equivalent amount of lost service.
  F013's approximately 8 s to MQTT for boot516 is an example, not a measured
  recovery cost for every short episode.
- Same-channel recovery is reported for Neon's sampled re-associations.
  Reusing an address is compatible with a fresh association and a renewed
  or reused lease. Strong RSSI argues against persistently weak signal and
  leaves interference and scheduling mechanisms open. Reason 2 alone also
  cannot identify who initiated the failure. The ESP-IDF guide's reason
  description includes a local authentication-response timeout as well as
  an AP-originated deauthentication case. Raising the inactivity threshold
  does not directly change those mechanisms.

## Answers to the seven questions

### 1. Coverage and placement

The four joins are at `companion.ino:947,1015,2649,2654`. Setup fallback
and retries turn STA off at lines 943 and 1096. For successful shutdown of
STA-only WiFi, `WiFi.disconnect(true)` calls `STA.end()`, disables STA,
and proceeds through `mode(WIFI_OFF)`, `esp_wifi_stop()`, then
`esp_wifi_deinit()`. A failed disconnect can return before `STA.end()`.
With AP enabled, removing STA would leave AP running. See Arduino
`WiFiSTA.cpp:134–141`, `STA.cpp:325–330,537–568`, and
`WiFiGeneric.cpp:320–376,624–658,732–743`.

There is an earlier start path. `scanForSSID()` invokes `scanNetworks(true)`
at `companion.ino:883`, which enables STA in Arduino `WiFiScan.cpp:75`.
This starts the driver before the first explicit join and may leave a scan-only
boot on the default until a late retry. It adds no separate intentional
association path. Core auto-reconnect uses the Arduino disconnect handler's
`STA.disconnect()` and `STA.connect()` on the running driver
(`STA.cpp:139–173,333–360`), with no stop or deinit. Retention is expected
and can be checked after an actual reconnect. Setup and shutdown's explicit
`WIFI_OFF` calls are at `companion.ino:2468,1925`. OTA/log retrieval hand the
HTTP listener over without restarting WiFi
(`diagnostics_retrieval.cpp:48–89`, `ota_update.cpp:493–531`).
An OTA reboot creates a new boot through setup.

Use the four main-task calls and a bounded `GOT_IP` handoff through the existing
network hook and `netMainTick()`. That tick is serviced during both setup waits
and the normal loop (`companion.ino:716–719,810–817,2625`). Consume a pending
check only against a current link and discard or supersede stale events after
disconnect or stop. A START callback is unnecessary and its asynchronous
notification would not sequence the setting ahead of association on its own.
Handle setter and getter errors separately, log mismatches, and treat `0`
as the control sentinel throughout so a readback of 6 never triggers a write
of 0. A single post-join check costs one driver read when the value matches.

### 2. Setting during a connection attempt

On its successful start path, `WiFi.begin(ssid, password)` waits for the
STA START bit before it issues the connect request. If enable or the
up-to-1 s wait fails, it can return `WL_CONNECT_FAILED` without successful
startup. The same return value can also follow a connect/configuration failure
after startup. The setter's own error code is the appropriate check.
See `WiFiSTA.cpp:85–95`, `STA.cpp:193–196,310–322,415–429`.

`esp_wifi.h:1353–1384` specifies a started driver, a 6 s default, a 3 s STA
minimum, and no flash persistence. The public contract does not specify when
an already-armed beacon timer sees a new setting. A readback of 15 verifies
the configured value. Verify effective timing on the first association and
again after auto-reconnect. If the first association retains default timing,
start STA and set the value before issuing the credentialed connect, on the
main task. Preserve the existing start-failure and retry behavior.

### 3. Beacon event and event task

Expect a threshold event after approximately the configured interval without
a received beacon, followed by probes. The public guide provides no guarantee
of one event per physical gap and does not specify S3 delivery jitter.
`esp_wifi_types_generic.h:1087` declares the raw event. Arduino
`STA.cpp:189–235` and `WiFiGeneric.cpp:176–184` do not forward it as an
Arduino event. The documented default event mask only masks AP probe-request
events (`esp_wifi.h:1152–1164`). No event mask change is needed.

One checked, event-specific registration after default-loop initialization can
coexist with Arduino's handlers. A lock-free count, or a short synchronized
snapshot if a timestamp is required, adds little work. Keep driver calls,
allocation, formatting and logging out of the IDF callback. Use the existing
monotonic diagnostic timebase and bounded/rate-limited output on the main
task. No additional task or socket is needed. Record apply/readback duration
and compare `HEALTH` stack and internal heap minima, the largest free internal
block, and `LOOP_GAP` records with the control. Unexpected extra network waits
can have more impact on the main loop than the counter itself.

### 4. Threshold to test

Use 15 s for the first trial. It provides more margin than 10 s against the
brief-interruption hypothesis and has less real-loss detection delay than
20 s. The recovery data cannot select an optimum. A hard RF loss should
trigger the respective 6 s or 15 s beacon threshold plus probe and delivery
delay before reason 200. A received deauthentication or another failure can
end the link sooner. The new detection delay does not govern normal
USB-power-driven shutdown (`companion.ino:2704–2746)). The proposed call
sites also apply to HOME and its fallback network. State that scope and smoke
test HOME if it is included in the trial build.

### 5. Application timers

| Path          | Effect of a silent gap with WiFi still associated |
| ------------- | ------------------------------------------------- |
| MQTT worker   | A partial online read or extended client operation can hit 5 s. Connection phases have independent limits including 5 s TCP, 15 s TLS and 10 s MQTT exchange. |
| P005 and P007 | Retry policies act after loss/cleanup or a genuine link transition. A retained association cannot earn P007 link-return credit. A stable MQTT-only loss can earn P005's prompt retry after at least 60 s online. A genuine failed retry can retain the 15 s backoff. |
| Still image   | TCP and TLS setup each have 5 s limits and the blocking GET uses an 8 s socket timeout. The 15 s HTTP and 20 s loading checks cannot run while GET is blocked. |
| Live          | TCP/TLS setup has 5 s limits each, plus DNS. An established feed polls with a 15 s request deadline aged from send. A closed socket, write failure or expired response can stop the feed. |
| OTA           | The 5 s WebServer waits can drop a client or abort multipart input while STA remains up. Eligible upload failure can abort and restart on the existing image. The 180 s session deadline and 240 s parser safety guard cover separate cases. |
| Log download  | The transfer's 5 s receive/send progress limits can abort an HTTP session independently of WiFi. Retrieval has a separate 5 min idle-mode timer and releases port 80 back to OTA on exit. |

References for the application paths are `net_worker.h:6–7`,
`net_module.cpp:53,75–101,353–366`, `image_fetcher.cpp:38–57,426–453,506–524`,
`video_stream.cpp:337–360,482–495,885–895`, `ota_update.cpp:36–38,190–239,452–455,493–531`,
Arduino `WebServer.h:66–69`, `WebServer.cpp:446–474`,
`Parsing.cpp:368–409,513–517`, `diagnostics_http.cpp:28,94–129,361–385`,
and `diagnostics_retrieval.cpp:22,100–127`. Plan bench coverage should include
media responsiveness. If OTA or log download is active during a test, report
its outcome independently of the underlying STA result.

### 6. MQTT keepalive

Keep 15 s for the first trial. Test a deliberate short gap on an established
session and check actual MQTT traffic after recovery, along with the absence
of `MQTT_LOST` or a new `MQTT_CONNECTED`. A connected indicator can outlast
data delivery. Investigate keepalive separately if the treatment produces
MQTT-only losses with evidence of unanswered pings. Changing keepalive alone
does not extend the worker's online operation and packet-read deadlines.

### 7. Field power and acceptance

Two hours with four or fewer outages is a useful screening result. At the
F013 rate the expectation is 9.8 and a constant, independent Poisson model
gives about a 3.3% chance of four or fewer. F013's clusters and Neon's
daily spread of roughly 2.4–14 per hour on affected CarPlay-on days weaken
that model. The daily values are from Neon's drive-filtered table. Two hours
can come from an unusually quiet route or period.

For the bench, first compare sustained RF loss on matched 0 and 15 s builds.
Have JP mark the interruption time and collect the configured readback,
threshold event if available, first disconnect, IP return and next application
traffic. After confirming the timing difference, repeat the short-gap case
with a known interruption duration and observe association and MQTT separately.
Avoid toggling the hotspot as a substitute for RF attenuation in the short-gap
case because that can itself reset the AP or its association.

For the car, use the same current firmware with 0 and 15 as the only
configuration difference. Alternate comparable trips with CarPlay on and
keep both arms across multiple days. Treat the v1.0-car rates as historical
context. Use one exposure definition in both arms, such as post-first-IP
USB-on driving time with the same trip filter. Count first disconnects by
reason, preserve episodes censored at shutdown, and check log continuity.
Report per-trip exposure, WiFi episodes, MQTT losses, and gaps in incoming
dashboard updates when messages are expected. Record build, effective setting
and coverage for each boot. Call a reduction provisional until it repeats across
matched trips and application service is at least as good.

## Verdict

**Ready with changes.** Keep the 15 s setting as a single-variable trial.
Correct the beacon-event interpretation and replace the ride-through
log requirement. Check registration and apply/readback results on a started
driver, with a race-safe main-task recheck and a clean `0` control. Correct
the MQTT limits and evidence denominators. Verify first-association and
reconnect timing on the bench, then assess WiFi loss and application
continuity using matched CarPlay-on trips.
