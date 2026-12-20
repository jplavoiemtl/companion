# Companion in-car field analysis and improvements

Living journal for JP's companion field modules (car and bike). Keep new field results, open findings and improvement
proposals here rather than creating a separate analysis document for every ride.
Last updated: December 9, 2026.

## Current position

- **F013 (November 29 to December 9, `v1.0-car` firmware):** WiFi episodes on USB power
  fall from 4.9 per hour (78 in 955 minutes) to 0.5 per hour (1 in 111 minutes) after JP
  powered off the wireless CarPlay module on December 8. Drops happen at strong signal
  (`beacon_timeout`), so the trigger is on the phone/CarPlay side. v1.1 is flashed in the car
  (USB, then a successful first OTA to app1); tag `v1.1-car`.

- **F012 (October 12-18, unchanged P009 firmware):** 20 completed operating sessions
  cover 485.026 minutes. All 35 MQTT losses recover (longest 60.981 s). Live connects
  succeed 95/96 times, with one failed setup causing an 8.295 s main-loop gap.
  Full Live cycles average 2.920 FPS. P008 enables another 12.830 s TLS success.
  Continue ordinary rides; WiFi losses and media blocking remain unresolved.

- **F011 (October 8-11, P009 car):** October 11's 19:35 symptom matches three
  near-5 s TLS failures, one near-5 s TCP/setup failure and a separate one-frame
  response timeout. No WiFi/MQTT loss is recorded until 19:36:31. P009 identifies
  the failing stages, not the remote cause. Nineteen complete sessions cover
  590.233 operating minutes. A 180.563 s hotspot outage, retained DMA-largest
  12276 bytes and one 180/185 ms UI/IMU recovery window merit focused review.

- **P009 deployed to the car:** JP reports installation from **October 8, 2026,
  17:15 Montreal local (America/Toronto, EDT, UTC-04:00)**, or **21:15 UTC**.
  Implementation 870f258; Claude code clearance b0c1de0. Use this owner-reported
  cutoff for the next analysis and confirm the boot/compiled stamp in the logs.
  See the deployment entry below for interpretation and coverage rules.

- **F010 (October 3-8, P008 car):** four TLS successes at 11.8-12.7 s demonstrate
  the longer cap's benefit; four 15 s TLS failures show its cost. All 43 MQTT
  outages recover; 52 recovery windows keep UI/IMU gaps <100 ms. Today's
  13:34-13:35 Live failures occur with online MQTT, strong WiFi and no link loss;
  media setup causes a 10.144 s main-loop pause. Recommend retaining P008 and a
  focused media-path review; no automatic firmware change or bench campaign.


- **P008 deployed to the car:** JP reports all rides from **October 3, 2026,
  18:00 local (America/Toronto, EDT, UTC-04:00)** use the latest firmware.
  P008 source change e4457f6, Claude code clearance 8555e6e; TLS/attempt/stuck
  limits are 15/50/55 s. Use this reported boundary for subsequent field analysis;
  benefit and hardware behavior remain to be evaluated from new ride evidence.


- SD diagnostics and iPhone retrieval completed the accepted bench scope, including
  increment 11, UI polish, no-card refusal and blank FAT32 initialization.
- JP installed the car firmware around September 24 at 21:30. The first morning ride
  demonstrated logging and successful iPhone export from the real car module.
- Two G-meter freezes correlate strongly with measured blocking MQTT reconnects.
  Both reconnects succeeded. The initiating WiFi loss remains unexplained.
- F002 repeats the UI stall with failed MQTT attempts (8.771 s and 5.115 s loop gaps),
  then automatic recovery. Two ~0.12 s storage operations were also recorded without loss.
- **MQTT responsiveness issue I001 addressed by P001:** owned MQTT worker and bounded
  timing/service telemetry implemented, reviewed and bench-validated. JP accepted
  increment 2 and all three retained cases on September 25. F003 now contains car
  worker/SERVICE records from firmware compiled September 25 at 11:28:38; exact flashed
  Git identity is not embedded.
- The accepted bench covers successful reconnect, two five-second TCP failures and
  recovery, and hotspot loss during a pending attempt with same-IP recovery. G-meter
  remained responsive; maximum reconnect UI gap 27 ms, IMU/loop gap 26 ms, no drops
  or resets during the cases. Stack and 20480-byte memory gates passed.
- **F003 supports P001 in the field:** all 14 post-startup MQTT attempts in afternoon/
  evening boots kept UI gaps <=23 ms and IMU/loop gaps <=25 ms, including failures.
- **WiFi loss (I002) remains open:** nine afternoon/evening beacon-timeout episodes.
  A separate 59.209 s MQTT outage near 20:26 occurred without recorded WiFi loss (I005).
  Image requests still block main for up to 5.264 s (I003); JP deferred P004 pending
  demonstrated practical impact.
- **P005 A+B with P006 accepted:** JP approved design revision 2 after
  Claude clearance 2d93c24. The combined [implementation handoff](p005_p006_implementation_handoff.md)
  records 379 passing host checks, Claude clearance 271f94b, and two passing retained
  bench cases on JP's build (boot 136). JP explicitly accepted P005/P006.
  P004 is deferred: preserve the design, but no implementation, review or bench campaign
  is the automatic next step. Continue ordinary car use and evidence-based improvements.
  No build or flash performed by Codex.
- **F004 (September 26 snapshot):** three completed operating sessions plus the export
  boot up to its snapshot record no WiFi disconnects or MQTT losses. Startup MQTT attempts all succeeded
  in 607-1009 ms. Media delays remain measurable (5.302 s maximum explicit loop
  gap), with no symptom reported by JP; P004 remains deferred. This clean sample
  does not establish a WiFi fix or exercise P005 recovery after an established loss.
- **F005 (September 27):** JP reports stable behavior, matching about 50 minutes
  without WiFi/MQTT loss. Four full Live cycles average 2.87 FPS in aggregate.
  No reconnect occurred, so this does not validate P005 as the cause of fewer drops.
  The cumulative export adds a September 26 post-export loss after USB power removal;
  see the dated F005 addendum rather than treating F004 as a complete-day claim.
- **F006 (September 27, bike):** afternoon boot 145 connected after a startup scan
  miss/retry, then stayed connected through shutdown. One unmeasured 1.102 s loop
  gap and retained DMA-largest 19444 bytes merit review; no media/logging failure.
  Bike evidence includes older bench history, which is not counted as ride faults.
- **F007 (September 27 later car rides):** recurring beacon losses explain JP
  reporting a long outage around 12:50 (logged cluster 12:53-12:55). Eleven recovered
  MQTT outages lasted 8.548-44.329 s. P005 now has field evidence: prompt attempts
  after stable-session losses and four successful TLS phases above the old 5 s cap.
  P001 kept recovery UI gaps <=77 ms and IMU/loop <=74 ms. Radio cause remains open.
- **F008 (September 28-29, car):** JP reports no noticeable driving problems.
  New-firmware boots 68-77 exercise P007: 11 WiFi-led recovered outages, including
  five short-session losses and two cancelled attempts; recovery BEGIN follows each
  usable IP return in 2-19 ms. A separate 20.597 s associated-WiFi MQTT outage recurs
  (I005). All 15 post-startup attempts keep UI <=66 ms and IMU <=65 ms. Beacon cause
  remains open; no evidence justifies a new bench campaign or firmware change now.
- **F009 (September 29-October 3, car):** archive/current join without a sequence gap
  and preserve F008 exactly. Fifty recovered MQTT outages (47 WiFi-led, three with
  no WiFi loss) across roughly 9 h 49 min of complete new sessions. Longest 93.180 s
  combines link loss, network failures and protected backoff; P007 remains correct in
  observed cases. All 63 recovery windows have UI/IMU gaps <100 ms. September 30
  06:50-07:08 has a separate media-failure cluster and measured main-loop pauses up to
  6.193 s; JP does not recall a symptom. Claude review integrated October 3; P008
  now proposes a longer MQTT TLS allowance for review only. No implementation or
  bench campaign authorized.
- Reference: [bench results](../sd_iphone_log_download_bench.md),
  [retrieval spec](../sd_iphone_log_download_spec.md),
  [accepted UI polish](../sd_iphone_log_download_ui_polish.md).

## How to add a field session

Append dated sessions below with a stable ID (F001, F002, ...). Preserve earlier
observations; put corrections in a dated note rather than silently rewriting evidence.
Update the findings and improvement tables when the new evidence changes a conclusion.

For each session record:
- JP's approximate local time, screen, symptom and estimated duration; distinguish
  those observations from device measurements. Note parked/driving and unusual power
  or phone events only when known. No interaction while driving is required.
- Firmware commit/build label if known, boot IDs and log coverage, including time-zone
  offset and clock quality. Never infer an exact flashed commit from current Git HEAD.
- Evidence filenames, byte lengths, CRC/SHA where checked, and screenshots used.
- Measured event timeline, logging/connection/recovery results, and evidence gaps.
- Which finding the session supports or contradicts, and the next decision.

Evidence lives beside this journal in `evidence/YYYY-MM-DD-description/`, ignored by
Git. Preserve original names and verified hashes. Each session gets its own folder so
generic screenshot names cannot overwrite another session. The first session's three
files have been copied here and verified; Downloads copies remain as a separate copy.
Git does not back up this evidence directory: include it in normal project backups.
Do not force-add raw evidence without JP's approval. Both assistants read the same local
files and keep their analysis in this tracked journal.
A current.log snapshot normally excludes its own transfer END; the last-result view or
later log can supply that completion evidence. Avoid requesting another transfer when
existing evidence is sufficient.

## Shared editing protocol

Rule (agreed September 25, 2026): **one author, one reviewer.** Every piece of work has a
single owner who writes it and one reviewer who checks it. The two assistants do not
both produce full analyses or designs of the same thing. F001 predates this rule and
contains two full analyses; later sessions follow the workflow below.

- Edit sequentially: JP hands the journal to one assistant at a time. Check Git status
  and read the latest journal before editing; preserve another assistant's work.
- Record author and date on analyses, reviews and corrections. Cross-review consensus is
  separate from JP's approval to implement. Proposals remain unapproved until JP agrees.
- Annotate disputed items rather than silently replacing them. Record implementation and
  validation evidence when a proposal eventually progresses.

### Ride analysis workflow

1. **Codex is the primary analyst.** Codex inspects the raw evidence, writes the session
   entry (JP observations, evidence and hashes, timeline, conclusions) and updates the
   findings table, improvement list and the session's agreed findings / unresolved section.
2. **Claude reviews, when JP asks.** Claude spot-checks the key claims against the raw
   evidence, scans it for anything the entry missed and adds one dated "Claude review"
   block of about 10-15 lines: agreements, disagreements with evidence, additions. Claude
   does not re-transcribe the timeline and does not edit the shared tables or sections.
3. **Codex integrates the review.** Codex updates the findings table and agreed /
   unresolved section, stating any disagreement explicitly for JP to decide.
4. **Review is optional for routine rides.** Request it when JP saw a symptom, a new event
   type appears, or a conclusion would change a finding or proposal. Otherwise Codex's
   entry stands alone. Several rides may be batched into one export and one analysis.

### Design and code workflow

1. **Design:** Codex owns the design document. Claude reviews it and the review is
   recorded, with Codex incorporating agreed changes. If JP wants Claude's view before a
   design exists, Claude writes a short options note that Codex builds on; Claude does
   not write a competing design. JP approves the design before implementation.
2. **Code:** Codex implements with host checks. Claude reviews the commit against the
   approved design and reports blockers before JP builds. Codex applies fixes; Claude
   re-reviews only the changed parts.
3. **Hardware:** JP builds, flashes and runs one case at a time. Codex records results.
   Claude reviews results only when a case fails or looks unusual.

### Defaults so JP's prompts can stay short

- **New evidence:** any folder under `docs/car_testing/evidence/` that no session
  references yet. If there are several, handle them in date order as one session each,
  unless JP says they belong together.
- **Session ID:** the next number after the highest existing session (F001, F002, ...).
- **JP's observations:** whatever JP writes in the prompt. If the prompt has none,
  record "no symptoms reported" rather than asking.
- **Review target:** the newest session that has no "Claude review" block yet.
- **Always:** follow the workflow above, verify and record evidence hashes, make no
  firmware changes, builds or flashes, then commit and push the journal.

### Prompt templates for JP

Analysis request to Codex:

```text
New car evidence added. Analyze it following the field journal workflow.
My observations: <time, screen, symptom, duration, what the phone was doing>
```

Review request to Claude:

```text
Review the newest field session following the field journal workflow.
```

## Open findings

| ID | Finding | Evidence / confidence | Status |
|---|---|---|---|
| I001 | UI pauses during MQTT recovery | F001: two ~8 s G-meter gaps; F002: 8.771 s and 5.115 s gaps on screen 1 during failed connects, matching spinner symptom | Addressed by P001, accepted by JP. F003 now supports field responsiveness: UI <=23 ms, IMU/loop <=25 ms during post-startup attempts. F007 adds 16 recovery attempts with UI <=77 ms, IMU/loop <=74 ms, none >100 ms F008 adds 15 post-startup attempts with UI <=66 ms, IMU <=65 ms, loop <=64 ms; none over 100 ms. F009: all 63 recovery windows UI <=94 ms, IMU/loop <=98 ms; no over100 count. F010: 52 recovery windows UI <=91 ms, IMU/loop <=95 ms, no over100 counters. F011: 43 post-setup worker windows; one UI/IMU gap 180/185 ms with a 174 ms UI call and screen changes, others <=97/95 ms. No multi-second worker-attributed stall. F012: 53 post-setup recovery windows; 52 UI <=89 ms and IMU/loop <=87 ms, one 153/148 ms window with a 143 ms UI call. No multi-second worker-attributed stall. |
| I002 | Hotspot link loses beacons | F001: two episodes; F002: three beacon-timeout losses in a 73.735 s MQTT recovery episode | Open: F003 adds nine afternoon/evening beacon-timeout episodes at reported RSSI -31 to -42 dBm. Cause unproven; separate power-associated interruption. F004 snapshot and F005 morning have no beacon losses; F005 adds a September 26 post-export auth_expired loss after power removal. I002 remains open. F007 adds 14 powered beacon-loss events in 11 recovered MQTT outages plus a separate post-power-loss beacon episode F008 new firmware adds 13 powered beacon events in 11 recovered outages; P007 prompt scheduling is field-validated, radio cause remains open. F009: 54 powered beacon events; 47 recovered WiFi-led outages plus one ending at shutdown. Prompt retry remains effective; some WiFi rejoins take ~37 s. F010: 47 powered beacon events; 41 WiFi-associated recovered outages (40 beacon-led, one auth-expired); radio cause still unknown. F011: 39 beacon-timeout records, 35 recovered link-caused MQTT outages and two shutdown-censored losses. Longest outage 180.563 s is dominated by hotspot rediscovery; radio cause unresolved. F011 review integration: strong -38 dBm RSSI does not establish that the hotspot stopped; missing beacons can have other radio/receiver causes. F012: 41 beacon-timeout records, 33 WiFi-led MQTT losses plus one initially associated loss that later loses WiFi; all recover. One startup takes about 6.5 minutes to acquire the hotspot, availability unknown. Cause remains open. F013: with wireless CarPlay on, 78 episodes in 955 minutes (4.9/h), 90 of 92 first disconnects at RSSI above -50 dBm; with it off, 1 in 111 minutes (0.5/h). Wireless CarPlay is the main trigger; small off sample. |
| I003 | Other image/Live latency | F001 image/Live gaps; F002 1.514 s Live-connect loop gap. Later Live disconnect was JP's intervention, not a field fault | Measured, not fixed: F003 image-request main-loop gaps reach 5.264 s. JP deferred P004 until practical impact justifies added complexity; separate from accepted MQTT improvements. F004 adds a 5.302 s Live-connect gap with eventual success; no reported symptom. F005 maximum explicit loop gap 1.222 s; JP reports stable behavior F008 adds five media-attributed 1.029-1.092 s loop gaps and two 4.37/4.54 s Live frame gaps; the latter are not main-loop freeze measurements. No symptom reported; P004 stays deferred. F009: Sep 30 06:50-07:08 has one failed still, six failed Live sessions and seven >4 s media-attributed main-loop gaps (max 6.193 s). JP does not recall symptoms. Stronger measured impact; P004 stays deferred after F009 review: reconsider if >4 s pauses recur across sessions or occur on non-media screens. F010: JP reports Live trouble; Oct8 boot133 has four first-connect failures and a two-frame timeout while MQTT remains online, plus 10.144 s main-loop gap. Recurrent cross-session media pauses justify focused review; P004 not authorized. F011/P009: 10 failed Live connects (8 TLS, 2 TCP/setup), no DNS failure. Oct11 19:35 matches JP symptom; one-frame response timeout is distinct. Main-loop gap reaches 10.120 s. Server/path review recommended; no timeout or P004 approval. F011 Pi addendum: no proxy request for failed starts; two 200 records for one-frame session. Delivery fault likely after response generation, not proven complete body delivery. Near-limit TLS/TCP timings strongly favor transport wait exhaustion; see integration caveats. F012: 95/96 Live connects succeed; one TLS failure causes an 8.295 s loop gap and delays a due MQTT retry. Additional mid-stream failures are detailed below; two media failures coincide with power removal. No code change proposed. |
| I004 | Occasional slow storage operations | F002: write 114.893 ms, flush 122.353 ms; slow counter 2, zero drops/truncation | Monitor: F003 write/flush maxima include 118.747/229.690 ms with zero drops. F004 adds two slow operations (flush maximum 124.554 ms), zero drops. F005 write/flush maxima 235.312/240.719 ms, zero drops. No evidence these explain multi-second network spans F008 new firmware adds five slow-count increments across three boots, max write/flush 118.569/233.910 ms; drops/truncation remain zero. F009: 11 slow-count increments, max flush 236.491 ms, zero drops/truncation; rotation/export integrity verified. F010: three slow-count increments, flush max 239.429 ms, zero drops/truncation; no storage fault. F011: zero slow writes, drops or truncation; write/flush maxima 10.195/18.625 ms. Archive CRCs and rotation join verified. F012: two slow-count increments, write/flush maxima 121.542/142.508 ms, zero drops/truncation. New export prefix and duplicate archive verified. |
| I005 | MQTT/TLS outage while WiFi stays associated | F003 boot 48: 59.209 s observed MQTT outage, two ~5 s TLS failures, no driver WiFi disconnect | Open: path/broker/transport cause unresolved; association is not proof of working internet. No recurrence in F004 snapshot or F005 morning coverage F008 boot 72: September 28 16:10:27, 20.597 s MQTT outage with no WiFi event, failed 5 s TCP setup then successful retry after 15 s. Cause remains unlocalized. F009: three associated-WiFi state=-3 losses recover in 7.196/1.811/15.492 s, last one correctly keeps 15 s after only 59.542 s ONLINE. Broker/path cause remains unproven. F009 review: four post-rejoin TLS failures hit 10004 ms, successful TLS reaches 9708 ms; P008 proposes a 15 s cap for review, not a fix for WiFi loss. F010: two associated-WiFi losses recover in 1.915/5.106 s; P008 separately enables four TLS successes above 10 s and has four 15 s timeout failures. Recommend retaining pending review/acceptance. F011: two associated-WiFi losses in boot143 recover in 15.930/21.582 s. P008 enables an 11.069 s TLS success; no full 15 s TLS failure in the cohort. F012: one fully associated-WiFi outage lasts 60.981 s with three TCP failures; another initially associated loss later loses WiFi. P008 enables a 12.830 s TLS success, while three TLS failures consume 15 s. |
| I006 | Reduced retained DMA-capable largest block during media | F006 bike boot 145: 19444 bytes first reported after first Live, versus previous car minima 21492; no allocation failure, periodic general-internal largest >=31732 | Review/monitor. DMA capability differs from the formal internal-largest gate; do not declare the full retained gate passed from periodic samples alone F008 reproduces retained DMA-largest 19444 in car boots 68/72/75/76, so this is not bike-specific; no allocation failure. MQTT attempt internal-largest >=47092; periodic general-largest >=28660. F009: retained DMA minimum unchanged at 19444; periodic general-largest >=24564 and recovery largest >=45044; no allocation failure recorded. F010: retained DMA-largest 19444 again; recovery internal-largest >=42996, periodic >=26612; no recorded allocation failure. F011: retained DMA-largest falls to 12276 bytes in boot143. Periodic general-internal largest >=24564, worker attempt largest >=34804; no allocation failure recorded. Continuous general-internal gate is not established by periodic samples. F011 review: the 12276-byte low appears during successful Live after earlier failures, not during Oct11 19:35. No demonstrated causal link; monitor without a memory-driven firmware change. F012: retained DMA minimum 19444 bytes, periodic general-internal largest >=24564 and worker-attempt largest >=47092. No repeat of 12276 or recorded allocation failure; periodic samples do not prove a continuous gate. |
| I007 | Isolated unattributed main-loop pause | F006 bike at 15:38:00.468: 1102 ms, span=unmeasured; nearby snapshots show inclinometer, online MQTT, no storage spike | Unexplained; no corresponding user symptom reported yet. Review before assigning a cause or adding code No new unmeasured >=1 s loop gap in F008; keep the isolated bike observation open without speculative changes. F009 has no unmeasured LOOP_GAP; all 28 explicit gaps are image_request/live_connect. F010: no unmeasured gap; all 34 cohort gaps are media-attributed. F011: all 45 explicit post-cutoff LOOP_GAP records are media-attributed (34 Live, 11 still); no new unmeasured >=1 s gap. F012: all 15 completed-cohort explicit loop gaps are media-attributed (10 Live, 5 still); no new unmeasured gap. |

Do not count retry no_ap_found/sta_leaving records as separate full outages without
checking the timeline. Do not attribute unknown-freshness TLS errors to a current TLS
failure. Health snapshots can be stale while the main loop is blocked.

## Possible improvements and decision gates

### P001 - Keep UI and IMU responsive during MQTT reconnection

Status: **implemented, reviewed, bench-validated and accepted by JP on September 25.**
Increment 1 and increment 2 are accepted. [Increment 2 closeout](p001_increment2_handoff.md)
records the three retained passes. Source checkpoint a83c96a is the bench-tested firmware;
subsequent commits through acceptance contain documentation only. Development branch:
`codex/car-improvements-p001`. No additional corrective implementation or bench matrix
is indicated by the MQTT bench results. F003 subsequently establishes P001-era car
deployment and responsive field recovery; the exact flashed Git hash is not embedded.

The owned worker keeps MQTT connection waits off the UI/IMU main task. Failed, cancelled
and successful attempts preserve cleanup, epoch checks, subscriptions and resource
admission. Separate DNS/TCP/TLS/MQTT timing and per-attempt UI/IMU/loop service measurements
now make field validation possible. Existing main-loop gap records remain in place.

Measured bench result: maximum UI service gap 27 ms, IMU/loop gap 26 ms across retained
reconnect windows, no intervals over 100 ms; JP saw no G-meter freezes. Worker stack
minimum 7228 bytes, recovery internal-largest minimum 51188 bytes; retained media/logger
largest minimum 24564, all above the gates. Subsequent Latest and USB export worked.
These observations address I001 on the bench; they do not prove all future field behavior
or explain WiFi losses. The earlier field firmware's synchronous MQTT call produced the
multi-second stalls in F001/F002.

F003 now supplies field recovery evidence: 14 post-startup attempts include long
successful and failed connections with bounded UI/IMU service gaps. Continue full exports
and symptom times, distinguishing media stalls and network outage from MQTT UI blocking.
Increment 3 is evidence-justified corrections if needed and field rollout; no code change
is proposed now. The known VS Code monitor-close reset limitation remains separate.

### P002 - Add targeted timing detail only if needed

Status: delivered with P001 and accepted by JP September 25. Split phase timing and
service telemetry were exercised in the three retained bench cases and F003 field
reconnects. The 20:26 episode now separates DNS, TCP setup and failed TLS. Historical
priority disagreement below is retained for provenance.
The new design includes bounded DNS, TCP setup, TLS handshake and MQTT-exchange timing;
no separate instrumentation-only flash is proposed.

F002 update (Codex, September 25): failed connect durations vary (8659 and 5004 ms),
then recovery takes 870 ms. A universal fixed 7.9-second wait is not supported across
rides. Phase attribution remains unknown; this neither proves nor rules out DNS waits.
The existing P002 priority disagreement is preserved pending review/JP decision.

Historical pre-P001 rationale: the field log identified the blocking MQTT span but did
not separate DNS/TCP/TLS/CONNACK timing. Consider bounded phase timing only if needed to validate
P001; avoid high-volume per-frame or per-sample records. Do not claim such measurements
exist today. A second useful measure could be UI/IMU service gaps, with a defined metric
and bounded reporting, if loop gaps alone cannot validate the selected design.

### P003 - Investigate recurring hotspot loss from field patterns

Status: observing field data; no WiFi-policy change approved.

Collect time, recovery duration and known phone/power circumstances across sessions.
The first ride does not identify weak signal, cellular handover or iPhone behavior as
the cause. Change WiFi policy only when repeatable evidence supports it; do not make
speculative power-save, retry or radio changes while diagnosing UI blocking.

#### Investigation plan - Claude, September 25, 2026 (requested by JP; no changes made)

What F001/F002 already show (5 beacon_timeout drops):

| Ride | Drop, time into ride | RSSI | Channel before -> after | AP invisible (no_ap_found) |
|---|---|---|---|---|
| F001 | 07:04:12, ~15 min | -35 | 6 -> 6 | ~2.5 s |
| F001 | 07:04:36 | -41 | 6 -> 6 | ~12 s |
| F002 | 08:51:21, ~5 min | -29 | 4 -> 4 | ~24 s |
| F002 | 08:52:17 | -30 | 4 -> 4 | ~2.5 s |
| F002 | 08:52:30 | -30 | 4 -> 4 | ~2.5 s |

- Signal was very strong at every drop, so range is not the cause.
- ESP32 power save is already off (`WiFi.setSleep(false)`, companion.ino:790). The
  module is always listening, so missed beacons are not due to modem sleep.
- There was no channel change: each drop recovered on the same channel.
- After each drop the module actively scanned and could not see the hotspot for
  2.5-24 s. Combined with the points above, this points to the iPhone pausing its
  hotspot radio rather than the module losing reception. Strong indication, not proof:
  the module only sees its own side.
- Drops cluster (2 within 24 s; 3 within 70 s), then the link stays stable for the
  rest of the ride.

Plan, in priority order:

1. **Second client on the same hotspot (decisive; no firmware change).** During a ride,
   connect a laptop or iPad to the iPhone hotspot with a continuous ping (for example
   `ping -t 172.20.10.1` on Windows) and compare ping failures with the module's drop
   times.
   - Both drop together: the iPhone is pausing its hotspot. The module cannot prevent
     that; P001 improves the recovery.
   - Only the module drops: investigate the ESP32 side.
2. **Record phone circumstances for each drop,** for P003:
   - leaving home Wi-Fi range (fits "a few minutes into a ride"; the iPhone switching
     off home Wi-Fi may restart the hotspot)
   - wireless CarPlay or Bluetooth audio connecting (they share the iPhone's radio)
   - navigation, calls, screen lock, Low Power Mode
3. **Keep collecting normal ride logs.** Per drop, tabulate time into the ride, time the
   hotspot was invisible, channel and RSSI, to see whether drops always come early (which
   would support the home-Wi-Fi hypothesis) or at random.
4. **Only if 1-3 are inconclusive (a firmware change, needs approval):** sample RSSI
   about once a second (bounded) before drops, to tell a gradual fade from an instant
   disappearance. An instant disappearance would confirm the AP switching off.

This plan changes no WiFi policy. Per the workflow, Codex integrates any resulting
finding into the tables.

**Update, September 25 (JP):** a second client is not available now, so step 1 is
replaced by a stationary test, alongside more ordinary rides:

- **A. Driveway, within home Wi-Fi range, stationary, 20-30 min.** Module on the hotspot
  as usual. Note whether the iPhone's own Wi-Fi shows the home network.
- **B. Parked outside home range, stationary, 20-30 min.**
- **C. Transition.** Start in the driveway, drive away, and note the time you leave home
  range.

Interpretation:
- Drops only in C, shortly after leaving: the home-Wi-Fi hand-off restarting the hotspot
  is the likely cause.
- Drops in A or B while stationary: iPhone hotspot behaviour independent of movement and
  home Wi-Fi. Suspect phone settings next (Low Power Mode, CarPlay/Bluetooth, screen
  lock).
- No drops in A or B, but drops while driving: movement or cellular hand-offs.

Keep the phone state constant within each test. Note start and end times and any phone
activity. Keep the module powered continuously and export the log afterwards; the log
records every drop and its timing. Evidence goes in a new folder under `evidence/` as
usual.

## Working agreement

Keep the accepted reduced bench scope. Reopen a waived case only for relevant evidence
or a code change. JP performs builds/flashes; firmware changes go through Claude review.
No new IMU average-rate or writer-core investigation without new relevant symptoms.
The next useful field input is a timestamped symptom plus a later log export, not an
expanded test suite. Deployment and successful retrieval do not close I001 or I002.

### P004 - Keep UI/IMU responsive during image-request setup

Status: **deferred by JP on September 25, 2026**, after reviewing the benefit versus
complexity. [P004 revision 1](p004_image_responsiveness_design.md) is retained for
reference; no implementation, further review or bench testing is currently planned.
Measured blocking alone does not establish sufficient practical benefit. Reopen with
concrete field impact or new evidence and JP's explicit agreement, considering a narrower
solution first.
F003 records main-loop gaps of 5.192 and 5.264 s around synchronous image requests,
plus shorter image/Live setup gaps. The deferred design examines image HTTP/TLS
setup, shared media ownership, Live/handover, cancellation, memory and logging
constraints. Do not blindly reuse the MQTT worker or move LVGL across threads. This
would preserve responsiveness during slow network work, not necessarily shorten remote
response times or prevent outages. No firmware change or new bench campaign now.

## Field sessions

### F001 - September 24 evening installation and September 25 first ride

Firmware identity: log reports compiled "Sep 24 2026 21:02:06", build label
stage3-context; CAR selection was confirmed in the workspace before deployment.
Exact flashed Git commit is not encoded in this evidence and is not assumed.
Analysis first recorded at e3951ea; consolidated here without changing its conclusions.

#### JP observations

JP installed the car firmware around September 24 21:30, tested parked, and drove
about 20 minutes the next morning. He noticed two roughly three-second G-meter freezes
around 07:04, without noticing connection loss. Analysis below uses local -04:00 times.

#### Codex analysis - September 25, 2026

##### Evidence and retrieval

Preserved evidence folder (September 25, copied at JP's request):
`docs/car_testing/evidence/2026-09-25-first-ride/` (relative to the project root).
Originally preserved in Downloads; project copies verified against those copies.
All three copies were verified SHA256-identical to their originals; originals retained.
- `start-unknown_41-1-current-98264.log`: hash below.
- `listing.PNG`: SHA256 58bb086e36e5f45c545d8ff933a6a023a0af89995ef1a24d315bc511407d8e2e.
- `last-result.PNG`: SHA256 7b723808354a3a15702570dfb29815ef900e5468a152f1e0e25dd4485f8aed85.


Downloads/start-unknown_41-1-current-98264.log: 98264 bytes, independently computed
CRC32 F1E81AFB; SHA256
4aa2f1a6da3baceb0c466bcd4bf8202ef8839bbe09b6772ef70a991e82b57e43.
Both listing.PNG and last-result.PNG were visually inspected. The latter shows expected,
transport and writer bytes all 98264, both CRCs F1E81AFB, match, result ok, appends resumed.
Pause 1214814 -> resume 1216325 ms = 1511 ms; listing grows to 99138 bytes afterward.
Actual exported file agrees with the device size and CRC, proving phone export integrity
at that level. No independent physical-card byte comparison is claimed.

The file spans boots 39/40 (evening) and 41 (morning). Its first header has unknown clock,
so start-unknown is correct. Boot 41 reports power_on and clock sync at 06:49:10.938;
the snapshot ends at HTTP_GET_BEGIN 07:09:07.722. The transfer's own END cannot be in
its frozen snapshot; screenshot supplies final result. No morning reboot is recorded.
Panel Stop after this download is not in supplied evidence; do not claim verified exit.

##### Two G-meter freezes: strong correlation with blocking reconnects

| Event | First interruption | Second interruption |
|---|---|---|
| WiFi beacon_timeout | 07:04:12.232 | 07:04:36.159 |
| WiFi got IP again | 07:04:15.849 | 07:04:49.692 |
| MQTT connect began | 07:04:15.952 | 07:04:49.796 |
| MQTT recovered | 07:04:23.807 | 07:04:57.689 |
| MQTT call duration | 7855 ms | 7893 ms |
| Measured main-loop gap | 7985 ms | 8018 ms |

Screen 3 (G-meter) is active through both reconnects. Between them JP navigated home
and back (07:04:28.977-31.149). Both reconnects succeed and resubscribe; green UI
status follows. Total time from first WiFi loss to MQTT recovery is 11.575 s and 21.530 s.
Driver also emits no_ap_found/sta_leaving during retries, some suppressed. These are
retry events within two outages, not independent additional complete outages.

Source inspection: companion.ino loop runs UI/IMU background work on the main task;
net_module.cpp calls synchronous PubSubClient connect inside the mqtt_connect span.
Thus the roughly 7.9 s reconnect calls account for nearly all of each 8 s loop gap and
strongly explain the two observed dot freezes. JP's three-second estimate is visual;
the logged loop duration is about eight seconds. This is not evidence of an SD stall.

WiFi's underlying cause is NOT established. Beacon-timeout RSSI was -35 and -41 dBm;
these last reported levels do not establish what happened during the lost beacons.
No inference that cellular handover, weak signal or the iPhone itself caused it.
MQTT_LOST tls_code=48 has tls_fresh=unknown and is not proof of a fresh TLS fault.
The combined reconnect span does not separate DNS/TCP/TLS/CONNACK time. Per-stage
5-second limits are not a five-second total-connect budget.

##### Other observations

- Morning records show zero logger drops/truncated and slow writes=0. Write max 7199 us,
  flush max 10515 us, SD max 165686 us, unchanged around the freezes. Logging continued
  during a main-loop stall: 07:04:55 health snapshot_age_ms=6349, so wifi=0 there is
  stale main-task state, not a contradiction of the earlier driver got-IP event.
- Writer stack minimum 3704; retained DMA largest 24564 and sampled internal blocks
  remain above the 20480 gate. No evidence here of exhaustion or logging corruption.
- Other timing events: manual history image at 07:00:16 caused a 1220 ms loop gap;
  Live had a 2.688 s frame gap at 07:01:09.463. Separate from G-meter incidents.
- MQTT-triggered image at 07:08:30 and subsequent Live handover succeeded after recovery.

##### Disposition

First real-car fresh-card logging and phone retrieval are demonstrated. User-observed
G-meter freezes are a field responsiveness issue, with measured blocking MQTT reconnects
as the supported mechanism; hotspot loss trigger remains unresolved. No firmware edit,
build or flash for this analysis. Do not reopen accepted IMU average-rate investigations.
Continue field observations with approximate time/screen/symptom and a later log export.
Proposed next code work, if JP wants to address responsiveness: review a bounded design
for keeping UI/IMU responsive during MQTT recovery, preserving network/TLS ownership;
do not simply move the existing shared client to another task without that review.

#### Claude analysis - September 25, 2026

Raw evidence inspected before reading the Codex analysis, at head b4464cf.

##### Evidence integrity

- All three files are SHA256-identical to the hashes recorded above and to the Downloads
  copies. The log is 98264 bytes, CRC32 F1E81AFB (independently recomputed), pure ASCII,
  LF-only, and ends on a complete line. This agrees with the last-result screenshot
  (expected, transport and writer 98264, both CRCs F1E81AFB, match, appends resumed).
- Sequence numbers are gap-free within each boot: 39 (1-97), 40 (1-109), 41 (1-308).
  No record was lost or truncated in the exported file.
- Boots 39 and 40 each end with POWER_DECISION shutdown (usb=0, idle 60 s) followed by
  SESSION_END pending=0. The WiFi loss just before each shutdown (auth_expired, then
  no_ap_found) is consistent with the car being switched off, not a field fault. Both
  evening panel downloads were complete (10931 and 31363 bytes, CRC match, paused 186
  and 456 ms), and both ended with panel_stop result=ok.
- PREVIOUS_BREADCRUMB valid=0 on each boot is expected after a PMIC power-off.

##### G-meter freezes

I agree with the Codex timeline and mechanism; every value in its table checks against
the raw records. Each loop gap is the connect call plus about 130 ms of other work, which
includes the fixed `delay(100)` before `connect()` in `netCheckMqtt()`. The health record
at 07:04:55.293 was written during the second block (snapshot_age_ms=6349), which confirms
Codex's point that health snapshots can be stale while the main loop is blocked.

Two additions:

1. **The constant reconnect duration is a lead.** The two reconnects took 7855 and 7893 ms,
   38 ms apart, while the three boot-time connects in this file took 455-1081 ms. Two
   independent reconnects landing within 0.5% of each other point to a fixed wait inside
   the connect path rather than cellular variance. Source check: in the CAR configuration
   the broker is a hostname (only the configuration structure was checked, not the value),
   so DNS resolution runs inside the timed span. `netCheckMqtt()` sets TCP (5000 ms), TLS
   handshake (5 s) and CONNACK (5 s) limits, but no DNS limit. Which phase holds the
   ~7.9 s is **not measured**; this is a hypothesis, not a finding.
2. **The observed case is the mild one.** Both reconnects succeeded. Reconnects are only
   attempted while WiFi is connected, so the likely bad case in a car is WiFi up with no
   internet behind it, for example the iPhone keeping its hotspot through a cellular dead
   zone. From source, each failed attempt would then block for up to the unmeasured DNS
   time plus the 5 s stage limits it reaches, and repeat 15 s after each return
   (`MQTT_RECONNECT_INTERVAL`, stamped after the call). That would give repeated freezes,
   not two. Derived from source only; not yet observed in the field.

##### Storage and memory

Agree with Codex: zero drops, truncation and slow writes; write/flush maxima unchanged;
writer stack minimum 3704; internal minimum 34296 bytes, stable since boot; sampled
internal and DMA largest blocks stay above the 20480 gate. `sd_max_us` (~165 ms) is set
in the first minute of every boot and never rises during driving, so it is a
startup/mount cost, not a field stall.

Addition: SD queue high-water rose from 6 to 8 at the 07:04 event burst. Eight of 16 is
exactly the transfer queue-pressure early-abort threshold (spec: 50 %, 8 of 16). It is
harmless outside a transfer and nothing was dropped. However, a download running during a
WiFi flap would probably have early-aborted by design, even before the link loss itself.
No change proposed; note it when interpreting a future aborted download.

##### Other observations

Agree that the 07:00:16 image gap (1220 ms) and the 07:01:09 Live gap (2.688 s) are
separate from the freezes. The 07:00 Live feed averaged 2.1 fps (128 frames in 60 s,
transfer-dominated) and the 07:08 feed about 2.9 fps (34 frames in 11.5 s). Both are
below the 3.2-4.1 fps bench range, which is expected on a moving cellular link. The
07:08:30 MQTT image and motion handover to Live succeeded, as Codex states.

##### Assessment of proposals

- **P001:** agree it is the right first improvement, and that moving the shared client to
  another task without an ownership design is unacceptable. Additional input for the
  design review: PubSubClient's `connect()` and `WiFiClientSecure` are synchronous, so a
  genuinely nonblocking approach in practice means an MQTT client with its own event-driven
  task (for example ESP-IDF's esp-mqtt), not a change of timeouts. That option must be
  weighed against the TLS memory constraint and the 20480-byte gate. The design must
  bound the WiFi-up/no-internet case above, not only the observed successful reconnect.
- **P002:** **disagreement on priority.** Codex makes phase timing conditional. I recommend
  a small version before the P001 design is chosen: time DNS separately (one explicit
  lookup before connect, logging its duration) and record when `connect()` returns in
  relation to CONNACK. Reconnects are rare, so the volume is bounded. If the 7.9 s turns
  out to be a single fixed wait, such as a DNS retry, a narrow fix could remove most of
  the observed freeze independently of P001, while P001 remains necessary for the
  no-internet case. Still subject to JP approval; no implementation here.
- **P003:** agree. Both drops happened with strong last-reported RSSI, 24 s apart, and the
  link was stable for the rest of the ride. JP's note of phone circumstances (call,
  navigation, screen lock) at the time of a future drop is the most useful extra input.

#### Agreed findings and unresolved questions

Updated September 25 by Claude after cross-review of the Codex analysis.

Agreed (Codex and Claude):
- Evidence integrity and phone export are verified (size, CRC, gap-free sequence).
- The two G-meter freezes are explained by two ~7.9 s synchronous MQTT reconnects on the
  main loop after two short WiFi beacon-timeout outages. Both reconnects succeeded.
- Logging, storage and memory were healthy throughout. No SD stall contributed.
- The image and Live gaps are separate from the freezes. No IMU-rate or writer
  investigation is reopened.
- The cause of the WiFi outages is unknown. RSSI does not explain it, and TLS codes
  with unknown freshness are not evidence of a TLS fault.

Explicit disagreement:
- P002 priority. Codex: phase timing only if needed for P001. Claude: add bounded DNS and
  connect-phase timing first, because the constant 7.9 s suggests a fixed wait with a
  possibly narrow fix. JP decides.

Unresolved:
- Which connect phase holds the ~7.9 s (DNS, TCP, TLS or CONNACK)?
- How long the main loop blocks when WiFi is up but the broker is unreachable (derived
  from source, not yet observed).
- What initiated the two WiFi outages.
- Which P001 architecture preserves network ownership while servicing the UI.

JP has authorized shared documentation and review, not a firmware implementation.

### F002 - September 25 second ride, spinner pause around 08:51

#### JP observations

JP saw a WiFi disconnect around 08:51. The LVGL spinner continued turning initially,
then stopped for a few seconds. JP confirmed he trimmed earlier boots from the supplied
log. No answer yet about phone/power circumstances at 08:58:49; no circumstance assumed.

#### Codex analysis - September 25, 2026

##### Evidence and limits

Folder: `docs/car_testing/evidence/2026-09-25-second-ride/`.
Only `start-unknown_42-1-current-157410.log` was supplied: actual size 49755 bytes,
CRC32 of this excerpt 46050290; SHA256
881535583f14c1055d49017449f1906d973c4b68373b4adc39ac01953419922f.
JP confirmed trimming, so filename size 157410 is not the size of this evidence file
and the discrepancy is not evidence of transfer corruption. Boot 42 has all sequence
numbers 1-250 without gaps and a complete final LF-terminated record. Do not compare
the excerpt CRC to a CRC of the original full download. No screenshots or transfer END
were supplied; this session's download integrity/resume/Stop cannot be independently
validated from the excerpt. No repeat transfer requested for the symptom analysis.

Boot 42: power_on, context append; build stage3-context, compiled Sep 24 2026 21:02:06.
Exact flashed commit is not encoded. Clock sync 08:46:19.584, up_ms=17505; last record
HTTP_GET_BEGIN at 08:59:23.910. All times below are synced local -04:00. No reboot within
the supplied session. Earlier historical boots are deliberately absent.

##### Disconnect and spinner timeline

| Local time | Measured event |
|---|---|
| 08:51:21.365 | WiFi beacon_timeout, last RSSI -29 dBm; MQTT loss follows 10 ms later |
| 08:51:21.581 | Connection UI red; screen 1 remains active |
| 08:51:45.672 / 46.795 | Association restored / IP acquired after no_ap_found retry events |
| 08:51:46.898-55.557 | MQTT attempt 11 fails, state=-2, elapsed 8659 ms |
| 08:51:55.559 | Main-loop gap 8771 ms: connect 8659 + other 112 ms |
| 08:51:55.573 | Connection UI orange (WiFi up, MQTT down) |
| 08:52:10.660-15.665 | Attempt 12 fails, state=-2, elapsed 5004 ms |
| 08:52:15.667 | Main-loop gap 5115 ms: connect 5004 + other 111 ms |
| 08:52:17.686 / 22.377 | Another beacon timeout / IP restored |
| 08:52:30.517 / 34.123 | Third beacon timeout / IP restored |
| 08:52:34.229-35.100 | Attempt 13 succeeds in 870 ms; subscriptions and motion publish resume |
| 08:52:35.125 | Connection UI green |

Initial WiFi loss to MQTT recovery: 73.735 seconds. This is not a continuous 74-second
UI freeze: it contains retry time with loop service, plus the two measured blocking calls.
Screen 1 is recorded before, during and after the episode. Source still services LVGL
from the main loop and performs synchronous MQTT connect there; this strongly explains
why the spinner can animate while disconnected but freeze during reconnect calls.
The log measures main-loop gaps, not individual spinner frames or a physical observation
of the exact freeze boundaries. No G-meter/IMU average-rate investigation is implied.

Unlike F001, the long attempts FAIL. Repeated blocking MQTT attempts while WiFi is
associated are now observed, rather than only predicted from source. This does not prove
cellular internet was absent: DNS/TCP/TLS/CONNACK are not separately timed. state=-2 and
tls_code=-1, tls_fresh=unknown do not identify the failed phase. Last RSSI -29/-30 and
beacon_timeout do not establish the hotspot outage cause. Retry disconnect records,
including suppressed duplicates, are not counted as additional distinct full outages.

##### Storage, memory, and later events

- New finding I004: slow counter rises to 1 at 08:51:47.024 and 2 at 08:51:55.569.
  Next HEALTH records write_max_us=114893 and flush_max_us=122353; both exceed the
  100000 us threshold. Source counts BOTH writes and flushes in slowWrites. These are
  two slow operations, not two write failures. Wall time can include scheduling delay;
  the log does not isolate physical card latency. They are much shorter than the loop
  gaps, whose measured MQTT spans already explain nearly all elapsed time.
- Across all 13 HEALTH records: drops=0, truncated=0, queue_high=7/16; slow stays 2
  afterward. SD max stays 165519 us. No persistent storage error or record loss shown.
  Writer stack minimum 3592, internal minimum 34148, sampled internal largest minimum
  31732, DMA largest minimum 26612: all relevant largest-block samples exceed 20480.
- Earlier Live completes 145 frames in 60350 ms (~2.40 FPS), with a separate 1514 ms
  main-loop gap attributed to live_connect (1340 ms) at 08:47:54.847. No paired bench
  comparison or regression conclusion is justified by this ride alone.
- A later, distinct episode has POWER_USB present=0 at 08:58:41.632, WiFi auth_expired
  at 08:58:49.763 and Live connection_closed at 08:58:49.767 after 25 frames. MQTT retry
  is deferred until media clears, then an attempt fails in 1 ms with wifi_connection=0.
  This can reflect a state transition; not enough evidence to call it a separate bug.
  USB returns at 08:58:59.377, association changes from channel 4 to 6, IP returns
  08:59:01.657 and MQTT reconnects in 595 ms at 08:59:05.701. Last-result retrieval mode
  starts at 08:59:14.955 and reaches ACTIVE. User circumstances remain unconfirmed;
  do not assume ignition-off or hotspot toggling caused this sequence.
- An image succeeds at 08:58:37.609 after the main outage, before the later Live failure.

#### Claude review - September 25, 2026

Spot-checked against the raw excerpt: SHA256 and CRC32 46050290 match; the timeline, both
loop gaps, the 73.735 s recovery and the 08:58 sequence are as stated. Agree with the
disposition and with not treating the excerpt as download-integrity evidence.

Additions and one refinement:
1. **state=-2 narrows the failed phase.** In PubSubClient, -2 (MQTT_CONNECT_FAILED) means
   the network `connect()` itself failed; a missing CONNACK returns -4. So attempts 11 and
   12 failed in DNS, TCP or TLS, not in the MQTT exchange. Attempt 12's 5004 ms matches a
   single 5 s stage limit (TCP connect or TLS handshake). Attempt 11's 8659 ms exceeds any
   single limit, so at least two phases consumed time, as did F001's 7.9 s successes.
   Unmeasured DNS time remains the leading candidate for the extra ~3-4 s (hypothesis).
2. **The failures were on a flapping link, not a stable link without internet.** Attempt
   11 began 1.2 s after re-association, and attempt 12 ended 2 s before the next beacon
   timeout, within three losses in 70 s. This is not yet the "WiFi stable, no internet"
   case derived in F001, although the UI effect is the same kind of repeated block.
3. **The two slow storage operations bracket connect attempt 11.** slow_total=1 is logged
   126 ms after the connect began and slow_total=2 12 ms after it ended. Given this, CPU
   contention on core 1 during the connect is at least as likely as card latency. The
   loop task and SD writer share core 1 at priority 1. F001's slower successful
   connects produced no slow operations, so this is weak evidence. Hypothesis; I004 stays
   "monitor".
4. **The 08:58 episode was JP's own intervention** (correction, September 25, after JP
   confirmed it). JP switched the hotspot off manually and turned the car off by mistake,
   then restarted it to download the log. That explains the USB loss (08:58:41.6 to
   08:58:59.4), the auth_expired disconnect and the channel change (4 -> 6) when the
   hotspot came back. My earlier start-stop / shared-USB hypothesis is withdrawn. This
   episode is not a field fault and should not count toward I002 or I003. The Live
   connection_closed and the 1 ms failed MQTT attempt are expected consequences of it.

No disagreement with Codex's conclusions. P002 priority position unchanged (see F001).

#### Agreed findings and unresolved questions

Codex integrated Claude's review September 25 while preparing P001. F001 cross-review
remains intact. Accepted refinements: F002 state=-2 excludes the CONNACK phase; failure
was during a flapping link, not demonstrated stable WiFi without internet. The 08:58
power/hotspot sequence was JP's confirmed intervention and is excluded from field-fault
counts. SD scheduling contention remains a hypothesis, not a card-latency diagnosis.
A 5004 ms duration is consistent with a five-second transport limit, but wall duration
alone does not prove how many phases consumed time; requested phase timing will resolve it.
F002 supports I001/P001 with failed as well as successful reconnect blocking. I002 remains
unexplained. I004 is a bounded storage-latency observation to monitor, not a diagnosed
cause of the UI freeze. P002's priority disagreement is unchanged; no code is approved.

Review warranted because JP observed a symptom and failed long attempts/slow storage
are new field evidence. Suggested Claude focus: timeline and 73.735 s recovery duration,
failed-connect versus no-internet distinction, storage counter interpretation, and the
excerpt's integrity limits. Append one concise Claude review per workflow, not a second
full analysis. Next field input can be another normal ride log; no extra bench case,
build or flash requested. Keep original untrimmed exports in future if available, and
label any excerpts separately, so phone-download CRC verification remains possible.

## September 25 - P001 design handoff

JP requested the design now, covering successful/failed recovery, F002 link flapping,
TLS memory and the 20480-byte gate, with bounded DNS separate from TCP/TLS/CONNACK timing.
Codex authored [P001 revision 1](p001_mqtt_responsiveness_design.md). It recommends an
exclusive MQTT worker, fixed cross-task messaging, split measured connection phases,
absolute MQTT packet deadlines and resource admission. Main-thread UI/IMU responsiveness
is measured independently from worker duration. Several behavior trade-offs are explicit
approval items. Claude reviews this design before JP approves implementation. No firmware
changes, tests, builds or flashes accompany this documentation. Historical analyses above
retain their original uncertainty; the integrated corrections and latest status govern.

### P001 revision 2 - review integration

At JP's request, Codex integrated Claude review 8daed34 into P001 revision 2. Required
vTaskDelay polling protection and its host check ship with increment 1. DNS wait is
15 s, attempt budget 35 s, worker-stuck threshold 40 s; socket timeout remains a constant
5000 ms. Media/retrieval lease starts only before TCP setup; shared admission includes
USB as well as panel refusal. DNS callback lifetime and both ERR_MEM paths are explicit.
The first hardware check after increment 1 is one TLS handshake/CONNACK on the worker.
The obsolete 3.1.3 capability branch is removed. Remaining JP decisions are enumerated
in design section 11. Design only; focused B1/B2 check and implementation approval remain
pending. No code, build, flash or host execution accompanied this documentation change.

### P001 increment 1 � September 25, 2026, Codex

JP approved all four revision-2 decisions and increment 1 following Claude focused
review e3ae528. At JP's request, development moved to `codex/car-improvements-p001`,
branched at that checkpoint. `iphone-log-retrieval` stays at the return point.

Implemented the permanent MQTT owner, local PubSubClient polling/deadline patch,
bounded DNS, split hostname-verified TLS, post-DNS lease, cancellation/cleanup,
main-only callback dispatch and minimal phase/memory/stack reporting. See
[handoff](p001_increment1_handoff.md). All 14 host suites pass: 329 checks. These are
source-body simulations and integration assertions, not compiled firmware or hardware
validation. No build, flash, card access or field-evidence change. Claude code review
is next; the first hardware gate remains one worker TLS handshake/CONNACK. Increment 2
service-gap telemetry and failure/flap validation have not been implemented.


### P001 increment 1 focused review fixes � September 25, 2026, Codex

Addressed Claude review e51ef5a at JP's request: bounded oversized-packet discard that
keeps the session, 10 ms idle/ONLINE cadence, phase/1 Hz stack sampling, busy-only heap
sampling, buffered-body batch yields, duplicate GOT_IP filtering, and counted stale RX
drops. All 14 host suites pass, **341 checks**. See the [focused handoff](p001_increment1_handoff.md)
for changes and review scope. Claude re-check is pending; no build, flash or hardware
results. The car installation and raw field evidence remain unchanged.


### P001 first worker TLS/CONNACK bench result � September 25, 2026, Codex

JP compiled/flashed after Claude clearance c9629df. Boot 130 connected successfully:
DNS 77 ms, TCP setup 91 ms, TLS 445 ms, MQTT exchange 50 ms, total 696 ms.
Worker stack margin 7260 bytes, PSRAM placement and internal TCB confirmed; attempt
internal-largest minimum 53236 bytes exceeds 20480. Subscriptions accepted, green
connection recorded, no reported drops/faults. JP confirms the reset preceding boot 130
was caused by closing/switching the VS Code monitor, the known separate limitation.

The technical placement/connection/resource gate passes. This does not yet prove
reconnect responsiveness or failure/flap behavior. JP acceptance / increment 2 approval
pending. Full evidence, hashes and limitations are in the
[handoff result](p001_increment1_handoff.md#p001-increment-1-first-hardware-gate--september-25-2026-codex).
The original 57,256-byte USB export is preserved under
`evidence/2026-09-25-p001-first-handshake/130-current.log` (ignored by Git).


### P001 increment 2 � September 25, 2026, Codex

JP accepted increment 1 and requested essential-only testing, then authorized increment 2.
Implemented bounded per-attempt main UI/IMU/loop service records, overlapping-operation
context, DMA-largest memory sampling and normal worker phase/age/backoff health snapshots.
355 host checks / 15 suites pass. See [review handoff](p001_increment2_handoff.md).
No firmware build/flash or additional hardware test. Three retained bench cases only:
successful reconnect, failed attempts/recovery, and a pending-attempt hotspot flap; one
at a time after review clearance. Actual failure/flap evidence remains pending. Car
rollout follows acceptance and only evidence-justified corrections.


### P001 retained case 1 � September 25, 2026, Codex

PASS: JP reports no G-meter freeze. Boot 132 real recovery took 888 ms; measured maximum
UI/IMU/loop service gaps were 23/26/26 ms with zero intervals over100 ms. A preceding
five-second TCP wait was cancelled by serial on; gaps remained 27/23/23 ms. This adds
long-wait/cancellation evidence but does not replace failed-attempt or WiFi-flap cases.
Worker stack 7228, attempt largest 51188; retained media/logger largest 24564, all above
gates. No drops/reset during the case; Latest displayed after recovery. See the
[increment 2 handoff](p001_increment2_handoff.md) for timing, hashes and qualifications.
Evidence is preserved in `evidence/2026-09-25-p001-case1/`. Cases 2 and 3 remain pending.


### P001 retained case 2 � September 25, 2026, Codex

PASS. JP observed no G-meter freeze. Boot 132 attempts 4/5 each failed after 5003 ms TCP
setup, with maximum UI/IMU/loop gaps 21/21/21 ms and no over100 intervals. Retry began
15004 ms after first result adoption. Real recovery took 1087 ms; gaps 21/20/20 ms.
USB retrieval admission correctly refused `mqtt_reconnecting` while the lease was held.
Worker stack 7228 and attempt largest minimum 51188 passed; no new reset, cancellation,
drops or stuck worker. Full evidence/hashes are in the [increment 2 handoff](p001_increment2_handoff.md)
and `evidence/2026-09-25-p001-case2/`. Only the retained hotspot-flap case remains; no
controlled failure endpoint or extra failure tests are needed from this result.


### P001 retained case 3 / bench closeout � September 25, 2026, Codex

PASS: JP observed responsive G-meter. Driver WiFi loss at up_ms=785205 overlapped attempt
7; that epoch ended cancelled. Same-IP GOT_IP (172.20.10.2, changed=0) preceded the next
attempt. A further test attempt was cancelled by serial restore; real epoch 43 then
connected in 613 ms with UI/IMU/loop gaps 16/18/18 ms. No stale epoch reported connected,
no reset/drops/stuck worker; stack and memory gates passed. Full results/hashes are in
[increment 2 handoff](p001_increment2_handoff.md); evidence is retained under
`evidence/2026-09-25-p001-case3/`.

All three agreed essential cases pass. Maximum measured reconnect UI gap 27 ms,
IMU/loop gap 26 ms, no over100 intervals. No additional firmware correction or bench
case is proposed. JP acceptance and approval for car rollout are pending. Next evidence
would be one ordinary car ride with full export; field WiFi-loss causes remain open,
and no-outage driving alone cannot validate field reconnection behavior.


### JP acceptance and car-testing handoff � September 25, 2026, Codex

JP explicitly accepted increment 2 and will conduct car testing and report findings.
I001 is now **addressed: implemented, reviewed, bench-validated and accepted**, with field
confirmation pending. P001/P002 current statuses above are updated; dated prior entries
remain as historical checkpoints. All three retained cases passed; no further bench
case or code change is requested. The next evidence is a full ride export with symptom
and reconnect times if observed. I002 WiFi-loss cause remains unresolved. No claim is
made that the car has already been flashed with P001.


### F003 - September 25 afternoon/evening rides; MQTT outage around 20:26

Author: Codex, September 25, 2026. Analysis complete; Claude review recommended because
this is P001's first field confirmation and stronger evidence of a separate media issue.
No firmware changes, builds or flashes. Raw evidence read in place, unchanged.

#### Observation, integrity and coverage

JP reports additional rides from about 13:00 and an MQTT disconnection lasting many
seconds around 20:26. No explicit UI-freeze observation was supplied for these rides.
Phone location/power actions and which intervals were parked versus driving are unknown.

File: `evidence/2026-09-25-ride-3/start-unknown_49-1-current-524908.log`.
524908 bytes (matches filename), 2491 lines; SHA-256
`3d1e989fbda022250ae3ecd924c6e62de878fdce134dded67297bf7770b759cb`;
computed CRC32 `638048F8`. These are local integrity fingerprints, not a comparison to
an independently supplied device END/phone CRC. No screenshots/last-result supplied.
Last record: boot 49 seq146 HTTP_GET_BEGIN, 20:43:14.378; a current snapshot normally
excludes its own transfer END/CLOSE. No extra export is required just for that reason.

Cumulative log starts at FILE_OPEN boot 39, clock unknown, and includes boots 39-49.
Boots 39-43 embed firmware Sep 24 21:02:06: do not count their older stalls as a P001
regression. Boots 44-49 embed Sep 25 11:28:38 and contain worker/SERVICE records,
establishing P001-era deployment, not an exact Git hash. Every boot 44-49 has contiguous
record sequences. Boot 44 is supplemental pre-ride data. Afternoon/evening analysis
below uses boots 45-49. There is no synchronized 13:00 record; coverage is not invented.
Synced wall times are local -04:00; durations below use same-boot up_ms. Unknown-clock
startup is not assigned an exact wall time by extrapolation.

| Boot | Synced coverage | End |
|---|---|---|
| 44 | 12:05:08-12:08:57 | Clean shutdown; supplemental before reported rides |
| 45 | 15:23:26-15:45:35 | Clean shutdown |
| 46 | 16:05:32-16:25:49 | Clean shutdown |
| 47 | 18:22:17-19:31:49 | Clean shutdown |
| 48 | 20:23:07-20:28:58 | Clean shutdown; reported outage |
| 49 | 20:35:53-20:43:14 | Active at export |

These are powered-session windows, not measured driving durations. Boots 45-49 report
power_on; no watchdog reset boot in this scope. Boot 44 code 11 is labelled other;
its initiating cause is not inferred.

#### Reported outage: boot 48, 20:26

MQTT_LOST at **20:25:59.818**, MQTT_CONNECTED at **20:26:59.027** = **59.209 s**
(up_ms 238376 to 297585). The physical transport may have failed earlier while main
served an image: main observation is not a precise remote-disconnect timestamp.
Orange UI 20:26:00.697; green 20:26:59.884. No WIFI_DISCONNECT during the episode;
WiFi health remains associated, RSSI -29 to -37 dBm around the incident.

| Time | Event and measurement |
|---|---|
| 20:25:32.005-37.092 | Latest fails, 5087 ms image network span; LOOP_GAP 5192 ms |
| 20:25:40.274-42.143 | Latest succeeds, 1867 ms request span; LOOP_GAP 1969 ms |
| 20:25:49.597-51.279 | Back succeeds, 1679 ms request span; LOOP_GAP 1784 ms |
| 20:25:54.516-59.677 | Back fails, 5157 ms request span; LOOP_GAP 5264 ms |
| 20:25:59.818 | MQTT_LOST state=-3; no corresponding WiFi loss |
| 20:26:02.006-03.092 | Back succeeds; temporary media deferral fits inside existing retry wait |
| 20:26:14.822-22.863 | Attempt 2: TLS failure; DNS/TCP/TLS 1/3022/5003 ms, total 8042 ms |
| 20:26:37.871-43.001 | Attempt 3: TLS failure; DNS/TCP/TLS 1/112/5004 ms, total 5131 ms |
| 20:26:58.009-59.020 | Attempt 4 succeeds; DNS/TCP/TLS/MQTT 224/265/458/44 ms, total 1011 ms |

About 45 s is three configured ~15 s waits (initial delay plus post-failure backoffs);
about 14.2 s is connection work/transition overhead. Media clears before the first retry
is due, so that short deferral does not add delay beyond the normal wait. No evidence of
an unbounded/stuck worker. Shortening backoff is an availability/load tradeoff, not an
automatically warranted fix on this evidence.

TLS failures align with the ~5 s bound, but error=0/error_fresh=0 does not diagnose their
cause. Fast DNS rules out DNS as the major delay in these two attempts. TCP success and
WiFi association do not prove working internet/TLS/broker service. State=-3 identifies
lost connection, not which endpoint/path component caused it. Nearby HTTPS failures
suggest broader path or endpoint difficulty (inference only); they do not prove a
cellular outage, common cause, or that MQTT loss was caused by image requests.

P001 worked during the retry windows: SERVICE UI/IMU gaps were **17/17, 17/17, 19/19 ms**;
loop gaps 17/18/18 ms, all over100 counts zero. These windows exclude the earlier image
stalls. Post-recovery subscriptions accepted (SUBACK unobserved); later inbound power/
energy counts advance. The near-minute disconnection is not a near-minute UI freeze.

#### Other network episodes

Nine driver beacon_timeout losses in boots 45-49 had reported RSSI -31 to -42 dBm.
Strong event/last RSSI does not exclude interference/missing beacons or prove the phone
paused its radio. Repeated no_ap_found/sta_leaving during recovery are not new outages.
Observed MQTT loss-to-adopted-recovery intervals:

| Boot | Loss | Recovery | Duration | Context |
|---|---|---|---:|---|
| 45 | 15:27:16.789 | 15:27:41.943 | 25.154 s | Beacon loss; successful attempt 10.141 s |
| 45 | 15:28:34.614 | 15:29:13.140 | 38.526 s | Beacon loss; TLS failure then success |
| 45 | 15:39:16.517 | 15:39:42.479 | 25.962 s | Beacon loss; successful attempt 10.958 s |
| 46 | 16:09:57.598 | 16:10:17.685 | 20.086 s | Beacon loss |
| 46 | 16:11:05.588 | 16:11:21.236 | 15.648 s | Beacon loss |
| 47 | 18:27:32.568 | 18:27:54.800 | 22.232 s | Beacon loss |
| 47 | 19:11:35.880 | 19:12:00.394 | 24.514 s | Beacon loss |
| 47 | 19:12:21.749 | 19:13:09.006 | 47.257 s | Beacon loss; 5003 ms TCP failure then recovery |
| 48 | 20:25:59.818 | 20:26:59.027 | 59.209 s | WiFi stays associated; two TLS failures |
| 49 | 20:41:30.045 | 20:41:48.189 | 18.143 s | Beacon loss |

Separate power-associated event: boot 46 POWER_USB=0 at 16:25:19.362, then Live
connection_closed and WiFi auth_expired/MQTT loss at 16:25:24, shutdown 16:25:49. No
recovery before shutdown. Actual phone/car action not reported; do not group it with
unexplained beacon loss. Boot 44 adds two pre-13:00 beacon losses (12:07:27.998 and
12:08:30.365); the first recovers, the second ends in shutdown. Excluded from count nine.

Boots 45-49 have 19 worker attempts: five startup and **14 post-startup**, comprising
ten successes and four failures (three TLS, one TCP). Across all 14 recovery SERVICE
windows: **UI gap <=23 ms, IMU/loop <=25 ms, all over100 counts zero**. Long successful
attempts span 7-11 s with delays spread across DNS/TCP/TLS/MQTT, not one universal failing
phase. At 15:39 the successful MQTT exchange took 4986 ms; reducing timeout could reject
such legitimate slow success.

Startup differs: boots 46/48 have ~222-223 ms UI/IMU gaps, loop_n=0, with wifi_setup
context. Boot 44 initially returns lease_deferred with similar spacing then succeeds.
Setup's fixed-delay background paths (including 200 ms in initWiFi) are consistent with
this spacing; exact per-gap causality is not measured. Record this limitation, not a
recurring multi-second worker regression or a reason for a new test matrix.

#### Other findings and limits

- Image/Live: 11 explicit >1 s LOOP_GAP records across boots 45-49, all attributed to
  image_request/live_connect; one also carries suppressed=1. Eleven records are not
  all possible gaps. Maximum 5.264 s, plus two code=-1 image failures with TLS error
  freshness unknown. Supports I003/P004 independently of MQTT blocking.
- MQTT MEM minima: stack 7228, internal/DMA largest 47092 bytes, above 2048/20480 gates.
  HEALTH retained DMA-largest reaches 21492 in boot 47, only 1012 above gate; media
  headroom is narrower than MQTT's. These are sampled minima, not guarantees about
  unsampled transients. No allocation-failure event found.
- All 124 afternoon/evening HEALTH records: drops=0, truncated=0, queue high <=9.
  Boot 46 two slow operations: write max 118.747 ms, flush max 122.073 ms. Boot 48 one
  slow flush, 229.690 ms. They do not explain measured multi-second image network spans.
  Writer stack minimum 3480 in these sessions.
- Boot 46 uses MQTT profile 2 with WiFi association 1, mismatch=1 at seq44/90/114, yet
  connects and exchanges data. Profile numbers do not establish endpoint equivalence
  or intent. Flag for reviewer, not a proven defect; unrelated to boot-48 profile-1
  outage at 20:26. Do not expose credentials to investigate.
- Boot 48 initial WiFi setup took 56992 ms including a second scan/retry. Hotspot absence
  at startup is not an in-ride loss. Early wall time was unknown. Filename start-unknown
  is correct for original boot-39 FILE_OPEN, not evidence current time remained unknown.
- No supplied last-result/CRC record for this export; size matches and sequences are
  contiguous. Do not claim byte-for-byte phone/device verification beyond these facts.

#### Conclusions and review handoff

**I001/P001 is now field-supported:** long successful and failed MQTT recovery keeps
UI/IMU servicing responsive. **I002 remains open:** recurring WiFi beacon loss continues.
**I005 is new:** the reported outage is associated-WiFi MQTT/TLS disruption; normal retry
policy recovered it in 59.209 s, cause unresolved. **I003/P004** is the next concrete
responsiveness design candidate: nonblocking image request setup, subject to JP approval.

Claude should spot-check this F003 entry against the raw file, especially the 20:26
timeline, attribution separation, nine beacon episodes, SERVICE scope and memory margin,
and append a short review under the shared workflow. This is Codex analysis, not yet
cross-review consensus. No firmware edits, new bench cases or timeout/backoff/radio
changes proposed now. Continue full exports and approximate symptom times; phone/power
context may narrow causes, but no extra export is needed to establish these findings.

#### Claude review - September 25, 2026 (b2fda36)

**Spot-checked and agreed:**
- SHA-256 and CRC32 `638048F8` match; 2491 lines; sequences are gap-free in every boot
  39-49; boots 45-49 embed "Sep 25 2026 11:28:38".
- The 20:26 timeline is exact, including the three retry waits of exactly 15.0 s each.
- The 14 post-startup SERVICE windows (boots 45:4, 46:2, 47:4, 48:3, 49:1) show UI <= 23
  ms, IMU and loop <= 25 ms, with zero over-100 counts. Startup windows are rightly
  separated.
- Nine beacon timeouts at -31 to -42 dBm, each re-associating on the same channel. Eleven
  LOOP_GAP records, all image/Live. Memory and logging figures as stated.

**Additions and disagreements:**
1. **20:26, what the evidence establishes.**
   - `state=-3` comes from the transport reporting disconnected. A keepalive expiry or
     worker deadline would give -4. So the socket was closed or errored; this was not a
     silent keepalive lapse.
   - Image and MQTT use the **same configured server host**, checked by comparing the
     configuration without recording it. Both independent TLS clients hit the ~5 s bound
     (image 5087/5157 ms, MQTT TLS 5003/5004 ms) within 90 s, while image requests in
     between took 1.7-1.9 s against about 0.7 s normally.
   - That is stronger than "suggests": a degraded common endpoint or path. Cellular versus
     server-side still cannot be separated.
2. **My F001 DNS hypothesis is refuted.** DNS never exceeds 3.5 s here. Slow attempts are
   spread across phases, as Codex states.
3. **Disagreement: the 5 s phase caps are now too tight.**
   - Successful phases reached TLS 4975 ms, MQTT 4986 ms and TCP 3903 ms.
   - Failures sit exactly at the caps: TLS 5003/5004 ms, TCP 5003 ms. After the 15:28:56
     TLS failure, the next attempt succeeded.
   - Cap-edge failures are likely slow-but-working handshakes converted into a failure
     plus a 15 s wait.
   - With the non-blocking worker, raising TCP/TLS/MQTT to about 10 s costs only a
     longer media lease.
4. **Disagreement: backoff, not the network, dominates recovery.**
   - In 7 of the 9 beacon episodes, IP returned within 3.5-5.4 s (13.2 s in two, 25.2 s
     in one), yet the first MQTT attempt always began exactly 15.0 s after the loss:
     about 10-11.5 s of idle wait per episode.
   - At 20:26, 45 of the 59 s were policy waits.
   - The 15 s interval originally protected LVGL from blocking attempts. P001 removed
     that reason.
   - Proposed **P005**, for JP: attempt promptly after GOT_IP or loss, keep 15 s after
     failures, and raise the caps as in point 3.
5. **P004.** Agree it is the right *responsiveness* item: image requests are the only
   remaining multi-second main-loop stalls. But 9 of the 11 gaps are <= 1.4 s, and the
   two 5.2 s gaps are user-initiated failures. P005 is small, evidence-based and gives more
   availability per effort. Suggested order: P005, then P004.
6. **Boot 46 mismatch: cause found (pre-existing, not P001).**
   `connectToWiFi(secondary)` began the secondary profile (8.4 s), but the driver
   associated with **primary** (19.8 s). `connectToWiFi` then configures MQTT from the
   *requested* index (2), not the actual SSID; the late-WiFi path in `loop()` uses
   `WiFi.SSID()`. This is harmless in the CAR build, where both profiles use the same host
   and port (verified by comparison). In HOME builds (1883 versus 9735) it would pair the
   wrong broker profile. Low-priority fix candidate.
7. **Memory context.** The retained DMA-largest low of 21492 was set between 18:46:57 and
   18:48 in a Live session started right after Back images, with MQTT online and no MQTT
   attempt in progress. This confirms media, not P001, as the tightest consumer.


### P005/P006 design and F003 review integration - September 25, 2026, Codex

JP requested P005 A+B together with P006, then P004. Reviewed Claude's proposal
092b32c against current source, installed core 3.3.11 and raw F003 evidence. The
[combined design](p005_p006_recovery_design.md) agrees with the direction and specifies
one implementation increment, host checks and two essential bench cases. It remains
unapproved for implementation pending Claude review and JP approval.

Corrections to the proposal/review, preserving their original text: six of nine beacon
losses recovered IP in 3.5-5.4 s; two took about 13.2 s and one 25.25 s. Eight first
attempts began near 15 s, the last near 25.26 s. Removing only the first wait from
the 20:26 outage predicts about 44.2 s with identical attempt outcomes, not 30 s.
Longer TLS/MQTT allowances might help but success beyond the old caps is unproven.
Seven of eleven explicit image LOOP_GAP records were <=1.4 s, two were 1.784/1.969 s,
and two 5.192/5.264 s. These corrections do not change the agreed improvement order.

P005 retains TCP/ONLINE five-second limits, raises connect-only TLS/MQTT to ten seconds,
and permits one prompt retry after established loss; failed attempts keep 15 s backoff.
P006 selects the recognized actual SSID at initial/late configuration, deferring unknown
selection rather than treating it as secondary. No radio tuning or image changes.
The first bench case must use normal hotspot recovery: serial on already bypasses the
wait, so it cannot validate the new scheduling behavior. No bench case is issued yet.


### P005/P006 revision 2 - September 25, 2026, Codex

Integrated Claude review f5a25b7 at JP's request in the combined design. Prompt retry
now requires at least 60 seconds ONLINE, measured from real READY adoption to loss
adoption; repeated short sessions retain the normal 15-second wait. SSID selection
returns the configured network number, including reversed WIFI_PRIORITY=2 roles.
Added host-case requirements for both corrections and noted the accepted nonblocking
items (cancelled-attempt backoff, shutdown no-dispatch, and nondiscriminating bench
timing). Two bench cases remain planned, with a stable-session preparation for case 1.
Design only; awaiting Claude's focused check and JP implementation approval.


### P005/P006 implementation - September 25, 2026, Codex

JP approved revision 2 after Claude clearance 2d93c24 and authorized the combined
increment. Implemented >=60 s stable-session prompt retry, connect-only TLS/MQTT
ten-second allowances with ONLINE five-second restoration, 45/50-second attempt/stuck
bounds, and joined-SSID network-number selection shared by initial/late configuration.
The design records approval and section 9's editorial correction. All 379 checks in
16 host suites pass; no firmware compilation or hardware validation is claimed.
See the implementation handoff for review focus, counts and retained two-case scope.
Awaiting Claude code review before JP builds; no new bench procedure issued. P004
and changes to WiFi radio policy remain outside this increment.


### P005/P006 retained case 1 - September 25, 2026, Codex

JP reports responsive G-meter. Boot 136 demonstrates prompt recovery: 96.719 s ONLINE
before loss, MQTT BEGIN 11 ms after GOT_IP and 10.972 s after loss (earlier than the
old 15-second eligibility). Reconnected 750 ms after GOT_IP; worker total 730 ms.
UI/IMU/loop gaps 19/20/20 ms, stack 7228, internal/DMA largest 47092, zero drops/errors.
Joined/configured network 1 agrees. Recovery case passes; case 2 and JP acceptance
remain pending. JP confirmed the pre-test boot watchdog occurred during the serial
monitor switch, the known limitation; no reset occurred during this case. Evidence, hashes, clock caveat and
full metrics are in the P005/P006 implementation handoff, with raw copies preserved
in evidence/2026-09-25-p005-p006-case1/. No firmware changes or rebuild required.


### P005/P006 retained case 2 / bench complete - September 25, 2026, Codex

JP reports responsive G-meter. Same boot 136: hotspot loss cancelled pending id 7,
then id 8 began 15.011 s after worker END (about 15.005 s after adoption), despite IP
returning 11.146 s before that retry. JP sent on during id 8; it cancelled and cleaned
up before id 9 restored the real broker in 671 ms. This procedure variation preserves
the intended gate and also verifies restore waits for native TCP cleanup; no repeat
needed. UI/IMU/loop maxima all <=24 ms, worker stack 7228, internal/DMA largest >=51188
for these attempts, zero drops/errors/stuck faults or resets during the case.

The cumulative log also demonstrates the short-session rule: a loss after 16.919 s
ONLINE retained 15.002 s before retry. No physical cause is inferred for those earlier
transitions outside the submitted console window. Raw evidence preserved under
evidence/2026-09-25-p005-p006-case2/; hashes and precise timeline in the handoff.
Both planned cases pass. Awaiting JP's explicit acceptance, then separate P004 design;
no further testing or firmware work is requested now.


### P005/P006 accepted; P004 design - September 25, 2026, Codex

JP explicitly accepted P005/P006 after both retained cases and said to proceed.
The accepted checkpoint includes implementation 734ad92, Claude clearance 271f94b
and bench results through 02bd7bf. No additional P005/P006 bench case is required;
longer-handshake benefit remains a field measurement, not a guaranteed outcome.

Prepared P004 design revision 1 against current image/Live/source ownership. It proposes
one shared media transport worker for still and Live network operations, keeping LVGL
and decode/render on main, explicit single-buffer Live prefetch ownership, asynchronous
cleanup, preserved MQTT/retrieval exclusion and unchanged 20480-byte gate. Residual
decode/blit gaps are explicitly outside the network responsiveness target. The design
lists protocol/admission trade-offs, host checks and at most four focused bench cases.
Claude design review and JP implementation approval are next. No firmware changes,
build, flash, new measurements or bench instructions in this step.


### P004 deferred - September 25, 2026, JP decision recorded by Codex

JP approved deferring P004. The logs establish image-related main-loop blocking, but
JP has not identified the two F003 image waits as a practical issue requiring a fix.
A worker would keep UI/IMU service active during those waits, not necessarily shorten
network response time, and introduces substantial cancellation/buffer/Live complexity.
The expected benefit currently does not justify that complexity.

Preserve the findings and design; do not mark I003 fixed or automatically proceed with
review, implementation or its proposed tests. Continue ordinary car testing with accepted
MQTT improvements. Revisit only for demonstrated practical impact or new concrete
evidence, with JP's agreement, and assess a smaller solution first. This supersedes the
earlier planned P005/P006-to-P004 sequence. Project principle: address real problems
with a clear benefit and the smallest effective change; do not add architecture solely
because a measured delay exists. No firmware changes, build or flash.


## F004 - September 26 car sessions and cumulative export

Author: Codex, September 26, 2026. JP added today's car evidence and requested a
WiFi/MQTT review. **No symptoms reported.** Exact driving versus parked intervals,
route, and phone movements were not supplied; operating sessions below are not a
claim that the car was moving throughout. No firmware changes, build or flash.

### Evidence and coverage

Folder: `evidence/2026-09-26/`. One log, no screenshots in this submission:
`start-unknown_55-1-current-732766.log`.

- Actual length 732766 bytes, matching filename; 3460 records.
- SHA256 `62db8dafb2ab49229f8d1573b5719963c48ca9e1316ec926f3c4a0fd40df3211`.
- Computed CRC32 `09F0623B`. This is a local evidence checksum, not comparison with
  an independently supplied HTTP completion CRC.
- The complete 524908-byte F003 export is an exact prefix. Earlier boots 39-49
  are cumulative history, not new September 26 failures. New boots 50-55 have
  contiguous sequence numbers from 1; no missing sequence numbers within them.
- Boots 51-55 report compiled `Sep 25 2026 22:37:00`, consistent with the accepted
  P005/P006 bench build label. Exact flashed Git SHA is not embedded.
- All times below are synced local time, UTC-04:00. Initial boot/setup records may
  precede clock synchronization. File-open clock was unknown, hence start-unknown;
  this does not make the later synced event times unknown.

| Boot | Synced coverage, September 26 | End state |
|---|---|---|
| 52 | 13:18:47.849-13:35:58.912 | Clean shutdown, pending=0 |
| 53 | 14:17:49.704-14:41:40.440 | Clean shutdown, pending=0 |
| 54 | 16:40:12.671-17:01:46.798 | Clean shutdown, pending=0 |
| 55 | 18:55:56.214-18:56:14.827 | Current-log HTTP export begins |

The three completed sessions cover about 63 minutes of powered uptime in total.
All four September 26 boots report power_on, with no recorded watchdog/brownout.
The snapshot ends at HTTP_GET_BEGIN boot 55 id 1, as expected for current.log;
its own END/CLOSE and phone last-result screenshot are unavailable. No extra export
is required for this connection analysis.

### WiFi and MQTT results

**Zero WIFI_DISCONNECT and zero MQTT_LOST records in boots 52-55.** Each boot has
one successful startup MQTT attempt; no retries or failed attempts. All 62 periodic
HEALTH/NET_HEALTH pairs report WiFi and MQTT connected, worker online. Joined and
configured network 1 agree on all four boots. All 33 NET_END records report ok;
all eight still-image requests complete successfully.

| Boot | MQTT total ms | DNS ms | TCP ms | TLS ms | MQTT exchange ms |
|---|---:|---:|---:|---:|---:|
| 52 | 607 | 35 | 72 | 407 | 53 |
| 53 | 729 | 110 | 66 | 458 | 57 |
| 54 | 622 | 17 | 60 | 462 | 45 |
| 55 | 1009 | 53 | 209 | 653 | 56 |

Totals include work outside the measured subphases, so columns need not sum exactly.
Startup SERVICE windows show UI gaps <=28 ms and IMU gaps <=30 ms. Their loop gaps
of 610-1024 ms occur during setup (contexts=8192, loop_n=0), while UI/IMU are serviced;
these must not be reported as an MQTT-induced runtime freeze.

RSSI samples range from -24 to -86 dBm. The weak sample at 14:41:32 is after USB
power loss at 14:40:52, shortly before shutdown, with both connections still reported
up. Phone separation is plausible but unverified. Unlike F003, there is no beacon
loss today to explain. These observations support stable operation in this sample,
not elimination of the intermittent fault. They do not exercise the stable-session
prompt-retry rule or prove the benefit of the extended handshake allowances.

### Other measured behavior

- **16:43-16:44 still images:** three requests completed in 3914, 6031 and 3022 ms.
  Their header waits were 2883, 2590 and 2108 ms; the 6031 ms request also spent
  3203 ms downloading. All returned HTTP 200 and decoded successfully.
- **16:44:12 Live start:** connection succeeded after 5195 ms, with a 5302 ms main-loop
  gap recorded at 16:44:17.717. First frame arrived after 6.803 s. The cycle completed
  normally: 114 frames / 60.460 s = 1.89 FPS, maximum inter-frame gap 3.318 s.
  The other two completed cycles delivered 151/60.352 = 2.50 and 170/60.312 = 2.82 FPS.
  These are different field conditions, not a controlled performance comparison.
- There are five explicit LOOP_GAP records: three image_request and two live_connect,
  from 1.234 to 5.302 s. No concurrent WiFi/MQTT loss. A slow server or network path
  is possible; the records do not identify which. The known synchronous media path
  accounts for measured blocking, not necessarily the cause of the remote delay.
- Five Live sessions began. Three have successful duration END records. The remaining
  two (boots 53 and 54's final motion handover) run into power-related shutdown with
  no LIVE_END record. Do not classify them as network failures or completed cycles.
  Boot 53 also reports an inter-frame gap of 4.195 s near its end of session.
- Across September 26 HEALTH records: drops=0, truncated=0, queue high=7; logger stack
  minimum 3480 bytes. Two slow operations in boot 53 near 14:38:39, maximum flush
  124.554 ms; maximum write 7.200 ms and mount-inclusive SD maximum 177.205 ms.
- MQTT attempt stack minimum 7228 bytes, internal-largest minimum 51188 bytes.
  Periodic HEALTH internal-largest minimum 31732 bytes; retained DMA-largest minimum
  21492 bytes, only 1012 above the unchanged 20480 gate. Thus no recorded gate breach,
  but the media memory margin remains worth monitoring. Free-byte minima are different
  metrics and must not be substituted for largest contiguous block.

### Additional previous-night history newly available

Boot 50 has 16 unsynced records on the older 11:28:38 build; its date and termination
are not established. Boot 51 is the first record here of the 22:37:00 build and reports
reset=other/code=11, not a recorded watchdog. Its synced coverage is September 25
23:27:54-23:47:45. Its reset cause is not assigned to a user action without evidence.

Boot 51 lost WiFi with auth_expired at 23:47:14.687 and MQTT 15 ms later. USB power
went away at 23:47:15.771; no_ap_found/sta_leaving retries followed until clean shutdown
at 23:47:45.817, without IP recovery. This is a real additional late-evening interruption
close to power removal, not a September 26 mid-ride beacon timeout. The proximity does
not prove a common cause, nor does it validate P005 retry after IP restoration.

### Findings, limits and next decision

Codex findings (not yet cross-reviewed): I002/I005 remain open, with no September 26
recurrence. I001 has no new contrary evidence, but today's attempts are startup only.
I003 remains measured: slower media and main-loop blocking still occur, with successful
results and no practical symptom reported by JP. I004 remains occasional short storage
latency without loss. **P004 remains deferred under JP's explicit decision**; this
entry does not authorize a media worker or another bench campaign.

Continue ordinary car use, retaining full cumulative exports and noting approximate
local times of any noticed connection or display issue. No new firmware change or
special test is justified by this sample. Claude review is optional; if requested,
focus on the 16:43-16:45 media interpretation and the separation of boot 51 from today's
clean connection record. Original evidence remains unchanged and ignored by Git.


## F005 - September 27 morning ride, stable connections and Live FPS

Author: Codex, September 27, 2026. JP reports very stable behavior while observing
his module, no unexplained WiFi/MQTT drops, and asks whether the last software change
explains the improvement. He also requests measured FPS for the Live sequences.
No firmware changes, build or flash; no new bench case proposed.

### Evidence and integrity

One file in `evidence/2026-09-27/`, no screenshots:
`start-unknown_56-1-current-854829.log`, 854829 bytes (filename agrees), 4010 records.
SHA256 `d9332167784fb674ed3a63fa2a118589550c9f15311256929c02c9e053f6ff04`;
computed CRC32 `0FA7EB89`. This export contains the complete 732766-byte F004 file
as an exact prefix. Preserve original evidence; no deletion performed by Codex.

New coverage is boot 55's tail from yesterday and boot 56 this morning. Both boots'
sequences are contiguous (55: 1-88; 56: 1-511). Boot 56 reports power_on and compiled
`Sep 25 2026 22:37:00`, matching the P005/P006-era label but not proving an exact Git
SHA. Synced time is local UTC-04:00, from 09:00:49.003 to 09:51:11.646. Total powered
uptime at the final record is 3040114 ms, about 50 min 40 s; driving/parked boundaries
are not established by these times. Initial setup precedes CLOCK_SYNC.

The snapshot ends at HTTP_GET_BEGIN boot 56 id 1. It cannot contain its own transfer
completion and no last-result screenshot was supplied. Its hash is a local integrity
record, not independent proof of HTTP completion. No repeat download is needed.

### Connections and responsiveness

- Zero WIFI_DISCONNECT, zero MQTT_LOST, zero failed MQTT attempts in boot 56.
  One startup connection succeeds in 616 ms: DNS 14, TCP 71, TLS 450, MQTT exchange
  39 ms (total also includes unassigned overhead). No recovery attempt occurs.
- All 50 periodic HEALTH/NET_HEALTH pairs report WiFi/MQTT connected and worker online;
  no WiFi-event suppression. RSSI samples -42 to -29 dBm. Configured network 1 matches
  joined network 1, with no profile mismatch. All 22 NET_END records report ok.
- Startup UI/IMU service gaps both 26 ms. The 631 ms loop interval with loop_n=0 and
  contexts=8192 is setup, not a runtime MQTT freeze. No later MQTT service window exists
  because there is no reconnect to measure.
- Only one explicit runtime LOOP_GAP: 09:12:32.430, 1222 ms, including 1111 ms in
  live_connect. It succeeds. The retained OP_HEALTH loop maximum is also 1222 ms.
  This is the known synchronous media behavior; JP reports no practical problem.

### Live frame rates

FPS is frames divided by the full recorded elapsed duration, including startup wait;
not a sampled peak rate or a rate computed after removing the first-frame delay.
Times below identify LIVE_BEGIN, with results from the matching LIVE_END.

| Local start | ID | Frames | Duration s | FPS | End reason | First frame s | Maximum frame gap s |
|---|---:|---:|---:|---:|---|---:|---:|
| 09:01:32 | 2 | 167 | 60.245 | 2.77 | duration | 1.077 | 0.995 |
| 09:03:23 | 8 | 82 | 26.611 | 3.08 | screen_left | 1.228 | 0.410 |
| 09:12:31 | 9 | 171 | 61.633 | 2.77 | duration | 1.776 | 1.762 |
| 09:18:25 | 10 | 176 | 60.167 | 2.93 | duration | 1.339 | 1.143 |
| 09:41:36 | 13 | 180 | 60.182 | 2.99 | duration | 1.219 | 0.961 |

All five report failure=none. ID 8 ended when the screen was left, not through a
recorded network failure. The four full-duration cycles delivered 694 frames over
242.227 s, weighted mean **2.87 FPS**. Different durations/content/path conditions
prevent interpreting the short cycle's higher rate as a firmware improvement.

All nine still images succeeded (HTTP 200, expected bytes received), total times
1112-1383 ms. There is no repeat of F004's 3-6 s still responses or 5.302 s Live-connect
loop gap this morning. This is a field comparison, not a controlled benchmark.

### Logger and resources

No dropped/truncated records; queue high=8, writer stack minimum 3592 bytes. Two
slow-operation warnings at 09:35:34 and 09:35:41; maximum write 235.312 ms and flush
240.719 ms, without loss. These extend I004's recorded maxima but do not warrant
changes in the absence of an observed impact.

MQTT attempt stack minimum 7324 bytes; internal/DMA largest minimum 51188 bytes.
Periodic internal-largest samples minimum 26612; retained DMA-largest minimum 21492,
1012 bytes above the 20480-byte gate, unchanged from F004's lowest value. Internal
free minimum 25664 and DMA free minimum 18000 are different metrics from contiguous
largest-block minima; their historical extrema need not occur at the same instant.
No recorded largest-block gate breach, watchdog or reset within this session.

### September 26 post-export addendum (does not describe this morning)

New boot 55 tail confirms F004's export completed: HTTP_GET_END bytes=writer_bytes=
732766, both CRCs=09F0623B, crc_check=match, result=ok, matching the preserved file.
Appends resumed after a 12133 ms pause.

Later, USB power disappeared at 18:56:43.548. At 18:56:58.065, 14.516 s later by
uptime, WiFi reported auth_expired; MQTT loss followed 4 ms later by uptime. A pending
image failed with http_status/code=-1 at the same transition. Subsequent no_ap_found/
sta_leaving records represent retries of this one outage, not separate established
session losses. No IP restoration preceded clean shutdown at 18:57:41.810 (pending=0).

F004's no-loss statement was correct for its captured prefix, but must not be expanded
to the entire day. This newly visible loss is temporally associated with end-session
power removal. Phone departure/hotspot shutdown is plausible, not established, and
there is no basis to call it a new unexplained mid-ride loss. Keep the observation
without assigning a physical cause or asking JP for another test.

### Did the software cause the improvement? Findings and next decision

The measured result agrees with JP's observation: this morning was stable. A causal
claim about fewer WiFi drops is **not supported** by this evidence:

- P001 keeps UI/IMU responsive during MQTT connection work. That benefit was already
  demonstrated in bench cases and F003, but no reconnect happened this morning.
- The latest P005 change permits prompt retry after a >=60 s stable session and gives
  connecting TLS/CONNACK up to 10 s. It reduces avoidable recovery waits and allows
  slower handshakes; it does not alter WiFi radio/beacon behavior. Today's 450 ms TLS
  and 39 ms MQTT exchange never approach even the previous 5 s bounds.
- P006 fixes initial broker-profile selection from the joined network. Today's profile
  agrees, but no mismatch occurred here to demonstrate that fix making a difference.
- Neither change adjusts Live pacing or media throughput. Better network/server
  conditions are a plausible explanation for today's faster media, but are unmeasured.

Thus the known software benefits and this clean ride can coexist without claiming
the changes prevented the radio losses. It is too early to separate natural variation
from any indirect effect. I002/I005 remain open; I001 remains addressed. I003/P004 stay
deferred under JP's decision. Monitor I004 and memory using ordinary exports; no new
implementation or dedicated bench test justified. Review by Claude remains optional.


## F006 - September 27 afternoon BIKE ride

Author: Codex, September 27, 2026. JP installed a companion module on his bike and
requested analysis using this same field-journal workflow. Similar setup to the car;
**this session is a bike ride**, not a car ride. JP supplied no specific symptom.
Keep this module's boot numbering separate from car boots 39-56 in F001-F005.
No firmware changes, build, flash or new bench case performed.

### Evidence and scope

Folder `evidence/bike/`, one file and no screenshots:
`start-unknown_146-1-current-544946.log`, actual 544946 bytes, filename size agrees,
2495 records. SHA256 `63fefbae7ef35dcdb4f98ac524ec20494005eeaa4c61ac2dd4f9e932fa32b89d`;
computed CRC32 `79E78976`. Preserve as received. This is a different cumulative log
from the car export, not its replacement. All boot sequences 128-146 are contiguous
within each boot; sequence order is authoritative when asynchronous timestamps differ.

The afternoon ride is **boot 145**: power_on, compiled `Sep 27 2026 10:48:00`, matching
the day's UI-change build era but not embedding an exact Git SHA. Synced local coverage
UTC-04:00 is 14:55:16.343-15:45:16.685; uptime at clean shutdown is 3063741 ms (51 min
3.741 s including unsynced startup). Boot 146 is the later export session, synced
15:46:54.098-15:47:07.964, also power_on on the same build. It ends at HTTP_GET_BEGIN;
its own END/CRC/close records are not in this snapshot. The computed checksum identifies
the supplied file but is not an independent HTTP completion comparison.

Boots 128-144 are earlier bench/setup/history, not the afternoon ride. In particular,
boot 142 contains morning disconnect/reconnect activity and boots 142/144 report
watchdog resets before the ride. Do not count these as bike-ride failures or assume
all were monitor switches without confirmation. Earlier boot 130/136 monitor-switch
resets were already confirmed in the bench record. No reset occurs within boot 145,
and it ends SESSION_END reason=shutdown pending=0. No unlogged interval between
physical departure/arrival and powered times is inferred.

### Connectivity: slow initial discovery, then stable

**No WIFI_DISCONNECT or MQTT_LOST in ride boot 145 or export boot 146.** All 51 ride
HEALTH/NET_HEALTH pairs report connected/online, with no suppressed WiFi events.
Periodic RSSI -51 to -25 dBm. Configured/joined network 1 agree; no profile mismatch.

Startup details, measured from boot because the clock was not yet synchronized:

| Event | Uptime ms | Interpretation |
|---|---:|---|
| First scan ends | 5305 | 13 networks seen, requested SSID not found |
| Second scan ends | 8331 | 14 networks seen, requested SSID not found |
| Setup retry 2 | 53529 | About 45.2 s after the second scan ended |
| Next scan succeeds | 56839 | Requested SSID found |
| GOT_IP | 58254 | First connection, not recovery of a lost session |
| MQTT worker END | 59067 | Success, total 677 ms |
| MQTT connected adopted | 59262 | Main observes worker completion |
| SETUP_COMPLETE | 61083 | Ready |

The scan 'failed' result means the requested SSID was absent from returned results,
not that the driver scan itself failed. The scan profile field reports primary even
on the helper used to search a secondary name; do not infer both scans targeted the
same SSID from that label alone. Once reachable, MQTT was quick: DNS 116, TCP 61,
TLS 354, MQTT exchange 35 ms. Most startup delay was the existing WiFi retry policy,
not a slow broker handshake. Hotspot discoverability/enable timing is unknown; the log
cannot tell when the phone began advertising relative to those scans.

Startup SERVICE reports UI gap 217 ms and IMU gap 226 ms over an 873 ms window,
loop_n=0, before SETUP_COMPLETE. Source initWiFi() services background work between
200 ms stabilization delays; this supports setup cadence as the explanation. Do not
claim the usual <=30 ms startup service result or a runtime MQTT reconnect freeze.
The P001 worker itself completes successfully; no post-startup reconnect is measured.
Export boot 146 connects successfully in 921 ms (UI/IMU gaps 26/28 ms).

### Media and the isolated pause

Both still requests succeed with HTTP 200 and exact expected byte counts: 14:57:50,
1806 ms total; 15:40:44, 1369 ms total. All three Live sessions report failure=none.
FPS below is frame count divided by full elapsed duration, including startup.

| Local start | ID | Frames | Duration s | FPS | End | First frame s | Max frame gap s |
|---|---:|---:|---:|---:|---|---:|---:|
| 14:57:51 | 2 | 156 | 60.308 | 2.59 | duration | 1.312 | 1.972 |
| 15:31:47 | 3 | 167 | 60.382 | 2.77 | duration | 1.353 | 0.991 |
| 15:40:45 | 5 | 14 | 6.089 | 2.30 | screen_left | 1.096 | 0.452 |

The short final sequence ended on leaving the screen, not a recorded network failure.
Only the two unsuccessful startup scans have failed NET_END results; all media network
operations succeed.

At **15:38:00.468**, one LOOP_GAP records **1102 ms**, observed_span=unmeasured,
span_ms=0. Nearby health snapshots show screen 4 (inclinometer), idle media, WiFi/MQTT
online and no increase in storage maxima. No recorded UI action or network attempt
coincides with it. The log establishes a main-loop scheduling gap, not its cause or
whether JP noticed a freeze. Do not attribute it to MQTT, SD, touch or NVS without
evidence. This becomes I007 for review/monitoring, not automatic implementation.

### Resources: a new low worth reviewing

Zero logger drops, truncations or slow-operation counts; queue high=7, writer stack
minimum 3592 bytes. Maximum write 9.225 ms, flush 12.352 ms, mount-inclusive SD
172.862 ms. Worker stack minimum 7228 bytes and attempt internal/DMA-largest minimum
51188 bytes. No error-level records, media allocation failures or logger errors in
ride boot 145. USB power disappears at 15:44:24.921; orderly shutdown follows at
15:45:16.685 with no pending log records.

A new low: retained **DMA-capable largest block 19444 bytes**, compared with 21492 in
F004/F005. It was 24564 at 14:58:15 during the first Live and 19444 at 14:59:15 after
that cycle, so the minimum occurred in that interval, not necessarily at the latter
sample. It remains 19444 thereafter because this is a boot-retained minimum, not proof
of a persistently small current block or accumulating leak. No MQTT attempt overlaps
this interval. Media activity is a temporal association; it does not identify the
allocation responsible or prove the two added UI labels caused it.

The specification's 20480-byte gate is for **internal largest block**. Periodic general
internal-largest samples stay >=31732, while DMA-largest uses the narrower internal+
DMA capabilities and is retained across samples. Thus 19444 is 1036 below the numerical
reference, but not alone proof that the formal general-internal gate was crossed.
Conversely, periodic samples cannot prove its transient minimum stayed above the gate.
No full log status or per-media general-internal retained minimum was supplied here.
Record I006 honestly as a reduced memory margin requiring focused review, not a crash,
not a proven leak, and not a blanket resource-gate pass.

### Findings and next decision

Connectivity during the actual ride was stable; I002/I005 remain open historically.
P005 retry after established loss was not exercised. Startup discovery wait is separate
from a disconnect. JP says late hotspot availability is possible and asks to focus
on the ride itself; no startup follow-up is requested. I001 remains addressed for the
previously measured MQTT problem; the new unmeasured I007 gap is not attributed to it.
P004 remains deferred. I006/I007 are the new observations for a focused Claude review,
with no authorization for memory tuning, a new worker, or a firmware change.

JP replied that delayed hotspot availability is possible and requested focusing on
the ride; he did not confirm a perceived pause at 15:38. Do not pursue startup testing.
Continue normal use and retain this module's logs separately from car exports. Recommend Claude
spot-check the retained-vs-current memory interpretation and unmeasured pause, following
the shared review workflow, before deciding whether any narrow follow-up is worthwhile.


## F007 - September 27 later CAR rides: repeated link loss and slow recovery

Author: Codex, September 27, 2026. JP reports WiFi drops and a long MQTT disconnection
around 12:50. This is the car module, separate from F006's bike module. No new UI-freeze
symptom was reported. Closest logged prolonged cluster is **12:53-12:55**; no recorded
WiFi/MQTT loss occurs at exactly 12:50. Treat JP's time as approximate.

### Evidence and coverage

`evidence/2026-09-27-car/start-unknown_65-1-current-1271452.log`: 1271452 bytes,
5889 records, filename size agrees. SHA256
`315decdd7e5286d1ceff97405b87c622dcce0fa60718580c7fc1ed6f0e2d9798`;
computed CRC32 `12A4B338`. No screenshots supplied. The entire 854829-byte F005
morning file is an exact prefix, so earlier faults are not new afternoon events.

Boot 56 tail confirms F005 export success, both device CRCs=0FA7EB89 over 854829 bytes,
matching that retained file, with appends resumed after 13703 ms. Boot 57 is a short
unsynced older-build session with no established date/ending. Boot 58 reports other/
reset_code=11 on the newer compiled label; do not infer a spontaneous fault from it.
Boots 59-65 report power_on, with no intervening ride watchdog or brownout recorded.
New analyzed boots 58-65 each have contiguous sequence numbers starting at 1.

All these new boots report compiled `Sep 27 2026 10:48:00`, consistent with the UI-label
build era including accepted P001/P005/P006, not proof of an exact flashed Git SHA.
Synced local times UTC-04:00; initial setup may be unsynced:

| Boot | Synced coverage | End |
|---|---|---|
| 58 | 11:20:09-11:22:36 | shutdown |
| 59 | 11:29:49-11:41:19 | shutdown |
| 60 | 11:48:03-11:53:32 | shutdown |
| 61 | 12:49:22-13:09:19 | shutdown |
| 62 | 14:22:22-14:45:16 | shutdown |
| 63 | 17:37:07-18:25:22 | shutdown |
| 64 | 18:53:56-19:32:45 | shutdown |
| 65 | 19:46:01-19:53:41 | current-log export begins |

All seven completed sessions end pending=0. The last snapshot excludes its own HTTP
completion as expected; no additional export needed for this analysis. Boot 63 also
records an earlier successful 1160268-byte HTTP export, device CRC check match and
result=ok; no separately supplied phone file is assumed for that intermediate transfer.

### The reported long outage: boot 61

The first WiFi beacon loss is 12:53:03.381, MQTT loss adopted at 12:53:03.403. IP
returns 12:53:17.690 after a failed reassociation/auth_expired within the same outage.
MQTT starts 2 ms after GOT_IP and succeeds at 12:53:26.987. Total MQTT outage
**23.583 s**, including about 14.3 s to regain IP and a 9.290 s connect attempt.
It then stays online only **10.196 s** before another loss.

The longest uninterrupted outage is **12:53:37.182-12:54:21.512 = 44.329 s**:

| Step | Local time | Contribution |
|---|---|---|
| MQTT loss after beacon timeout | 12:53:37.182 | Start |
| IP restored | 12:53:40.699 | 3.517 s after loss |
| Retry starts | 12:53:52.187 | 15.004 s after loss; short prior session retains backoff |
| TLS attempt fails | 12:54:04.161 | TCP 1958 ms + TLS 10003 ms; total 11975 ms |
| Next retry starts | 12:54:19.168 | 15.007 s after worker END |
| MQTT restored | 12:54:21.512 | Final successful attempt 2341 ms |

The first 15 s includes WiFi recovery; do not add those 3.517 s again. Approximately
30 s is the specified retry spacing, 14.3 s connection work/adoption. The ten-second
TLS failure has no fresh detailed TLS error, so no certificate/server error is inferred.

Online lasts another **12.301 s**, then a third loss at 12:54:33.813. IP returns
12:54:37.365; the short-session rule again waits until 12:54:48.814, then a 5550 ms
attempt restores MQTT at 12:54:54.368 (**20.555 s** outage). From first loss to this
restoration is about 111 s with two brief online intervals, not one continuous 111 s
MQTT disconnection. This repeated loss explains a prolonged impression of instability.

### All recovered MQTT outages in new coverage

Measured from MQTT_LOST adoption to MQTT_CONNECTED adoption; retry driver events do
not each count as a new outage. There are **11 recovered MQTT outages**, containing
**14 beacon-timeout events while USB power remains present**. Three additional beacon
losses occur during already-disconnected recovery, explaining the different counts.

| Loss time | Boot | MQTT unavailable s | Main recovery complication |
|---|---:|---:|---|
| 11:51:37 | 60 | 24.654 | TCP fails at 5002 ms, then 15 s retry spacing |
| 12:53:03 | 61 | 23.583 | 14.3 s IP recovery and slow successful TCP/TLS |
| 12:53:37 | 61 | 44.329 | Short-session backoff, ten-second TLS failure, retry |
| 12:54:33 | 61 | 20.555 | Short-session backoff plus 5.550 s connect |
| 13:06:06 | 61 | 35.645 | WiFi drops again during TLS; cancellation then retry |
| 13:07:14 | 61 | 24.269 | Short-session backoff, another WiFi loss, slow TLS |
| 14:27:12 | 62 | 8.548 | 3.6 s IP recovery, then 4.969 s connect |
| 14:27:57 | 62 | 38.505 | Short-session backoff, TCP timeout, another WiFi loss |
| 14:37:26 | 62 | 27.250 | DNS fails after 7000 ms, then retry succeeds |
| 19:16:31 | 64 | 16.219 | Successful TLS takes 9741 ms |
| 19:52:13 | 65 | 12.965 | DNS 2369 ms plus successful TLS 6766 ms |

The DNS failure is a resolver failure returned before the 15 s application deadline,
not proof that the configured wait was shortened to 7 s. Causes span DNS, TCP, TLS
and repeated link loss; no single universal DNS explanation fits.

Four further MQTT losses near session endings follow USB power removal: 11:22:13,
13:08:58, 14:44:54 (auth_expired), and 18:25:01 (beacon_timeout then assoc_expired).
They do not recover before clean shutdown and are separate from the 11 recovered
outages. The last has weak reported RSSI -78/-90 dBm. The 14 powered beacon events
report -34 to -47 dBm, so weak sampled signal alone does not explain those episodes.
RSSI at an event does not prove continuous beacon reception or a healthy internet path.
Phone movement, hotspot policy, radio environment and upstream conditions remain
unresolved; do not assert a physical cause from reason labels alone.

### What the accepted changes did and did not fix

P005 now has positive field evidence beyond the earlier clean rides:

- After stable sessions, the first MQTT attempt starts about 2-18 ms after restored
  IP in the measured cases; it does not impose an extra 15 s initial recovery wait.
- Short sessions of 10.196, 12.301, 32.248 and 36.815 s retain the intended backoff.
  These delays are policy operating as approved, not a newly found scheduling defect.
- Four successful TLS phases exceed the old 5000 ms allowance: boot 61 id 7 **8483 ms**,
  boot 61 id 8 **6641 ms**, boot 64 id 2 **9741 ms**, boot 65 id 2 **6766 ms**.
  This establishes that the extended allowance is useful for real slow handshakes;
  exact counterfactual recovery time on old firmware is not measurable here.
- One TLS attempt still fails at 10003 ms. The allowance helps but cannot guarantee
  success or keep a flapping WiFi association alive. No further timeout increase is
  proposed automatically.

There are 16 post-startup attempts: 11 success, two TCP failures, one TLS failure,
one DNS failure, one cancellation on renewed WiFi loss. Across all these windows,
UI gap <=77 ms, IMU/loop <=74 ms, and all over100 counters zero. P001 continues to
prevent multi-second main-task freezes during long MQTT work. These maxima are higher
than F003's <=25 ms but remain under 100 ms. A one-millisecond serial_commands span
in SERVICE is not evidence of actual user commands or the cause of larger UI calls.
No MQTT-only loss without a corresponding WiFi episode occurs in this new coverage.

### Media, logging and memory

All 18 still images succeed; the slowest completes in 1731 ms. Sixteen Live sessions
begin: ten end normally on duration, two on screen_left, three fail connection_closed
at the post-power-removal WiFi losses (13:08:58, 14:44:54, 18:25:01). One in boot 60
runs into shutdown without LIVE_END; do not invent its completion or a network failure.

Full-cycle FPS (frames divided by entire recorded duration):

| Start | Frames | Duration s | FPS |
|---|---:|---:|---:|
| 11:30:25 | 186 | 60.366 | 3.08 |
| 12:50:05 | 154 | 60.339 | 2.55 |
| 13:00:40 | 185 | 60.459 | 3.06 |
| 14:23:21 | 190 | 60.208 | 3.16 |
| 17:38:02 | 138 | 60.341 | 2.29 |
| 18:17:41 | 174 | 60.245 | 2.89 |
| 18:19:57 | 169 | 60.197 | 2.81 |
| 18:54:36 | 196 | 60.282 | 3.25 |
| 19:22:45 | 193 | 60.358 | 3.20 |
| 19:24:15 | 200 | 60.366 | 3.31 |

One successful cycle (19:22:45) includes a 4.557 s frame gap despite its 3.20 average
FPS, so average FPS is not proof of uniformly smooth playback. Only three explicit
main-loop gaps, all media spans, 1018-1140 ms; no F006-style unmeasured gap here.

Logger drops/truncations=0; queue high reaches 9 without loss. Three slow-operation
increments across boots 61/64, maximum write 118.180 ms and flush 232.659 ms. Writer
stack minimum 3016 bytes. Across all new MQTT attempts, worker stack >=7228 and
attempt internal/DMA-largest >=45044 bytes. Periodic general-internal-largest >=31732,
retained DMA-largest >=21492. No recurrence of bike I006's 19444 low. As with F006,
periodic general-memory samples and retained DMA minima are different metrics and
do not by themselves establish every transient general-internal minimum.

### Findings and next decision

I002 remains the principal unresolved issue: powered WiFi losses recur despite good
sampled RSSI. I001 stays addressed; P005 behavior and useful longer TLS allowances are
now demonstrated in the field, while some long recovery comes from intentionally
retained backoff during flapping. I005's earlier MQTT-only outage does not recur as
an independent pattern here. P004 remains deferred; I004 continues without loss;
I006/I007 from the bike are not reproduced by these car sessions.

Recommend Claude's focused review because JP observed a symptom and this evidence
changes P005's field-validation status. Review the 12:53 timing decomposition, stable/
short-session retry distinction, four slow successful TLS phases, and the powered versus
end-session outage count. Continue normal field collection; no code/build/flash or
extra bench campaign is justified solely by this analysis. Do not change retry policy
again without weighing faster flapping recovery against repeated connection load and
JP's preference for essential, evidence-based changes.

### Claude review - September 27, 2026 (acf05d5)

Raw file checked independently: SHA256 and CRC32 `12A4B338` match, with 5889 records.
All 11 recovered outages, their phase timings and the stable/short-session split
reproduce exactly.

**Confirmed findings**
1. **Every recovered outage starts with a driver beacon timeout 3-23 ms before MQTT
   loss,** at RSSI -34 to -47 dBm. None is an MQTT-only loss.
2. **After each beacon timeout the hotspot is back almost at once.** In 13 of 15
   powered beacon timeouts, the rejoin is identical: one failed scan at +2.4 s,
   association at +2.5 s, IP at +3.55 +/- 0.1 s. The exceptions are 12:53:03, which had
   an extra `auth_expired` and IP at +14.3 s, and the post-power 18:25 event. This
   differs from F002, where the AP stayed invisible for up to 24 s. In F007 the
   association breaks and the AP is available again about 2.5 s later.
3. **Losses come in bursts:** 12:53:03, 12:53:37, 12:54:33; 13:06:06, 13:06:18,
   13:07:14, 13:07:25; 14:27:12, 14:27:57, 14:28:31. Intervals are 11-56 s, then the
   link is quiet for 10+ minutes.
4. **P005 works as designed.** After stable sessions, the first attempt starts 2-18 ms
   after IP. Four successful TLS handshakes of 6.6-9.7 s would have failed under the old
   5 s cap. One TLS failure at 10003 ms shows the cap can still be reached.
5. **The 15 s waits in bursts are idle time with the link up.** Waiting with IP restored
   and no attempt: 12:53:37 11.5 s, 12:54:33 11.4 s, 14:27:57 11.4 s. At 13:06:06 an
   attempt was cancelled by a renewed WiFi loss, and the next one still waited 15 s from
   the cancellation: 11.5 s idle after IP returned at +15.2 s.
6. **P001 still holds.** In the 16 post-startup windows the maximum UI gap is 77 ms,
   with over-100 counts all zero.
   - The rise from F003's <= 25 ms comes from single long `lv_timer_handler` calls
     (ui_call_ms 46-67 ms), not from MQTT waits. These occurred on screens 1 and 4,
     about the cost of one full-frame blit.
   - One startup window (boot 65 id 1, unsynced) records `ui_over100=1` (120 ms gap,
     101 ms call). That is outside the post-startup scope, as Codex states, but should
     not be read as "never over 100 ms".

**Hypotheses (not established)**
- The beacon losses look like short interruptions on the phone or radio side, not loss
  of range or a long hotspot shutdown. The AP is back within about 2.5 s, RSSI is
  strong, and module power saving is off. The logs cannot show when beacons actually
  stopped, only when the driver gave up, so the true pause length is unknown.
- The recent rise in UI-call time is likely full-screen redraws on the active screen
  (dashboard or inclinometer), not networking. Look into it only if JP notices
  sluggishness.

**Proposed improvement (one, small; JP decision)**

**P007 - treat a WiFi-caused loss or cancellation as "link returned: retry now",
whatever the session length.** Keep the 60 s gate for losses while WiFi stays
associated (the broker-kick storm case B1 guarded against), and keep 15 s after a
genuinely failed attempt with the link up.
- **Why it is safe:** each prompt attempt needs a full WiFi down-then-up cycle first
  (at least about 3.5 s, and 11+ s between losses here). The attempt rate is therefore
  bounded by the physical link, not by the broker. There is still only one attempt,
  one TLS context and one lease at a time. The memory gate, cancellation and media
  refusal are unchanged.
- **Expected effect on F007:** 4 of the 11 outages about 11.5 s shorter, assuming the
  same attempt outcomes:
  - 12:53:37: 44.3 -> about 32.8 s
  - 12:54:33: 20.6 -> about 9.1 s
  - 13:06:06: 35.6 -> about 24.1 s
  - 14:27:57: 38.5 -> about 27.1 s

  In a burst, a prompt attempt may be cancelled again. That costs one handshake, not
  extra wall time.
- **Complexity:** main needs to know that a link-down event occurred between the last
  adopted connection or attempt and this loss or cancellation. The WiFi event callback
  can increment a counter (`netLinkEvent(false)` already exists). No worker or protocol
  change. Host checks: the link-caused short-session loss is prompt, the link-caused
  cancellation is prompt, and a link-up short-session loss keeps 15 s. Validate in
  ordinary rides; no bench campaign.

**Not recommended now**
- **Shorter spacing after a failed attempt with the link up (15 -> 5 s).** Only three
  cases (11:51 TCP, 12:53:37 TLS, 14:37 DNS). Each next attempt succeeded, but against a
  truly unreachable broker this would roughly triple attempt and lease frequency.
  Revisit with more evidence.
- **Keeping the MQTT socket across a 3.5 s same-IP rejoin, or lengthening the ESP32
  beacon/inactive timeout.** Either could avoid reconnects entirely, but both are
  unproven. We do not know whether the iPhone NAT preserves the TCP session, or how long
  beacons actually stop. They would also change WiFi or ownership policy. Revisit only
  if P007 plus more rides leave outages practically annoying.


### P007 direction and design handoff - September 27, 2026, Codex

JP approved the direction of Claude's F007 proposal at cb06706: link-caused MQTT
losses and cancellations should become eligible on link return even after short
sessions. The [P007 revision-1 design](p007_link_return_retry_design.md) specifies
main-side link-cycle tracking, terminal adoption and one pending eligibility flag,
while retaining broker-kick stability, genuine-failure spacing and all admission
protections. This is recovery scheduling, not a fix for the underlying beacon loss.
Design submitted for Claude review; implementation is not yet approved. Validation
will use ordinary rides, with no new bench campaign. No code, build or flash.

Claude's review is integrated as the basis of this proposal. Preserve the powered
count distinction: the analysis counts 14 powered beacon events plus one after power
removal, whereas review point 2 calls all 15 powered before identifying the post-power
exception. This wording does not change the 11 recovered outages or P007 rationale.


### P007 implementation handoff - September 27, 2026, Codex

Following Claude's no-blocker design review at 2362ea0, JP approved implementation
and explicitly adopted S1 (link-down counter under the existing owner lock, exposed
through View). The [implementation handoff](p007_implementation_handoff.md) records
the small counter change and main-side retry scheduling, with 405 passing host checks
in 17 suites. Broker-only stability and genuine-failure backoff remain; no radio,
worker execution or timeout change. Await Claude code review before JP builds.
No build, flash or hardware test performed. Ordinary rides will validate recovery
timing and media/refusal frequency; no new bench campaign. I002 remains open.


### P007 code-review notes - September 27, 2026, Codex

Claude cleared ec487bc at 1551e65. A small subsequent logging correction suppresses
the misleading wait-15-seconds retry record on successful Result adoption without
changing scheduling. All 407 host checks pass. Resource deferrals retain their
uncounted 15 s backoff and must be separated from network failures in ride analysis;
pre-dispatch request refusal instead retains prompt eligibility. See the handoff
addendum for the delta awaiting Claude's quick review. No build or flash.


## F008 - September 28-29 car rides: P007 exercised in the field

Analysis: Codex, September 29, 2026. JP reports updating firmware yesterday morning
and no noticeable problems during driving. Scope is every newly appended record since
F007, not just the new-firmware rides. Local times below are synced UTC-04:00; use
up_ms for interval calculations. Stationary/driving boundaries within each powered
session are not independently known.

### Evidence and cumulative boundary

- Folder: evidence/2026-09-car; one file, no screenshots supplied.
- File: start-unknown_77-1-current-1804524.log, **1,804,524 bytes / 8,301 records**.
  Filename length matches; computed CRC32 **A2A2F2ED**.
- SHA256: **6e558c8557882b5e902ecc27403d1b3958dcf0877a0328e9b679bea55578aa3f**.
- The first 1,271,452 bytes hash to F007's recorded SHA256
  **315decdd7e5286d1ceff97405b87c622dcce0fa60718580c7fc1ed6f0e2d9798**.
  Thus the earlier export is preserved byte-for-byte even though its former evidence
  folder currently contains no file. Do not count its historical faults again.
- New portion: **533,072 bytes / 2,412 records**, boot 65 tail plus boots 66-77.
  New sequences are contiguous within each boot. The final snapshot excludes its own
  HTTP_GET_END, so the computed file CRC is not independently matched to that latest
  device END or last-result screenshot. No extra export is needed for this analysis.
- Boot 65 tail now confirms F007 export completion: bytes=writer_bytes=1271452,
  both CRCs=12A4B338, crc_check=match, appends=resumed, paused_ms=20546.

### Firmware and coverage

Boot 66 and the brief unsynced boot 67 still identify compiled="Sep 27 2026 10:48:00".
Boots **68-77** identify compiled="Sep 28 2026 07:49:17". Their wifi_return records
and absence of successful-result retry records support deployment of the P007-era
behavior including the logging correction. The log does not embed a Git SHA; do not
claim an exact flashed commit from current main (79430dc, documentation clearance).

| Boot | Synced coverage | Interpretation |
|---|---|---|
| 65 tail | Sep 27 19:53:41-19:55:16 | Previous export completion and end of previous session |
| 66 | Sep 28 06:45:44-07:07:06 | Old firmware morning ride; recovered long outage |
| 67 | Unknown; only through up_ms=5365 | Brief old-build startup; no SESSION_END |
| 68 | Sep 28 08:14:36-08:19:59 | First new build, brief session with power toggles |
| 69 | Sep 28 09:45:20-10:03:09 | New build, three WiFi-led outages |
| 70 | Sep 28 11:37:20-11:48:03 | New build, three WiFi-led outages |
| 71 | Sep 28 11:57:44-12:17:34 | No recorded WiFi/MQTT loss |
| 72 | Sep 28 16:06:07-16:27:46 | MQTT-only outage while WiFi stays associated |
| 73 | Sep 28 17:11:34-17:34:07 | Two outages; one cancelled attempt during renewed loss |
| 74 | Sep 29 06:44:19-07:21:18 | One outage, mainly waiting for usable WiFi |
| 75 | Sep 29 10:31:07-11:02:09 | Two outages; one cancelled attempt; Live frame gaps |
| 76 | Sep 29 12:08:26-12:33:21 | No recorded WiFi/MQTT loss |
| 77 | Sep 29 13:31:33-13:31:40 snapshot | Successful startup and iPhone export |

Boots 68-76 total **193.64 minutes from boot to shutdown** (not all driving).
All nine end with SESSION_END reason=shutdown pending=0. Boot 68 reset=other/code11
coincides with the build transition; cause is not established, and it is not evidence
of an in-ride watchdog. Boots 69-77 are power_on. No new ride watchdog/brownout or
worker fault is recorded. Boot 67's missing end is explicitly left unexplained rather
than counted as a runtime firmware crash.

### Old-firmware and prior-session additions

Boot 65 loses USB power at Sep 27 19:54:17.558, then Live ends with a fetch timeout
at 19:54:53.495. MQTT reports state=-4 loss at 19:55:00.720 without a new WiFi event;
TCP setup fails after 5004 ms and shutdown follows at 19:55:16.442. This is a
post-power-removal end-session interruption, not a newly powered P007 outage.

Boot 66 has one **83.125 s** recovered MQTT outage, Sep 28 **06:51:03.915 to
06:52:27.041**, with three beacon losses. Initial IP return takes about 25.3 s;
the first reconnect fails at the 10 s TLS allowance, the next is cancelled by renewed
WiFi loss, and old policy waits another 15 s after cancellation (11.480 s after IP
has returned) before success. This precedes the new build and is not a P007 regression.
Its three recovery attempts keep UI <=90 ms, IMU/loop <=87 ms with no >100 counts.

### New-firmware outage timeline

All times in this table use MQTT_LOST to subsequent MQTT_CONNECTED, including cleanup
and retry delays. All twelve outages occur with recorded USB power present and recover.

| Date/time of MQTT loss | Boot | Outage seconds | Measured explanation |
|---|---:|---:|---|
| Sep 28 09:56:11 | 69 | 19.332 | WiFi IP return ~13.2 s; connect 6.110 s |
| Sep 28 09:56:44 | 69 | 12.973 | Short ONLINE 13.581 s; immediate retry after IP, connect 9.362 s |
| Sep 28 09:57:29 | 69 | 8.984 | Short ONLINE 32.179 s; immediate retry, connect 5.389 s |
| Sep 28 11:45:21 | 70 | 8.251 | IP return ~3.6 s then successful connect |
| Sep 28 11:45:45 | 70 | 29.987 | Short ONLINE 15.975 s; WiFi/auth recovery takes ~23.9 s |
| Sep 28 11:47:03 | 70 | 3.421 | Short ONLINE 47.671 s; IP return ~2.7 s and fast connection |
| Sep 28 16:10:27 | 72 | 20.597 | No WiFi loss; TCP setup fails at 5003 ms, retained 15 s retry then success |
| Sep 28 17:15:33 | 73 | 20.577 | WiFi returns, attempt cancelled by another beacon loss; prompt replacement succeeds |
| Sep 28 17:29:31 | 73 | 21.304 | IP return ~13.2 s; connect 8.138 s |
| Sep 29 06:49:54 | 74 | 26.034 | Repeated unsuccessful joins; IP return ~25.3 s, connect 729 ms |
| Sep 29 10:40:01 | 75 | 10.369 | WiFi return then connect 6.711 s |
| Sep 29 10:40:24 | 75 | 18.419 | Short ONLINE 12.159 s; renewed WiFi loss cancels first attempt; prompt replacement succeeds |

**WiFi:** eleven recovered outages begin with beacon loss. Two additional beacon
losses happen inside pending attempts: **13 powered beacon events**, not thirteen
separate MQTT outages. The other 39 driver disconnect records are 19 no_ap_found,
19 sta_leaving and one auth_expired during recovery. Last reported RSSI at beacon
loss is -33 to -47 dBm. These strong samples do not establish uninterrupted radio
quality, nor identify an iPhone/ESP32 cause. Some IP recoveries now take 13-25 s;
P007 cannot eliminate that unavailable-link interval.

### P007 field validation and retained failure policy

All **13** post-startup attempt starts following a fresh WiFi return occur **2-19 ms**
after the latest GOT_IP (device uptime). Each relevant terminal decision reports
policy=wifi_return, link_changed=1, wait_ms=0. No successful-result backoff record
appears; the logging correction is exercised.

- Five lost sessions were ONLINE for less than 60 s: **13.581, 32.179, 15.975,
  47.671 and 12.159 s**. They all receive wifi_return eligibility. Four have usable
  link back before the former 15 s deadline, so the scheduling improvement is directly
  visible; the 15.975 s session takes ~23.9 s to regain IP, where old backoff would
  already have expired. Do not claim a 15 s saving for every short session.
- Sep 28 17:15:46.256: TLS attempt cancelled after a second beacon loss. Result
  adoption at up_ms=272517 schedules zero wait. GOT_IP=273744, next BEGIN=273752:
  **8 ms after IP**, not another 15 s after cancellation.
- Sep 29 10:40:35.646: another TLS cancellation. Decision=586971, GOT_IP=590630,
  next BEGIN=590633: **3 ms after IP**. Both replacements succeed.
- A different path is correctly retained at Sep 28 **16:10:27**: no WiFi event in
  boot 72, MQTT state=-4 loss after ~265.6 s ONLINE, policy=stable. Immediate attempt
  fails TCP setup (5003 ms). policy=backoff at up_ms=283729; next BEGIN=298732,
  **15003 ms later**, and succeeds. This supports I005's recurrence, not a beacon
  cause or a proven broker defect. WiFi association is not proof of internet reachability.

There are **15 post-startup attempts**: twelve successes, two link-caused cancellations
and one TCP failure. All ten startup attempts also succeed. No resource-deferral
result, worker fault, initial-budget exhaustion or IMAGE_REFUSED/LIVE_REFUSED is
recorded. MQTT_IMAGE includes seven ignored_live results, which are the existing
Live exclusivity behavior, not new MQTT lease refusals. This sample therefore does
not show a practical increase in media refusals from prompt retries, but cannot
establish that none will occur in future bursts.

The data validates P007's intended scheduling paths. It does not support a claim
that P007 prevents WiFi loss or that total outage durations are a paired before/after
improvement under identical radio/cellular conditions.

### Responsiveness, memory and logging

- All 15 recovery SERVICE windows: UI gap <=**66 ms**, IMU <=**65 ms**, loop <=**64 ms**;
  every over100 counter is zero. This supports JP's symptom-free observation and I001
  remaining addressed, including failed/cancelled reconnects.
- Startup is separate: boot 72 id=1 records UI=105 ms and IMU=113 ms, one over100 each.
  Setup windows have loop_n=0 and a loop gap equal to the startup window (maximum
  912 ms); that is not evidence the serviced UI was frozen for that whole interval.
- MQTT attempt minimum stack margin **7164 bytes**, internal-largest **47092 bytes**,
  above the 2048/20480 gates. No allocation-failure record. Stack remains PSRAM with
  internal TCB in attempt reports.
- Periodic general-internal largest minimum **28660 bytes**. Retained DMA-largest
  reaches **19444 bytes in car boots 68/72/75/76**, reproducing I006 outside the bike.
  That retained capability-specific minimum is not the same measurement as the general
  internal-largest admission gate; periodic snapshots cannot certify every transient
  outside MQTT attempts. Keep monitoring; do not declare a gate failure or dismiss it.
- HEALTH drops=0, truncated=0 throughout; sequence continuity agrees. Queue high <=9.
  Five slow-operation count increments across boots 68/72/75; measured write/flush
  maxima **118.569/233.910 ms**. Writer stack minimum **3480 bytes**. No logging loss,
  incomplete shutdown queue, or new storage error is recorded.

### Images, Live and other pauses

All **20 still-image requests succeed**, longest total=1824 ms. There are 19 Live
starts: twelve duration completions, one fetch timeout and six without LIVE_END before
shutdown. Do not manufacture failure or FPS values for the six shutdown-truncated
sessions. The timeout is Sep 28 17:34:07, after USB removal at 17:33:13 and immediately
before session shutdown; it is an end-session media failure, not a recovery freeze.

The twelve full cycles deliver **1.92-3.16 FPS**, aggregate **2.73 FPS**
(1979 frames / 723.604 s), calculated from frames divided by elapsed duration.
Five explicit main-loop gaps are media-attributed, **1.029-1.092 s**; no new unmeasured
>=1 s gap reproduces I007. P004 stays deferred because JP reports no practical symptom.

Two separate Live frame gaps are **4.542 s at Sep 29 10:33:09** and **4.370 s at
10:35:39** (boot 75). Both cycles complete. MQTT and WiFi remain connected during
these intervals; the WiFi losses occur later around 10:40. These are frame-delivery
gaps, not proof of a 4.5 s UI/main-loop freeze. No new media worker is justified by
this measurement alone.

### Findings, decision and review handoff

P007's two target cases (short-session link loss and cancellation) now have ordinary-
ride evidence, with the unchanged genuine-failure backoff also exercised. I001 remains
addressed. I002 remains open; I005 recurs as an independently timed TCP/path problem
while associated. I006 now occurs in both car and bike. No new firmware change or
bench campaign is proposed from this symptom-free sample; continue ordinary use.

Request Claude's focused review because this is first field validation of P007 and
changes I005/I006 evidence. Check the cumulative hash boundary, build transition,
short-session/cancellation timelines, the 16:10 MQTT-only outage and memory distinction.
Keep radio/NAT/timeout changes and P004 deferred unless symptoms or stronger evidence
justify them. No code, build or flash performed by Codex; this update is documentation.

### Claude review - September 29, 2026 (cdf38f6)

**Confirmed (independently recomputed from the raw file):**
- **Evidence boundary.** SHA256 `6e558c85...` and CRC32 `A2A2F2ED`; 8301 lines. The first
  1,271,452 bytes hash to F007 (`315decdd...`), and the new portion (2412 lines) starts
  on a record boundary. The F001 (98,264 bytes, `4aa2f1a6...`) and F003 (524,908 bytes,
  `3d1e989f...`) exports are **also exact prefixes**, so this single file preserves the
  full car history from boot 39, even though the older evidence folders are gone.
  Sequences are contiguous in every boot.
- **Firmware separation.** Boots 64-67 carry `Sep 27 10:48:00`; boots 68-77 carry
  `Sep 28 07:49:17`. Old and new builds are correctly separated.
- **P007 works exactly as designed.**
  - All 11 WiFi-led losses log `wifi_return link_changed=1 wait_ms=0`. The next BEGIN
    follows GOT_IP by 2-19 ms, including all five sessions shorter than 60 s.
  - Both cancellations (17:15:46, 10:40:35) log `source=result policy=wifi_return`, and
    the replacement starts 8 ms and 3 ms after IP.
  - No success-result retry record appears.
- **The 16:10 outage is on the protected path.** It is a `state=-4` loss (keepalive or
  operation timeout, not a transport close), with no WiFi event, after a 265.6 s
  session. The `stable` prompt attempt fails TCP at 5003 ms. `backoff` then waits
  15003 ms before success, so the preserved 15 s failure spacing was exercised.
- **Service and memory figures as stated.** Post-startup UI/IMU/loop <= 66 ms with zero
  over-100 counts. MQTT attempt memory minima are well above the gates.

**Additions:**
1. **Retained DMA-largest low: Live, not MQTT.** In every new boot, the retained
   `dma_largest` minimum (19444, 21492 or 24564) is set in the minute containing the
   *first Live session*: `operation=live` or LIVE_END in that window, with no MQTT
   attempt. The attempt reports in the same boots show DMA-largest >= 47092. Periodic
   general `internal_largest` stays >= 28660 at those moments, so the 20480 TLS
   admission gate (general internal) was not the limiting measure. The only open
   question is whether anything needs a single DMA block over about 19 KB during Live.
   Keep I006 as a Live/media observation, with low practical risk on this evidence.
2. **Every completed Live feed reconnects once, at about frame 100.** In 14 of 14
   completed cycles there is exactly one mid-feed `live_connect`, at frames 92-105
   (30-52 s in). Three of the five >1 s main-loop gaps are these reconnects: 11:43:00,
   16:07:13 and 17:12:54, with `observed_span=live_connect` and 861-918 ms.
   - The Pi proxy runs Flask's development server (`app.run`, docs/proxy/app.py:410),
     which by default does not keep connections alive. Keep-alive is therefore most
     likely held by the Synology reverse proxy. nginx's historical default is
     `keepalive_requests 100`, which matches "once every ~100 frames".
   - This is a **hypothesis**. If confirmed, raising that limit on the Synology is
     server-side only: no firmware. It would remove about one 0.9 s UI stall plus one
     TLS handshake per 60 s feed. That is optional, for JP.
3. **The 4.5 s Live frame gaps (boot 75, frames 82 and 115) are separate.** They are
   not at the reconnect points (frames about 105 and 94). WiFi and MQTT stayed up, and
   no main-loop gap was recorded, so the main loop kept running while a frame fetch
   waited. This points to a stalled HTTP fetch on the network path. Cause unknown; no
   action.
4. **The slow WiFi rejoins show a fixed retry rhythm.** Eight of 13 beacon losses rejoin
   at the usual +3.6 s. The slow ones (13.2, 23.9, 25.3 s) show failed rejoin scans at
   about +2.4, +9.7, +16.9 and +24.1 s: a regular gap of about 7.3 s. The log cannot
   show whether the hotspot was absent for that whole time, or whether the ESP32's own
   retry/scan cadence adds up to about 7 s. Hypothesis only; it would be relevant if
   WiFi policy is ever revisited (P003).

**Decision:** agree with JP. No firmware change and no bench work. Continue ordinary
rides. The only low-cost action suggested is optional and server-side: check the
Synology reverse-proxy keep-alive request limit.


## F009 - September 29 to October 3 car rides, archive plus current

Analysis: Codex, October 3, 2026. JP supplied both rotated archive and current file
and requested all rides not covered by F008. No new symptom time was initially supplied.
When asked specifically about September 30 06:50-07:08 media failures/pauses, JP
answered "No" (does not recall anything unusual). Do not convert measured gaps into
reported symptoms. Local timestamps below are synced UTC-04:00; durations use up_ms.

### Evidence boundary and integrity

Folder: evidence/2026-10-car. No screenshots supplied.

| File | Bytes / records | Computed CRC32 | SHA256 |
|---|---:|---|---|
| start-unknown_108-2-archive-00000001-2097090.log | 2097090 / 9686 | 6DC9A7C3 | b89d10b821ec4b75abc1d71fb6fcb975787511ca65a69f2c6c3737dfad95ad6f |
| 2026-09-30T070835-0400_108-3-current-1244462.log | 1244462 / 5632 | 6B651CC7 | 97904e0cd94d7c80f39639800e30997a680b5831d5d3ec86da73cdb5021d3d25 |

Both filename lengths match. The archive's first **1,804,524 bytes / 8,301 records**
hash to F008 SHA256 **6e558c8557882b5e902ecc27403d1b3958dcf0877a0328e9b679bea55578aa3f**.
Exclude that exact historical prefix. New data totals **1,537,028 bytes / 7,017 records**:
1,385 appended archive records and all 5,632 current records.

Rotation is continuous in boot 81: archive ends seq=538, current FILE_OPEN is seq=539,
reason=size generation=2, at Sep 30 07:08:35.768. Seq=540 BOOT context=rotation is a
re-emitted header, not a reset. Seq=541 is a queued WiFi record with an earlier uptime;
retain sequence/file order rather than declaring a clock jump. All per-boot sequences
are contiguous across the join, including the partial boot 77 tail.

F008's export now has matching device END: 1804524 bytes, both CRCs A2A2F2ED,
crc_check=match. Current evidence also includes archive HTTP transfer id=2 on boot108:
2097090 bytes, both CRCs 6DC9A7C3, match the supplied archive. Its first attempt id=1
ended body_send_failed after 7328 bytes, with equal accepted-prefix CRCs A33D85EE;
the immediate retry succeeded. Client/network cause is not established; do not call
this a card-corruption event. The current snapshot ends at its own id=3 BEGIN, so its
computed CRC has no independent device END in the supplied evidence. No extra export
is required for ride analysis.

### Coverage and firmware

Boots 78-108 all identify compiled="Sep 28 2026 07:49:17", matching F008's P007-era
build behavior; no exact flashed Git SHA is embedded. Current source is main b079e61
(documentation-only F008 review). There are **31 actual new boots**, not 32: exclude
the rotation BOOT header. All identify reset=power_on/code1. No new watchdog,
brownout or fault reset is recorded.

Boots 78-107 are 30 completed powered sessions, **588.94 minutes (~9 h 49 min)**
from boot to shutdown; not all of that is necessarily driving. Each ends shutdown
pending=0. Add boot77's previous-session tail and boot108's current export session.
A boot/power session is not assumed to equal one uninterrupted car ride.

| Boot | Synced local coverage | MQTT losses |
|---|---|---:|
| 77 | 2026-09-29 13:31:40-13:33:22 | 1 |
| 78 | 2026-09-29 14:57:01-15:19:31 | 2 |
| 79 | 2026-09-29 15:48:41-16:07:49 | 2 |
| 80 | 2026-09-29 16:36:06-16:59:43 | 2 |
| 81 | 2026-09-30 06:40:50-07:12:45 | 3 |
| 82 | 2026-09-30 08:21:35-08:33:45 | 2 |
| 83 | 2026-09-30 08:34:18-08:39:15 | 0 |
| 84 | 2026-09-30 11:13:54-11:18:08 | 0 |
| 85 | 2026-09-30 11:20:20-11:24:19 | 0 |
| 86 | 2026-09-30 11:26:40-11:33:27 | 1 |
| 87 | 2026-09-30 11:39:40-11:49:15 | 3 |
| 88 | 2026-09-30 14:47:04-15:09:35 | 1 |
| 89 | 2026-09-30 18:24:36-18:45:14 | 4 |
| 90 | 2026-10-01 06:58:03-07:39:19 | 4 |
| 91 | 2026-10-01 09:53:38-10:02:39 | 2 |
| 92 | 2026-10-01 10:17:52-10:26:07 | 2 |
| 93 | 2026-10-01 10:31:23-10:43:35 | 3 |
| 94 | 2026-10-01 12:06:49-12:25:48 | 3 |
| 95 | 2026-10-01 14:09:46-14:33:10 | 2 |
| 96 | 2026-10-01 16:07:15-16:47:05 | 1 |
| 97 | 2026-10-01 17:49:38-18:13:29 | 0 |
| 98 | 2026-10-01 19:55:07-20:17:45 | 3 |
| 99 | 2026-10-02 06:48:17-07:15:11 | 2 |
| 100 | 2026-10-02 11:27:16-11:32:16 | 1 |
| 101 | 2026-10-02 11:41:55-12:03:51 | 2 |
| 102 | 2026-10-02 13:57:30-14:19:15 | 0 |
| 103 | 2026-10-02 15:38:47-16:07:38 | 1 |
| 104 | 2026-10-02 16:17:00-16:39:24 | 0 |
| 105 | 2026-10-02 17:32:37-18:27:22 | 1 |
| 106 | 2026-10-03 15:55:11-16:02:26 | 2 |
| 107 | 2026-10-03 16:15:02-16:25:20 | 2 |
| 108 | 2026-10-03 16:28:42-16:30:15 | 0 |

### MQTT outages and WiFi behavior

**52 new MQTT_LOST records:** 50 recover within the same boot, plus two that end
at shutdown. Of the 50 recovered, **47 start with beacon loss** and **three have no
concurrent WiFi event**. Median recovery is **12.711 s**, range **1.811-93.180 s**.

| Date | Recovered outages | Range (s) | Median (s) |
|---|---:|---:|---:|
| Sep 29, after F008 snapshot | 6 | 4.531-26.861 | 12.973 |
| Sep 30 | 14 | 4.284-35.967 | 11.480 |
| Oct 1 | 20 | 1.811-43.364 | 12.063 |
| Oct 2 | 6 | 7.021-93.180 | 12.186 |
| Oct 3, through export | 4 | 11.257-24.183 | 14.114 |

Unrecovered tails: boot77 loses WiFi/MQTT at Sep29 13:33:10 after USB removal,
then shuts down. Boot100 loses MQTT at Oct2 11:31:29 with power still present;
USB removal follows at 11:31:36, followed by a TLS failure, cancelled DNS attempt,
and shutdown 11:32:16. This is **47.091 s to shutdown**, not a measured recovery.
Do not count either as a stuck worker persisting through continued normal operation.

There are **56 beacon-timeout events**: 54 with USB present, two after removal
(boot77 and the second boot100 loss). Extra events occur while already disconnected,
so 186 total driver-disconnect records are not 186 independent outages. Beacon RSSI
samples range -68 to -30 dBm (last-valid snapshots, not continuous radio measurements).
I002 remains unexplained. Good or weak instantaneous RSSI alone cannot locate the
cause in the iPhone, ESP32, radio interference or cellular path.

Notable longer recovered outages:

| Start | Boot | Seconds | Evidence |
|---|---:|---:|---|
| Sep29 16:40:13 | 80 | 26.861 | TCP failure, retained backoff, renewed link loss |
| Sep30 11:43:29 | 87 | 35.967 | TLS reaches 10004 ms, 15 s backoff, later success |
| Oct1 07:16:25 | 90 | 36.002 | Link loss cancels TLS; later IP recovery then prompt retry |
| Oct1 10:38:26 | 93 | 31.862 | TLS reaches 10004 ms, 15 s backoff, success |
| Oct1 16:10:30 | 96 | 43.364 | ~37.4 s before IP returns, then 5.954 s connect |
| Oct2 16:00:16 | 103 | 49.775 | MQTT exchange timeout at 10002 ms, multiple link cycles, cancelled TLS, recovery |
| Oct2 17:35:15 | 105 | 93.180 | Repeated TCP/TLS failures and link loss; detailed below |
| Oct3 16:23:49 | 107 | 24.183 | TCP failure at 5004 ms, 15 s backoff, success |

**Longest outage, boot105:** loss 17:35:15.861; IP 17:35:19.456; BEGIN 2 ms later.
TCP fails at 17:35:24.476; retry begins 15.004 s after that END. Renewed beacon loss
cancels it at 17:35:39.696. IP returns 17:35:52.955, next BEGIN 4 ms later. TLS fails
at its 10004 ms limit, followed by 15 s backoff; another TCP failure follows, then
another 15 s backoff; final connect succeeds at **17:36:49.041**. Approximately 45 s
is retained failure spacing, 17 s is link recovery and 31 s is attempt work/adoption.
P007 is not withholding a link-return retry here. Shortening failure backoff could
reduce part of this duration but would increase attempts against an unavailable path;
no policy change is authorized or proposed without JP weighing that tradeoff.

**Three independent associated-WiFi losses (I005):**
- Oct1 **07:31:22**, boot90: state=-3, no link change, stable policy; recovered **7.196 s**.
- Oct1 **14:14:46**, boot95: state=-3, stable policy; recovered **1.811 s**.
- Oct3 **16:01:12**, boot106: state=-3 after only **59.542 s ONLINE**; no link change,
  backoff=15000, BEGIN 15002 ms later; recovered **15.492 s**. This directly exercises
  the retained short-session protection. Do not call it a known broker kick: the log
  establishes lost transport, not the remote cause. Association does not prove internet
  connectivity or broker health.

### P007, responsiveness and resource gates

**63 post-startup recovery attempts:** 50 successful, four cancelled, nine genuine
failures (four TCP, four TLS, one MQTT exchange). Seventeen short ONLINE WiFi losses
receive wifi_return eligibility. Four cancelled results also receive wifi_return;
three have successful replacements, while boot100 shuts down before recovery.
Across **53 recovery BEGINs closely following fresh GOT_IP**, IP-to-BEGIN is **1-13 ms**.
The remaining starts follow protected failure backoff or associated-WiFi loss. Link
cycles during idle genuine-failure backoff do not independently erase that backoff,
matching the approved design. No success-result retry record reappears.

The 31 new boot startups ultimately connect. Boot108 is a distinct setup case:
first attempt returns lease_deferred (132 ms, no TCP) and logs a 15 s scheduling stamp;
second BEGIN follows only 1.892 s after decision adoption. Source initMQTT explicitly
uses netCheckMqtt(true), bypassing runtime rate limiting during setup. This is existing
startup behavior, not a runtime P007 failure or proof all resource deferrals wait 15 s.
Its startup UI/IMU gaps reach 235/245 ms; do not mix it with the 63 recovery windows.
Boot79/83 startup gaps also exceed 100 ms once (UI107/117, IMU113/119).

For the **63 recovery windows**, UI gap <=**94 ms**, IMU/loop <=**98 ms**, all over100
counts zero. No multi-second MQTT-driven main-loop freeze or worker fault is recorded.
Worker stack minimum **7100 bytes**, attempt internal-largest and DMA-largest minimum
**45044 bytes**, safely above the accepted 2048/20480 gates. Sixteen successful TLS
phases take over 5 s (maximum **9708 ms**), supporting the retained longer TLS allowance;
four genuine TLS attempts still fail at 10004 ms. Do not automatically lengthen it.

No IMAGE_REFUSED/LIVE_REFUSED or MQTT-image refusal for mqtt_reconnecting is recorded.
No in-ride resource deferral, initial failure-budget exhaustion or allocation failure
is recorded. Faster retries have not produced an observed media-refusal problem in
this sample, but sparse user requests cannot rule it out generally.

### Media cluster: September 30 morning (boot81)

This is the largest new non-MQTT issue. **06:50-07:08** contains:
- One still request fails at **06:50:35**, code=-1 / http_status, headers=6088 ms,
  total=6190 ms; a measured main-loop gap of **6193 ms** accompanies it. This negative
  code is a client-side HTTP error, not an HTTP status returned by the server.
- Six failed Live sessions: four first_request/connect failures (**06:51:01,
  07:07:07, 07:07:22, 07:07:35**), one prefetch reconnect failure at **06:53:36** after
  99 frames, and one connection_closed at **07:08:33** after 18 frames.
- Seven explicit media-attributed main-loop gaps over 4 s: **6.193, 5.936, 5.241,
  5.360, 5.543, 5.586 and 4.748 s**. These are real measured main-loop pauses, unlike
  frame-delivery gaps where background processing may continue.
- Live frame gaps also reach **5.939 s**. The last Live failure precedes the recorded
  07:08:33 beacon loss closely; earlier media failures do not all coincide with WiFi
  events. Continued MQTT association is not proof the HTTPS route was healthy.

JP does not recall a visible problem in this interval. Evidence strengthens I003's
measured impact, but does not establish a new root cause, a P007 regression, or consent
to implement P004. A failed connection at frame 99 is compatible with Claude's optional
reverse-proxy keep-alive hypothesis; it does not prove the Synology limit or explain
the earlier still/first-request failures. No server configuration is changed.

Across all new records: **72 still requests, 71 successful / one failed**. Successful
still total time reaches **5275 ms** (includes more than main blocking time).
**69 Live starts:** 41 duration completions, seven failure ends, one screen-left end,
and 20 without LIVE_END before shutdown. The seventh failed end is boot77's post-power
export-session tail, not another boot81 failure. Do not invent FPS for unclosed sessions.

Full Live cycles: **1.95-3.75 FPS**, weighted **2.76 FPS** = 6828 frames / 2474.476 s.
Lowest full cycle is boot81's 06:50 session with long fetch gaps. There are **28 explicit
LOOP_GAP records**, all image_request or live_connect, maximum6193 ms. No unmeasured
pause reproduces I007. A separate 4.033 s live_connect gap occurs Oct1 07:39:08 near
shutdown; most remaining explicit gaps are around 1-1.7 s.

### Storage, memory and shutdown

HEALTH drops=0, truncated=0, queue_high<=9. Eleven slow-operation count increments
across eight boots; write/flush maxima **118.353/236.491 ms**, writer stack minimum
**3016 bytes**. Every completed SESSION_END has pending=0. Log rotation and archive
CRC verification succeed. No new storage error or loss is recorded.

Periodic general internal-largest minimum **24564 bytes**, retained DMA-largest
minimum **19444 bytes**, unchanged from I006. These are different capability/time
measurements; the low retained DMA figure is not a failure of the general-internal
TLS admission gate. Per-attempt memory remains well above the gate. No allocation
failure is recorded; do not infer all instantaneous non-MQTT minima from periodic data.

### Integration of Claude F008 review and next decision

Claude b079e61 confirmed F008's boundary, firmware split, prompt retry, protected
backoff and recovery service figures. Incorporate his distinction between retained
Live-associated DMA minima and MQTT memory, and between HTTP frame waits and blocking
reconnect calls. The ~100-frame reverse-proxy keep-alive explanation and WiFi scan
cadence contribution remain hypotheses, not verified configuration or causes. P004
and radio/NAT/timeout policy changes remain deferred; no optional server change has
been authorized merely by submitting these logs.

F009 supports continued P001/P007 correctness but contains two review-worthy findings:
the 93 s network recovery despite prompt scheduling, and the concentrated Sept30 media
failures with multi-second main-loop pauses. Recommend a focused Claude review of
those and the three MQTT-only losses. JP's existing decision remains ordinary-ride
collection without a new bench campaign or firmware changes. If media symptoms become
noticeable, reconsider P004 explicitly rather than silently expanding scope.
No firmware changed, built or flashed during this analysis. Raw evidence remains
ignored and unmodified; Git backs up the journal, not these logs.

### Claude review - October 3, 2026 (8eccdae)

**Confirmed (independently recomputed from the raw files):**
- **Boundary and rotation.** Both SHA256/CRC32 values match. The archive's first
  1,804,524 bytes hash to F008 `6e558c85...` and end on a newline, leaving 7,017 new
  records. Per-boot sequences are contiguous in all 32 boots: boot 77 resumes at seq 46,
  and boot 81 runs 538 -> 539 across the rotation with the queued seq 541 as described.
- **P007 and service figures.** 63 post-startup attempts: 50 ok, 4 cancelled, 4 TCP,
  4 TLS, 1 MQTT exchange. IP-to-BEGIN is 1-13 ms. Across all 63 windows UI <=94 ms,
  IMU/loop <=98 ms, zero over-100 counts. Minor addition: boot 108's second *startup*
  window has loop_gap 516 ms (UI/IMU 24). This is startup only and outside the
  recovery gates.

**1. October 2 17:35 (93.180 s): no avoidable firmware delay outside the policy.**
The total breaks down as link down 3.6 + 13.3 = 16.9 s, attempt work
5.02 + 0.21 + 11.14 + 5.01 + 9.90 = 31.3 s, and three backoffs of 15.00 s = 45.0 s.
That sums to 93.15 s, so Codex's split is exact. Both link returns get a BEGIN 2 and
4 ms after IP. The cancellation takes wifi_return; each genuine failure waits 15 s from
END. The attempt 15 s after the TLS failure (17:36:19) still failed TCP, so the path
was still unusable 15-20 s later. A shorter backoff could have saved about 15-25 s at
most, in one outage in about 9.8 h. Agree: no policy change.

**2. Addition: the typical ~13 s outage is set by the network, not by firmware.**
- **Startup vs recovery.** The 31 startup connects begin about 3 s after IP and take a
  median of 589 ms (TCP 60, TLS 406). The 43 successful recovery connects begun
  1-13 ms after IP take a median of 6690 ms (TCP 1331, TLS 3140).
- **Fixed path delay.** 19 of those 43 finish 9.1-10.7 s after IP, however that time
  splits between TCP, TLS and MQTT. Examples: 1626+6148, 4332+2871+2182, 559+7437.
  Recovered outages cluster at 12.4-13.7 s (16 of 50), matching about 3.6 s of rejoin
  plus about 9.3 s.
- **Reading.** The path seems to start carrying traffic at a roughly fixed time after
  rejoin. The cause (hotspot, NAT or cellular) is a hypothesis. Prompt starts cost
  nothing, and a delayed first attempt would not obviously help.
- **Only firmware knob the data points at: the MQTT TLS cap.** All four genuine TLS
  failures are prompt post-rejoin attempts stopped at exactly 10004 ms. Successful
  handshakes reach 9708 ms, and boots 87 and 93 then succeeded in 6468 and 933 ms
  after the 15 s backoff. A longer cap might turn some of these into earlier successes;
  the cost is longer attempts on dead paths, which the worker absorbs. Leave it
  unchanged unless JP wants the long tail shortened.

**3. September 30 media cluster: real but contained; does not reopen P004.**
- **One session only.** All six failed media connects in F009 are in boot 81. The
  other 29 complete sessions have none, so this is not a trend.
- **Pauses are bounded by existing timeouts.** Each pause equals one failed connect:
  Live 5128-5927 ms, the still 6088 ms. That is one 5 s limit plus overhead
  (`video_stream.cpp:346-347`, `image_fetcher.cpp:43-45`). `tls_code=-1` with unknown
  freshness cannot separate TCP from TLS.
- **Failures come before beacon losses.** Live failures at 07:07:07, 07:07:22 and
  07:07:35 precede the 07:07:36 beacon loss by 29, 14 and 1 s, while MQTT still showed
  online. The 07:08:00 connect after rejoin took 4637 ms, with 3-6 s frame gaps, the
  same post-rejoin slowness as in item 2. Media saw the I002 degradation before the
  driver declared it.
- **Someone was using the panel.** UI_ACTION live presses at 07:07:02, 07:07:16,
  07:07:29 and 07:07:55 answer each failure about 10 s later, and the fourth press
  works. This is measured interaction, not a reported symptom; it is compatible with
  JP not recalling it.
- **P004 assessment.** P004 would keep the IMU/LVGL running during those ~5 s, but each
  request would still fail at the same limit. The person is already on the media
  screen, and an MQTT still switches to Screen 2 before blocking. Reconsider P004 if
  >4 s pauses recur across sessions or appear on a non-media screen.

**4. The ~100-request Live reconnect is now measured.** 42 of 44 mid-feed reconnects
fall at an estimated frame 97-110, at elapsed times anywhere from 27 to 50 s. The two
longest feeds (214 and 226 frames) reconnect again at about frame 198. The trigger is a
request count, not a timer, which strongly supports a per-connection limit of about
100 requests in the chain. The component is still unverified; nginx
`keepalive_requests 100` remains the prime candidate. The 06:53:36 prefetch failure
happened exactly at this forced reconnect (frame 99), so the limit now has a measured
cost beyond the ~0.6-1 s stall.

**5. The three associated-WiFi losses: nothing actionable.**
- **No precursor.** All are `state=-3` (connection closed; F008's I005 case was a
  `-4` timeout), on three different days. Estimated inbound age at loss (68, 78,
  120 s) sits inside normal online values (p99 136 s over 565 samples). Inbound
  silence is not a usable early warning.
- **Upstream disturbance, as a hypothesis.** Two of the reconnects found a slow path
  with WiFi associated: 07:31 DNS 1096 ms / TLS 5441 ms, and 14:14 DNS 207 ms / TCP
  885 ms. That fits an upstream disturbance better than a broker close.
- **Policy correct in all three.** The 16:01 loss came 59.5 s after a beacon-led
  reconnect, and its retry 15 s later took 489 ms.

**Decision:** agree with Codex and JP. No firmware change and no bench work. The
optional Synology keep-alive check is now better supported. The MQTT TLS cap is the
only firmware candidate the data suggests, and it is recorded here for JP, not proposed.


### F009 review integration - October 3, 2026, Codex

Integrated Claude review 1489ec7; no disagreements with its measured additions.
- The 93.180 s outage has no scheduling defect: about 16.9 s without link, 31.3 s
  attempt work and 45 s retained failure backoff. Keep P007 and the 15 s backoff.
- Startup and recovery differ materially: Claude measures median connect times
  589 ms and 6690 ms respectively (43 prompt successful recovery attempts). The
  apparent post-rejoin path delay is real timing evidence; hotspot/NAT/cellular
  attribution remains unproven. Do not deliberately delay prompt attempts.
- Four genuine TLS failures end at 10004 ms; successful TLS reaches 9708 ms. This
  supports trying a longer cap, not claiming those four would have succeeded.
- Media failures cluster in boot 81. Panel presses establish interaction but not
  a remembered symptom. P004 remains deferred; reconsider with repeated >4 s
  pauses across sessions or pauses on non-media screens.
- Forty-two of 44 mid-feed reconnects fall around frames 97-110, with second
  reconnects around 198 in the longest feeds. A request-count limit is strongly
  supported; which server/component imposes it is not verified. No server edit.
- Three associated-WiFi losses have no actionable precursor; retain I005 monitoring.
- Add startup-only boot108 second-window loop gap 516 ms (UI/IMU 24 ms). This does
  not change the 63 post-startup recovery windows or their <100 ms service result.

### P008 - Extend MQTT TLS handshake allowance

Status: **accepted by JP October 8, 2026** (implemented October 3);
see the implementation entry below. JP originally requested a short
proposal after Claude's F009 finding. [P008 revision 1](p008_mqtt_tls_limit_design.md)
recommends TLS 15 s, attempt 50 s and stuck 55 s, preserving all other phase and
retry limits. Benefit is potential earlier completion on a slow recovering path;
cost is up to five additional seconds before failure/cleanup and longer media
exclusion. Claude reviews before JP decides. No code, build or flash; ordinary
ride validation is proposed only after approval, implementation and code review.


### P008 implementation - October 3, 2026, Codex

JP approved P008 after Claude design clearance b3dc48a. Implemented TLS_MS=15000,
ATTEMPT_MS=50000 and STUCK_MS=55000; all other phase limits and policies unchanged.
All 408 host checks across 17 suites pass, including full TLS allowance admission,
remaining MQTT/subscription budget and pre/exact stuck-boundary checks. No firmware
build or flash. [Code-review handoff](p008_implementation_handoff.md) is ready for
Claude; JP builds only after clearance. Ordinary rides, about 10 h of comparable
coverage, will assess benefit and regressions; no new bench campaign.


### P008 car deployment - October 3, 2026, Codex recording JP's report

JP installed the latest firmware in the car module and confirms that **all rides
from 18:00 local on October 3, 2026 (EDT, UTC-04:00; 22:00 UTC)** use it.
Implementation: e4457f6; Claude code-review clearance: 8555e6e.
This is the owner-reported field deployment boundary, not a build identity
independently extracted from a device log. Exact flash time and boot ID were not
provided. Separate earlier rides from this P008 cohort when analyzing the next
archive/current exports, checking boot/build records where available.

P008 is now deployed for ordinary-ride validation: TLS 15 s, attempt 50 s,
stuck 55 s; other phase limits and retry policy unchanged. No new bench campaign.
Evaluate roughly 10 hours of comparable coverage for >10 s TLS successes,
near-15 s failures, recovery responsiveness/memory and practical media delays.
Deployment alone does not demonstrate benefit or close field validation.


## F010 - October 3-8 car rides, first P008 field results

October 8, 2026. Primary analyst: Codex. Claude review pending.


### P008 accepted - October 8, 2026, JP decision recorded by Claude

**JP accepts P008** (TLS 15 s, attempt 50 s, stuck 55 s) as the retained field
configuration. Basis: F010 and Claude's review a70fa42. Four TLS handshakes
succeeded at 11.8-12.7 s, which the old cap would have cut off. The estimated net
gain is at least about +28 s over about 8.4 h. Responsiveness and memory gates are
unchanged, and no stuck, budget or media-refusal events were recorded. Keep the
values; no further timeout or backoff change. Monitor in ordinary rides as usual.

### JP observation and scope

JP reports several problems getting Live today despite a good connection. No exact
time was supplied. The strongest match is boot133 at 13:34-13:35 on October 8; a
separate failed still appears at 10:12:55. These are measured candidate matches,
not times independently confirmed by JP. All local times below are EDT (UTC-04:00).

Both files currently in evidence/2026-10-car were analyzed. Their names differ
from F009's originals, which are no longer in this folder. The first 1,244,462
bytes of archive2 exactly reproduce the entire F009 current snapshot, SHA256
97904e0cd94d7c80f39639800e30997a680b5831d5d3ec86da73cdb5021d3d25.
Exclude those 5,632 records from new statistics. This is a verified byte boundary,
not a date-based guess. Preserve these exports; Git does not back up raw evidence.

| File | Bytes | Records | CRC32 |
| --- | ---: | ---: | --- |
| 2026-09-30T070835-0400_133-1-archive-00000002-2096991.log | 2096991 | 9529 | C34652AF |
| 2026-10-07T064539-0400_133-2-current-552686.log | 552686 | 2526 | 53C1F2F2 |

SHA256:
- Archive2: 689e83943cb0ad387a01e9cb0efc01425b85015b002e462824e186d7b2b8621a
- Current: 6f7e6fdb60a15e9e15ed78c6104086db5860f3c3ade97a34481bf68c522c4ac3

New coverage: archive suffix 852,529 bytes/3,897 records plus current, totaling
**1,405,215 bytes / 6,423 records**. All per-boot sequences are contiguous; both
files end with a complete newline. Boot124 seq47 -> FILE_OPEN seq48 -> rotation
BOOT seq49 joins the files without a reboot. Queued seq50 has a slightly earlier
stamp and the preceding generation's HEALTH snapshot, not a new clock regression.

New boot108 tail confirms F009's current export: 1,244,462 bytes, both CRCs
6B651CC7, crc_check=match. Boot133 archive export succeeds with 2,096,991 bytes,
both CRCs C34652AF, matching the supplied file. Current ends at its own
HTTP_GET_BEGIN (13:50:07.069, seq267); its locally computed CRC lacks an independent
device END in this snapshot, as expected. No new export is required just for that.

### Firmware boundary and session coverage

- Boot108 export tail and boot109 are old firmware, compiled Sep 28 07:49:17.
- Boot109 ends without SESSION_END before the build changes. Boot110 is compiled
  Oct 3 17:34:48 and reports reset=other/reset_code=11 during the installation
  interval, before JP's 18:00 deployment boundary. Do not count this as an in-ride
  P008 fault or invent its exact reset cause from context alone. Boot110 then
  shuts down normally at 17:49:01.
- Boots111-133 all report compiled="Oct  3 2026 17:34:48", consistent with JP's
  P008 deployment from October 3 18:00 (implementation e4457f6, review 8555e6e).
  No exact Git SHA is embedded in the firmware record.
- **22 complete sessions, boots111-132, total 503.984 minutes (~8 h 24 min)**
  from boot to shutdown, plus 19 min 33 s of boot133 to export. This is operating
  time, including startup/parked tails, not a measurement of driving time. All
  actual boots in this post-boundary cohort are power_on; no watchdog/brownout
  or fault reset is recorded. Boot133 is a partial session, not an unclean shutdown.

Start columns use first synced time, so omit a few startup seconds.

| Boot | First synced local time | Last record time | MQTT losses | End |
| --- | --- | --- | ---: | --- |
| 111 | 2026-10-03 18:32:22 | 18:40:39 | 1 | shutdown |
| 112 | 2026-10-03 19:52:34 | 20:03:37 | 0 | shutdown |
| 113 | 2026-10-04 10:06:15 | 10:27:26 | 4 | shutdown |
| 114 | 2026-10-04 17:13:05 | 17:35:32 | 1 | shutdown |
| 115 | 2026-10-04 17:54:06 | 18:41:24 | 2 | shutdown |
| 116 | 2026-10-05 07:03:42 | 07:51:38 | 6 | shutdown |
| 117 | 2026-10-05 17:11:02 | 17:29:35 | 1 | shutdown |
| 118 | 2026-10-05 19:10:41 | 19:31:39 | 1 | shutdown |
| 119 | 2026-10-06 06:52:28 | 07:13:08 | 4 | shutdown |
| 120 | 2026-10-06 08:54:37 | 09:06:39 | 1 | shutdown |
| 121 | 2026-10-06 09:16:25 | 09:47:31 | 4 | shutdown |
| 122 | 2026-10-06 15:55:00 | 16:17:40 | 0 | shutdown |
| 123 | 2026-10-06 18:29:39 | 18:53:46 | 3 | shutdown |
| 124 | 2026-10-07 06:44:54 | 07:37:05 | 4 | shutdown |
| 125 | 2026-10-07 12:10:11 | 12:29:23 | 0 | shutdown |
| 126 | 2026-10-07 13:58:55 | 14:15:18 | 1 | shutdown |
| 127 | 2026-10-07 15:48:44 | 16:25:41 | 3 | shutdown |
| 128 | 2026-10-07 18:14:10 | 18:30:48 | 1 | shutdown |
| 129 | 2026-10-07 23:23:39 | 23:33:30 | 0 | shutdown |
| 130 | 2026-10-08 09:53:37 | 10:05:11 | 1 | shutdown |
| 131 | 2026-10-08 10:07:12 | 10:13:25 | 1 | shutdown |
| 132 | 2026-10-08 11:45:47 | 12:05:26 | 4 | shutdown |
| 133 | 2026-10-08 13:30:52 | 13:50:07 | 0 | snapshot/export |

### P008: demonstrated benefit and observed cost

Four successful TLS handshakes exceed the former 10 s allowance:

| Completion time | Boot / attempt | TLS ms | Total attempt ms |
| --- | --- | ---: | ---: |
| Oct 5 07:23:02 | 116 / 5 | 12111 | 17814 |
| Oct 7 07:32:00 | 124 / 5 | 11784 | 13394 |
| Oct 7 14:01:33 | 126 / 2 | 12016 | 14841 |
| Oct 8 09:59:08 | 130 / 2 | 12671 | 17712 |

These are direct evidence that the larger cap allowed useful connections to
finish. The old cap would have cut those observed handshake durations short;
we cannot compute exact outage savings or predict an earlier retry's outcome.
P008 changes the MQTT worker client, not the image/Live client's timeouts.

The cost is also exercised: four TLS attempts time out at 15003-15004 ms
(boots116/id7, 118/id2, 119/id6, 123/id3), about five extra seconds per failed
TLS leg versus the old allowance. One cancelled TLS lasts 13795 ms (121/id3).
All four cancellations complete 1-2 ms after the immediately preceding WiFi
loss record, including that long TLS call; no slow cancellation is observed.
There are no attempt_budget, worker_stuck, memory_refused or recorded
mqtt_reconnecting media-refusal events. Absence of such records is not proof
that no user ever waited.

This is a useful early result near the proposed ~10 h observation horizon.
Recommendation: retain 15/50/55 s and seek Claude's evidence review, then JP's
field acceptance. Do not raise the cap further or shorten backoff from this
sample. The longer limit does not cure a dead path or WiFi loss.

### WiFi/MQTT recovery

**43 established-session MQTT losses, all recovered:** 41 link-associated
(40 beacon-led, one auth_expired at boot116 07:03:50), plus two without a
concurrent driver WiFi loss. The latter are Oct5 17:15:21 (boot117, 1.915 s)
and Oct6 09:39:22 (boot121, 5.106 s), both state=-3 and stable-session prompt
policy. No broker/path root cause is established. Classification uses driver
events and matching loss policy, not merely a narrow beacon proximity window.

There are **47 beacon_timeout records**, all while the last recorded USB power
state is present, with recorded RSSI -48 to -29 dBm. The 192 WiFi disconnect
records include scan/rejoin chatter (68 no_ap_found, 68 sta_leaving), not 192
independent established outages. Auth/association/handshake failures also occur
during rejoin; strong signal is not proof of uninterrupted hotspot or internet
service. I002 remains unresolved.

Recovered MQTT outage duration: **median 13.028 s, range 1.915-102.971 s**.
There are 52 genuine post-startup recovery attempts: 43 successful, four
cancelled, four TLS failures, one TCP failure. Do not classify every id>1 as
recovery: boots119 and 133 each have a setup lease_deferred followed by id2
success before their first ONLINE adoption. They belong to startup, not rides.
All 25 startup attempts in the post-boundary cohort eventually establish the
23 initial sessions (23 ok, two lease_deferred).

Forty-six recovery BEGINs follow the latest returned IP in **1-11 ms**. The
remaining six are two associated-WiFi stable retries and four retries retaining
the 15 s genuine-failure backoff. All four cancellation decisions use wifi_return.
No P007 scheduling violation is apparent. A link cycle during an already-earned
failure backoff does not silently erase that failure's spacing.

Longest episode, **Oct6 07:05:56.659-07:07:39.630, boot119 (102.971 s)**:
- IP 07:06:00.245, BEGIN 9 ms later; DNS 2412 + TCP 3433 + TLS timeout 15003,
  END 07:06:21.118, total 20865 ms.
- A WiFi drop during backoff rejoins at 07:06:34.100; BEGIN 07:06:36.127
  correctly finishes the existing 15 s wait, rather than starting at IP.
- Attempt7 is cancelled at the next beacon loss 07:06:41.711; link recovery
  takes until 07:07:19.030 (multiple rejoin failures), then BEGIN 3 ms later.
- Attempt8 fails TCP after 5002 ms; after another 15 s backoff, attempt9
  succeeds in 559 ms and is adopted at 07:07:39.630.

Other long episodes include Oct5 19:13:40 (58.873 s: late IP, TLS timeout,
backoff/rejoin and successful slow connect), Oct7 18:21:39 (56.181 s: late IP,
cancelled TLS, another rejoin), and Oct5 07:44:20 (46.613 s: TLS timeout and
retained backoff). Network conditions differ from F009; the higher maximum
does not by itself demonstrate a P008 regression. The timeout tradeoff is
measurable, but alternate-history total recovery time is not.

### Today's reported Live problem

Boot133 has **no driver WiFi disconnect or MQTT_LOST at all** through the export.
Around the failure cluster, RSSI is -30 to -35 dBm, worker_phase=online, lease=0,
and MQTT inbound count advances 4 -> 6 -> 9 with recent message ages. This
supports JP's good-connection observation for WiFi/MQTT. It does not prove
that new HTTPS connections to the media endpoint were healthy.

| Local start -> end on Oct8 | Live id | Observed outcome |
| --- | ---: | --- |
| 13:34:27.924 -> 13:34:33.352 | 3 | first connect fails, 0 frames, 5.428 s |
| 13:34:38.291 -> 13:34:48.303 | 4 | first connect fails, 0 frames, 10.011 s |
| 13:34:53.430 -> 13:34:59.002 | 5 | first connect fails, 0 frames, 5.572 s |
| 13:35:03.476 -> 13:35:09.051 | 6 | first connect fails, 0 frames, 5.576 s |
| 13:35:12.136 -> 13:35:34.338 | 7 | connects in 4.210 s, 2 frames, response timeout |
| 13:35:40.811 -> 13:36:41.095 | 8 | normal completion, 171 frames / 60.283 s |
| 13:37:00.325 -> 13:38:00.532 | 9 | normal completion, 161 frames / 60.207 s |

The first four NET_END spans are 5331/9915/5475/5477 ms, result=failed,
phase=dns_tcp_tls, tls_code=-1 with **unknown freshness**. The media diagnostic
combines DNS, TCP and TLS; it cannot identify which phase failed. Do not call
this a proven TLS timeout, server outage, certificate problem or memory failure.
Nearby periodic internal-largest samples are >=40948 bytes and no allocation
failure is recorded, but snapshots cannot exclude an unmeasured instantaneous
allocation problem.

Source check: video_stream.cpp ensureConnected explicitly retains TCP 5000 ms
and TLS 5 seconds on the shared media client. P008 changes neither. A combined
connection span near 10 s is possible with separate phase limits; it is not
evidence that MQTT's new 15 s limit leaked into Live. Exact phase split is unknown.
The response timeout after two frames is a different failure from first-connect
refusal. First-connect failures cannot be caused by reaching a 100-request
keep-alive limit on that new session.

Measured main-loop gaps for ids3-7 are **5.561, 10.144, 5.705, 5.708 and 4.317 s**.
These are real media setup stalls, not MQTT worker stalls or mere low FPS.
UI_SCREEN/HEALTH may still report the prior screen because main observes after
the call; source loads the media screen before connecting, so do not infer a
non-media-screen freeze from that stale observation alone.

Earlier today: at 10:12:55.860, boot131's still fails with code=-1 after a
6.030 s image_request span / 6.140 s main-loop gap. MQTT had recovered at
10:12:30.591. USB removal is recorded just after this failure, not before.
A subsequent still succeeds at 10:13:11.309. Boot132's many requests around
11:55 all succeed; the evidence does not show every interaction today failing.

### Other media and Live performance

Post-boundary cohort: **79 still requests, 78 successful, one failed**.
**77 Live starts:** 51 duration completions, eight failure ends, one screen-left
end, and 17 without LIVE_END before shutdown. Do not count those unclosed
sessions as proven failed transfers or assign them invented FPS.

The eight failures comprise today's five, two connection_closed failures
coincident with beacon loss (Oct6 09:40:14, boot121; Oct7 16:06:15, boot127),
and an Oct7 12:29:18 timeout after USB removal (boot125). The latter's power
context is known; whether it caused the response failure is not proven.

Full-cycle FPS: **2.85 aggregate**, 8754 frames / 3076.616 s, range **2.16-3.63**.
Today's seven full cycles average **2.79 FPS**. These exclude failures and
interrupted sessions. F009's 2.76 aggregate is not a controlled performance
comparison; scene sizes and networks differ.

There are 34 explicit main-loop gaps in the post-boundary cohort, all attributed
to image_request (13) or live_connect (21), none unmeasured. In addition to today,
Oct6 09:40:05 has a 4.985 s successful Live-connect gap before a later WiFi loss.
P004's reconsideration criterion (long pauses recurring across sessions) now has
further support, plus JP reports practical media failures. P004 could protect
UI/IMU responsiveness but would not by itself make failed network requests
succeed. A focused review should separate reliability diagnosis from worker
complexity; do not automatically implement P004 or raise media timeouts.

### Responsiveness, memory, storage and export

All **52 post-startup MQTT recovery windows**: UI <=91 ms, IMU/loop <=95 ms,
all over100 counters zero. P001 remains effective, including the >10 s TLS
successes and timeout/cancellation cases. Startup is separate: several UI/IMU
gaps exceed 100 ms (max 217/230 ms on boot133's setup deferral), and loop gaps
measured around setup waits are not ride-time freezes.

MQTT recovery minimum stack **7132 bytes**, internal-free **86608**,
internal-largest **42996**, DMA-largest **42996**. The 20480-byte internal
gate and 2048-byte stack target have margin. Periodic HEALTH internal-largest
minimum **26612**, retained DMA-largest **19444**, writer stack **3256**.
The retained DMA number repeats I006; it is a different capability/time metric,
not an automatic failure of the general internal-largest gate. No allocation
failure, worker fault or new unmeasured main-loop pause is recorded.

Logging: drops=0, truncated=0, queue_high<=9; three slow-count increments
(boot113 two, boot115 one). Maximum write/flush **114.681/239.429 ms**.
All 24 new SESSION_END records, including old export/installation tails,
are shutdown with pending=0. Post-boundary shutdowns are orderly. Rotation
and byte-verified archive export work; no sequence loss or storage fault found.

### Agreed findings / unresolved and next decision

- P008 has demonstrated useful >10 s handshake successes and its expected
  extra waiting on failures. Recommend retaining it pending Claude review and
  JP field acceptance; no further timeout/backoff adjustment proposed.
- P001/P007 still work as designed. WiFi beacon loss remains an unresolved
  environmental/driver/path issue; no radio root cause or radio fix proven.
- Today's good WiFi/MQTT status coexists with genuine media endpoint failures.
  The logs localize first failures to combined connection setup, not a precise
  DNS/TCP/TLS cause. Keep proxy/server and cellular explanations as hypotheses.
- Ask Claude to review the 13:34 cluster, combined media timeout semantics and
  the smallest useful next diagnostic/design step. Separate making the UI
  responsive (P004) from making HTTPS succeed. No new worker, media timeout
  change, server change or bench campaign is authorized by this analysis.
- Continue ordinary evidence collection. Record approximate symptom time when
  convenient; no interaction while driving is requested. No additional download
  is needed to complete this analysis.

No firmware changed, built or flashed. Raw evidence read-only and ignored by Git.

### Claude review - October 8, 2026 (5d64d05)

**Confirmed (independently recomputed):**
- **Boundary.** Archive2's first 1,244,462 bytes hash to F009's current
  `97904e0c...` and end on a newline. The SHA256/CRC32 values of both files match,
  and the new data is 6,423 records / 1,405,215 bytes.
- **Build stamps.** Boot 109 is `Sep 28`; boots 110-133 are `Oct 3 17:34:48`.
- **P008 counts.** Four TLS successes at 11784-12671 ms, four `tls_failed` at
  15003-15004 ms, four cancellations (one at 13795 ms), and zero
  `attempt_budget`, stuck, memory-refused or media-refused events.
- **Recovery service and memory.** All 52 recovery windows: UI <=91 ms, IMU/loop
  <=95 ms, zero over-100 counts. Stack >=7132; internal/DMA-largest >=42996.

**Addition - boot 110's reset_code=11 is `ESP_RST_USB` ("Reset by USB peripheral",
`esp_system.h`).** The firmware's name table stops at `ESP_RST_SDIO`
(`diagnostics_clock.cpp:89-98`), so it logs `other`. A USB-peripheral reset during
installation fits the post-upload reset, and it is not a fault class. Optional
cosmetic follow-up: add the remaining enum names.

**1. October 8 13:34-13:35: what is established and what is not.**
- **Bounded episode.** The episode lasts about 66 s, between two healthy sessions:
  Live at 13:31:17 (connect 636 ms, 175 frames) and from 13:35:40 onward (connect
  758 ms). Normal Live connect in the cohort is a median of 653 ms, p90 918 ms. The
  recovering connect at 13:35:16 (4210 ms) is the cohort's second-slowest success.
- **Two failure modes in one minute.**
  - Four new TCP+TLS connections fail.
  - The fifth succeeds slowly, serves two frames, then gets no response for the full
    15 s. The non-blocking `HTTP_TIMEOUT_MS` (`video_stream.cpp:117`) expires at
    22.2 s, with no main-loop gap.
  - The path to the media endpoint degraded both for new connections and inside an
    established TLS session, then healed on its own. That argues against a
    certificate, memory or firmware-state cause, all of which would persist.
- **MQTT health is weaker evidence than stated.** The car's MQTT target (`SERVER1`)
  is a *different hostname* from `IMAGE_SERVER_REMOTE`. I compared the names only;
  no values were printed. The two names could still resolve to one address; that is
  unknown. So continued MQTT traffic shows the phone and cellular uplink worked,
  not that the media host, its port or its upstream chain did.
- **Unknown.** Whether this was cellular routing, the Synology port/reverse proxy,
  or the Pi/Node-RED/Frigate chain. The response stall after TLS succeeded is
  compatible with an upstream stall; that is a hypothesis.
- **What you saw.** `videoStreamStart()` loads Screen 2 and refreshes it before
  connecting (`video_stream.cpp:777-783`). Each failure then silently returns to
  Screen 1 (`UI_RETURN "live feed failed to start"`), with no message. You pressed
  again 3-5 s after each return.

**2. The 10.144 s pause: verified, and the bound is DNS + 5 s + 5 s, not 5 s.**
- **Why.** `ensureConnected()` sets a 5000 ms TCP limit and a 5 s handshake limit
  separately (`video_stream.cpp:346-347`) and then calls one combined
  `connect(host,port)`. DNS is not separately bounded there.
- **What the spans show.** The 9915 ms span must contain a slow-but-successful earlier
  phase (about 4.9 s) followed by a failure in a later one, because neither limit
  alone reaches 9.9 s. The 5.3-5.5 s spans are one limit plus 0.3-0.5 s and cannot
  be split.
- **Undocumented bound.** No comment states the Live worst case, unlike the still
  path's 18 s note (`image_fetcher.cpp:36-40`). Document it as about 10 s + DNS.
- **Smallest useful diagnostic:** give Live's connect the phase split the MQTT
  worker already uses: resolve, then `setPlainStart()`,
  `connect(IP,port,host,CA)` and `startTLS()` (`net_worker.cpp:266-277`). Log
  dns/tcp/tls ms and the failed phase in the existing NET_END. This keeps the same
  limits, adds no worker, and changes only the Live path (the still path uses
  HTTPClient). This answers "TCP or TLS" on the next occurrence.
- **Zero-firmware diagnostic, time-sensitive.** Check the Synology reverse-proxy and
  Pi proxy logs for October 8 13:34:28-13:35:34 before they rotate. This only reads
  logs. The Pi logs at INFO (`docs/proxy/app.py:45-50`).
  - No Live requests at the Pi while 13:31 and 13:35:40 appear: the failure is at or
    before the Synology.
  - Requests at the Pi with slow upstream: the failure is behind the TLS endpoint.
- **UI, separately from P004.** A one-line failure notice on the
  failed-to-start return would make the cause visible ("Live unavailable") instead
  of a silent bounce. A notice mechanism already exists (`netShowReconnectNotice`, `net_module.cpp:261`).
  It changes no timing and adds no worker. P004 would keep the IMU/LVGL running for
  those 5-10 s, but it would not make a single one of today's requests succeed. The
  problem you saw is reliability, so P004 remains the wrong first lever.

**3. P008: retain. The net effect is now bounded, not just plausible.**
- **Benefit (lower bound).** Under the old cap, each of the four >10 s successes
  would have failed at 10 s. P007 keeps a failure's 15 s backoff through link
  cycles, so the earliest old-cap success is about 25 s after the TLS start plus
  the retry. The actual successes came 11.8-12.7 s after it. That saves **at least
  about 12 s each, >=48 s in total**.
- **Cost (upper bound).** A handshake still unfinished at 15 s would also have failed
  at 10 s, so each timeout cost **at most 5 s, <=20 s in total**.
- **Net.** At least about +28 s over about 8.4 h, in P008's favour. The cancellations
  are neutral or better: 121/id3 would have become a genuine failure plus backoff
  at 10 s, before its 13.8 s link loss. The resource and responsiveness gates are
  unchanged. Recommend that JP accept P008; do not raise the cap further.

**The 10:12:55 still failure is a different class from 13:34.** It came 33 s after
a beacon loss, into a degraded path: the MQTT reconnect at 10:12:26 shows DNS
2239 ms. That is the F009 post-rejoin pattern, not the no-WiFi-event episode at 13:34.

**Next steps, in order:** check the server logs (now, no change); a small Live
phase-split diagnostic, plus the bound comment, for Codex to design; an optional
failure notice; keep P004 deferred; accept P008.

### Claude addendum - October 8, 2026: Pi proxy log check

At JP's request, I read the `esp32-image-proxy` Docker log on dockerpi (read-only;
nothing changed). The Synology refuses SSH, so its reverse-proxy logs were not read.
Saved as `evidence/2026-10-08-pi-proxy/esp32-image-proxy_2026-10-08_redacted.log`:
554 lines, SHA256 `5635d22b...`. The API token and the carrier client IP are
redacted. The proxy logs in UTC; requests reach it from 192.168.1.131 (the
Synology). The Pi rebooted at about 14:10, after the episode; the container log
survived because it is the same container and json-file driver.

- **The proxy was up throughout.** `/health` returned 200 every 30 s from
  13:29 to 13:39, and every logged request returned 200.
- **The four failed Live starts (13:34:28-13:35:09) never reached the Pi.** No
  request was logged between the end of the 13:31 feed and 13:35:16.628. Because
  those connections failed during TCP/TLS setup, they ended at or before the
  Synology. The Pi, Node-RED and Frigate are cleared for these four.
- **The 13:35:12 session's stall happened downstream of the Pi.** The Pi served three
  requests with 200 (13:35:16.628, 19.222 and 19.524), but the board received only
  two frames, then timed out after 15 s. Even the first response was logged at the
  Pi about 2.5 s before the board's first frame (13:35:19.155). So the third
  response was lost or stalled between the Pi and the board: in the Synology, the
  internet or the cellular path. The next request reached the Pi at 13:35:41.8,
  for the healthy feed.
- **The 10:12:49 still failure also never reached the Pi.** The next `/esp32/latest`
  is 10:13:10, the successful retry.
- **Conclusion.** Both failure modes on October 8 sit at or before the Synology,
  never in the Pi chain. The logs cannot separate the Synology reverse proxy from
  the internet/cellular path. Only Synology-side logs could, and they are not
  logged by default. A board-side DNS/TCP/TLS split still adds information:
  failing in TCP versus TLS against the Synology narrows it further.


### P009 design - October 8, 2026, Codex

JP requested [P009 Live-connect diagnostics](p009_live_connect_diagnostics_design.md)
after Claude F010 review and Pi-proxy addendum. Design only, awaiting Claude
review and JP approval. Split DNS/TCP/setup/TLS timing on Live only; retain
5000 ms TCP and 5 s TLS, no application DNS deadline, no retry/worker/UI change.
Verified the cached target core 3.3.11: stop() and failed TCP OR TLS leave the
plain-start flag set. The proposed scoped reset on the same shared client is
mandatory to prevent a subsequent still request from connecting in plaintext.
Native startTLS supplies no fresh lastError; records must mark that unavailable.
The Pi evidence narrows the failed starts to at/before the Synology, while
established-response stalls remain a separate path issue. No source edited,
compiled or flashed. P008 accepted; P004 remains deferred.


### P009 implementation - October 8, 2026, Codex

JP approved P009 after Claude design clearance 718fff9 / 125fc18.
Implemented Live-only DNS, TCP/setup and TLS measurements with unchanged
5000 ms TCP / 5 s TLS and no application DNS deadline. A scoped guard on the
existing shared client clears plain-start on every connection outcome, so a
failed Live attempt cannot leave the next still request in plaintext mode.
Native startTLS error detail remains explicitly unavailable; TCP/setup errors
are captured fresh. No still flow, retry, worker or UI change.

[Implementation handoff](p009_implementation_handoff.md): 426 passing host checks
in 18 suites; awaiting Claude code review before JP builds/flashes. No firmware
build or hardware validation performed. The design approval section qualifies
Claude A4: phase timing narrows the failing operation, but near-timeout does not
prove remote silence and a fast failure does not prove active rejection.
Ordinary rides remain the validation plan; record the deployment boundary after
review clearance. P004 remains deferred.


### P009 car deployment and next-analysis cutoff - October 8, 2026

JP reports installing the new firmware in the car from **October 8, 2026,
17:15 Montreal local** (America/Toronto, EDT, UTC-04:00; **21:15 UTC**).
Implementation: 870f258. Claude code clearance: b0c1de0. This deployment boundary
is owner-reported, not yet verified against an exported boot or compiled= record.
JP performed the build/flash; Codex did neither.

For the next cumulative archive/current analysis:
- Cover all previously unanalysed records, separating pre-cutoff and post-cutoff
  firmware. Use F010 overlap for deduplication; retain any older unanalysed sessions.
- Confirm the new boot/compiled stamp and P009 phase fields. Report any conflict
  between log identity/clock evidence and the reported cutoff before attributing
  behavior to P009; do not infer an exact flashed Git identity from current HEAD.
- Read Live NET_END/LIVE_CONNECT using dns_ms, tcp_ms, tls_ms, phase_valid,
  failed_phase and error freshness. TLS code=0 with unavailable detail is not
  success. Duration alone cannot prove remote silence versus active rejection;
  correlate with server evidence where available.
- Continue checking WiFi/MQTT recovery, UI/IMU pauses, memory and Live FPS.
  Successful connection followed by response timeout remains a separate issue.
  P009 adds diagnosis, not a timeout/retry change or a responsiveness fix.

Continue ordinary rides. No dedicated bench campaign or further code change is
scheduled. P004 remains deferred; hardware results await the next evidence.


## F011 - October 8-11 car rides: P009 diagnoses missed Live starts

Author: Codex, October 11, 2026. Claude review integrated below after 9632212. No
firmware change, build, flash or bench campaign. JP reports green screen without
Live on several events, particularly October 11 around 19:35 and earlier that
day despite an apparently good connection. Times below are Montreal EDT
(UTC-04:00). Logs confirm zero-frame failures, not the physical screen colour.

### Evidence and new coverage

All three files in evidence/2026-10-car were checked. Archive2 is identical to
F010's archive, with a different export filename. The first 552686 bytes / 2526
records of archive3 exactly reproduce F010's current snapshot, SHA256
6f7e6fdb60a15e9e15ed78c6104086db5860f3c3ade97a34481bf68c522c4ac3.
Exclude both overlaps from new statistics. New coverage is **1569108 bytes /
6817 records**, boot133 seq268 through boot156 seq65. Per-boot sequences are
contiguous and every file ends with a newline.

| Export filename                                           | Bytes   | Records | CRC32    |
| --------------------------------------------------------- | ------: | ------: | -------- |
| 2026-09-30T070835-0400_156-1-archive-00000002-2096991.log | 2096991 | 9529    | C34652AF |
| 2026-10-07T064539-0400_156-2-archive-00000003-2096828.log | 2096828 | 9221    | 0C93E1A8 |
| 2026-10-11T194754-0400_156-3-current-24966.log            | 24966   | 122     | 9AFD8460 |

SHA256, same order:

- 689e83943cb0ad387a01e9cb0efc01425b85015b002e462824e186d7b2b8621a
- f26ab7d8cd86406e2eeda9b0f7d0faad2fbc77dcc8ed52fb7000196e37493445
- 2baf99aafdb452c5ed06c6d8510a5cfafaa52b85230a34468b6397f55c16b271

Boot156 HTTP_GET_END seq54/62 confirms both archive sizes/CRCs with
crc_check=match. Current ends at its own HTTP_GET_BEGIN and lacks its independent
END, as expected. Boot133 seq269 confirms F010's current CRC 53C1F2F2. Archive3
boot155 seq274 -> current FILE_OPEN seq275 -> rotation BOOT seq276 joins without
reboot. Queued records can carry slightly earlier stamps across rotation.

The reported cutoff remains October 8 17:15. The actual compiled stamp changes
from Oct3 17:34:48 to **Oct8 16:03:21** in boot136, first synced 17:13:39 and
already emitting P009 fields, about 81 seconds before the reported cutoff.
Treat boot136 as installation/transition, not a clean post-cutoff ride. Boot135
has four unsynced records without SESSION_END; boot136 reports other/reset_code=11.
Exact cause is unproven; do not count this installation transition as a ride fault.

Old-firmware new tail: boot133 ends normally after a ten-frame response timeout
at 13:51:15; boot134 ends 16:33:48 with four MQTT losses. Boots137-155 are
**19 complete sessions, 590.233 minutes (~9 h 50 min)** from boot to shutdown,
including startup/parked tails, not measured driving time. All have power_on
resets and normal SESSION_END. Boot156 is the later export session, 21:51-21:53.
No exact flashed Git SHA is embedded.

| Boot | First synced local time | End                 | MQTT losses |
| ---- | ----------------------- | ------------------- | ----------: |
| 137  | 2026-10-08 17:58:32     | 2026-10-08 18:01:26 | 0           |
| 138  | 2026-10-08 18:07:18     | 2026-10-08 18:13:30 | 2           |
| 139  | 2026-10-08 18:27:37     | 2026-10-08 18:49:24 | 1           |
| 140  | 2026-10-09 06:48:03     | 2026-10-09 07:31:04 | 3           |
| 141  | 2026-10-09 09:30:51     | 2026-10-09 09:48:27 | 0           |
| 142  | 2026-10-09 10:20:29     | 2026-10-09 10:39:31 | 1           |
| 143  | 2026-10-09 16:03:15     | 2026-10-09 16:55:42 | 8           |
| 144  | 2026-10-09 17:05:58     | 2026-10-09 17:30:06 | 0           |
| 145  | 2026-10-09 19:47:37     | 2026-10-09 20:05:36 | 1           |
| 146  | 2026-10-10 12:45:29     | 2026-10-10 12:54:00 | 3           |
| 147  | 2026-10-10 13:04:13     | 2026-10-10 13:15:38 | 1           |
| 148  | 2026-10-10 14:50:55     | 2026-10-10 15:13:48 | 4           |
| 149  | 2026-10-10 18:56:13     | 2026-10-10 19:45:34 | 5           |
| 150  | 2026-10-10 19:50:12     | 2026-10-10 19:59:27 | 2           |
| 151  | 2026-10-10 21:03:28     | 2026-10-10 21:11:31 | 0           |
| 152  | 2026-10-10 23:46:36     | 2026-10-11 00:31:32 | 2           |
| 153  | 2026-10-11 11:11:46     | 2026-10-11 13:05:02 | 3           |
| 154  | 2026-10-11 17:02:00     | 2026-10-11 18:31:19 | 0           |
| 155  | 2026-10-11 19:31:25     | 2026-10-11 19:53:22 | 3           |

### October 11 around 19:35

Connect completion times, boot155. Durations in milliseconds; seq85-130 contain
the matching NET_END / LIVE_CONNECT / LIVE_END records.

| Time / Live id   | DNS  | TCP/setup | TLS     | Result                                      |
| ---------------- | ---: | --------: | ------: | ------------------------------------------- |
| 19:35:27.707 / 3 | 1    | 4884      | 5003    | TLS failed; zero frames                     |
| 19:35:39.005 / 4 | 0    | 1086      | 5004    | TLS failed; zero frames                     |
| 19:35:48.624 / 5 | 0    | 608       | 837     | Connected; one frame, then response timeout |
| 19:36:16.670 / 6 | 527  | 346       | 5001    | TLS failed; zero frames                     |
| 19:36:28.911 / 7 | 1    | 5002      | skipped | TCP/setup failed; fresh generic -1          |

The first attempt starts 19:35:17.722 and spends 9888 ms connecting, with a
**10120 ms main-loop gap** at seq92. Failed first requests explicitly return
with UI_RETURN reason="live feed failed to start". Successful id5 displays its
first frame at 19:35:49.012, then times out at 19:36:03.860. That is a separate
established-response failure; extending the handshake limit cannot fix it.

No WiFi/MQTT loss is recorded until **19:36:31.373 beacon loss**, then MQTT loss
at .379. HEALTH at 19:35:07 / 19:36:07 reports wifi=1, mqtt=1, RSSI -45/-47.
A green MQTT status is not proof of working HTTPS. A common underlying disturbance
is possible, but the later beacon loss does not prove the earlier failures were
already WiFi disconnections. MQTT recovers 19:36:35.845, after 4.466 s.

**P009 helped:** DNS completed; three TLS handshakes exhausted approximately five
seconds, one TCP/setup call approximately five seconds. Native TLS detail is
correctly unavailable, not success/code-zero evidence. TCP/setup also covers local
secure configuration. Neither the generic -1 nor duration alone identifies peer
refusal, Synology silence, return-path loss or local/verification failure. No
October 11 server log was supplied at initial analysis. Claude subsequently
preserved it; see the review integration below, which supersedes this evidence gap.

### Other media outcomes and earlier symptoms

Post-cutoff cohort: **181 Live connect calls, 171 successful, eight TLS failures,
two TCP/setup failures, zero DNS failures**. Including new-firmware installation/
export produces 184 calls (174 successes); keep these populations separate.
Seven of eight TLS failures take 5001-5005 ms; the remaining 1418 ms failure
(Oct9 10:24:39) is closely followed by link loss.

| Other failed connect completion | Boot / Live id | Phase     | DNS / TCP / TLS ms |
| ------------------------------- | -------------- | --------- | ------------------ |
| Oct9 09:34:50.036               | 141 / 4        | TLS       | 0 / 3610 / 5005    |
| Oct9 10:24:39.804               | 142 / 2        | TLS       | 0 / 246 / 1418     |
| Oct9 16:36:47.932               | 143 / 10       | TLS       | 0 / 125 / 5003     |
| Oct9 16:36:59.497               | 143 / 11       | TLS       | 1 / 136 / 5004     |
| Oct9 16:40:39.521               | 143 / 15       | TCP/setup | 1 / 5003 / skipped |
| Oct10 13:13:11.856              | 147 / 2        | TLS       | 0 / 550 / 5002     |

94 LIVE_END records: 73 duration-completed, ten failed first connects, five
connection-closed mid-response, four response timeouts, two screen exits. Nine
additional begins have first frames but no END before normal shutdown; exclude
from full-cycle FPS/failure counts. Three further entry requests are refused
while offline in boot142. Still requests: 36/37 display successfully; Oct10
14:56:09 boot148 id3 fails with HTTPClient -1 after 5401 ms waiting for headers.

Earlier October 11, **all 19 ended cycles in boots153/154 complete their duration**,
but frame gaps reach 10.681 s at 12:28:24.562, 7.149 s at 17:57:23.116 and
5.461 s at 18:02:33.433. Boot154 id1 takes 4.699 s to its first frame, then has
a 2.045 s gap at 17:11:33.532. These are candidate matches to earlier symptoms,
not confirmed exact matches or main-loop freeze measurements.

Full-cycle FPS: **11715 frames / 4410.233 s = 2.656 FPS aggregate**, median
per-cycle 2.734, range 0.367-3.547 across the 73 duration completions. Partial
and failed sessions are excluded. Network/scene variation prevents attributing
this to P009 without a controlled comparison.

### WiFi/MQTT and prior improvements

- 39 MQTT losses: 37 recover; two end at normal shutdown (boots138/139, after
  USB power removal). Of recovered losses, 35 have link_changed=1 / wifi_return;
  two remain associated in boot143. The 39 recorded beacon timeouts are not
  39 independent recovered outages; repeated no_ap_found/sta_leaving reports
  and suppressed repeats must not be counted as separate rides.
- Longest outage: Oct8 18:08:50.910 -> 18:11:51.473, **180.563 s**, with USB
  power present. Repeated hotspot rediscovery failures dominate. IP returns
  18:11:50.897; MQTT connects 576 ms later. Not a three-minute MQTT handshake;
  phone discoverability/availability or radio cause remains unproven.
- Oct10 12:49:19 loss takes 63.117 s including a TCP failure. Oct11 19:46:20
  and 19:47:16 losses recover in 46.077/37.713 s, with renewed link drops and
  a cancelled TLS attempt.
- Associated-WiFi losses Oct9 16:24:49 and 16:40:39 recover in 15.930/21.582 s.
  First uses short-session 15 s backoff; second earns prompt retry but TCP fails,
  then normal backoff applies. The second loss is adopted just after failed
  Live TCP: blocking main can delay adoption, so record time is not the exact
  physical disconnect instant.
- P007: 38 synced GOT_IP events whose next relevant event is BEGIN dispatch in
  1-14 ms. This conditional statistic excludes intervening drops/shutdown and
  is not a bound for every physical restoration.
- P008: Oct11 19:47:06.899, boot155 attempt3, succeeds with **TLS 11069 ms**,
  MQTT exchange 5824 ms and total 20775 ms. The longer cap again allows a
  handshake above the old 10 s limit. No completed full 15 s TLS timeout here.
  Seven non-ok attempts: three TCP failures, two link cancellations, one DNS
  failure, one startup lease deferral.
- P001: 43 post-setup worker service windows; 42 have UI <=97 ms, IMU/loop <=95 ms.
  Boot142 id2 reports UI 180 ms, IMU 185 ms, loop 184 ms with **UI call 174 ms**
  and Screen1/G-meter changes (seq104-113). This short UI-work overlap is not
  evidence of multi-second synchronous MQTT networking. Unlike F010, do not
  claim every recovery window stayed below 100 ms. Boot145 startup retry id2
  reports loop_gap=573 but loop_n=0; excluded. Attempt id>1 alone is not a valid
  post-setup filter.

### Resources and integrity

No post-cutoff fault reset, sequence gap, logger drops/truncation, slow-write
count or explicit allocation-failure record. Write/flush maxima 10.195/18.625 ms;
SD-operation maximum 190.617 ms includes other SD work. Logger stack >=3256;
MQTT stack >=7132 with external stack/internal TCB. All 45 explicit LOOP_GAP
records are media-attributed (34 Live, 11 still), maximum 10.120 s. No new
unmeasured >=1 s main-loop gap.

**New I006 observation:** boot143 retained DMA-largest falls through 15860 at
16:43:01 to **12276 bytes** by 16:44:01, following successful Live id17 (145 frames,
including another successful connection at 16:43:30). Earlier field minimum was
19444. General internal-free minimum is 22032; periodic general-internal largest
>=24564 and worker attempt largest >=34804, above 20480 where measured.
DMA-largest is a retained minimum of a different capability pool (sd_diagnostics
sampleMemory). Periodic general-largest does not prove a continuous gate pass;
the retained DMA value does not mean the current idle block remains that small.
No allocation failure is recorded, but unavailable native TLS error detail means
local allocation failure is not conclusively excluded. Review separately, rather
than assigning all handshake failures to memory.

### Findings, improvements and review

P009 provides field diagnostic value, not a reliability fix. I002/I003/I005/I006
remain open; I001 remains addressed with the short UI-call exception above.
P004 stays deferred, not automatically reopened.

Recommend **Claude review of F011**, especially boot155 seq85-150, boot143 memory
and the recovery populations. If server logs are retained, correlate Oct11
19:35:17-19:36:29 EDT (23:35:17-23:36:29 UTC) with Synology TLS/access records
and Pi proxy requests. Determine which stage accepted each request and whether
responses left the server. Do not blame Pi/Node-RED for failed pre-HTTP setup.

Do not raise Live TLS timeout solely because seven failures hit five seconds:
a longer limit might help slow handshakes but extends an already measured ~10 s
main pause and cannot fix a one-frame response stall. Any timeout/UI/worker
change requires a separate reviewed proposal and JP approval. A clearer failure
message can be considered after review; no implementation is authorized here.

### Agreed findings / unresolved

Codex findings pending Claude review: overlap and archive export integrity
verified; P009 present in the new compiled stamp; zero-frame events match the
19:35 symptom; no DNS failure in those attempts; a separate post-connect response
timeout; P007/P008 benefits persist. Unresolved: cellular path versus Synology
versus local TLS cause, exact earlier symptom times, reduced DMA block and physical
green-screen appearance. Continue evidence-based diagnosis, with no firmware change.

### Claude review - October 11, 2026 (9a265d0)

Checked against evidence/2026-10-car, ssl_client.cpp in the 3.3.11 core and current
source. The boot155 seq85-150 table, the 181/171/8/2 connect cohort, the TLS
durations, the 39/37 MQTT losses, the 180.563/63.118/46.077/37.713 s outages and
the P008 11069 ms TLS success all reproduce. The overlap and the cutoff handling
are correct. Three points sharpen or correct F011.

**1. The ~5 s TLS failures are timeouts, not local errors.** In the core,
`ssl_starttls_handshake` (`ssl_client.cpp:325-338`) keeps looping only while mbedTLS
returns WANT_READ or WANT_WRITE. Any other error, including allocation failure or
certificate-verification failure, returns at once through `handle_error`. Record
buffers are allocated in `mbedtls_ssl_setup` (`:317`), which runs inside P009's
tcp_setup span, before TLS starts.
- So the seven 5001-5005 ms failures mean the server's handshake flight had not
  fully arrived within 5 s. That excludes local allocation and verification failure
  for those seven. F011's "local/verification failure" and its I006 caveat still
  apply only to the single 1418 ms failure (Oct9 10:24, followed by link loss).
- Likewise, a TCP failure at ~5002 ms with a fresh -1 is the `select()` timeout
  (`:139-143`): no SYN-ACK arrived in 5 s. An immediate `connect` errno would end
  in a few milliseconds.
- F011 is right that duration cannot say *where* packets were lost. It does say
  that they were missing, rather than refused.

**2. The Pi log for October 11 is retained, and it confirms the October 8 pattern.**
I read the Pi proxy log for 23:33-23:38 UTC (read-only; the token is redacted and
the log contains no carrier IP). It is saved as
`evidence/2026-10-11-pi-proxy/esp32-image-proxy_2026-10-11_redacted.log`: 12 lines,
SHA256 `72034d52...`. The 10 `/health` checks all returned 200.
- **Live ids 3, 4, 6 and 7 never reached the Pi.** Those failures ended at or
  before the Synology.
- **id5: the Pi served two requests with 200,** at 23:35:48.742 and 48.964 UTC.
  The first matches the board's connect at 19:35:48.624 plus its 109 ms TTFB. The
  second is the prefetch, and the board never received its response, so it timed
  out 15 s later.
- So the one-frame stall is again a response lost **downstream of the Pi**: in the
  Synology, the internet or the cellular path. That matches the October 8 id7
  pattern exactly. Pi, Node-RED and Frigate are cleared for both failure types on
  both days.

**3. The link was not dead during the failures.** SERVER1 (MQTT, port 9735) and
IMAGE_SERVER_REMOTE (Live, port 9835) resolve today to the same public IP. I
compared them by equality only and printed no values.
- One power/energy pair was dispatched at about 19:35:27.85, right after id3's
  10 s block. Its ~60 s cadence (previous pair at about 19:34:25.97) places its
  arrival during id3's TLS wait, though not proven. The next pair was dispatched at
  19:36:30.9, before the beacon loss.
- So the existing MQTT session to the same address kept receiving small downlink
  packets, while new 9835 handshakes received no server flight and id5's 13 KB
  responses stopped.
- This counts against "cellular fully down" and points to new-flow or large-packet
  loss on the path, or to the Synology's 9835 reverse proxy. It doesn't separate
  those two.
- The 19:36:31 beacon loss, at RSSI -38, is the phone's hotspot stopping, not weak
  signal. That is consistent with a phone-side disturbance that starts about a
  minute earlier, but not proof of one.

**Boot143 DMA (I006): agreed, with one timing fact.** The retained `dma_largest`
was still 21492 at 16:36:00 and 16:37:00, so it dropped only *after* the
16:36:47/16:36:59 TLS failures. It then fell to 17396, 15860 and finally 12276
(16:44:01), all during *successful* Live sessions ids 12-17.
- MQTT TLS reconnects (16:48:39, 16:49:01, 16:49:36) and Live id19 (16:55:13)
  still succeeded afterwards.
- At 19:35 the boot155 retained value stayed 19444 from 19:34 to 19:36, so there
  was no new low during those failures.
- So 12276 is a low-water mark recorded during healthy use. It explains none of
  F011's failures. Keep it as an I006 observation, with no action now.

**WiFi/MQTT recovery:** the figures and wording are agreed.
- The 180.563 s outage is spent in hotspot rediscovery; MQTT connected 576 ms
  after IP returned.
- P007/P008 benefits persist.
- The caveat about the boot142 174 ms UI call is fair.

**Next step.** The smallest justified step is no firmware change. Keep riding with
P009. Pull the Pi log the same day for any reported Live failure, since that one
check separated the stall cases twice.
- The remaining unknown, Synology versus path, needs Synology-side evidence. JP's
  smallest step is to turn on the reverse-proxy access log on the Synology (DSM
  setting; Claude has no SSH there). Its access log shows whether each
  response left the Synology, and whether a request reached it at all.
- Its error log at info level, or a short capture on port 9835, would show TLS
  handshakes that never completed. Do this only if JP wants to close the
  question; it is optional.
- I agree with not raising the 5 s TLS limit: nothing shows these handshakes would
  have finished at 6-8 s (no logged Live success took over 4 s), and a longer limit
  lengthens the main-loop freeze. A clearer "Live unavailable" notice remains a reasonable later proposal.


### F011 Claude review integration - October 11, 2026, Codex

Reviewed Claude's a68b77e / 9632212 against the saved proxy excerpt, installed
3.3.11 ssl_client.cpp and the source used in F011. Original review retained above;
this section states the integrated conclusions and remaining disagreements.

**New evidence accepted.** The 12-line redacted Pi excerpt is at
[evidence/2026-10-11-pi-proxy/esp32-image-proxy_2026-10-11_redacted.log](evidence/2026-10-11-pi-proxy/esp32-image-proxy_2026-10-11_redacted.log),
SHA256 72034d52b4eda9029c0412bfe6ca394c9c16f396ae210904460fd1dc0532a4db.
It has ten health checks and two Live 200 records at 23:35:48.742/.964 UTC.
These align with boot155 id5; no proxy request aligns with failed ids3/4/6/7.
The four failed starts do not implicate downstream image generation. For id5,
repository proxy code obtains response.content from the upstream before returning
HTTP 200, so the evidence weighs against upstream capture failure and toward
response delivery from the proxy onward. A Werkzeug 200 access record does not
prove the entire body was transmitted or received. Thus "the board did not
complete the second response" is supported; "received none" and complete
exoneration of the Pi serving/socket path are stronger than the excerpt proves.
No fresh server connection, secret inspection or server configuration change
was performed by Codex.

**Timeout interpretation sharpened, not made absolute.** Installed
ssl_client.cpp:325 onward waits only on WANT_READ or WANT_WRITE and checks its
five-second allowance in that branch. Other errors return immediately *when
detected*. Seven durations at 5001-5005 ms strongly support wait exhaustion,
not an immediate allocation/certificate rejection. Successful TCP/setup also
means initial mbedtls_ssl_setup succeeded. However, an error detected after
slow handshake progress need not occur near the start, and P009 does not retain
the native TLS return code. Duration alone cannot categorically rule out every
local/verification error. WANT_WRITE also permits outgoing backpressure; it is
not proof that only the server's flight was missing. For the 5002/5003 ms TCP
failures, select timeout is the strongest interpretation, but several socket
branches return the same -1. Without errno/packet evidence, prefer "TCP setup
did not complete within its allowance" over a proven absence of any SYN-ACK.
This qualifies Claude point 1; it does not put memory failure on equal footing
with the much better supported transport-wait explanation.

**Concurrent MQTT accepted with limits.** F011 counters support continued small
MQTT-message dispatch around this interval; exact packet arrival during a blocked
main-loop span is not timestamped by those counters. Claude reports an equality-only
comparison showing the two endpoints currently resolve to one address; Codex has
not independently resolved private endpoints, and a present lookup is not a
historical DNS capture. Ongoing MQTT traffic counts against a sustained total
outage, but does not establish a large-packet-specific fault or identify the
reverse proxy as its cause. A short interruption can affect a new TLS connection
while an established MQTT connection survives through retransmission.

**Strong RSSI is not proof of a stopped hotspot.** Reason 200 records missed
beacons. A strong measured signal does not exclude interference, missed reception,
radio/driver scheduling or an AP interruption. Phone-side disturbance is a
hypothesis; the driver record does not establish that the phone stopped its
hotspot. This qualifies Claude point 3 and leaves I002's physical cause open.

**Memory and recovery.** Accept that the 12276-byte retained DMA observation is
not causally tied to the failed starts: it developed later during successful
Live and was not a new dip in the October 11 cluster. Keep I006 under observation;
no memory-driven change is justified. Small correction to the review's example:
boot143's 16:48:39.227 MQTT attempt is dns_failed, not a successful TLS reconnect;
the later successes still support the overall recovery conclusion. Existing
WiFi/MQTT counts and P007/P008 benefit remain agreed.

**Next step agreed:** no firmware or timeout change. Continue ordinary rides and
preserve same-day Pi logs when symptoms occur. Optional Synology access/error
logging could further narrow request/response progress, if JP chooses it. Access
logs alone do not guarantee delivery to the board and do not normally capture
pre-HTTP TLS failures; error/TLS or packet evidence may be needed. The exact DSM
logging controls have not been verified here; no setting instructions are issued.
The <4 s success observation applies to successful TLS phases in this cohort
(maximum 3853 ms), not a guarantee about all historical connections or total
DNS+TCP+TLS duration. A longer Live limit remains unjustified without stronger
benefit evidence because it increases main-loop blocking.

Consensus: P009 is useful; new proxy evidence narrows the failure chain; no
firmware change now. Still disputed: categorical packet-loss/local-error exclusion,
complete Pi delivery clearance and the stopped-hotspot assertion. These remain
qualified above for JP rather than silently adopting them as established causes.

## F012 - October 12-18 car sessions: recovery continues, fewer Live setup failures

Analysis: Codex, October 18, 2026. JP supplied additional car exports and requested
all new rides since F011. No specific new symptom or intervention was reported.
Times below are Montreal local, EDT (UTC-04:00), except explicitly unsynced records.
This is evidence analysis only: no firmware, settings, build or flash changes.

### Evidence, overlap and firmware

Folder: [2026-10-car](evidence/2026-10-car/). All four files end with a newline;
actual sizes match their download filenames. SHA-256 values:

| Export | Bytes | SHA-256 | Treatment |
|---|---:|---|---|
| `2026-09-30T070835-0400_156-1-archive-00000002-2096991.log` | 2096991 | `689e83943cb0ad387a01e9cb0efc01425b85015b002e462824e186d7b2b8621a` | Already analyzed |
| `2026-10-07T064539-0400_156-2-archive-00000003-2096828.log` | 2096828 | `f26ab7d8cd86406e2eeda9b0f7d0faad2fbc77dcc8ed52fb7000196e37493445` | Already analyzed |
| `2026-10-07T064539-0400_177-1-archive-00000003-2096828.log` | 2096828 | `f26ab7d8cd86406e2eeda9b0f7d0faad2fbc77dcc8ed52fb7000196e37493445` | Exact duplicate of preceding archive |
| `2026-10-11T194754-0400_177-2-current-1265634.log` | 1265634 | `02666de0405ffe99c7c1633746d8c0af09f7e8eeb2157c030731f4991198f673` | Contains new coverage |

The current file's first 24966 bytes (122 records) match the prior F011 snapshot:
SHA-256 `2baf99aafdb452c5ed06c6d8510a5cfafaa52b85230a34468b6397f55c16b271`.
New coverage is **1240668 bytes / 5413 records**, boot156 seq66 through boot177
seq164. Per-boot sequence continuity is intact. No archive is counted twice.
Current-file CRC32 is DB522424; archive3 CRC32 is 0C93E1A8, matching the dual-CRC
successful download in boot177 seq161. Boot156 seq67 confirms completion of the
previous 24966-byte snapshot. The newest current snapshot ends at its own
HTTP_GET_BEGIN: its missing completion record is expected, not a failed export.

Boots157-176 form the primary completed-session cohort: **20 power-on sessions,
485.026 operating minutes**, all ending in normal shutdown. Boot175 is a brief
10.603 s unsynced startup, not a demonstrated ride. Operating time includes
startup and parked use; it is not measured driving time. Boot156's new export
tail and boot177's still-open export session are reported separately below.
All new startup stamps remain `Oct  8 2026 16:03:21`, with P009 phase records.
There is no evidence of a newer firmware deployment; current Git HEAD is not
used as a flashed identity.

### WiFi/MQTT: all observed losses recover

In boots157-176 there are **35 MQTT losses, all followed by recovery**. Thirty-three
are initially WiFi-led (`wifi_return`); two begin while associated. There are
41 beacon-timeout records, including repeated drops during recovery, so these
are not 41 independent MQTT outages. Beacon loss establishes missed beacons,
not the phone, interference or receiver as the proven cause.

| Loss time | Boot | MQTT outage | Significant evidence |
|---|---:|---:|---|
| Oct16 06:55:12.573 | 169 | 60.981 s | WiFi stays associated; three ~5 s TCP failures, 15 s failure spacing, then success |
| Oct18 15:23:15.554 | 174 | 51.252 s | WiFi-led, eventually recovered |
| Oct17 15:14:42.921 | 172 | 51.135 s | WiFi-led, includes a DNS failure returning after 7000 ms |
| Oct12 17:55:31.657 | 157 | 50.837 s | WiFi-led, includes TLS failure at 15004 ms |
| Oct18 00:27:49.607 | 173 | 49.565 s | WiFi-led, includes a DNS failure returning after 7001 ms |
| Oct14 16:50:08.181 | 165 | 47.669 s | WiFi-led, cancellation and subsequent 15 s TLS failure |
| Oct15 06:56:13.936 | 166 | 37.107 s | WiFi-led, TLS failure at 15003 ms |
| Oct16 21:10:48.399 | 171 | 36.407 s | Failed TCP, backoff, then blocking Live setup postpones due retry |

The other initially associated loss is boot163, Oct13 21:21:26.028, state=-3.
It recovers after 35.595 s, but WiFi subsequently reports beacon loss at
21:21:44.276. Do not classify the entire interval as associated-WiFi: only its
onset was. Boot169 state=-4 above is the clear fully associated recurrence of I005.
Neither case identifies a broker, cellular or server cause from the board alone.

There are 75 MQTT_CONNECT_END records: 54 ok, 10 TCP failures, four startup
lease_deferred results, three TLS failures, two cancellations during TLS and two
DNS failures. The DNS failures return at about 7 s, before the 15 s wait bound;
they are not evidence that the configured 15 s deadline fired.

**P008 still has demonstrated benefit and cost:** boot174 attempt4 succeeds on
Oct18 at 15:41:15.265 after **12830 ms TLS** (15753 ms total). That exceeds the
former 10 s cap. Three failed TLS phases take 15003-15004 ms, using the longer
allowance without success. Retain the accepted limit; these are not grounds to
raise it again.

**P007 remains effective, with one scope edge worth recording.** Of 40 synced
GOT_IP events followed by an attempt before another link loss or shutdown, 39
dispatch within 1-15 ms. Boot168 is the exception: TCP fails at Oct15
12:01:16.143, the normal 15 s backoff is adopted, another beacon loss occurs at
12:01:18.842 while already offline/idle, and IP returns at 12:01:22.401. The next
attempt begins at 12:01:31.159: **8758 ms after IP return**.

Source check (`net_module.cpp`, scheduleRetry/adoptResultRetry/loss adoption): a
genuine attempt failure clears prompt eligibility and starts normal backoff;
P007 grants prompt retry on adoption of a WiFi-caused session loss or cancelled
attempt. This later drop has neither an ONLINE session nor an active attempt to
cancel. It therefore preserves the failed-attempt backoff. This is a scope edge,
not evidence of a P007 regression. Changing it would be a separate retry-policy
decision with flap-rate implications; no change is proposed from this one case.

**Startup outlier:** boot176 spends about 389 s before GOT_IP and 390 s before
MQTT is connected. Ten scans report no usable match; setup proceeds offline at
about 216 s. The first synced time is Oct18 16:18:45.520. Hotspot availability/
discoverability during startup is unknown. This does not establish a six-minute
UI freeze or an MQTT failure; subsequent Live cycles and shutdown are normal.
Boot175 just before it shuts down after 10.603 s without syncing.

### Live and still images

The completed cohort has **96 Live connection attempts: 95 successful and one
TLS failure**, no DNS/TCP setup failures. F011 had 171/181 successes. The same
compiled firmware is present, so the lower observed failure rate cannot be
credited to a new software change or establish a permanent network improvement.

There are 39 LIVE_END records: 34 duration, two screen_left, one first_request,
and two fetch_error (connection_closed and timeout). Thirteen additional started sessions have
first frames but no LIVE_END before normal shutdown; they are censored, not
silently classified as failures or complete 60 s cycles. Still images have
42 successful IMAGE_END records and one HTTP -1 failure.

| Time | Boot / id | Observation and context |
|---|---|---|
| Oct13 21:21:44.278 | 163 / Live4 | Connection closed after three frames, 21.913 s elapsed; maximum frame gap 12.533 s. Connect succeeded, MQTT was lost at 21:21:26, then WiFi beacon loss appears 2 ms before Live ends. This is not an isolated TLS setup failure. |
| Oct16 21:11:19.356 | 171 / Live3 | Zero frames: DNS 0 ms, TCP/setup 3060 ms, TLS 5004 ms failed. Main LOOP_GAP is 8295 ms. MQTT was already recovering from WiFi loss. |
| Oct17 15:19:34.462 | 172 / Live2 | Response timeout after 50 frames/34.335 s; USB power removed at 15:19:01.382, shortly after successful connect. Normal shutdown follows at 15:19:43.673. Power-associated context, not a proven fault during powered driving. |
| Oct18 15:42:57.684 | 174 / still9 | HTTP -1, headers 5257 ms/total 5363 ms. Power removed at 15:42:51.677 with further transitions immediately after failure. A later Live connect succeeds before shutdown. |

Boot171 shows the remaining main-loop limitation clearly. Live starts at
21:11:11.197 during MQTT failure backoff, while the worker is not busy. The MQTT
retry becomes due during the blocking Live call and is dispatched only at
21:11:19.485 after it returns. Recovery completes at 21:11:24.807. A later Live
button request is correctly refused as mqtt_reconnecting. This is media blocking
main dispatch, not the MQTT worker blocking the UI; P004 remains deferred.
The near-limit TLS failure supports transport-wait exhaustion but does not
identify Synology versus cellular/path behavior. No new same-day server evidence
was supplied or fetched for these events.

**FPS:** the 34 full duration cycles deliver **5993 frames / 2052.161 s = 2.920 FPS**.
Median cycle FPS is 2.942; range 1.500-3.656. Use frames divided by actual measured
duration, not a rounded FPS label. F011's aggregate was 2.656 FPS; this is an
uncontrolled between-days difference, consistent with changing scene/link
conditions, not an established code speedup. A 12.533 s frame gap is not itself
a 12.533 s measured main-loop freeze.

### Responsiveness, memory and logging

There are 53 MQTT_CONNECT_SERVICE windows after SETUP_COMPLETE. In 52, UI gaps
are <=89 ms and IMU/loop gaps <=87 ms. Boot171 attempt3 is the exception: UI gap
153 ms with a 143 ms UI call, IMU/loop 148 ms and over100=1, around the refused
Live action. No multi-second worker-attributed stall is recorded. The 15 explicit
LOOP_GAP records in the completed cohort are all media-attributed: ten Live
connects and five still requests, maximum 8295 ms. No new unmeasured >=1 s gap.

- Periodic general-internal largest block: minimum 24564 bytes; MQTT attempt
  minimum 47092 bytes. These exceed 20480 at their measured scopes, not proof
  that a continuous whole-boot general-internal gate never dipped.
- Retained DMA-largest minimum: 19444 bytes. F011's 12276 low does not recur;
  DMA and general-internal metrics remain distinct. No allocation failure recorded.
- MQTT worker stack minimum 7228 bytes; logger stack minimum 3320 bytes.
- HEALTH drops and truncation remain zero. Two slow-count increments occur in
  boot174; write/flush maxima are 121.542/142.508 ms. They do not explain the
  multi-second network waits. No fault reset, stuck-worker or exhausted-attempt-
  budget record was found; completed sessions end in normal shutdown.

### Export tails kept separate

Boot156's new October11 tail includes Live2 ending at 21:53:54.468 with a
zero-frame response timeout after a successful connection (17.669 s elapsed).
It is new evidence after F011's snapshot but belongs to the export session.
Boot177 on October18 includes a successful full Live cycle (162 frames/60.412 s)
and a recovered **69.468 s MQTT outage**, 17:09:34.286-17:10:43.754, with failed
TCP and 15 s TLS attempts. This is the longest outage across *all* newly supplied
records, distinct from the 60.981 s maximum in the completed-session cohort.
The archive transfer later succeeds with matching CRCs. Boot177 remains open at
the current export; absence of shutdown at that point is not a reset or loss.

### Conclusions, possible improvements and next analysis

I001 remains addressed, with the short UI-call exception recorded; I002/I003/I005
remain observable and unresolved. I004/I006 stay monitoring items; no new I007
unattributed pause. Existing deferred backlog items are not inferred as causes
without matching evidence. No new firmware proposal or bench campaign is warranted
from this sample. Retain P007/P008/P009 and collect ordinary rides.

A focused Claude review can independently check the cohort boundary, boot168's
idle-backoff edge, boot171's media-delayed retry, and power-associated media failures.
These are observations for review, not authorization to widen P007 or implement
P004. If JP notices another Live failure, note local time and preserve same-day
Pi/Synology evidence where available; timing alone does not locate the failing hop.

Next analysis starts **after boot177 seq164**, current prefix **1265634 bytes /
5535 records**, SHA-256 above. Keep both archive and current exports for verified
prefix/rotation overlap; filenames alone are not coverage proof. Repository work
is documentation-only; no host checks or hardware tests are required for this
analysis. Commit locally under the current shared Git rule; no push requested.

### Claude review - October 18, 2026 (4051b26)

Focused review against evidence/2026-10-car and current `src/net/net_module.cpp`.
Codex's analysis above is retained unchanged. I did not recount every statistic.

**Boundary: agreed.**
- The current file's first 24966 bytes hash to F011's
  `2baf99aa...` prefix.
- The new tail starts at boot156 seq66.
- The two 2096828-byte archives are byte-identical (`cmp`).
- Every new boot, 157-177, carries `compiled="Oct  8 2026 16:03:21"`, and 157-176
  end in SESSION_END. The cohort and the separate tails are correctly drawn.

**1. Boot168, 8.758 s after IP return: agreed. It is P007 working as designed.**
The records show:
- the genuine TCP failure at 12:01:16.143 (`tcp_setup_failed`, 5002 ms, fresh -1);
- `MQTT_RETRY_DECISION source=result policy=backoff pending=0 wait_ms=15000` at
  .153;
- a beacon loss at 12:01:18.842, with no retry decision recorded for it;
- GOT_IP at 22.401;
- the next BEGIN at 12:01:31.159, which is 15.006 s after the backoff was adopted.

So the wait is exactly the remaining backoff, not an extra delay.

In the source, `linkRetryPending=true` is set in only two places:
- `adoptResultRetry` (`net_module.cpp:91`), only for a *cancelled* attempt;
- `takeLoss` adoption (`:356`), only when a session or attempt was live.

A genuine failure clears it (`:94`). The 12:01:18 drop came while the worker was
idle in backoff, so nothing was adopted and nothing re-armed it. GOT_IP alone does
not shorten the backoff.

This edge is consistent with P007's design, not a regression. Re-arming on any
idle-time link return would be a policy change: it would add an attempt per flap
after a *real* failure. One 8.8 s case does not justify that.

**2. Boot171, 8.295 s Live block delayed MQTT dispatch: agreed.**
- Backoff was adopted at 21:10:57.081 (wait 15000), so the retry was due at about
  21:11:12.081.
- NET_HEALTH at 21:11:02.775 shows `worker_phase=idle backoff_ms=9784`, so the
  worker held no attempt.
- The Live button at 21:11:11.197 came 0.88 s before the retry was due.
- The Live connect blocked main from 21:11:11.292 to 19.356 (LOOP_GAP 8295).
- `MQTT_CONNECT_BEGIN id=3` followed at 21:11:19.485, about 7.4 s after it was due.

The freeze is the Live connect blocking main, the documented ~10 s + DNS bound.
The MQTT worker did not block the UI. Its service window for that attempt is the
small 143 ms UI call that Codex already recorded.

Two additions:
- The MQTT attempt itself then spent 4447 ms in DNS. Total recovery,
  21:10:48.399 -> 21:11:24.807, was about 7.4 s longer than without the Live press.
- Even a non-blocking Live connect would hold the single TLS client, so MQTT would
  still have to wait for it or preempt it. Removing the delay is therefore P004
  scope (worker-owned media), not a small fix.

**3. Power-associated media failures: agreed, with one supporting detail.**
- Boot172 Live2 connected 15:19:00.764, about 0.6 s before USB power dropped at
  15:19:01.382. It then ran 50 slow frames, with 7.9 s of cumulative TTFB, and
  timed out. RSSI at 15:19:14 was still -47.
- Boot174 still9 started 0.6 s after power dropped. It failed at 5257 ms with
  `ERROR - Generic error`, and USB power bounced (present=1, then 0) right after.
- By 15:43:23 the boot174 RSSI was **-93**. That is consistent with the phone
  moving away from the car after it was switched off.

These sit in the car-off transition, when the phone's role (USB, CarPlay,
position) is changing. They say nothing about media reliability while powered.
I agree with Codex in excluding them from any driving-reliability conclusion.
- Uncertainty: the logs can't tell whether the phone's cellular or hotspot state
  changed, or only its distance.

**3b. Better Live success rate: no conclusion beyond better conditions.** F011's
10 failures out of 181 and F012's 1 out of 96 are not independent trials. F011's
failures cluster into repeated presses within single minutes, at 19:35 and at
boot143 16:36-16:40.
- Counted as episodes, F011 has about 6 failure episodes in about 590 min and F012
  has 1 in about 485 min.
- If the rate were equal, 1 or fewer of those 7 episodes would fall in F012 about
  10% of the time.
- Both samples run the same firmware.

So the drop is consistent with chance and with day-to-day network conditions. It
is not evidence of a lasting improvement or of any software effect. The higher FPS
(2.920 vs 2.656) is likewise uncontrolled, as Codex states.

**4. Recommendation: no concrete change is justified. Continue ordinary rides on
the unchanged firmware.**
- The boot168 edge is by design.
- The boot171 delay is a known P004 trade-off, costing about 7 s once in 485 min.
- The power-transition failures are outside normal use.
- The sole in-drive Live failure (boot171) is the same ~5 s TLS wait seen before.

P007, P008 and P009 continue to show their intended behaviour. Keep the
same-day Pi-log habit for any noticed Live failure. Reopen P004 only if
media-delayed MQTT recovery recurs often enough to matter to JP. One case does
not.

**Disagreements:** none of substance. **Uncertainty:** phone-side state during
power transitions, and the physical cause of beacon losses (I002), remain
unproven.

### Claude addendum - November 8, 2026: remote image push disabled

At JP's request, the module no longer subscribes to the MQTT image topic, so camera
detections no longer start the still-then-Live sequence. The Live button is unchanged.
Details and restore steps: [remote_image_push_disabled.md](../remote_image_push_disabled.md).
JP reports flashing the CAR build and confirming it works in the car on November 8, 2026. The
log-verified deployment boundary is the first new `compiled=` stamp in the car logs.
From then on, `MQTT_SUBSCRIBE category=image accepted=1` is misleading (an empty topic counts
as accepted), and every Live feed comes from a button press, so Live counts and rates are not
directly comparable with earlier rides.

## F013 - November 29 to December 9 car rides: wireless CarPlay and WiFi loss; v1.1 and first car OTA

Analysis: Claude, December 9, 2026. JP brought back the car logs after flashing v1.1 by USB
and doing the first OTA in the car. JP reports far fewer WiFi disconnects since powering off
the wireless CarPlay module on December 8, first noticed while investigating other modules
such as the EVOBD2. Times are Montreal local, EST (UTC-05:00). Analysis only; no firmware change.

### Evidence and firmware

Folder: [2026-12-09-OTA](evidence/2026-12-09-OTA/). Both files end with a newline and their
sizes match their names.

| Export | Bytes | SHA-256 |
|---|---:|---|
| `2026-11-29T115508-0500_519-2-archive-00000012-2096615.log` | 2096615 | `9cd8b4072ac2f8e338d1729bcd04bc40f4d845c8e66b58eef13cc046c0e4d456` |
| `2026-12-09T071437-0500_519-1-current-150407.log` | 150407 | `30c425391ffc876b55e67efb7d5f83f2e111a01fd8678325fb646b81f373fa32` |

The archive ends at boot513 seq157 and the current file starts at boot513 seq158, so the join
is continuous. Coverage: boot470 (tail) to boot519. Boots470-517 all report
`compiled="Nov  8 2026 19:13:50"` (the `v1.0-car` firmware), so the CarPlay comparison below
is on one unchanged firmware.

### v1.1 USB flash and first car OTA

| Boot | Record |
|---|---|
| 517 | Old firmware; ends 7.5 s into setup (JP's USB flash) |
| 518 | `reset_code=11` (USB), `OTA_VERIFY state=valid slot=app0`, `OTA_BUILD version="v1.1 Dec  9 2026 15:48:08"`. `OTA_LISTEN result=open` after setup; closed with `reason=usb_power` while USB was unplugged for 15 s, then reopened. Latest and Back stills both displayed. |
| 518 | 17:20:40 `OTA_BEGIN stage=start`, `OTA_PREPARE mqtt=released wait_ms=11`, `OTA_UPLOAD result=accepted`; 17:21:07 `OTA_END result=success bytes=2348608 error=0 stack_min=3436` (27.5 s) |
| 519 | Software restart into `app1`, `OTA_VERIFY state=pending guard=1`, same v1.1 build; WiFi and MQTT up in 10.1 s, listener reopened; at 33.1 s `OTA_LISTEN result=closed reason=log_download` |

JP sent the same v1.1 image the car already ran. The `state=valid` record for app1 is not in
this export: the health window ends near 70 s and the download copied `current.log` at 39 s.
The check keeps running during a download (`otaVerifyLoop()` in `loop()`); the next export
should show `OTA_VERIFY state=valid slot=app1`.

### WiFi loss with wireless CarPlay on and off

An episode runs from the first `WIFI_DISCONNECT` after `WIFI_GOT_IP` to the next
`WIFI_GOT_IP`, counted only on USB power. Episodes after USB removal (JP leaving with the
phone) are excluded. Cutover between boot511 (December 8, 11:05) and boot512 (12:15): the
December 8 morning drives still had 14 episodes.

| | Sessions | Minutes | Episodes | Per hour | Offline | Sessions with none |
|---|---:|---:|---:|---:|---:|---:|
| CarPlay on (boots471-511) | 41 | 955 | 78 | 4.9 | 797 s (1.4%) | 3 |
| CarPlay off (boots512-516) | 5 | 111 | 1 | 0.5 | 4 s | 4 |

- At the earlier rate, 111 minutes would have about 9 episodes; 1 or fewer by chance is about
  1 in 800. With CarPlay on, only one session of 18 minutes or more had none (December 6).
- The single CarPlay-off episode was boot516 at 12:11:49, parked, RSSI -21 dBm, IP back in
  3.7 s and MQTT in 8.2 s.
- With CarPlay on, 90 of 92 first disconnects were at RSSI stronger than -50 dBm: 75
  `beacon_timeout`, 15 `auth_expired`. Weak signal is not the cause.
- Recovery time (CarPlay on): 45 of 78 about 3.5 s, 13 about 13 s, 12 between 18 and 83 s.
  Episodes often came in clusters (boot505: 7 in 3.3 minutes).

The likely mechanism is the iPhone's single WiFi radio sharing time between the wireless
CarPlay link and the 2.4 GHz hotspot, leaving gaps in the hotspot beacons. This is an
inference: the log shows missed beacons, not why. Neon analysed the same files independently
(`docs/wifi_disconnect_carplay_analysis_Neon.md`, with a different drive filter) and found the
same picture: 5.00 against 0.55 outages per hour.

### Findings and next decision

- **I002:** wireless CarPlay is the main trigger of beacon loss in the car. The CarPlay-off
  sample is small (5 sessions, under 2 hours).
- **v1.1** flashed by USB and updated by OTA in the car; tag `v1.1-car`.
- Next: Neon proposes raising the ESP32 station inactive time (beacon timeout, default 6 s)
  to ride through short beacon gaps with CarPlay on. Claude's review follows in the chat; no
  firmware change yet.

## F014 - December 10 to 16 car rides: v1.2-test1 (WiFi inactive time 15 s) with wireless CarPlay on

Analysis: Claude, December 13, 2026. JP flashed `v1.2-test1` by OTA in the car on December 10
and drove with wireless CarPlay on during every drive (Spotify or radio). JP saw no disconnect on
the companion, and none on the companion large module or EVOBD2 either. Times are Montreal local,
EST (UTC-05:00). Analysis only; no firmware change. Plan:
[wifi_inactive_time_plan.md](../wifi_inactive_time_plan.md). Updated December 16, 2026 with the
December 14-16 drives and a test of whether the change helped the other modules; Codex analysed the
same data independently in [wifi_carplay_stability_Codex.md](../wifi_carplay_stability_Codex.md).

### Evidence and firmware

Folders: [2026-12-13-wifi](evidence/2026-12-13-wifi/) and
[2026-12-16-wifi](evidence/2026-12-16-wifi/). Both files end with a newline and their sizes match
their names. The December 16 file starts with the whole December 13 file, byte for byte (Codex
checked), and adds boots531-544.

| Export | Bytes | Records | SHA-256 |
|---|---:|---:|---|
| `2026-12-09T071437-0500_531-1-current-626436.log` | 626436 | 2707 | `027dd0621fee8e45a975844810abf8ecaaf7366b1211ac7554867f138adf4c29` |
| `2026-12-09T071437-0500_544-1-current-1197319.log` | 1197319 | 5118 | `7ceea5293352c2c4a9de340828e30d92c46bae32c268c1def9dd17bed834f8fa` |

It is the same `current.log` as F013's second file, grown: it starts at boot513 seq158 and covers
boots513-531. New coverage starts at boot519.

| Boot | Record |
|---|---|
| 519 | `OTA_VERIFY state=valid slot=app1` at 70.7 s: the F013 v1.1 OTA confirmed |
| 520 | v1.1; 12:13:38 `OTA_BEGIN`, 12:14:03 `OTA_END result=success bytes=2350400` (24.7 s) |
| 521 | Software restart into `app0`, `OTA_BUILD version="v1.2-test1 Dec 10 2026 11:52:06"`, `OTA_VERIFY state=pending`, then `state=valid` at 70.3 s. `WIFI_INACTIVE target=15 before=6 result=ok readback=15` |
| 522-531 | Same build, `WIFI_INACTIVE before=15 readback=15` and `WIFI_LINK_CHECK inactive=15 ps=none bcn_handler=ok` on every boot |

### WiFi and MQTT with CarPlay on

Same method as F013: an episode runs from a `WIFI_DISCONNECT` after `WIFI_GOT_IP` to the next
`WIFI_GOT_IP`, counted on USB power only.

| Boot | Start | Minutes on USB | Episodes | MQTT lost |
|---|---|---:|---:|---:|
| 521 | 12-10 12:14 | 2.1 | 0 | 0 |
| 522 | 12-11 06:56 | 38.8 | 0 | 0 |
| 523 | 12-11 10:26 | 23.7 | 0 | 0 |
| 524 | 12-11 13:56 | 17.3 | 0 | 0 |
| 525 | 12-11 14:26 | 8.7 | 0 | 0 |
| 526 | 12-11 15:41 | 15.0 | 0 | 0 |
| 527 | 12-11 21:50 | 12.8 | 0 | 0 |
| 528 | 12-12 18:48 | 24.6 | 0 | 0 |
| 529 | 12-12 20:51 | 26.3 | 0 | 0 |
| 530 | 12-13 09:30 | 8.5 | 0 | 0 |
| 531 | 12-13 09:49 | 54.8 (to the log download) | 0 | 0 |
| **Total** | | **about 233** | **0** | **0** |

- F013's CarPlay-on rate (4.9 per hour) would give about 19 episodes in 233 minutes. `bcn_timeouts`
  is 0 in every `NET_HEALTH` record (233 of them in these boots): the board never went 15 s
  without a beacon.
- The only `WIFI_DISCONNECT` records come after USB removal (boots 522, 523, 529), when JP leaves
  with the phone: `auth_expired` at -34 to -40 dBm, then `no_ap_found`. Excluded, as in F013.
- Boot523: the first WiFi attempt failed, and the retry at 53.6 s got an IP at 61.6 s. Most likely
  the hotspot was not up yet. No other effect.

### EVOBD2 as a 6 s reference

EVOBD2 (`v2.45 wifi log`, unchanged since December 8) shares the hotspot and keeps the default
6 s beacon timeout. It logs its WiFi drops through InfluxDB (EVOBD2 `GOM_v245_plan.md` 8.12). Its
11 sessions for December 10-13 match the companion sessions above.

- **EVOBD2 dropped together with the companion before the change.** On December 8 (CarPlay on,
  v1.1), EVOBD2 lost the hotspot at about 10:48:05 and 11:14:30; the companion logged
  `beacon_timeout` at 10:48:11 and 11:14:25. Both boards were missing the same beacon gaps.
- **EVOBD2 also dropped much less in these drives:** 3 drops (reason 200) in about 226 minutes,
  all between 07:00 and 07:02:30 on December 11, against 1 per drive (2 in about 35 minutes) with
  CarPlay on December 8. Its firmware did not change, so the beacon gaps themselves were rarer.
- **The 15 s setting rode through EVOBD2's burst:** at 07:00-07:02:30 on December 11 the
  companion (boot522) logged no disconnect, `bcn_timeouts=0`, and MQTT messages kept arriving each
  minute (`inbound_age_ms` 1442 to 2172). The car was stopped from 07:00:31 to 07:02:18
  (`MOTION`).
- EVOBD2's only drop in its plan 8.11 drives (December 9) also began at about 07:02, so it may be
  the same place on JP's morning route. Not confirmed.

### December 14 to 16 drives (boots532-544)

| Boot | Start | Minutes on USB | Episodes | MQTT lost |
|---|---|---:|---:|---:|
| 532 | 12-14 06:59 | 19.5 | 1 at shutdown | 1 at shutdown |
| 533 | 12-14 08:59 | 8.3 | 0 | 0 |
| 534 | 12-14 09:14 | 8.3 | 0 | 0 |
| 535 | 12-14 09:51 | 22.3 | 1 at shutdown | 1 at shutdown |
| 536 | 12-14 16:02 | 23.1 | 0 | 0 |
| 537 | 12-14 16:44 | 25.5 | 1 at shutdown | 1 at shutdown |
| 538 | 12-15 06:53 | 42.6 | 0 | 0 |
| 539 | 12-15 10:45 | 16.3 | 0 | 0 |
| 540 | 12-15 11:14 | 8.1 | 0 | 0 |
| 541 | 12-15 15:03 | 28.3 | 0 | 0 |
| 542 | 12-15 16:15 | 33.7 | 0 | 0 |
| 543 | 12-15 18:39 | 27.5 | 0 | 0 |
| 544 | 12-16 07:01 | 25.6 (to the export) | 0 | 0 |
| **Total** | | **about 290** | **3 at shutdown** | **3 at shutdown** |

- **The three losses are shutdown events, not beacon gaps:** each is `auth_expired` (reason 2)
  at -27 to -35 dBm, 4.0, 10.7 and 6.0 s before `POWER_USB present=0`, followed within 15 ms by
  `MQTT_LOST`. The car is being switched off and the hotspot ends the association a few seconds
  before USB power goes. They count under F013's strict rule (before USB removal), but they are
  not the CarPlay problem. Boot540 also has an `auth_expired` after USB removal, excluded as usual.
- `bcn_timeouts=0` in all 290 `NET_HEALTH` records of these boots; every boot confirmed
  `WIFI_INACTIVE readback=15`.
- Boot532 took 56 s to get its first IP (like boot523): a startup delay, not a loss.
- **Trial total, boots522-544:** 23 sessions, about 8.6 hours on USB power with CarPlay on,
  **0 beacon-timeout episodes**, and no MQTT loss apart from the 3 at shutdown. F013's rate would
  give about 42 episodes. Plan 5.2's target (4-5 hours over 3 or more days) is met.
- **EVOBD2, December 14-16:** no WiFi drop in any of its 122 link reports (channel 6, power save
  1), and no data gap of 20 s or more; the longest was 16 s (December 14 16:15:39), with the drop
  count 0 on both sides of it.

### Did the companion's change help the other modules?

JP saw no disconnect on EVOBD2 or the companion large module during the trial either, and knows of
no other change: same phone, car, CarPlay use, modules and roads. JP suspects the companion's
change helped them too. Codex's report argues that this is plausible: fewer companion reconnects
mean less scanning, association, DHCP and TLS/MQTT setup on the shared hotspot at the moments the
other devices are recovering.

**EVOBD2's data goes through the GPS gateway** (`gps_Beitian_BE_180/gateway_v3`), a third ESP32 on
the hotspot: EVOBD2 sends each packet to it by ESP-NOW and the gateway publishes it to MQTT.
Read by Claude, no change: the gateway keeps the default 6 s beacon timeout and modem sleep, drops
packets while its WiFi or MQTT is down (no buffer), waits in a loop until WiFi is back, and waits 5 s
(`delay(5000)`) before an MQTT retry. It keeps no log. So an EVOBD2 data gap with EVOBD2's own link
up is most likely a gateway loss: about 20-40 s, as the typical gaps below. Plan 8.10 of EVOBD2
had already found packets lost after the board while its own link stayed up.

**Test.** If companion reconnects caused or lengthened the other devices' outages, the EVOBD2 gaps
that disappeared should be those during a companion reconnect, while gaps with the companion
connected throughout should be unchanged. EVOBD2 data gaps of 20 s or more inside the companion's
powered sessions (the last 30 s before USB removal left out), split by whether a companion episode
(from 15 s before its disconnect to 5 s after its IP returned) overlaps the gap:

| Period | EVOBD2 hours | Gaps during a companion episode | Gaps with the companion connected |
|---|---:|---:|---:|
| CarPlay on, v1.0 (boots471-511) | 14.8 | 47 | **38 (2.6 per hour)** |
| CarPlay off (boots512-516) | 1.7 | 0 | **6 (3.5 per hour)** |
| 15 s trial (boots522-544) | 8.3 | 0 | **4 (0.5 per hour), all in the December 11 burst** |

- **Gaps with the companion connected fell by about 80% as well.** A companion reconnect cannot
  have caused them. With a wider window (5 minutes on each side of any companion episode), the
  baseline still has 15 such gaps (1.0 per hour) against that one burst in the trial.
- **With CarPlay off, the companion barely reconnected (1 episode), yet EVOBD2 gaps continued at
  the baseline rate or above.** If companion reconnect traffic were what disturbed the others, that
  quiet period should have looked like the trial. The sample is small (1.7 hours, including one
  11.5-minute outage), but it agrees with the first point.
- The change only acts once beacons stop: while the companion is connected and hearing beacons it
  behaves as before (modem sleep was already off after a normal connection).
- **Confound:** JP unplugged the wireless CarPlay module on December 8 and plugged it back in
  around December 10, within a day or two of the OTA. A power cycle can change how the module and
  the iPhone share the radio, and the logs cannot separate the two changes. Unseen changes (iOS
  version, cellular conditions) cannot be ruled out either.

### Findings and next step

- **The companion has had no beacon-timeout loss in 8.6 hours on USB power with CarPlay on**
  (23 sessions, December 11-16); the only WiFi and MQTT losses are 3 at shutdown. Keep 15 s.
- **The improvement of the other modules is unlikely to come mainly from the companion's change.**
  EVOBD2's data gaps, most likely gateway losses, fell also at times when the companion never
  reconnected, and did not fall when the companion went quiet with CarPlay off. A smaller effect
  remains possible: companion reconnect traffic may have lengthened outages that were already under
  way. The logs cannot measure that. (The first version of this entry said the change "cannot
  explain" the other modules' improvement: too strong.)
- **One direct case for the 15 s setting:** the December 11 burst, which the 6 s EVOBD2 board lost
  three times and the companion rode through.
- **The only clean test is optional:** 15, then 6, then 15 s on the companion alone (the control
  build `-DWIFI_STA_INACTIVE_S=6`), a few days of CarPlay drives each, EVOBD2 and the gateway's
  data as the measure. JP has not decided; a working system comes first.
- **Passive check meanwhile:** with each new companion log, read EVOBD2 and the gateway's GPS data
  from InfluxDB. Gaps returning while the companion stays at 15 s would point to the phone or
  CarPlay side.
- **If EVOBD2 gaps return,** the gateway is the weak link: the same 15 s timeout and
  `setSleep(false)`, a shorter MQTT retry delay, and a drop counter in its data would make its
  losses rarer and visible. Not planned while the system works.
- Then decide whether 15 s becomes the release value (`v1.2`).

## F015 - December 16 and 17 car rides: EVOBD2 drops six times, the companion stays connected

Analysis: Claude, December 17, 2026. JP saw an EVOBD2 WiFi disconnection at about 07:08 on the
morning drive, and later ones, while the companion kept its connection. CarPlay on. Times are
Montreal local, EST (UTC-05:00). Analysis only; no firmware change.

### Evidence and firmware

Folder: [2026-12-17-wifi](evidence/2026-12-17-wifi/). The file ends with a newline, its size matches
its name, and its first 1197319 bytes are the whole F014 December 16 file, byte for byte (`cmp`).
It adds the end of boot544 (the export) and boots545-546.

| Export | Bytes | Records | SHA-256 |
|---|---:|---:|---|
| `2026-12-09T071437-0500_546-4-current-1296706.log` | 1296706 | 5542 | `636d0e810f9d3ccdb0745ecca3d442ad7c1fff97b735171d2cf5054537910e84` |

Both boots still run `v1.2-test1 Dec 10 2026 11:52:06` (`OTA_VERIFY state=valid slot=app0`): JP
has not yet sent the `v1.2` release by OTA. The WiFi code is the same. Each boot logged
`WIFI_INACTIVE target=15 before=15 readback=15` and `WIFI_LINK_CHECK inactive=15 ps=none`.

| Boot | Start | Minutes on USB | Episodes | MQTT lost | `bcn_timeouts` |
|---|---|---:|---:|---:|---|
| 545 | 12-16 16:09 | 23.7 | 0 | 0 | 0 in 24 records |
| 546 | 12-17 07:03 | 23.9 (to the export) | 0 | **1, WiFi up** | 0 in 23 records |

### December 17 morning: the same minutes on both boards

EVOBD2 (6 s, unchanged) read from InfluxDB as in F014: 676 packets from 07:03:27 to 07:29:05, link
reports (code W) with reason 200 (beacon timeout) for every drop, RSSI -11 to -23 dBm, channel 6.
The drop times come from W's count and the last drop's age (15 s steps), matched to the packet gaps.

| Time | EVOBD2 | Companion |
|---|---|---|
| 07:06:44 to 07:07:27 | Drops 1 and 2; packet gaps of 25 and 11 s | Connected, RSSI -23 to -26 dBm |
| 07:08:18 to 07:08:29 | Sending | **`MQTT_LOST state=-3`, WiFi up**; reconnect 11.2 s |
| 07:08:50 to 07:09:33 | Drop 3; gaps of 29 and 13 s | Connected |
| 07:12:37 to 07:13:31 | Drops 4 and 5; gaps of 22 and 21 s | Connected |
| 07:24:10 to 07:24:57 | Drop 6; gaps of 12 and 29 s | Connected; car parked at 07:24:27 (`MOTION`), JP's log download from 07:24:22 |

- **The 15 s setting rode through all six of EVOBD2's beacon gaps.** No `WIFI_DISCONNECT` in
  boot546 and `bcn_timeouts=0` throughout: the companion never went 15 s without a beacon while
  EVOBD2 went 6 s without one six times. This is the second such case after F014's December 11
  burst (3 EVOBD2 drops), and the larger one.
- **The hotspot still hurt the companion once.** At 07:08:18, between EVOBD2's drops 2 and 3, the
  companion lost MQTT (`state=-3`, connection lost) right after a motion publish, with WiFi up and
  the last MQTT message received about 6 s earlier. The reconnect took 11.2 s (TLS 3.8 s, MQTT
  exchange 7.3 s) against about 0.6 s normally (0.4 s and 0.04 s at boot546's start): the phone
  was passing very little traffic. It is the first MQTT loss without a WiFi loss in the CarPlay-on
  trial (boots521-546); every earlier one came with a shutdown `auth_expired`. Even so, the
  companion was back in 11 s, where each EVOBD2 drop cost it about 25 to 50 s of data.
- EVOBD2 also has gaps right after parking (07:25:02 to 07:25:57) without a new drop: most likely
  the gateway, or airtime taken by the log download. The gateway's GPS data is not in the InfluxDB
  bucket read here, so its gaps cannot be separated from EVOBD2's.
- The companion received no MQTT message for 60 to 120 s at 07:11 and 07:13 to 07:14. Not a
  symptom: pauses of 30 to 200 s appear in almost every trial session (the home publisher's rhythm).
- **December 16 afternoon (boot545):** clean on both sides. EVOBD2 had 0 drops in 10 link reports;
  the companion had no loss before USB removal, and none after it.

### Findings

- **Direct evidence for the 15 s setting under real stress:** six beacon gaps that took the 6 s
  board off the hotspot did not take the companion off. Keep 15 s; send `v1.2` by OTA as planned.
- **The beacon gaps were back on a day when the companion was stable throughout.** This weakens the
  idea that the companion's change was what calmed the other modules (F014): the quiet December
  14-16 period more likely reflects calmer phone and CarPlay conditions. The bursts come from the
  hotspot side.
- **A gap can still cost MQTT:** while the phone passes almost no data, the TCP/TLS session can
  break even when the association holds. Recovery is fast (11 s) and needs no change for now. Watch
  for more `MQTT_LOST` with WiFi up in the next logs.
- EVOBD2 and the gateway are the ones left with the 6 s default. Giving them 15 s (EVOBD2 plan
  8.14) is JP's decision; not planned yet.

### Addendum - December 20, 2026: v1.2 in the car

JP sent the `v1.2` release (commit `33509a7`, tag `v1.2-car`, build
`v1.2 Dec 16 2026 09:12:08`) to the car by OTA on December 20 at about 10:15. Same WiFi code as
`v1.2-test1`; only the version name changed. Not yet seen in a log: the next export should show
`OTA_BUILD version="v1.2 Dec 16 2026 09:12:08"`, `OTA_VERIFY state=pending` then `state=valid`, and
`WIFI_INACTIVE before=15 readback=15`.
