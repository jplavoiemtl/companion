# CarPlay, WiFi and MQTT stability after the Companion 15-second change

Codex field report, 16 December 2026. All times are Montreal local time (EST).
The analysis covers Companion, EVOBD2 and JP's observations of Companion Large.

## Decision

**Keep the 15-second setting.** Across 23 CarPlay-on sessions and 8 h 38 min
of powered WiFi observation, Companion recorded zero beacon-timeout disconnects.
The three WiFi losses all occurred within 11 seconds of power removal. Each
also ended an MQTT connection. The original field target of 4–5 hours over
at least three days has been met.

EVOBD2 delivery improved at the same time. Gaps of at least 20 seconds fell
from 5.64 to 0.47 per hour, a 92% reduction. The latest 13 sessions had none.
JP also saw no disconnects on Companion Large. We have no independent log
from that display.

**A benefit to other devices is plausible.** Earlier interruptions often
overlapped. Some EVOBD2 gaps began well before Companion disconnected, so
Companion reconnects cannot explain their onset. Fewer probes and retries
could still shorten a shared disruption. The logs cannot quantify that effect
or separate it from changes in the hotspot or CarPlay link.

## Field conditions and evidence

JP used wireless CarPlay on every trial drive, listening to Spotify or the
radio. He reported the same phone, car, dashboard modules and usual routes,
with no other known configuration change. The CarPlay adapter had been
unplugged for the earlier CarPlay-off comparison and later reconnected.
Its internal state and radio conditions were not measured.

- The [December 9 archive](car_testing/evidence/2026-12-09-OTA/) supplies
  boots 471–511, the CarPlay-on baseline from November 29 through the
  morning of December 8. These ran `v1.0-car`. Boots 512–516 were the
  CarPlay-off comparison and are excluded from the main rates.
- The [December 16 export](car_testing/evidence/2026-12-16-wifi/2026-12-09T071437-0500_544-1-current-1197319.log)
  contains the entire [December 13 export](car_testing/evidence/2026-12-13-wifi/)
  as a byte-for-byte prefix. The newer copy supplies boots 522–544 once,
  including the end of boot 531. The last session ends at the export.
- Boot 521 was the December 10 OTA restart. It changed the readback from
  6 to 15 seconds and marked `v1.2-test1` valid after about 70 seconds.
  It is excluded from the drive comparison.
- EVOBD2 records came from read-only InfluxDB queries using the sibling
  project's [exporter](../../evobd2_v2/tools/gom_export.py) and
  [v2.45 diagnostic definitions](../../evobd2_v2/doc/GOM_v245_plan.md).
  The EVOBD2 WiFi logging build was installed December 8. Most of the
  historical period therefore supports delivery comparisons only.

See the [field journal, F013 and F014](car_testing/field_journal.md) and
[trial plan, section 5.2](wifi_inactive_time_plan.md) for the earlier
interpretation and acceptance criteria.

## Companion results

| Measure                 | Nov 29–Dec 8 | Dec 11–13 | Dec 14–16 | Trial |
| ----------------------- | ------------ | --------- | --------- | ----- |
| Sessions                | 41           | 10        | 13        | 23    |
| WiFi hours              | 15.43        | 3.82      | 4.82      | 8.64  |
| Beacon-timeout episodes | 72           | 0         | 0         | 0     |
| Authentication expired  | 5            | 0         | 3         | 3     |
| Other first reasons     | 1            | 0         | 0         | 0     |
| WiFi losses             | 78           | 0         | 3         | 3     |
| WiFi losses per hour    | 5.05         | 0         | 0.62      | 0.35  |
| MQTT hours              | 15.38        | 3.81      | 4.81      | 8.62  |
| MQTT losses             | 72           | 0         | 3         | 3     |
| MQTT losses per hour    | 4.68         | 0         | 0.62      | 0.35  |
| MQTT down / checks      | 24/906       | 0/224     | 0/285     | 0/509 |

WiFi loss rates fell 93% and MQTT loss rates fell 93% using unrounded
counts and exposure times. The short beacon-timeout group targeted by the
change
(about 45 recoveries within four seconds in F013) disappeared along with
the longer beacon-timeout episodes.

The original journal gives 78 episodes in 955 minutes, or 4.9 per hour.
This report consistently starts at the first IP and stops at USB removal
or the last record. That yields 925.6 baseline minutes and 229.1 minutes
for boots 522–531. The earlier December 13 export ended about 34 seconds
before boot 531 lost USB power. All rates use unrounded durations.

### The three December 14 losses

| Boot | Local time   | RSSI    | Seconds before USB removal |
| ---- | ------------ | ------- | -------------------------- |
| 532  | 07:18:38.467 | -35 dBm | 3.98                       |
| 535  | 10:13:14.087 | -27 dBm | 10.71                      |
| 537  | 17:09:34.300 | -34 dBm | 5.97                       |

Each began with `auth_expired` (reason 2), followed within milliseconds by
`MQTT_LOST`. The last EVOBD2 record preceded each loss. The timing fits
parking or shutdown, although the log cannot establish when the car stopped
or why the hotspot ended the association. All three count under the original
power rule. Their full recovery times are unknown. Applying the same
30-second end-of-session exclusion to both periods leaves all 78 historical
episodes and zero trial episodes.

### Connection health and message delivery

All 23 trial sessions confirmed 15 seconds, `ps=none` and a registered
beacon handler. Sampled `bcn_timeouts` remained zero. A zero count cannot
reveal shorter beacon gaps or prove uninterrupted reception. No logger
drops appeared in the powered health samples.

Boots 523 and 532 took about 62 and 57 seconds respectively to obtain an
IP. Startup delays are separate from losses after connection. Three other
new boots showed failed attempts before obtaining an IP within nine seconds.

The latest 13 sessions recorded 502 locally accepted MQTT publishes while
powered. Acceptance does not establish broker receipt. Eight powered
snapshots had an inbound age over two minutes, peaking at 209.6 seconds
on December 14. In the first ten sessions two snapshots exceeded two
minutes, including a 203-second age on December 13. Updates resumed.
The log cannot distinguish quiet upstream publishers from delayed delivery.
No trial MQTT loss occurred independently of a WiFi loss. Minute snapshots
missed all three brief end-of-trip transitions, which the event log captured.

## EVOBD2 delivery and WiFi diagnostics

EVOBD2 sends data by ESP-NOW to a gateway about every five seconds.
The gateway forwards data through MQTT. A gap in InfluxDB can originate
at the board, gateway, hotspot, cellular link, broker or ingestion stage.
Only the board's WiFi counters directly describe its WiFi disconnects.
The gateway's MQTT session history was unavailable.

| Measure              | Nov 29–Dec 8 | Dec 11–13 | Dec 14–16 | Trial |
| -------------------- | ------------ | --------- | --------- | ----- |
| Observation hours    | 15.08        | 3.77      | 4.77      | 8.54  |
| Distinct timestamps  | 10,113       | 2,673     | 3,405     | 6,078 |
| Gaps at least 12 s   | 113          | 7         | 1         | 8     |
| Gaps at least 20 s   | 85           | 4         | 0         | 4     |
| Gaps at least 30 s   | 55           | 3         | 0         | 3     |
| Gaps >=20 s per hour | 5.64         | 1.06      | 0         | 0.47  |
| Longest gap, seconds | 196.1        | 36.0      | 16.0      | 36.0  |
| WiFi link reports    | Partial      | 95        | 122       | 217   |
| Reported WiFi drops  | Partial      | 3         | 0         | 3     |

The thresholds are cumulative. All four trial gaps of at least 20 seconds
occurred on December 11 during the first drive. The following 22 sessions
covered about 7 h 54 min without a reported WiFi drop. The link counter
is sampled roughly every 140 seconds. In these sessions the unobserved
tail after the last counter reached 137 seconds. A late drop can be missed.

During the latest 13 sessions all 122 link reports showed zero drops.
All 115 radio reports showed channel 6 and power-save code 1. All 244
ESP-NOW diagnostic reports showed zero recorded send or acknowledgement
errors. The 16-second gap at 16:15:39 on December 14 was bracketed by
zero WiFi drop counts at 16:15:39 and 16:18:02.

### New sessions by local date and Companion boot

Start is estimated from Companion uptime and a synchronized timestamp.
Minutes count powered time after the first IP. The last column measures
the longest interval between EVOBD2 records, rounded to whole seconds.

| Date   | Start | Boot | Minutes | WiFi / MQTT losses | EVOBD2 max gap |
| ------ | ----- | ---- | ------- | ------------------ | -------------- |
| Dec 14 | 06:58 | 532  | 19.5    | 1 / 1              | 7 s            |
| Dec 14 | 08:59 | 533  | 8.3     | 0 / 0              | 6 s            |
| Dec 14 | 09:14 | 534  | 8.3     | 0 / 0              | 6 s            |
| Dec 14 | 09:50 | 535  | 22.3    | 1 / 1              | 6 s            |
| Dec 14 | 16:02 | 536  | 23.1    | 0 / 0              | 16 s           |
| Dec 14 | 16:44 | 537  | 25.5    | 1 / 1              | 6 s            |
| Dec 15 | 06:53 | 538  | 42.6    | 0 / 0              | 6 s            |
| Dec 15 | 10:45 | 539  | 16.3    | 0 / 0              | 6 s            |
| Dec 15 | 11:14 | 540  | 8.1     | 0 / 0              | 6 s            |
| Dec 15 | 15:03 | 541  | 28.3    | 0 / 0              | 6 s            |
| Dec 15 | 16:15 | 542  | 33.7    | 0 / 0              | 6 s            |
| Dec 15 | 18:39 | 543  | 27.5    | 0 / 0              | 6 s            |
| Dec 16 | 07:01 | 544  | 25.6    | 0 / 0              | 6 s            |

### December 11 provides the clearest comparison

At 07:00:00 EVOBD2's drop count was zero. At 07:03:39 it was three,
with last reason 200 (beacon timeout). The counter preserves only the
last reason. Telemetry gaps of 15, 31, 16, 36 and 29 seconds began
between 07:00:05 and 07:02:18.

During the same interval Companion boot 522 stayed associated. At the
four minute checks from 07:00:12 through 07:03:12 its inbound MQTT count
rose from 7 to 9 to 11 to 13. The newest message was 1.4–2.6 seconds old
at every check. This demonstrates useful service while the other board
struggled. There is no record of the exact beacons each receiver missed.

## Could Companion improve the other modules?

### What changed

Commit `f2b9ed1` sets the station inactivity threshold from 6 to 15 seconds
and verifies it after connection. It also requests disabled modem sleep
before startup, covering late retries. Normal successful joins already
disabled sleep. See [WiFi tuning](../src/net/wifi_tuning.cpp),
[the threshold definition](../src/net/wifi_tuning.h) and
[the connection paths](../companion.ino).

The setting applies to Companion's station. It does not configure peer
timers or the iPhone. If beacons resume before the longer threshold,
Companion may avoid both the driver's probing and a subsequent reconnect.
That can remove bursts of scanning, reassociation, DHCP, TCP/TLS setup
and MQTT subscriptions precisely when other devices are trying to recover.
Shared airtime or hotspot processing could matter even if the average
traffic volume is low. No packet capture measures that load here.

### Independent Codex timing review

A second Codex reviewer examined the old drives independently. The main
analysis reproduced the overlap counts. We selected EVOBD2 gaps of at
least 35 and under 120 seconds wholly inside the historical powered
post-IP windows. This isolates long interruptions while leaving out the
most ambiguous multi-minute silences. The full delivery table above
includes those longer gaps.

| Companion episode times used | EVOBD2 gaps containing an onset |
| ---------------------------- | ------------------------------- |
| Actual timestamps            | 22 of 39                        |
| Shifted 120 seconds earlier  | 3 of 39                         |
| Shifted 120 seconds later    | 6 of 39                         |

The same-session shifts are a timing check. They can move events outside
the observation window, and clustered events are dependent. These counts
cannot establish cause or a statistical significance level.

Of the 22 overlapping gaps, 17 had no Companion episode onset in the
60 seconds before the gap. In eight of those 17, more than ten seconds
passed between the last EVOBD2 record and the first Companion disconnect
inside the gap. At the usual five-second cadence an expected update was
already missing before that reconnect could begin. An InfluxDB timestamp
does not locate the exact start of a radio outage.

**The evidence supports a shared disturbance and leaves amplification
open.** Companion recovery traffic could extend an interruption already
underway. It cannot account for the onset of every gap. The earlier
F014 conclusion ruled out a cross-device benefit too strongly. Assigning
most of the improvement to Companion would also exceed the evidence.

### Other explanations and limits

- All 23 trial sessions used channel 6. In the baseline, 36 sessions
  started on channel 6 and had 64 losses in 13.90 hours. The other five
  started on channel 4 and had 14 losses. Channel 6 alone cannot explain
  the change.
- F013 recorded just one powered episode over five CarPlay-off sessions.
  CarPlay was subsequently reconnected. Hotspot scheduling, adapter state
  and local interference could all vary despite similar routes and usage.
- EVOBD2's two December 8 CarPlay-on drives with WiFi logging recorded two
  drops in about 35 minutes. That short sample is a weak baseline for
  actual drops. The longer historical comparison measures delivery and
  spans different EVOBD2 builds.
- Companion Large remains an eyewitness observation. The two measured
  devices share operating conditions, so neither supplies an independent
  experimental control for a network-wide effect.

## Counting rules and follow-up

1. Count the first `WIFI_DISCONNECT` after `WIFI_GOT_IP` as one episode.
   Wait for the next IP before counting another. Exclude startup failures
   and losses after USB removal. Keep outage time in the denominator.
   Count `MQTT_LOST` separately from the first `MQTT_CONNECTED`.
2. Use the exporter's board fields, excluding Companion motion. Collapse
   identical InfluxDB timestamps. Match each boot from five seconds before
   estimated startup through five seconds after power removal. For boot 544
   allow 65 seconds past the export to include the EVOBD2 tail ending at
   07:28:01. Sum first-to-last record durations within sessions. Never
   count time between drives.
3. Decode WiFi link and radio records by firmware era. Use each session's
   maximum cumulative drop count once. Compare the gap thresholds using
   unrounded timestamps. A silent period alone cannot prove WiFi loss.

For normal use, retain 15 seconds. If identifying a cross-device effect
becomes important, compare matched drives at **15, then 6, then 15
seconds** using the same Companion code with only the threshold changed.
Verify readback after every switch because the value persists. Keep the
other firmware, phone placement and CarPlay use fixed. Repeat comparable
routes and times, recording the channel and any adapter power cycles.

The strongest evidence for a shared benefit would be repeatable increases
in EVOBD2 drops and delivery gaps at 6 seconds followed by recovery at 15.
Compare time to recovery as well as incident counts. Gateway MQTT session
logs and Companion Large logs would help distinguish a local radio event
from a downstream delivery problem. This experiment remains optional.
