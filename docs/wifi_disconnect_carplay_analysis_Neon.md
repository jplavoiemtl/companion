# Companion WiFi Disconnect Analysis (Wireless CarPlay ON vs. OFF) — Neon

**Author:** Neon (Gemini 4 Neon)  
**Date:** 2026-12-09  
**Evidence:** `docs/car_testing/evidence/2026-12-09-OTA/`

- `2026-11-29T115508-0500_519-2-archive-00000012-2096615.log` (generation 12, 2,096,615 bytes)
- `2026-12-09T071437-0500_519-1-current-150407.log` (generation 13, 150,407 bytes)

**Related issue:** `I002` ("Hotspot link loses beacons") in `docs/car_testing/field_journal.md`

---

## 1. Executive Summary

Analysis of 11 days of car logs (50 boots total: 40 driving sessions in Boots 472–516 plus 10 stationary/flash sessions) confirms JP's field observation that powering OFF the wireless CarPlay module sharply reduces mid-drive WiFi disconnects on the companion board:

- **Sharp transition between Boot 511 and Boot 512 (Dec 8, 11:30 → 12:16):** Across the 35 drives from Nov 29 through Dec 8 11:30, the board averaged **5.00 mid-drive WiFi outages/hour** (73 outages in 14.60 hr) and only **6% of drives (2/35)** were disconnect-free — never two in a row. Starting at Boot 512, JP had **4 consecutive clean drives** (~89 min uninterrupted) and only **1 brief 3.7 s outage across 5 drives** (1.80 hr, **0.55 outages/hour**, **80% clean drives**).
- **Measured improvement:** ~**9× fewer mid-drive outages/hour** (`5.00/hr → 0.55/hr`) and ~**20× less WiFi downtime/hour** (`41.5 s/hr → 2.0 s/hr`).
- **Dominant failure signature:** 96% of pre-cutoff mid-drive outages (`70/73`) started with `reason=200 (beacon_timeout)` while signal strength was strong (median **`-25 dBm`**), and 100% of recoveries re-associated on the **exact same channel**. Most recoveries (`71%`) completed in **≤ 3.0 s** (median `2.54 s`, `1× no_ap_found`).
- **Root-cause assessment:** Because both companion and EVOBD2 improved simultaneously when wireless CarPlay was turned off, the primary driver is on the **iPhone / wireless CarPlay side** (shared WiFi radio time-slicing and/or RF contention stalling 2.4 GHz Personal Hotspot beacons past ESP32's default 6-second timeout), not a fault in companion's WiFi stack.

---

## 2. Scope and Methodology

- **Sessions covered:** Boots 470–519 (`2026-11-29` through `2026-12-09`).
  - **40 driving sessions** (Boots 472–516, filtered to boots with at least one `MOTION moving=1` event and duration ≥ 1 min).
  - **10 non-driving / flash sessions excluded from drive rates:** Boots 470 (rotation tail, 2.7 min), 471, 476, 477, 480, 483, 490 (stationary sessions with `moving=0`), and Boots 517–519 (USB flash, first car OTA, and log download on Dec 9).
- **Mid-drive vs. post-shutdown separation:** Only outages occurring **after initial `WIFI_GOT_IP` and while `POWER_USB present=1`** are counted as mid-drive outages. Disconnects after `POWER_USB present=0` (when JP parks and walks away with the iPhone before auto-shutdown) are tracked separately and excluded from drive metrics.
- **Outage definition:** One contiguous loss from the first `WIFI_DISCONNECT` after `WIFI_GOT_IP` until the next `WIFI_GOT_IP` (so multi-event reconnect sequences like `beacon_timeout → no_ap_found → sta_leaving` count as 1 outage while raw `WIFI_DISCONNECT` and `wifi_suppressed` counts are also reported).

---

## 3. Measured Results

### 3.1 Before vs. After CarPlay OFF

| Metric                                  | Before (Boots 472–511, Nov 29 – Dec 8 11:30) | After (Boots 512–516, Dec 8 12:16 – Dec 9) | Dec 9 only (Boots 513–516) |
| --------------------------------------- | -------------------------------------------: | -----------------------------------------: | -------------------------: |
| Driving sessions                        |                                           35 |                                          5 |                          4 |
| Clean drives (0 mid-drive outages)      |                                       2 (6%) |                                    4 (80%) |                    3 (75%) |
| USB-on driving time                     |                           14.60 hr (876.2 m) |                          1.80 hr (108.2 m) |           1.45 hr (87.3 m) |
| Mid-drive WiFi outages                  |                                           73 |                                          1 |                          1 |
| Outages per driving hour                |                                  **5.00/hr** |                                **0.55/hr** |                **0.69/hr** |
| Outages per drive                       |                                         2.09 |                                       0.20 |                       0.25 |
| Total mid-drive WiFi downtime           |                                      605.8 s |                                      3.7 s |                      3.7 s |
| WiFi downtime per driving hour          |                                **41.5 s/hr** |                               **2.0 s/hr** |               **2.5 s/hr** |
| Raw mid-drive `WIFI_DISCONNECT` events  |                            294 (+ 186 supp.) |                              3 (+ 0 supp.) |              3 (+ 0 supp.) |
| Mid-drive `MQTT_LOST` events            |                                 67 (4.59/hr) |                                1 (0.55/hr) |                1 (0.69/hr) |

### 3.2 Daily Breakdown (All 40 Driving Sessions)

| Date       | Drives | Clean | USB-on min | Outages | Out/hr | Downtime (s) | Raw Disc | `MQTT_LOST` | First-Event Reasons                                              |
| ---------- | -----: | ----: | ---------: | ------: | -----: | -----------: | -------: | ----------: | ---------------------------------------------------------------- |
| 2026-11-29 |      1 |     0 |       54.1 |       4 |   4.44 |         27.8 |       15 |           4 | `200:beacon_timeout` ×4                                          |
| 2026-11-30 |      6 |     0 |      174.8 |       7 |   2.40 |         77.1 |       31 |           5 | `200:beacon_timeout` ×5, `2:auth_expired` ×1, `8:assoc_leave` ×1 |
| 2026-12-01 |      6 |     0 |      146.8 |      13 |   5.31 |         60.4 |       42 |          13 | `200:beacon_timeout` ×13                                         |
| 2026-12-02 |      3 |     0 |       73.5 |       5 |   4.08 |         37.1 |       19 |           5 | `200:beacon_timeout` ×5                                          |
| 2026-12-03 |      6 |     1 |      123.2 |      10 |   4.87 |        107.0 |       45 |          10 | `200:beacon_timeout` ×10                                         |
| 2026-12-04 |      3 |     0 |       73.0 |       4 |   3.29 |         25.1 |       13 |           5 | `200:beacon_timeout` ×4                                          |
| 2026-12-05 |      1 |     0 |       21.3 |       5 |  14.07 |         27.3 |       17 |           4 | `200:beacon_timeout` ×5                                          |
| 2026-12-06 |      1 |     1 |       22.6 |       0 |   0.00 |          0.0 |        0 |           0 | —                                                                |
| 2026-12-07 |      4 |     0 |       98.7 |      13 |   7.90 |        145.8 |       63 |          10 | `200:beacon_timeout` ×13                                         |
| 2026-12-08 |      5 |     1 |      109.2 |      12 |   6.60 |         98.2 |       49 |          11 | `200:beacon_timeout` ×11, `2:auth_expired` ×1                    |
| 2026-12-09 |      4 |     3 |       87.3 |       1 |   0.69 |          3.7 |        3 |           1 | `200:beacon_timeout` ×1                                          |

### 3.3 Drive-by-Drive Detail Around the Transition (Dec 7 – Dec 9)

| Boot | Date & Time        | USB-on min | Mid-drive Outages | Downtime | `wifi_suppressed` | Channel(s) | Notes                                                               |
| ---: | ------------------ | ---------: | ----------------: | -------: | ----------------: | ---------- | ------------------------------------------------------------------- |
|  504 | Dec 7 09:47–10:15  |       27.5 |                 2 |   17.3 s |                 2 | 6          | 2× `beacon_timeout` (34 s apart)                                    |
|  505 | Dec 7 17:34–17:57  |       22.9 |                 7 |   44.0 s |                10 | 4          | Burst of 7× `beacon_timeout` in 3.3 min (`17:36:03`–`17:39:19`)     |
|  506 | Dec 7 18:41–19:10  |       29.5 |                 3 |   47.2 s |                20 | 4          | 3× `beacon_timeout` (18.3 s, 3.6 s, 25.3 s)                         |
|  507 | Dec 7 19:22–19:41  |       18.9 |                 1 |   37.3 s |                20 | 6          | 1× `beacon_timeout` (37.3 s stall)                                  |
|  508 | Dec 8 06:54–07:36  |       42.1 |                 2 |   30.0 s |                12 | 6          | 2× `beacon_timeout` (3.5 s, 26.5 s); +1 post-USB disconnect         |
|  509 | Dec 8 10:16–10:27  |       10.6 |                 1 |   28.8 s |                15 | 6          | 1× `auth_expired` (only 1 `moving=1` event; median RSSI `-38 dBm`)  |
|  510 | Dec 8 10:43–10:53  |       10.5 |                 3 |   20.6 s |                 6 | 4          | Burst of 3× `beacon_timeout` in 45 s (`10:48:11`–`10:48:56`)        |
|  511 | Dec 8 11:05–11:30  |       25.0 |                 6 |   18.7 s |                 0 | 6          | Burst of 5× `beacon_timeout` in 1m 42s + 1 more; +1 post-USB drop   |
|  512 | Dec 8 12:16–12:37  |       20.9 |             **0** |    0.0 s |                 0 | 4          | First drive after CarPlay OFF — completely clean                    |
|  513 | Dec 9 06:51–07:19  |       27.2 |             **0** |    0.0 s |                 0 | 6          | Clean drive (spans log rotation gen 12 → 13)                        |
|  514 | Dec 9 09:49–10:12  |       22.7 |             **0** |    0.0 s |                 0 | 4          | Clean drive                                                         |
|  515 | Dec 9 10:35–10:53  |       18.1 |             **0** |    0.0 s |                 0 | 6          | Clean drive                                                         |
|  516 | Dec 9 12:08–12:27  |       19.2 |             **1** |    3.7 s |                 0 | 4 (6 post) | 1× `beacon_timeout` at `12:11:49`, RSSI `-21 dBm`, MQTT back 8.5 s  |

*Note on Boot 516:* A second disconnect at `12:27:55` occurred 37 s after `POWER_USB present=0` with RSSI dropping from `-26` to `-66` and `-88 dBm` right before shutdown — normal walk-away behavior, not a mid-drive drop.

### 3.4 Disconnect Signature and Recovery Timing (Measured)

Across all mid-drive `beacon_timeout` recoveries in Boots 472–516 (`n = 72` re-associations, `n = 71` IP recoveries):

- **Signal strength at drop (Boots 472–511, `n = 70`):** Median **`-25 dBm`** (10th–90th percentile `-28` to `-23 dBm`; full range `-34` to `-21 dBm`). These are **not** weak-signal drops.
- **Channel stability:** **100% same-channel recovery** (`6 → 6`: 56 cases, `4 → 4`: 16 cases; zero channel switches during a mid-drive outage). Overall outage rate was high on both channels (channel 4: `6.15/hr`; channel 6: `4.22/hr`), and Boots 512–515 were clean on both channel 4 and channel 6.
- **Bimodal recovery time:**
  - **Short drops (`71%`, 51/72):** Re-associated in **≤ 3.0 s** (25th percentile `2,510 ms`, median `2,536 ms`), typically logging `1× reason=201 (no_ap_found)` during the ~2.4 s reconnect scan (`56/72` cases) and regaining the same IP at median **`3.57 s`**.
  - **Long stalls (`24%`, 17/72):** Took **> 10 s** to re-associate (90th percentile `12.6 s`, max `54.1 s`), with `2–7` `no_ap_found` events and `wifi_suppressed` up to `26`.
- **Clustering:** With CarPlay ON, drops often arrived in rapid clusters 20–35 s apart (e.g., Boot 505: 7 drops in 3.3 min; Boot 511: 5 drops in 1.7 min).

---

## 4. Root-Cause Assessment

### What is established by the evidence

1. **Companion's WiFi sleep is not the cause:** `WiFi.setSleep(false)` is already enabled in `companion.ino` (line 853).
2. **ESP32-S3's beacon timeout is at the 6-second default:** Companion does not call `esp_wifi_set_inactive_time()`, so ESP-IDF uses the default **6 seconds** for STA (`esp_wifi.h` in core 3.3.11: *"If the station does not receive a beacon frame from the connected SoftAP during the inactive time, disconnect from SoftAP. Default 6s."*).
3. **Both companion and EVOBD2 improved together when wireless CarPlay was powered OFF:** Two independent ESP32 clients improving at the same time rules out a companion-specific firmware or hardware defect and points directly to the **iPhone Personal Hotspot / wireless CarPlay RF environment**.

### Likely mechanism (inferred, consistent with all measurements)

1. **Single-radio sharing on the iPhone (primary suspect):** Wireless CarPlay maintains a continuous, low-latency WiFi link (typically 5 GHz, with Bluetooth/P2P control) to the CarPlay adapter **on the same iPhone WiFi chip** that hosts 2.4 GHz Personal Hotspot. Serving both links simultaneously requires radio time-slicing / band switching and shared host-driver scheduling. During CarPlay video/audio bursts, UI redraws, or P2P re-syncs, the iPhone can pause 2.4 GHz hotspot beacons for several seconds (or stall longer during heavy contention).
2. **Threshold interaction with ESP32's 6 s timeout:** Because 71% of mid-drive drops re-associate right after a single ~2.4 s scan (`2.54 s` median), most iPhone beacon pauses appear to be roughly **6–9 seconds** — just long enough to trip ESP32's 6-second `beacon_timeout` and trigger a full disconnect → scan → re-associate → DHCP → MQTT TLS reconnect cycle.
3. **Direct cabin RF interference / desense (secondary suspect):** If the wireless CarPlay dongle also transmits on 2.4 GHz or sits physically close to the iPhone or companion board, co-channel interference or receiver desense can compound missed beacons.

---

## 5. Possible Fixes (Keeping CarPlay ON)

### Option 1 — Firmware mitigation on companion: Raise ESP32 STA beacon timeout (and MQTT keepalive)

- **Mechanism:** Call `esp_wifi_set_inactive_time(WIFI_IF_STA, 15)` (or `20`) once WiFi is started, and raise PubSubClient's keepalive from its 15 s default (currently not overridden in `companion.ino` or `src/net/`) to `30 s` so MQTT does not time out during a 10–14 s radio pause.
- **Expected impact:** Because **71% of drops** recovered in ≤ 3 s (pointing to ~6–9 s beacon pauses), raising the STA inactive timeout from 6 s to 15–20 s should allow companion to **ride through most short pauses without dropping WiFi or tearing down the MQTT/TLS session**.
- **Limits:**
  - Will **not** prevent the ~24% of longer hotspot stalls (`> 10–54 s`), nor prevent packet latency/loss while the iPhone radio is actually stalled.
  - Trade-off: When JP walks away from the car with the iPhone, WiFi will take 15–20 s instead of 6 s to detect loss (harmless during normal use because shutdown is driven by `POWER_USB present=0`, not WiFi loss).
- **Portability:** Easy to A/B test on companion via WiFi OTA, and the same `esp_wifi_set_inactive_time(WIFI_IF_STA, ...)` call can be applied to EVOBD2 if it proves effective.

### Option 2 — Wireless CarPlay dongle and phone settings (no firmware change)

- **Dongle configuration page:** Many aftermarket wireless CarPlay adapters expose a local web settings page when connected. If available:
  - Force **5 GHz only** on a fixed channel (e.g., 36 or 149) and disable any 2.4 GHz AP/channel-hopping mode.
  - Reduce frame rate or video quality slightly if configurable, lowering iPhone WiFi radio duty cycle.
- **Physical separation:** Keep the CarPlay adapter, iPhone, and companion board separated by at least 15–30 cm where practical to reduce near-field receiver desense.
- **iPhone Personal Hotspot setting:** Keep **Maximize Compatibility ON** — ESP32-S3 is 2.4 GHz only, and turning it off prevents the board from seeing the hotspot.

### Option 3 — Architectural fixes (eliminate the root cause completely)

- **Wired CarPlay (USB cable to head unit):** Keeps full CarPlay while completely removing the CarPlay WiFi link from the iPhone's radio, freeing Personal Hotspot for companion, EVOBD2, and any other in-car ESP32s (and charging the phone at the same time). Trade-off: loses wireless convenience.
- **Dedicated in-car 2.4 GHz AP / LTE hotspot:** Keeps wireless CarPlay ON while moving all car ESP32 modules onto a dedicated 2.4 GHz hotspot that never shares a radio with CarPlay. Trade-off: extra hardware and SIM/plan cost.

---

## 6. Recommended Next Steps

1. **Keep `v1.1-car` clean as the baseline** (commit and tag once JP confirms `app1` is `valid`).
2. **Check the wireless CarPlay dongle settings** (Option 2 — zero code risk, verify 5 GHz-only mode and physical spacing).
3. **If JP wants to keep wireless CarPlay ON on the iPhone hotspot:** run a small, reversible OTA experiment testing `esp_wifi_set_inactive_time(WIFI_IF_STA, 15)` (plus MQTT keepalive 30 s) across 4–5 drives with CarPlay ON and compare the measured outage rate against the `5.00/hr` baseline in Section 3.
