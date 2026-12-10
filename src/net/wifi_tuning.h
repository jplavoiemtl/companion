#pragma once
// WiFi station inactive time (beacon timeout). Plan: docs/wifi_inactive_time_plan.md.
#include <stdint.h>

// Seconds without a beacon before the station probes the AP (5 probes, 2.5 s) and then drops the
// link. IDF default 6. Control build: -DWIFI_STA_INACTIVE_S=6. Always set explicitly: IDF 5.5
// stores the value in WiFi NVS ("sta.ina_time") and reloads it at boot (plan 3.1).
#ifndef WIFI_STA_INACTIVE_S
#define WIFI_STA_INACTIVE_S 15
#endif
static_assert(WIFI_STA_INACTIVE_S >= 3 && WIFI_STA_INACTIVE_S <= 60,
              "WIFI_STA_INACTIVE_S: the driver needs at least 3 s; above 60 s is not a tested value");

// Main task, right after each WiFi.begin(): set the value if it differs, read it back, log
// WIFI_INACTIVE. Also registers the beacon-timeout counter the first time WiFi is started.
void wifiTuningApply(const char* source);
// WiFi event callback (GOT_IP): sets a flag only, no driver call.
void wifiTuningNoteGotIp();
// Main task (netMainTick): consumes the flag while associated, reapplies on a mismatch, retries
// the beacon counter registration if missing, logs WIFI_LINK_CHECK (value, power save, counter).
void wifiTuningTick();
// WIFI_EVENT_STA_BEACON_TIMEOUT count since boot (inactive time reached, before the probes).
uint32_t wifiTuningBeaconTimeouts();
