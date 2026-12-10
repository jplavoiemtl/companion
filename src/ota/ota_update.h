#pragma once
#include <stdint.h>

// WiFi firmware update from the iPhone (docs/wifi_ota_plan.md).
//
// A WebServer on port 80 serves a status page at "/", ElegantOTA 3.1.7's page at "/update", and
// companion's own "/ota/start" and "/ota/upload" (ElegantOTA's versions of those two routes are
// registered after ours and never run). Listens only on USB power with WiFi up and no log
// download running. Main task only, except the safety timer callback (esp_restart() only).

// Firmware version shown in the boot log, the SD log and the status page (plan 3.13).
#ifndef OTA_TEST_CRASH
#define OTA_TEST_CRASH 0   // Plan test 16 build only: -DOTA_TEST_CRASH=1
#endif
#ifndef OTA_TEST_HANG
#define OTA_TEST_HANG 0    // Plan test 18 build only: -DOTA_TEST_HANG=1
#endif
#if OTA_TEST_CRASH
#define FW_VERSION "v1.1-TEST16-crash"
#elif OTA_TEST_HANG
#define FW_VERSION "v1.1-TEST18-hang"
#else
#define FW_VERSION "v1.2-test1"  // WiFi inactive time trial (docs/wifi_inactive_time_plan.md). Bump with each release.
#endif
// Version plus build date and time. Use it only in companion.ino, which passes it to the OTA module:
// one translation unit, so the boot line, the SD log and the status page always agree (review #10).
#define FW_BUILD FW_VERSION " " __DATE__ " " __TIME__

struct OtaConfig {
  const char* username;  // Never printed or logged
  const char* password;
  bool carBuild;
  const char* build;     // "<FW_VERSION> <date> <time>", from companion.ino only (one source)
};

// After setup(), once: registers the routes and creates the safety timer.
void otaInit(const OtaConfig& config);
// Every loop() turn, after LVGL and updateCalibration(). Never from runBackgroundTick().
void otaLoop();

// Armed, Receiving or Restarting: everything that could compete with the update stands down.
bool otaActive();
// Listener open with a confirmed bind, serviced, and the update page reachable: the address to
// show next to the battery voltage, or nullptr when the IP must be hidden.
const char* otaVisibleIp();

// Log download entry, on the main task, after its own refusal checks and before it wakes its
// HTTP worker: closes the OTA listener and its client. Returns false while otaActive().
bool otaReleasePort80();
// Sleep and shutdown: close the listener and keep it closed. Safe before otaInit().
void otaPowerDown();
