#include "ota_verify.h"
#include <Arduino.h>
#include <Preferences.h>
#include <esp_ota_ops.h>
#include <esp_timer.h>
#include <string.h>
#include "HWCDC.h"
#include "../diagnostics/diagnostics_network.h"
#include "../diagnostics/sd_diagnostics.h"
extern HWCDC USBSerial;

// The core declares this weak hook in a C file (esp32-hal-misc.c) with no header. Without
// extern "C" a C++ definition gets a mangled name, links silently and never overrides the
// weak one: initArduino() would then mark every new image valid at once (plan 3.11, v5 A).
extern "C" bool verifyRollbackLater() { return true; }

namespace {
constexpr uint32_t HEALTH_WINDOW_MS = 60000;            // Loop time after setup() (3.11)
constexpr uint64_t GUARD_US = 90ULL * 1000 * 1000;      // A freeze restarts within 90 s
constexpr uint32_t GUARD_CAP_MS = 15UL * 60 * 1000;     // Absolute cap from boot
constexpr uint32_t KICK_EVERY_MS = 1000;
constexpr uint32_t MARK_RETRY_MS = 10000;
const char* NVS_NAMESPACE = "ota";
const char* NVS_EXPECT = "expect";

bool pending = false;
bool unhealthy = false;
bool factory = false;
bool rolledBackNow = false;
bool pmicHealthy = false, displayHealthy = false, imuHealthy = false;
bool setupDone = false;
uint32_t setupDoneMs = 0, lastKickMs = 0, lastMarkTryMs = 0;
bool markTried = false;
bool guardChecked = false;
char runningSlot[8] = "unknown";
char lastInvalid[8] = "";
esp_timer_handle_t guard = nullptr;

// Only esp_restart(): no serial, no logger, no LVGL, no I2C (same rule as the OTA safety timer).
void guardExpired(void*) { esp_restart(); }

void copyLabel(char* out, size_t size, const esp_partition_t* partition) {
  if (!partition) return;
  strncpy(out, partition->label, size - 1);
  out[size - 1] = 0;
}

void stopGuard() {
  if (!guard) return;
  esp_timer_stop(guard);
  esp_timer_delete(guard);
  guard = nullptr;
}

// Never past the absolute cap from boot (#6). 0 once the cap is reached.
uint64_t guardTimeoutUs(uint32_t nowMs) {
  if (nowMs >= GUARD_CAP_MS) return 0;
  const uint64_t remainingUs = uint64_t(GUARD_CAP_MS - nowMs) * 1000;
  return remainingUs < GUARD_US ? remainingUs : GUARD_US;
}

void clearExpected(const char* why) {
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, false)) return;
  if (prefs.isKey(NVS_EXPECT) && !prefs.remove(NVS_EXPECT)) {
    USBSerial.printf("[OTA] NVS: expected slot not cleared (%s)\n", why);
    diagnet::event("OTA_VERIFY", "state=nvs_error op=clear");
  }
  prefs.end();
}
}  // namespace

void otaVerifyArmGuard() {
  if (guardChecked) return;
  guardChecked = true;
  const esp_partition_t* running = esp_ota_get_running_partition();
  copyLabel(runningSlot, sizeof(runningSlot), running);
  factory = running && running->subtype == ESP_PARTITION_SUBTYPE_APP_FACTORY;

  esp_ota_img_states_t state = ESP_OTA_IMG_UNDEFINED;
  if (running && esp_ota_get_state_partition(running, &state) == ESP_OK) {
    pending = state == ESP_OTA_IMG_PENDING_VERIFY;
  }
  if (!pending) return;
  const esp_timer_create_args_t args = { .callback = &guardExpired, .arg = nullptr,
                                         .dispatch_method = ESP_TIMER_TASK,
                                         .name = "ota_verify_guard", .skip_unhandled_events = true };
  const uint64_t timeoutUs = guardTimeoutUs(millis());
  if (esp_timer_create(&args, &guard) != ESP_OK || !timeoutUs ||
      esp_timer_start_once(guard, timeoutUs) != ESP_OK) {
    if (guard) { esp_timer_delete(guard); guard = nullptr; }
    // Logged by otaVerifyEarly() (guard=0); the 60 s health check still confirms or restarts.
  }
}

void otaVerifyEarly() {
  otaVerifyArmGuard();  // No-op when setup() already called it

  // Validates the whole image (over 100 ms) and keeps answering until the next update or USB
  // flash, so it is read once here and reported as history (v5 I).
  copyLabel(lastInvalid, sizeof(lastInvalid), esp_ota_get_last_invalid_partition());

  // A rollback is new only on the first boot after an update that did not come up: the commit
  // recorded the slot it expected (esp_ota_get_boot_partition() skips the aborted entry).
  // The pending image keeps the key until it is confirmed, so a failure later in its first boot
  // is still reported by the image that boots instead (code review #1).
  Preferences prefs;
  if (prefs.begin(NVS_NAMESPACE, false)) {
    if (prefs.isKey(NVS_EXPECT)) {
      char expected[8] = "";
      const size_t len = prefs.getString(NVS_EXPECT, expected, sizeof(expected));
      const bool match = len > 0 && strcmp(expected, runningSlot) == 0;
      if (len == 0) {
        USBSerial.println("[OTA] NVS: expected slot unreadable, cleared");
        diagnet::event("OTA_VERIFY", "state=nvs_error op=read");
      }
      if (!(pending && match)) {
        // Mismatch: a rollback, but only if the bootloader recorded an invalid image. A USB flash
        // rewrites otadata (no invalid entry), so a stale key is not reported as a rollback.
        rolledBackNow = len > 0 && !match && lastInvalid[0];
        if (!prefs.remove(NVS_EXPECT)) {
          USBSerial.println("[OTA] NVS: expected slot not cleared");
          diagnet::event("OTA_VERIFY", "state=nvs_error op=clear");
        }
      }
    }
    prefs.end();
  }

  USBSerial.printf("[OTA] verify state=%s slot=%s last_invalid=%s rolled_back_now=%u guard=%u\n",
                   otaVerifyStateName(), runningSlot, lastInvalid[0] ? lastInvalid : "none",
                   rolledBackNow, guard != nullptr);
  diagnet::event("OTA_VERIFY", "state=%s slot=%s last_invalid=%s guard=%u", otaVerifyStateName(),
                 runningSlot, lastInvalid[0] ? lastInvalid : "none", guard != nullptr);
  if (rolledBackNow) {
    diagnet::event("OTA_VERIFY", "state=rolled_back slot=%s from=%s", runningSlot,
                   lastInvalid[0] ? lastInvalid : "unknown");
  }
}

void otaVerifyKick() {
  if (!guard) return;
  const uint32_t now = millis();
  if (now - lastKickMs < KICK_EVERY_MS) return;
  lastKickMs = now;
  // Clamped to the cap; at the cap, stop pushing it back: the guard fires and the bootloader rolls back.
  const uint64_t timeoutUs = guardTimeoutUs(now);
  if (!timeoutUs) return;
  if (esp_timer_restart(guard, timeoutUs) != ESP_OK) {
    USBSerial.println("[OTA] WARNING: recovery guard renewal failed");
  }
}

void otaVerifySetHealth(bool pmicOk, bool displayOk, bool imuOk) {
  pmicHealthy = pmicOk; displayHealthy = displayOk; imuHealthy = imuOk;
}

void otaVerifySetupComplete() {
  setupDone = true;
  setupDoneMs = millis();
}

void otaVerifyLoop() {
  if (!pending || !setupDone) return;
  const uint32_t now = millis();
  if (now - setupDoneMs < HEALTH_WINDOW_MS) return;
  if (markTried && now - lastMarkTryMs < MARK_RETRY_MS) return;

  if (!pmicHealthy || !displayHealthy || !imuHealthy) {
    unhealthy = true;
    USBSerial.printf("[OTA] verify state=unhealthy pmic=%u display=%u imu=%u: restarting to the previous firmware\n",
                     pmicHealthy, displayHealthy, imuHealthy);
    diagnet::event("OTA_VERIFY", "state=unhealthy pmic=%u display=%u imu=%u", pmicHealthy,
                   displayHealthy, imuHealthy);
    diagnosticsClose(false);
    USBSerial.flush();
    esp_restart();  // Still pending: the bootloader marks it aborted and boots the previous one.
  }

  markTried = true;
  lastMarkTryMs = now;
  const esp_err_t result = esp_ota_mark_app_valid_cancel_rollback();
  if (result == ESP_OK) {
    pending = false;
    stopGuard();
    clearExpected("confirmed");
    USBSerial.printf("[OTA] verify state=valid slot=%s\n", runningSlot);
    diagnet::event("OTA_VERIFY", "state=valid slot=%s", runningSlot);
  } else {
    // Retried every 10 s; the recovery guard's cap still applies.
    USBSerial.printf("[OTA] verify mark failed err=0x%x\n", unsigned(result));
    diagnet::event("OTA_VERIFY", "state=mark_failed err=0x%x", unsigned(result));
  }
}

bool otaVerifyPending() { return pending; }
const char* otaVerifyStateName() {
  if (unhealthy) return "unhealthy";
  if (pending) return "pending";
  if (factory) return "factory";
  return "valid";
}
const char* otaVerifyRunningSlot() { return runningSlot; }
const char* otaVerifyLastInvalidSlot() { return lastInvalid; }
bool otaVerifyRolledBackThisBoot() { return rolledBackNow; }

bool otaVerifyRecordExpectedSlot(const char* slot) {
  Preferences prefs;
  bool ok = slot && prefs.begin(NVS_NAMESPACE, false);
  if (ok) {
    ok = prefs.putString(NVS_EXPECT, slot) > 0;
    prefs.end();
  }
  if (!ok) {
    // The update itself is fine; only a rollback of it would go unreported as "this boot".
    USBSerial.println("[OTA] NVS: expected slot not recorded");
    diagnet::event("OTA_VERIFY", "state=nvs_error op=record");
  }
  return ok;
}
