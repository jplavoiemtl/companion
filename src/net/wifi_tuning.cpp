#include "wifi_tuning.h"
#include "../diagnostics/diagnostics_network.h"
#include "HWCDC.h"
#include <WiFi.h>
#include <esp_event.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <atomic>

extern HWCDC USBSerial;

namespace {
constexpr uint16_t TARGET_S = WIFI_STA_INACTIVE_S;

std::atomic<uint32_t> beaconTimeouts{0};
std::atomic<bool> gotIpPending{false};
bool handlerRegistered = false;  // Main task only
esp_event_handler_instance_t handlerInstance = nullptr;

// Default event loop task: count only. No logging, driver call or allocation (plan 3.3).
void onBeaconTimeout(void*, esp_event_base_t, int32_t, void*) {
  beaconTimeouts.fetch_add(1, std::memory_order_relaxed);
}

const char* psName(wifi_ps_type_t ps) {
  switch (ps) {
    case WIFI_PS_NONE: return "none";
    case WIFI_PS_MIN_MODEM: return "min_modem";
    case WIFI_PS_MAX_MODEM: return "max_modem";
    default: return "other";
  }
}

// The default event loop exists only once WiFi has started (Network.begin()), so register here
// rather than next to diagnet::init(). Retried on the next apply if it failed.
void registerBeaconHandler() {
  if (handlerRegistered) return;
  const esp_err_t err = esp_event_handler_instance_register(
      WIFI_EVENT, WIFI_EVENT_STA_BEACON_TIMEOUT, &onBeaconTimeout, nullptr, &handlerInstance);
  handlerRegistered = err == ESP_OK;
  diagnet::event("WIFI_BCN_EVENT", "result=%s", err == ESP_OK ? "ok" : esp_err_to_name(err));
}
}  // namespace

void wifiTuningApply(const char* source) {
  const int64_t startUs = esp_timer_get_time();
  uint16_t before = 0, readback = 0;
  bool beforeKnown = false, readbackKnown = false;
  const char* step = "get";
  esp_err_t result = esp_wifi_get_inactive_time(WIFI_IF_STA, &before);
  if (result == ESP_OK) {
    beforeKnown = true;
    // Write only when different: the driver saves the value to flash (plan 3.1).
    if (before != TARGET_S) {
      step = "set";
      result = esp_wifi_set_inactive_time(WIFI_IF_STA, TARGET_S);
    }
  }
  if (result == ESP_OK) {
    step = "readback";
    result = esp_wifi_get_inactive_time(WIFI_IF_STA, &readback);
    readbackKnown = result == ESP_OK;
    if (readbackKnown && readback != TARGET_S) { step = "mismatch"; result = ESP_FAIL; }
  }
  wifi_ps_type_t ps = WIFI_PS_NONE;
  const bool psKnown = esp_wifi_get_ps(&ps) == ESP_OK;
  const int64_t applyUs = esp_timer_get_time() - startUs;

  diagnet::event("WIFI_INACTIVE", "target=%u before=%d result=%s step=%s readback=%d ps=%s apply_us=%lld source=%s",
                 unsigned(TARGET_S), beforeKnown ? int(before) : -1,
                 result == ESP_OK ? "ok" : esp_err_to_name(result), result == ESP_OK ? "none" : step,
                 readbackKnown ? int(readback) : -1, psKnown ? psName(ps) : "unknown",
                 static_cast<long long>(applyUs), source);
  USBSerial.printf("[WIFI] inactive time target=%u before=%d readback=%d result=%s ps=%s source=%s\n",
                   unsigned(TARGET_S), beforeKnown ? int(before) : -1, readbackKnown ? int(readback) : -1,
                   result == ESP_OK ? "ok" : esp_err_to_name(result), psKnown ? psName(ps) : "unknown", source);

  if (result != ESP_ERR_WIFI_NOT_INIT && result != ESP_ERR_WIFI_NOT_STARTED) registerBeaconHandler();
}

void wifiTuningNoteGotIp() { gotIpPending.store(true, std::memory_order_relaxed); }

void wifiTuningTick() {
  if (!gotIpPending.load(std::memory_order_relaxed)) return;
  // A flag from a link that dropped stays until the next association overwrites it (plan 3.2).
  if (WiFi.status() != WL_CONNECTED) return;
  gotIpPending.store(false, std::memory_order_relaxed);
  uint16_t current = 0;
  esp_err_t err = esp_wifi_get_inactive_time(WIFI_IF_STA, &current);
  if (err == ESP_OK && current != TARGET_S) {
    wifiTuningApply("recheck");  // A start path the plan missed; logs WIFI_INACTIVE
    err = esp_wifi_get_inactive_time(WIFI_IF_STA, &current);
  }
  // One attempt per association while missing: a boot that loaded the target from NVS has no
  // other apply to retry a failed registration (code review).
  registerBeaconHandler();
  // Power save is applied by the core's STA_START event on another task, so the sample taken in
  // wifiTuningApply() can precede it; this one is taken once associated (code review).
  wifi_ps_type_t ps = WIFI_PS_NONE;
  const bool psKnown = esp_wifi_get_ps(&ps) == ESP_OK;
  diagnet::event("WIFI_LINK_CHECK", "inactive=%d result=%s ps=%s bcn_handler=%s",
                 err == ESP_OK ? int(current) : -1, err == ESP_OK ? "ok" : esp_err_to_name(err),
                 psKnown ? psName(ps) : "unknown", handlerRegistered ? "ok" : "missing");
  USBSerial.printf("[WIFI] link check inactive=%d ps=%s bcn_handler=%s\n", err == ESP_OK ? int(current) : -1,
                   psKnown ? psName(ps) : "unknown", handlerRegistered ? "ok" : "missing");
}

uint32_t wifiTuningBeaconTimeouts() { return beaconTimeouts.load(std::memory_order_relaxed); }
