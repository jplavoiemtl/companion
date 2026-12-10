#pragma once
#include <stdint.h>
#include "diagnostics_config.h"

// All calls from task context. No caller touches SD; only the writer owns it.
struct DiagnosticsHealth {
  char mqttWorkerPhase[16] = "idle";
  uint32_t mqttWorkerId = 0, mqttBackoffMs = 0;
  uint64_t mqttWorkerAge = 0;
  bool mqttLease = false;
  uint64_t loopMaxMs = 0, loopGaps = 0;
  uint32_t loopSuppressed = 0;
  bool wifi = false;
  bool mqtt = false;
  int16_t rssi = 0;
  bool usbPower = false;
  bool battery = false;
  uint16_t batteryMv = 0;
  uint8_t screen = 0; // 0=other, 1=dashboard, 2=media, 3=G-meter, 4=inclinometer
  bool live = false;
  bool image = false;
  bool moving = false;
  bool rssiValid = false, mqttInboundKnown = false;
  int16_t lastRssi = 0;
  uint8_t wifiConnection = 0;
  uint32_t wifiSuppressed = 0, mqttImageSuppressed = 0;
  uint32_t wifiBeaconTimeouts = 0;  // WIFI_EVENT_STA_BEACON_TIMEOUT since boot
  uint64_t mqttInbound = 0, mqttPower = 0, mqttEnergy = 0, mqttInboundAt = 0;
};
void diagnosticsInitEarly(); // setup, internal stack: NVS, RTC, queue, clock
void diagnosticsStart();     // setup only, same core as USBSerial.begin(); does not wait for SD
void diagnosticsSetupComplete();
bool diagnosticsHealthDue(); // main task only: health rate limit and optional NVS stress tick
void diagnosticsUpdateHealth(const DiagnosticsHealth& health);
void diagnosticsPrintStatus(); // snapshots only; never waits for SD
bool diagnosticsCommand(const char* command); // Bounded USB commands and fault hooks
bool diagnosticsUsbTransferActive();
void diagnosticsUsbMainTick(); // Control-only fallback when writer is disabled/off
bool diagnosticsClose(bool deepSleep, uint32_t waitMs = 500); // bounded, idempotent

// Main-task admission snapshots; never access the filesystem.
bool diagnosticsStorageReady();
bool diagnosticsStorageClosing();
