#pragma once
#include <stdint.h>

// Rollback check for images installed over WiFi (docs/wifi_ota_plan.md 3.11).
//
// Core 3.3.11 builds the bootloader with app rollback enabled. companion defers the
// "image valid" mark (extern "C" verifyRollbackLater(), in ota_verify.cpp) and confirms a new
// image only after the loop has run 60 s with local health (display, PMIC, IMU), never WiFi.
// Main task only, except the recovery guard callback, which only calls esp_restart().

// Very first thing in setup(), before any other init: on a pending boot, arms the recovery guard
// (code review #6). Touches only the partition table, otadata and esp_timer.
void otaVerifyArmGuard();
// After diagnosticsInitEarly(): reads the rollback history and the expected slot, and logs.
void otaVerifyEarly();
// Pushes the recovery guard back. Called from runBackgroundTick() and every loop() turn.
void otaVerifyKick();
// Real init results from setup(). IMU: initIMU() halts on failure, so returning means OK.
void otaVerifySetHealth(bool pmicOk, bool displayOk, bool imuOk);
// End of setup(): the 60 s health window starts here.
void otaVerifySetupComplete();
// Every loop() turn: marks the image valid (or restarts when unhealthy) once 60 s have passed.
void otaVerifyLoop();

// True while the running image is still waiting for its health check after an update.
bool otaVerifyPending();
// For the status page and the boot log. Fixed strings, never null.
const char* otaVerifyStateName();   // "valid", "pending", "unhealthy", "factory"
const char* otaVerifyRunningSlot(); // "app0", "app1" or "unknown"
// Last rollback recorded by the bootloader (history), or "" when none.
const char* otaVerifyLastInvalidSlot();
// True when this boot is the first after an update that did not come up (rolled back now).
bool otaVerifyRolledBackThisBoot();
// Called after a successful commit, before the restart: records the slot the update expects.
// Kept until that image is confirmed, or read and cleared by the image that booted instead (#1).
bool otaVerifyRecordExpectedSlot(const char* slot);
