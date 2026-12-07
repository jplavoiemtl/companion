// WiFi firmware update (docs/wifi_ota_plan.md v5). ElegantOTA 3.1.7 serves only its page.
#include "ota_update.h"
#include "ota_verify.h"
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ElegantOTA.h>
#include <Update.h>
#include <esp_timer.h>
#include <esp_ota_ops.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <lvgl.h>
#include <string.h>
#include <ctype.h>
#include "ui.h"
#include "HWCDC.h"
#include "calibration.h"
#include "../net/net_module.h"
#include "../image/image_fetcher.h"
#include "../video/video_stream.h"
#include "../diagnostics/diagnostics_retrieval.h"
#include "../diagnostics/diagnostics_usb.h"
#include "../diagnostics/diagnostics_network.h"
#include "../diagnostics/diagnostics_mqtt_service.h"
#include "../diagnostics/sd_diagnostics.h"
extern HWCDC USBSerial;

// Provided by companion.ino (main task).
extern bool vbusPresent;                // Cached level, refreshed every 200 ms
int readVbusChecked();                  // Fresh reading: 1 present, 0 absent, -1 unknown (I2C)
bool calibrationCountdownPending();     // Either 1 s calibration countdown running

namespace {
// --- Limits (plan 3.4) ---
constexpr uint32_t SESSION_MS = 180000;              // /ota/start to commit
constexpr uint64_t SAFETY_US = 240ULL * 1000 * 1000; // Last resort for a blocked parser
constexpr uint32_t MQTT_RELEASE_MS = 18000;          // Longer than the 15 s TLS allowance (3.6)
constexpr uint32_t VBUS_CHECK_MS = 500;
constexpr uint32_t BIND_RETRY_MS = 5000;
constexpr uint32_t IP_REFRESH_MS = 1000;
constexpr uint32_t RESULT_SHOW_MS = 1500;
constexpr size_t MIN_IMAGE_BYTES = 4096;             // Shorter files underflow Updater (code review #3)

// begin() returns void and a failed bind leaves the server silently closed; the upload object
// exists only for multipart requests (a raw POST would make upload() dereference null).
class OtaWebServer : public WebServer {
 public:
  explicit OtaWebServer(int port) : WebServer(port) {}
  bool listening() { return static_cast<bool>(_server); }
  bool hasUpload() const { return static_cast<bool>(_currentUpload); }
  void dropClient() { _currentClient.stop(); }
};

enum class State : uint8_t { Off, Listening, Armed, Receiving, Restarting };

OtaWebServer server(80);
OtaConfig cfg{};
bool enabled = false;         // Secrets set and routes registered
bool poweringDown = false;    // Sleep or shutdown started: never reopen
State state = State::Off;
uint32_t lastBindTryMs = 0;
bool bindFailedReported = false;
char ip[16] = "";
uint32_t ipCheckedMs = 0;
esp_timer_handle_t safetyTimer = nullptr;
esp_timer_handle_t parseGuard = nullptr;   // Same restart, around each request outside a session (#5)

// --- Session (from /ota/start; every exit from Armed on is a restart) ---
uint32_t sessionStartMs = 0;
uint32_t lastVbusCheckMs = 0;
uint8_t vbusUnknownStreak = 0;
bool uploadAdmitted = false;   // This request's file was accepted (login, Armed, Update running)
bool fileComplete = false;     // UPLOAD_FILE_END seen for the admitted file
bool completionRan = false;    // POST completion handler ran for the admitted upload
bool committed = false;        // Update.end(true) succeeded
size_t bytesReceived = 0;
uint32_t progressShownMs = 0;
const char* failReason = nullptr;   // First terminal reason; later callbacks never overwrite it
uint8_t updateError = 0;
char updateErrorText[48] = "";

lv_obj_t* overlay = nullptr;
lv_obj_t* overlayLabel = nullptr;

// --- Helpers ---------------------------------------------------------------------------------

void safetyExpired(void*) { esp_restart(); }  // Only this: no serial, logger, LVGL, I2C, Update

bool startsWithNoCase(const char* text, const char* word) {
  for (; *word; ++text, ++word) {
    if (!*text || tolower((unsigned char)*text) != *word) return false;
  }
  return true;
}

// Empty would silently disable ElegantOTA's login; template placeholders are not credentials.
// Only the start of the value is checked, so a real password may contain these words (#17).
bool credentialUsable(const char* value) {
  return value && value[0] && !startsWithNoCase(value, "your") && !startsWithNoCase(value, "change") &&
         !strchr(value, '<') && !strchr(value, '>');
}

bool calibrationPaused() { return calibrationBusy() || calibrationCountdownPending(); }

void uiService() {
  diagmqtt::Call service(diagmqtt::Service::Ui);
  lv_timer_handler();
}

void showOverlay(const char* text) {
  if (!overlay) {
    // Full-screen and clickable so taps behind it reach nothing (3.8).
    overlay = lv_obj_create(lv_layer_top());
    lv_obj_remove_style_all(overlay);
    lv_obj_set_size(overlay, lv_disp_get_hor_res(NULL), lv_disp_get_ver_res(NULL));
    lv_obj_set_pos(overlay, 0, 0);
    lv_obj_set_style_bg_color(overlay, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(overlay, LV_OPA_80, 0);
    lv_obj_add_flag(overlay, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_clear_flag(overlay, LV_OBJ_FLAG_SCROLLABLE);
    overlayLabel = lv_label_create(overlay);
    lv_obj_set_width(overlayLabel, 360);
    lv_obj_center(overlayLabel);
    lv_label_set_long_mode(overlayLabel, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_align(overlayLabel, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(overlayLabel, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(overlayLabel, lv_color_white(), 0);
    lv_obj_set_style_bg_color(overlayLabel, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(overlayLabel, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(overlayLabel, lv_color_hex(0xFFB700), 0);
    lv_obj_set_style_border_width(overlayLabel, 2, 0);
    lv_obj_set_style_pad_all(overlayLabel, 16, 0);
  }
  lv_label_set_text(overlayLabel, text);
  lv_obj_clear_flag(overlay, LV_OBJ_FLAG_HIDDEN);
  lv_obj_move_foreground(overlay);  // Above the MQTT reconnect notice (v5 L)
  lv_refr_now(NULL);
}

// No String per refresh (#12). 0.0.0.0 (DHCP not done) hides the address.
void refreshIp() {
  const IPAddress addr = WiFi.localIP();
  if (static_cast<uint32_t>(addr) == 0) ip[0] = 0;
  else snprintf(ip, sizeof(ip), "%u.%u.%u.%u", addr[0], addr[1], addr[2], addr[3]);
  ipCheckedMs = millis();
}

void openListener() {
  lastBindTryMs = millis();
  server.begin();
  if (!server.listening()) {
    server.stop();
    if (!bindFailedReported) {
      bindFailedReported = true;
      USBSerial.println("[OTA] port 80 bind failed, retrying every 5 s");
      diagnet::event("OTA_LISTEN", "result=bind_failed");
    }
    return;
  }
  bindFailedReported = false;
  state = State::Listening;
  refreshIp();
  USBSerial.println("[OTA] listening on port 80");
  diagnet::event("OTA_LISTEN", "result=open");
}

void closeListener(const char* reason) {
  if (state != State::Listening) return;  // Off: already closed (a failed bind closes itself)
  // WebServer::stop() closes only the listening socket; drop the accepted client first.
  server.dropClient();
  server.stop();
  state = State::Off;
  USBSerial.printf("[OTA] listener closed (%s)\n", reason);
  diagnet::event("OTA_LISTEN", "result=closed reason=%s", reason);
}

void sendText(int code, const char* text) {
  server.sendHeader("Cache-Control", "no-store");  // The core adds Connection: close itself
  server.send(code, "text/plain", text);
}

void saveUpdateError() {
  if (updateError || !Update.hasError()) return;
  updateError = Update.getError();
  strncpy(updateErrorText, Update.errorString(), sizeof(updateErrorText) - 1);
  updateErrorText[sizeof(updateErrorText) - 1] = 0;
}

// Terminal failure inside a session: latch the first reason, keep the real Update error
// (abort() overwrites it with "Aborted", v5 E), abort, and restart once handleClient() returns.
void failSession(const char* reason) {
  if (!failReason) {
    failReason = reason;
    saveUpdateError();
    USBSerial.printf("[OTA] session failed: %s%s%s\n", reason, updateErrorText[0] ? " / " : "",
                     updateErrorText);
  }
  if (Update.isRunning()) Update.abort();
  state = State::Restarting;
}

// Fresh VBUS during a session. One unknown reading is tolerated before aborting (3.3).
bool sessionPowerOk() {
  const int vbus = readVbusChecked();
  if (vbus == 1) { vbusUnknownStreak = 0; return true; }
  if (vbus == 0) { failSession("usb_power_lost"); return false; }
  if (++vbusUnknownStreak >= 2) { failSession("usb_power_unknown"); return false; }
  return true;
}

bool sessionDeadlinePassed() { return millis() - sessionStartMs >= SESSION_MS; }

// --- Restart path (3.4) ------------------------------------------------------------------------

[[noreturn]] void performRestart() {
  const bool ok = committed && !failReason;
  // Lowest free loop stack since boot, in bytes: covers the start and upload handlers (#14).
  const unsigned stackMin = unsigned(uxTaskGetStackHighWaterMark(nullptr));
  diagnet::event("OTA_END", "result=%s bytes=%u error=%u stack_min=%u", ok ? "success" : failReason,
                 unsigned(bytesReceived), unsigned(updateError), stackMin);
  USBSerial.printf("[OTA] end: %s, %u bytes, loop stack min %u\n", ok ? "success" : failReason,
                   unsigned(bytesReceived), stackMin);
  server.dropClient();
  server.stop();  // No more requests serviced while Restarting
  netShutdown();  // Idempotent; already requested at /ota/start
  char text[128];
  if (ok) snprintf(text, sizeof(text), "Update complete\nRestarting...");
  else if (!strcmp(failReason, "usb_power_lost")) snprintf(text, sizeof(text), "USB power lost\nUpdate cancelled\nRestarting...");
  else snprintf(text, sizeof(text), "Update failed:\n%s%s%s\nRestarting...", failReason,
                updateErrorText[0] ? "\n" : "", updateErrorText);
  showOverlay(text);
  const uint32_t shownAt = millis();
  while (millis() - shownAt < RESULT_SHOW_MS) { uiService(); delay(10); }
  const bool closed = diagnosticsClose(false);
  USBSerial.printf("[OTA] SD log close: %s\n", closed ? "ok" : "timeout");
  USBSerial.flush();
  ESP.restart();
  for (;;) delay(1000);
}

// --- Producers (3.6) ---------------------------------------------------------------------------

bool waitMqttReleased() {
  netShutdown();
  const uint32_t started = millis();
  while (!netMqttReleased()) {
    if (millis() - started >= MQTT_RELEASE_MS) return false;
    netMainTick();
    uiService();
    delay(10);
  }
  diagnet::event("OTA_PREPARE", "mqtt=released wait_ms=%lu", (unsigned long)(millis() - started));
  return true;
}

void stopProducers() {
  videoStreamStop("ota");
  imageFetcherCancel("ota");
  // Screen 2's unload handler restores the 90-degree rotation that Live and stills turn off.
  if (lv_scr_act() != ui_Screen1) lv_disp_load_scr(ui_Screen1);
  lv_disp_set_rotation(lv_disp_get_default(), LV_DISP_ROT_90);
  showOverlay("Preparing update...");
}

// --- Routes ------------------------------------------------------------------------------------

void handleRoot() {
  const char* lastInvalid = otaVerifyLastInvalidSlot();
  char rollback[48];
  if (lastInvalid[0]) snprintf(rollback, sizeof(rollback), "from %s%s", lastInvalid,
                               otaVerifyRolledBackThisBoot() ? " (this boot)" : "");
  else snprintf(rollback, sizeof(rollback), "none");
  char page[768];
  snprintf(page, sizeof(page),
           "<!doctype html><html><head><meta charset=utf-8>"
           "<meta name=viewport content='width=device-width,initial-scale=1'>"
           "<title>companion</title></head><body style='font-family:sans-serif'>"
           "<h2>companion</h2><p>Build: %s<br>Build type: %s<br>Running slot: %s<br>"
           "Firmware state: %s<br>Last rollback: %s<br>USB power: %s</p>"
           "<p><a href='/update'>Update firmware</a></p></body></html>",
           cfg.build, cfg.carBuild ? "CAR" : "HOME", otaVerifyRunningSlot(),
           otaVerifyStateName(), rollback, vbusPresent ? "yes" : "no");
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/html", page);
}

const char* startRefusal() {
  if (state != State::Listening) return "Update already in progress";
  if (calibrationPaused()) return "Calibration in progress, retry when it is done";
  if (!safetyTimer) return "Safety timer unavailable";
  if (otaVerifyPending()) return "Firmware not confirmed yet, retry in a minute";
  if (diagnosticsUsbBusy()) return "USB log export in progress";
  if (logRetrievalActive()) return "Log download active";
  if (netMqttFaulted()) return "MQTT stalled, restart the board first";
  return nullptr;
}

void handleStart() {
  if (!server.authenticate(cfg.username, cfg.password)) return server.requestAuthentication();
  if (const char* refusal = startRefusal()) {
    diagnet::event("OTA_REFUSED", "stage=start reason=\"%s\"", refusal);
    return sendText(409, refusal);
  }
  const int vbus = readVbusChecked();
  if (vbus != 1) {
    diagnet::event("OTA_REFUSED", "stage=start reason=%s", vbus == 0 ? "usb_power_required" : "usb_power_unknown");
    return sendText(409, vbus == 0 ? "USB power required" : "USB power reading failed, retry");
  }
  if (server.arg("mode") != "fr") {  // Required; ElegantOTA's page always sends it (#11)
    diagnet::event("OTA_REFUSED", "stage=start reason=mode");
    return sendText(400, "Only firmware updates are supported");
  }
  // The "hash" parameter is ignored. ElegantOTA 3.1.7's page passes an ArrayBuffer to its MD5
  // function, which hashes the same few bytes for every file (bench 2026-12-07: every update
  // failed "MD5 Check Failed"; companion_large never checked it because 3.1.7 called setMD5()
  // before begin(), which clears it). Integrity is still checked: Update.end() ends in
  // esp_ota_set_boot_partition(), which verifies the whole image checksum and SHA-256.
  // Checked before anything stops (v5 J).
  if (esp_timer_start_once(safetyTimer, SAFETY_US) != ESP_OK) {
    diagnet::event("OTA_REFUSED", "stage=start reason=safety_timer");
    return sendText(503, "Safety timer did not start");
  }

  state = State::Armed;
  sessionStartMs = lastVbusCheckMs = millis();
  vbusUnknownStreak = 0;
  uploadAdmitted = fileComplete = completionRan = committed = false;
  bytesReceived = 0;
  failReason = nullptr;
  updateError = 0;
  updateErrorText[0] = 0;
  USBSerial.println("[OTA] start accepted");
  diagnet::event("OTA_BEGIN", "stage=start");

  stopProducers();
  if (!waitMqttReleased()) {
    failSession("mqtt_not_released");
    return sendText(503, "Could not stop MQTT, restarting");
  }
  // The MQTT wait can last 18 s: USB power is read again before anything is erased (#2).
  lastVbusCheckMs = millis();
  if (!sessionPowerOk()) return sendText(409, "USB power lost, restarting");
  if (!Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)) {
    failSession("begin_failed");
    return sendText(500, updateErrorText[0] ? updateErrorText : "Update could not start");
  }
#ifndef UPDATE_NOCRYPT
  // The default AUTO mode treats a file without the image magic byte as encrypted and reports
  // "Decryption error"; plain images only, so a bad file reports "Wrong Magic Byte" (#4).
  Update.setCryptMode(U_AES_DECRYPT_NONE);
#endif
  showOverlay("Updating firmware...\nKeep USB power connected");
  diagnet::event("OTA_BEGIN", "stage=armed");
  sendText(200, "OK");
}

void handleUploadData() {
  if (!server.hasUpload()) return;  // Raw (non-multipart) POST: refused in the completion handler
  HTTPUpload& upload = server.upload();
  switch (upload.status) {
    case UPLOAD_FILE_START:
      if (uploadAdmitted) {  // A second file part in an admitted upload (v5 E)
        failSession("second_file");
        server.dropClient();
        return;
      }
      uploadAdmitted = state == State::Armed && Update.isRunning() &&
                       server.authenticate(cfg.username, cfg.password);
      if (uploadAdmitted) {
        state = State::Receiving;
        progressShownMs = millis();
        USBSerial.println("[OTA] upload accepted");
        diagnet::event("OTA_UPLOAD", "result=accepted");
        // Fresh power reading before the first write (plan 3.3, #2); the 500 ms cadence starts here.
        lastVbusCheckMs = millis();
        if (sessionDeadlinePassed()) { failSession("deadline"); server.dropClient(); }
        else if (!sessionPowerOk()) server.dropClient();
      } else {
        diagnet::event("OTA_REFUSED", "stage=upload reason=%s",
                       state == State::Armed ? "login_or_update" : "no_session");
      }
      return;
    case UPLOAD_FILE_WRITE: {
      if (!uploadAdmitted || failReason) return;
      if (sessionDeadlinePassed()) { failSession("deadline"); server.dropClient(); return; }
      const uint32_t now = millis();
      if (now - lastVbusCheckMs >= VBUS_CHECK_MS) {
        lastVbusCheckMs = now;
        if (!sessionPowerOk()) { server.dropClient(); return; }
      }
      if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
        failSession("write_failed");
        server.dropClient();
        return;
      }
      bytesReceived += upload.currentSize;
      if (now - progressShownMs >= 500) {  // The loop is blocked during the upload
        progressShownMs = now;
        char text[80];
        snprintf(text, sizeof(text), "Updating firmware...\n%u KB received\nKeep USB power connected",
                 unsigned(bytesReceived / 1024));
        showOverlay(text);
      }
      return;
    }
    case UPLOAD_FILE_END:
      // Not the commit: the core fires this before it finishes parsing the request (3.2).
      if (uploadAdmitted && !failReason) fileComplete = true;
      return;
    case UPLOAD_FILE_ABORTED:
      if (uploadAdmitted) { failSession("upload_aborted"); server.dropClient(); }
      return;
  }
}

void handleUploadDone() {
  if (!server.hasUpload()) {
    diagnet::event("OTA_REFUSED", "stage=upload reason=not_multipart");
    return sendText(400, "Not a file upload");
  }
  if (!uploadAdmitted) {
    if (!server.authenticate(cfg.username, cfg.password)) return server.requestAuthentication();
    return sendText(409, "No update session, start from the update page");
  }
  completionRan = true;
  if (!failReason) {
    if (!fileComplete) failSession("upload_incomplete");
    else if (bytesReceived < MIN_IMAGE_BYTES) failSession("file_too_small");  // #3
    else if (sessionDeadlinePassed()) failSession("deadline");
    else if (sessionPowerOk() && (vbusUnknownStreak == 0 || sessionPowerOk())) {
      // Last check before the boot slot switch (3.3 limit, v5 J).
      if (Update.end(true)) committed = true;
      else failSession("commit_failed");
    }
  }
  state = State::Restarting;
  if (committed) {
    // end(true) selected the new slot; the next boot reports a rollback if it is not running.
    const esp_partition_t* next = esp_ota_get_boot_partition();
    if (next) otaVerifyRecordExpectedSlot(next->label);
    sendText(200, "OK");  // Reply first; the client is dropped after the handler (v5 L)
  } else {
    char text[96];
    snprintf(text, sizeof(text), "Update failed: %s%s%s", failReason, updateErrorText[0] ? " / " : "",
             updateErrorText);
    sendText(400, text);
  }
}

// One handleClient() parses a whole request. An admitted upload whose completion handler did
// not run was cut or malformed: terminal (v5 M).
void serviceClient() {
  server.handleClient();
  if (uploadAdmitted && !completionRan && !failReason) failSession("upload_incomplete");
}
}  // namespace

// --- Public ----------------------------------------------------------------------------------

void otaInit(const OtaConfig& config) {
  cfg = config;
  if (!credentialUsable(cfg.username) || !credentialUsable(cfg.password)) {
    USBSerial.println("[OTA] disabled: set OTA_USERNAME and OTA_PASSWORD in secrets_private.h");
    diagnet::event("OTA_LISTEN", "result=disabled reason=secrets");
    return;
  }
  const esp_timer_create_args_t args = { .callback = &safetyExpired, .arg = nullptr,
                                         .dispatch_method = ESP_TIMER_TASK, .name = "ota_safety",
                                         .skip_unhandled_events = true };
  if (esp_timer_create(&args, &safetyTimer) != ESP_OK) {
    safetyTimer = nullptr;  // Starts are refused without it
    USBSerial.println("[OTA] safety timer not created; updates will be refused");
  }
  const esp_timer_create_args_t guardArgs = { .callback = &safetyExpired, .arg = nullptr,
                                              .dispatch_method = ESP_TIMER_TASK, .name = "ota_parse",
                                              .skip_unhandled_events = true };
  if (esp_timer_create(&guardArgs, &parseGuard) != ESP_OK) {
    parseGuard = nullptr;
    USBSerial.println("[OTA] parse guard not created; a stuck request outside an update is not recovered");
  }
  // Ours first: the WebServer runs the first matching handler.
  server.on("/", HTTP_GET, handleRoot);
  server.on("/ota/start", HTTP_GET, handleStart);
  server.on("/ota/upload", HTTP_POST, handleUploadDone, handleUploadData);
  ElegantOTA.setAutoReboot(false);
  ElegantOTA.begin(&server, cfg.username, cfg.password);  // Serves /update; loop() never called
  server.enableDelay(false);  // No delay(1) on every idle handleClient()
  enabled = true;
  USBSerial.printf("[OTA] ready, build %s\n", cfg.build);
}

void otaLoop() {
  if (!enabled) return;
  if (state == State::Restarting) performRestart();

  if (state == State::Armed || state == State::Receiving) {
    // Between /ota/start and the upload the loop runs: a loss here is a session failure (3.3).
    if (sessionDeadlinePassed()) failSession("deadline");
    else if (WiFi.status() != WL_CONNECTED) failSession("wifi_lost");  // #8
    else if (millis() - lastVbusCheckMs >= VBUS_CHECK_MS) {
      lastVbusCheckMs = millis();
      sessionPowerOk();
    }
    if (state == State::Restarting) performRestart();
    serviceClient();
    if (state == State::Restarting) performRestart();
    return;
  }

  // Off or Listening: the level-based rule (3.5).
  const bool wifiUp = WiFi.status() == WL_CONNECTED;
  const bool listen = !poweringDown && vbusPresent && wifiUp && !logRetrievalActive();
  if (!listen) {
    if (state == State::Listening) {
      closeListener(!vbusPresent ? "usb_power" : !wifiUp ? "wifi" : logRetrievalActive() ? "log_download" : "power_down");
    }
    return;
  }
  if (state == State::Off) {
    // Throttled only after a failed bind; a clean reopen is immediate (#13).
    if (!bindFailedReported || millis() - lastBindTryMs >= BIND_RETRY_MS) openListener();
    if (state != State::Listening) return;
  }
  if (millis() - ipCheckedMs >= IP_REFRESH_MS) refreshIp();
  if (calibrationPaused()) return;  // Bound but not serviced; the IP is hidden (3.10)
  // The core's multipart parser can loop forever on a dropped client (code review #5). Outside a
  // session nothing else would recover it; inside one, the safety timer armed by /ota/start does.
  const bool guarded = parseGuard && esp_timer_start_once(parseGuard, SAFETY_US) == ESP_OK;
  serviceClient();
  if (guarded) esp_timer_stop(parseGuard);
  if (state == State::Restarting) performRestart();
}

bool otaActive() {
  return state == State::Armed || state == State::Receiving || state == State::Restarting;
}

const char* otaVisibleIp() {
  if (state != State::Listening || !ip[0] || calibrationPaused()) return nullptr;
  return ip;
}

bool otaReleasePort80() {
  if (otaActive()) return false;
  if (enabled) closeListener("log_download");
  return true;
}

void otaPowerDown() {
  poweringDown = true;
  if (enabled && !otaActive()) closeListener("power_down");
}
