#include "src/diagnostics/diagnostics_mqtt_service.h"
#include "src/diagnostics/diagnostics_retrieval.h"
#include "src/diagnostics/diagnostics_retrieval_ui.h"
#include "calibration.h"
#if defined(__has_include) && __has_include("secrets_private.h")
#include "secrets_private.h"
#else
#include "secrets.h"
#endif
// WiFi OTA login (docs/wifi_ota_plan.md 3.13). JP sets both in secrets_private.h; while either
// is missing or empty the OTA listener stays off.
#ifndef OTA_USERNAME
#define OTA_USERNAME ""
#endif
#ifndef OTA_PASSWORD
#define OTA_PASSWORD ""
#endif
#include <Wire.h>
#include "SensorQMI8658.hpp"
#include <Arduino.h>
#include "pin_config.h"
#include <lvgl.h>
#include "Arduino_GFX_Library.h"
#include "ui.h"
#include "Arduino_DriveBus_Library.h"
#include <esp_arduino_version.h>
// Keep the 3.1.3 profiles usable; newer cores must not pull in the legacy I2C driver.
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 2, 0)
#define COMPANION_ADAFRUIT_EXPANDER 1
#include <Adafruit_XCA9554.h>
#else
#define COMPANION_ADAFRUIT_EXPANDER 0
#include <ESP_IOExpander_Library.h>
#endif
#include "HWCDC.h"
#include "XPowersLib.h"

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include "src/image/image_fetcher.h"
#include "src/imu/imu_module.h"
#include "src/net/net_module.h"
#include "src/net/wifi_tuning.h"
#include "src/screen_memory/screen_memory.h"
#include "src/video/video_stream.h"
#include "src/diagnostics/diagnostics_probes.h"
#include "src/diagnostics/sd_diagnostics.h"
#include "src/diagnostics/diagnostics_network.h"
#include "src/diagnostics/diagnostics_operation.h"
#include "src/ota/ota_update.h"
#include "src/ota/ota_verify.h"


// Main-task UI only. SquareLine owns layout; all status paths share text and color.
// Read the current globals on each update, and tolerate an uninitialized label.
void setConnectionStatusLabels(const char* text, uint32_t color) {
    lv_obj_t* labels[] = {
        ui_labelConnectionStatus,
        ui_labelConnectionStatusGmeter,
        ui_labelConnectionStatusInclinometer
    };
    for (lv_obj_t* label : labels) {
        if (!label) continue;
        lv_label_set_text(label, text);
        lv_obj_set_style_text_color(label, lv_color_hex(color), LV_PART_MAIN);
    }
}

// QMI8658 Register Addresses
#define QMI8658_CTRL2       0x03
#define QMI8658_CTRL7       0x08
#define QMI8658_CTRL9       0x0A
#define QMI8658_CAL1_L      0x0B
#define QMI8658_CAL1_H      0x0C
#define QMI8658_STATUS1     0x2F

// Forward-declare the USBSerial object so our class can see it.
extern HWCDC USBSerial;

SensorQMI8658 qmi;

// =================  CONFIGURATION =================
// Change this value to 1 or 2 to set the connection priority.
// 1: Tries ssid1 first, then falls back to ssid2.
// 2: Tries ssid2 first, then falls back to ssid1.
#define WIFI_PRIORITY 1

// --- WiFi Retry Configuration ---
#define WIFI_RETRY_DELAY_MS 45000  // 45 seconds between retry attempts when on USB power
// =================================================

// --- HTTP/S IMAGE INTEGRATION --- Configuration
// Image server URLs are now defined in secrets.h
// MQTT Topics
#define MQTT_IMAGE_TOPIC "esp32image"
// =================================================
const char HILO_POWER[] = "ha/hilo_meter_power";
const char HILO_ENERGY[] = "hilo_energie";
const char MOTION_TOPIC[] = "companion/motion";
const char IMU_TOPIC[] = "companion/imu";
const char IMU_CALIBRATION_TOPIC[] = "companion/calibration";

// Generic pointers that will be assigned based on WIFI_PRIORITY
const char* primarySsid;
const char* primaryPassword;
int primaryNetworkNum;

const char* secondarySsid;
const char* secondaryPassword;
int secondaryNetworkNum;

// Certificate for secure MQTT is in secrets.h

// MQTT clients are private to the network owner task.
// --- MQTT Reconnection Management ---


// G-Meter Display Constants
#define WIDTH_DISPLAY 448
#define HEIGHT_DISPLAY 368
#define G_SCALE_DISPLAY 0.4  // Max G-force shown at edge of circle 0.4 G
// Calculate number of tick marks based on G_SCALE_DISPLAY
#define TICK_INTERVAL 0.1
#define NUM_TICKS_PER_AXIS ((int)(G_SCALE_DISPLAY / TICK_INTERVAL))  // 0.4 / 0.1 = 4
#define TOTAL_TICK_MARKS (NUM_TICKS_PER_AXIS * 4)  // 4 directions × ticks per direction = 16

// G-Meter Color Constants - https://www.colorhexa.com/
#define GMETER_CIRCLE_COLOR 0xFF7F00   // Orange circle outline 0xFF8000
#define GMETER_AXIS_COLOR   0x0080FF  
#define GMETER_TICK_COLOR   0x00FF00  
#define GMETER_DOT_COLOR    0xFF0000   // Red main dot
#define GMETER_TRAIL_COLOR  0xFF0000   // Trail dots 0xFF0000 0xB8B800
#define GMETER_CIRCLE_FILL  0x300000   // Dark red fill 0x200000
#define GMETER_INNER_CIRCLE_COLOR 0x00FF00 // Green inner circle outline 0x00FF00
#define GMETER_INNER_CIRCLE_FILL 0x003200   // Green inner circle fill 0x003200

// Global variables for time tracking complementary filter
unsigned long last_inclinometer_display_update = 0;
const unsigned long INCLINOMETER_DISPLAY_INTERVAL = 500; // 200ms = 5 Hz, 500


// --- Global Objects ---
HWCDC USBSerial;
XPowersAXP2101 pmic;
#if COMPANION_ADAFRUIT_EXPANDER
static Adafruit_XCA9554 expanderInstance;
static Adafruit_XCA9554* const expander = &expanderInstance;
#else
ESP_IOExpander *expander = NULL;
#endif
SemaphoreHandle_t i2c_mutex = NULL;

// --- G-Meter Display Objects ---
lv_obj_t * ui_gMeterContainer = NULL; // Container for G-meter elements avoid leaking memory
lv_obj_t * ui_gMeterCircle = NULL;   // Green outline circle
lv_obj_t * ui_gMeterInnerCircle = NULL;  // White inner circle at half radius
lv_obj_t * ui_gMeterAxisV = NULL;    // Vertical green line
lv_obj_t * ui_gMeterAxisH = NULL;    // Horizontal green line
lv_obj_t * ui_gMeterDot = NULL;      // Red moving dot

lv_obj_t * ui_gMeterTicks[TOTAL_TICK_MARKS] = {NULL};  // Tick marks array

// Trail dots (5 additional dots behind current position)
lv_obj_t * ui_gMeterTrail[5] = {NULL, NULL, NULL, NULL, NULL};

// Trail position history
#define TRAIL_LENGTH 5
int trail_pos_x[TRAIL_LENGTH] = {0, 0, 0, 0, 0};
int trail_pos_y[TRAIL_LENGTH] = {0, 0, 0, 0, 0};

// Trail opacity levels (100% to 10%)
const int trail_opacity[TRAIL_LENGTH] = {80, 60, 40, 25, 10};

// Stationary detection
unsigned long last_position_change_time = 0;
int last_x_display = 0;
int last_y_display = 0;

// --- Global State Variables (shared between functions) ---
lv_obj_t* ui_previous_screen = NULL;  // Track previous screen for return
bool adc_switch = false;
String batteryPercent = "";
float batteryVoltage = 0.0;
bool batteryConnected = false;
bool vbusPresent = false;
// Real init results for the OTA rollback health check (plan 3.11).
bool g_pmicOk = false;
bool g_displayOk = false;
const unsigned long MOTION_CHECK_INTERVAL = 20;  // Motion state update interval (10ms) 10
const unsigned long INACTIVITY_TIMEOUT = 60000;   // Touch user inactivity for going to sleep
const unsigned long MOTION_TIMEOUT = 30000;      // Time to consider the device stationary after motion stops and send MQTT
unsigned long lastActivityTime = 0;
bool shutdownRequested = false; 

unsigned long lastBatteryUpdate = 0;
unsigned long lastConnectionUpdate = 0;
unsigned long lastMotionTXTime = 0;

// --- Custom Event Handler for Back Button ---
void custom_buttonBack_event_handler(lv_event_t * e) {
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_CLICKED) {
        diagnet::event("UI_ACTION", "action=navigate_back result=processed");
        if (ui_previous_screen != NULL) {
             lv_disp_load_scr(ui_previous_screen);
        } else {
             // Fallback to default behavior if no previous screen tracked
             _ui_screen_change(&ui_Screen1, LV_SCR_LOAD_ANIM_NONE, 0, 0, &ui_Screen1_screen_init);
        }
    }
}

// --- USB Power Transition Tracking ---
bool allowSleep = false;
bool usbWasEverPresent = false;           // Track if USB was present during this session
unsigned long usbDisconnectedTime = 0;    // Timestamp when USB was disconnected
const unsigned long USB_GRACE_PERIOD = 30000;        // 30 seconds minimum after USB loss
const unsigned long MAX_RUNTIME_AFTER_USB_LOSS = 180000;  // 3 minutes maximum safety limit

// --- WiFi Boot State (drives "local-only" mode when WiFi never came up at boot) ---
bool g_wifiUpAtBoot = false;          // true if attemptWiFiConnection() succeeded during setup()
bool g_mqttConfiguredFromWifi = false; // Initial or late successful joined-network selection

// --- POINTERS for manual initialization to prevent race conditions ---
std::shared_ptr<Arduino_IIC_DriveBus> IIC_Bus = nullptr;
std::unique_ptr<Arduino_IIC> FT3168 = nullptr;

#if !COMPANION_ADAFRUIT_EXPANDER
#define _EXAMPLE_CHIP_CLASS(name, ...) ESP_IOExpander_##name(__VA_ARGS__)
#define EXAMPLE_CHIP_CLASS(name, ...) _EXAMPLE_CHIP_CLASS(name, ##__VA_ARGS__)
#endif

#define LVGL_TICK_PERIOD_MS 2
static const uint16_t screenWidth = 368;
static const uint16_t screenHeight = 448;

// QSPI clock for the SH8601 AMOLED. Arduino_GFX defaults this bus to 8 MHz
// when gfx->begin() is called without an explicit speed. The 16 MHz hardware
// test passed; the next isolated clock-sweep step is 20 MHz.
// See docs/qspi_video_clock_experiment.md for the A/B bench-test sequence.
static constexpr int32_t DISPLAY_QSPI_HZ = 20000000;

static lv_disp_draw_buf_t draw_buf;
static lv_color_t buf[screenWidth * screenHeight / 10];

Arduino_DataBus *bus = new Arduino_ESP32QSPI(
  LCD_CS, LCD_SCLK, LCD_SDIO0, LCD_SDIO1, LCD_SDIO2, LCD_SDIO3);

// The 3.3.11 trial profile pairs the core with Waveshare graphics 1.6.4.
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 3, 11)
Arduino_GFX *gfx = new Arduino_SH8601(bus, -1 /* RST */,
                                      0 /* rotation */, LCD_WIDTH, LCD_HEIGHT);
#else
Arduino_GFX *gfx = new Arduino_SH8601(bus, -1 /* RST */,
                                      0 /* rotation */, false /* IPS */, LCD_WIDTH, LCD_HEIGHT);
#endif


#if LV_USE_LOG != 0
/* Serial debugging */
void my_print(const char *buf) {
  Serial.printf(buf);
  Serial.flush();
}
#endif


//***************************************************************************************************
void printMemoryStats(const char* location) {
  USBSerial.printf("[MEM] %s - Free Heap: %d, Free PSRAM: %d, Min Free Heap: %d, Internal largest: %u, Internal min: %u\n",
                   location, 
                   ESP.getFreeHeap(), 
                   ESP.getFreePsram(),
                   ESP.getMinFreeHeap(),
                   (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                   (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
}


//***************************************************************************************************
// Helper to create G-Meter UI elements
void createGMeterUI() {
    USBSerial.println("Creating G-meter UI elements...");
    
    // Prevent multiple creation - check if objects already exist
    if (ui_gMeterCircle != NULL) {
        USBSerial.println("G-meter objects already exist, skipping creation");
        return;
    }         
    
    // --- Create the master container object ---
    ui_gMeterContainer = lv_obj_create(ui_Screen3);
    // Make the container transparent and non-interactive, covering the whole screen
    lv_obj_remove_style_all(ui_gMeterContainer);
    lv_obj_set_size(ui_gMeterContainer, lv_pct(100), lv_pct(100));
    lv_obj_clear_flag(ui_gMeterContainer, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);

    // Move the container to the background layer, so it doesn't block buttons.
    lv_obj_move_background(ui_gMeterContainer);        

    // Create G-meter display elements
    // Calculate center position and circle dimensions
    int center_x = WIDTH_DISPLAY / 2;   // 224
    int center_y = HEIGHT_DISPLAY / 2;  // 184
    int radius = HEIGHT_DISPLAY / 2;    // 184 (circle diameter = 368)
    int circle_left = (WIDTH_DISPLAY - HEIGHT_DISPLAY) / 2;  // 40
    int circle_right = circle_left + HEIGHT_DISPLAY;         // 408
    
    // 1. Create circle outline
    ui_gMeterCircle = lv_obj_create(ui_gMeterContainer); // Create inside the container
    lv_obj_set_size(ui_gMeterCircle, radius * 2, radius * 2);
    lv_obj_set_pos(ui_gMeterCircle, center_x - radius, center_y - radius);
    lv_obj_set_style_radius(ui_gMeterCircle, LV_RADIUS_CIRCLE, LV_PART_MAIN);
    lv_obj_set_style_bg_color(ui_gMeterCircle, lv_color_hex(GMETER_CIRCLE_FILL), LV_PART_MAIN);  
    lv_obj_set_style_bg_opa(ui_gMeterCircle, LV_OPA_COVER, LV_PART_MAIN);  // Opaque fill
    lv_obj_set_style_border_color(ui_gMeterCircle, lv_color_hex(GMETER_CIRCLE_COLOR), LV_PART_MAIN);  
    lv_obj_set_style_border_width(ui_gMeterCircle, 4, LV_PART_MAIN);
    lv_obj_set_style_border_opa(ui_gMeterCircle, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_clear_flag(ui_gMeterCircle, LV_OBJ_FLAG_SCROLLABLE);

    // 1.5. Create white inner circle at half radius
    int inner_radius = radius / 2;  // Half the main radius (92 pixels)
    ui_gMeterInnerCircle = lv_obj_create(ui_gMeterContainer);
    lv_obj_set_size(ui_gMeterInnerCircle, inner_radius * 2, inner_radius * 2);
    lv_obj_set_pos(ui_gMeterInnerCircle, center_x - inner_radius, center_y - inner_radius);
    lv_obj_set_style_radius(ui_gMeterInnerCircle, LV_RADIUS_CIRCLE, LV_PART_MAIN);
    lv_obj_set_style_bg_color(ui_gMeterInnerCircle, lv_color_hex(GMETER_INNER_CIRCLE_FILL), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(ui_gMeterInnerCircle, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_color(ui_gMeterInnerCircle, lv_color_hex(GMETER_INNER_CIRCLE_COLOR), LV_PART_MAIN);  // White
    lv_obj_set_style_border_width(ui_gMeterInnerCircle, 2, LV_PART_MAIN);
    lv_obj_set_style_border_opa(ui_gMeterInnerCircle, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_clear_flag(ui_gMeterInnerCircle, LV_OBJ_FLAG_SCROLLABLE);        
    
    // 2. Create vertical axis (green line) - full height inside circle
    ui_gMeterAxisV = lv_line_create(ui_gMeterContainer); // Create inside the container
    static lv_point_t line_points_v[] = {{center_x, 0}, {center_x, HEIGHT_DISPLAY}};
    lv_line_set_points(ui_gMeterAxisV, line_points_v, 2);
    lv_obj_set_style_line_color(ui_gMeterAxisV, lv_color_hex(GMETER_AXIS_COLOR), LV_PART_MAIN);  // Green
    lv_obj_set_style_line_width(ui_gMeterAxisV, 2, LV_PART_MAIN);
    
    // 3. Create horizontal axis (green line) - constrained to circle width
    ui_gMeterAxisH = lv_line_create(ui_gMeterContainer); // Create inside the container
    static lv_point_t line_points_h[] = {{circle_left, center_y}, {circle_right, center_y}};
    lv_line_set_points(ui_gMeterAxisH, line_points_h, 2);
    lv_obj_set_style_line_color(ui_gMeterAxisH, lv_color_hex(GMETER_AXIS_COLOR), LV_PART_MAIN);  // Green
    lv_obj_set_style_line_width(ui_gMeterAxisH, 2, LV_PART_MAIN);
    
    // 4. Create tick marks at 0.1g intervals
    float g_per_tick = TICK_INTERVAL;
    float pixels_per_g = radius / G_SCALE_DISPLAY;
    int tick_spacing = (int)(pixels_per_g * g_per_tick);
    int tick_length = 15;
    
    int tick_idx = 0;
    // USBSerial.printf("Starting tick creation, array size: 16\n");
    
    // Create tick marks on vertical axis (horizontal lines)
    for (int i = 1; i <= NUM_TICKS_PER_AXIS; i++) {
        int offset = i * tick_spacing;
        
        // Tick above center (negative y, braking)
        if (tick_idx < TOTAL_TICK_MARKS) {  // SAFETY CHECK
            lv_obj_t * tick_up = lv_line_create(ui_gMeterContainer);
            static lv_point_t tick_points_up[NUM_TICKS_PER_AXIS][2];  
            tick_points_up[i-1][0].x = center_x - tick_length / 2;
            tick_points_up[i-1][0].y = center_y - offset;
            tick_points_up[i-1][1].x = center_x + tick_length / 2;
            tick_points_up[i-1][1].y = center_y - offset;
            lv_line_set_points(tick_up, tick_points_up[i-1], 2);
            lv_obj_set_style_line_color(tick_up, lv_color_hex(GMETER_TICK_COLOR), LV_PART_MAIN);
            lv_obj_set_style_line_width(tick_up, 1, LV_PART_MAIN);
            
            ui_gMeterTicks[tick_idx] = tick_up;
            tick_idx++;
        }
        
        // Tick below center (positive y, accelerating)
        if (tick_idx < TOTAL_TICK_MARKS) {  // SAFETY CHECK
            lv_obj_t * tick_down = lv_line_create(ui_gMeterContainer);
            static lv_point_t tick_points_down[NUM_TICKS_PER_AXIS][2];  // CHANGED from [6] to [4]
            tick_points_down[i-1][0].x = center_x - tick_length / 2;
            tick_points_down[i-1][0].y = center_y + offset;
            tick_points_down[i-1][1].x = center_x + tick_length / 2;
            tick_points_down[i-1][1].y = center_y + offset;
            lv_line_set_points(tick_down, tick_points_down[i-1], 2);
            lv_obj_set_style_line_color(tick_down, lv_color_hex(GMETER_TICK_COLOR), LV_PART_MAIN);
            lv_obj_set_style_line_width(tick_down, 1, LV_PART_MAIN);
            
            ui_gMeterTicks[tick_idx] = tick_down;
            tick_idx++;
        }
    }
    
    // Create tick marks on horizontal axis (vertical lines)
    for (int i = 1; i <= NUM_TICKS_PER_AXIS; i++) {
        int offset = i * tick_spacing;
        
        // Tick left of center (negative x, right turn)
        if (tick_idx < TOTAL_TICK_MARKS) {  // SAFETY CHECK
            lv_obj_t * tick_left = lv_line_create(ui_gMeterContainer);
            static lv_point_t tick_points_left[NUM_TICKS_PER_AXIS][2];  // CHANGED from [6] to [4]
            tick_points_left[i-1][0].x = center_x - offset;
            tick_points_left[i-1][0].y = center_y - tick_length / 2;
            tick_points_left[i-1][1].x = center_x - offset;
            tick_points_left[i-1][1].y = center_y + tick_length / 2;
            lv_line_set_points(tick_left, tick_points_left[i-1], 2);
            lv_obj_set_style_line_color(tick_left, lv_color_hex(GMETER_TICK_COLOR), LV_PART_MAIN);
            lv_obj_set_style_line_width(tick_left, 1, LV_PART_MAIN);
            
            ui_gMeterTicks[tick_idx] = tick_left;
            tick_idx++;
        }
        
        // Tick right of center (positive x, left turn)
        if (tick_idx < TOTAL_TICK_MARKS) {  // SAFETY CHECK
            lv_obj_t * tick_right = lv_line_create(ui_gMeterContainer);
            static lv_point_t tick_points_right[NUM_TICKS_PER_AXIS][2];  // CHANGED from [6] to [4]
            tick_points_right[i-1][0].x = center_x + offset;
            tick_points_right[i-1][0].y = center_y - tick_length / 2;
            tick_points_right[i-1][1].x = center_x + offset;
            tick_points_right[i-1][1].y = center_y + tick_length / 2;
            lv_line_set_points(tick_right, tick_points_right[i-1], 2);
            lv_obj_set_style_line_color(tick_right, lv_color_hex(GMETER_TICK_COLOR), LV_PART_MAIN);
            lv_obj_set_style_line_width(tick_right, 1, LV_PART_MAIN);
            
            ui_gMeterTicks[tick_idx] = tick_right;
            tick_idx++;
        }
    }

    // 5. Create red dot (initially at center) - INCREASED SIZE TO 30px
    ui_gMeterDot = lv_obj_create(ui_gMeterContainer); // Create inside the container
    lv_obj_set_size(ui_gMeterDot, 30, 30);  // Increased from 8 to 30
    lv_obj_set_pos(ui_gMeterDot, center_x - 15, center_y - 15);  // Center the 30px dot
    lv_obj_set_style_radius(ui_gMeterDot, LV_RADIUS_CIRCLE, LV_PART_MAIN);
    lv_obj_set_style_bg_color(ui_gMeterDot, lv_color_hex(GMETER_DOT_COLOR), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(ui_gMeterDot, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(ui_gMeterDot, 0, LV_PART_MAIN);  // No border
    lv_obj_clear_flag(ui_gMeterDot, LV_OBJ_FLAG_SCROLLABLE);
    
    // This is to ensure the G-meter elements are at the back of the screen stack and 
    // do not obscure other UI elements like buttons.
    lv_obj_move_background(ui_gMeterCircle);
    lv_obj_move_foreground(ui_gMeterInnerCircle);
    lv_obj_move_foreground(ui_gMeterAxisV);
    lv_obj_move_foreground(ui_gMeterAxisH);

    // Move all tick marks to foreground (above inner circle)
    for (int i = 0; i < tick_idx; i++) {  // Use tick_idx instead of hardcoded 16
        if (ui_gMeterTicks[i] != NULL) {  // NULL check
            lv_obj_move_foreground(ui_gMeterTicks[i]);
        } 
    }

    lv_obj_move_foreground(ui_gMeterDot);  // Ensure dot is in foreground

    // Create 5 trail dots
    for (int i = 0; i < TRAIL_LENGTH; i++) {
        ui_gMeterTrail[i] = lv_obj_create(ui_gMeterContainer); // Create inside the container
        lv_obj_set_size(ui_gMeterTrail[i], 20, 20);  // Smaller than main dot
        lv_obj_set_pos(ui_gMeterTrail[i], center_x - 10, center_y - 10);  // Start at center
        lv_obj_set_style_radius(ui_gMeterTrail[i], LV_RADIUS_CIRCLE, LV_PART_MAIN);
        lv_obj_set_style_bg_color(ui_gMeterTrail[i], lv_color_hex(GMETER_TRAIL_COLOR), LV_PART_MAIN);
        lv_obj_set_style_bg_opa(ui_gMeterTrail[i], LV_OPA_TRANSP, LV_PART_MAIN);  // Start invisible
        lv_obj_set_style_border_width(ui_gMeterTrail[i], 0, LV_PART_MAIN);
        lv_obj_clear_flag(ui_gMeterTrail[i], LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_clear_flag(ui_gMeterTrail[i], LV_OBJ_FLAG_CLICKABLE);
        
        lv_obj_move_foreground(ui_gMeterTrail[i]);
        
        // Initialize position history
        trail_pos_x[i] = center_x;
        trail_pos_y[i] = center_y;
    }
    
    if (ui_Gscale != NULL) {
        char gscale_text[16];  // Buffer for formatted text
        snprintf(gscale_text, sizeof(gscale_text), "%.1f G", G_SCALE_DISPLAY);
        lv_label_set_text(ui_Gscale, gscale_text);
    }

    // Initialize stationary tracking
    last_x_display = center_x;
    last_y_display = center_y;
    last_position_change_time = millis();        

    USBSerial.println("G-meter display elements created");
    USBSerial.printf("Free heap: %d bytes, Free PSRAM: %d bytes\n", 
                ESP.getFreeHeap(), ESP.getFreePsram());
}


//***************************************************************************************************
// Button event handler for G-meter display
void buttonGmeter_event_handler(lv_event_t * e) {
    lv_event_code_t code = lv_event_get_code(e);
    
    if (code == LV_EVENT_CLICKED) {
        diagnet::event("UI_ACTION", "action=gmeter result=processed");
        USBSerial.println("G-meter button clicked");

        // Don't reload if already on Screen3
        if (lv_scr_act() == ui_Screen3) {
            USBSerial.println("Already on Screen3, ignoring button click");
            return;
        }        

        // Load Screen3 - The SCREEN_LOADED event will trigger createGMeterUI()
        lv_disp_load_scr(ui_Screen3);        
    }
}


//***************************************************************************************************
// Event handler for Screen 3 (G-meter display)
void screen3_event_handler(lv_event_t * e) {
    lv_event_code_t code = lv_event_get_code(e);
    
    // Only build UI when fully loaded (not during initialization if not active)
    if (code == LV_EVENT_SCREEN_LOADED) {
       createGMeterUI();
    }
    else if (code == LV_EVENT_SCREEN_UNLOAD_START) {
        USBSerial.println("Screen 3 Unloading: Cleaning up G-meter objects and resetting pointers");
        
        // Delete the single parent container, which will delete all children
        if (ui_gMeterContainer != NULL) {
            lv_obj_del(ui_gMeterContainer);
        }
        
        // Set ALL associated global pointers to NULL to prevent dangling pointer crashes.
        ui_gMeterContainer = NULL;
        // ... (other NULL resets are handled by child deletion, but safety is good)
        ui_gMeterCircle = NULL;
        ui_gMeterInnerCircle = NULL;
        ui_gMeterAxisV = NULL;
        ui_gMeterAxisH = NULL;
        ui_gMeterDot = NULL;

        for (int i = 0; i < TRAIL_LENGTH; i++) {
            ui_gMeterTrail[i] = NULL;
        }
        // Reset tick mark pointers
        for (int i = 0; i < TOTAL_TICK_MARKS; i++) {
            ui_gMeterTicks[i] = NULL;
        }
    }
}


//***************************************************************************************************
/* Display flushing */
void my_disp_flush(lv_disp_drv_t *disp, const lv_area_t *area, lv_color_t *color_p) {
  uint32_t w = (area->x2 - area->x1 + 1);
  uint32_t h = (area->y2 - area->y1 + 1);

#if (LV_COLOR_16_SWAP != 0)
  gfx->draw16bitBeRGBBitmap(area->x1, area->y1, (uint16_t *)&color_p->full, w, h);
#else
  gfx->draw16bitRGBBitmap(area->x1, area->y1, (uint16_t *)&color_p->full, w, h);
#endif

  lv_disp_flush_ready(disp);
}


//***************************************************************************************************
void increase_lvgl_tick(void *arg) {
  /* Tell LVGL how many milliseconds has elapsed */
  lv_tick_inc(LVGL_TICK_PERIOD_MS);
}


//***************************************************************************************************
// Interrupts wake an idle pointer; contact state comes from the controller, not IRQ cadence.
static bool touchContactActive = false;
static bool touchAwaitingRelease = false;
static uint32_t touchRecoveryAt = 0;
static uint8_t touchBadCoordinates = 0;
static int32_t touchLastX = 0, touchLastY = 0;
static uint32_t touchLastGoodAt = 0;
static bool touchCancelReported = false;
static uint32_t touchCancelReportAt = 0;
static void cancelTouchContact(const char* reason) {
  touchContactActive = false;
  touchAwaitingRelease = true;
  touchRecoveryAt = millis();
  touchBadCoordinates = 0;
  // Returning REL with wait_release sends PRESS_LOST, clearing the pressed style
  // and informing the handler, without RELEASED/CLICKED. A reset would skip that.
  lv_indev_t* input = lv_indev_get_act();
  if (input) lv_indev_wait_release(input);
  if (!touchCancelReported || uint32_t(millis()-touchCancelReportAt) >= 5000) {
    touchCancelReported = true; touchCancelReportAt = millis();
    diagnet::event("TOUCH_CANCEL", "reason=%s", reason);
    USBSerial.printf("[TOUCH CANCEL] reason=%s\n", reason);
  }
}
/*Read the touchpad*/
void my_touchpad_read(lv_indev_drv_t *indev_driver, lv_indev_data_t *data) {
  data->state = LV_INDEV_STATE_REL;
  if (!FT3168) return;
  // After a failed sample, wait for a verified lift. Throttle recovery even if IRQ stays low.
  if (touchAwaitingRelease && uint32_t(millis()-touchRecoveryAt) < 50) return;
  if (digitalRead(TP_INT) == LOW) FT3168->IIC_Interrupt_Flag = true;
  if (!touchContactActive && !touchAwaitingRelease && !FT3168->IIC_Interrupt_Flag) return;
  if (!i2c_mutex || xSemaphoreTakeRecursive(i2c_mutex, pdMS_TO_TICKS(10)) != pdTRUE) {
    cancelTouchContact("mutex"); return;
  }
  // Consume the observed signal BEFORE reading, so a new IRQ during I2C remains pending.
  FT3168->IIC_Interrupt_Flag = false;
  const int32_t touchPoints = FT3168->IIC_Read_Device_Value(FT3168->Arduino_IIC_Touch::Value_Information::TOUCH_FINGER_NUMBER);
  if (touchPoints == 0) {
    xSemaphoreGiveRecursive(i2c_mutex);
    touchContactActive = false;
    touchAwaitingRelease = false;
    touchBadCoordinates = 0;
    return; // A verified lift is the ordinary release/click path.
  }
  if (touchPoints < 0 || touchPoints > 2) {
    xSemaphoreGiveRecursive(i2c_mutex);
    cancelTouchContact("count"); return;
  }
  if (touchAwaitingRelease) {
    xSemaphoreGiveRecursive(i2c_mutex);
    touchRecoveryAt = millis();
    return; // Do not acquire another screen/button until that same finger has lifted.
  }
  const int32_t touchX = FT3168->IIC_Read_Device_Value(FT3168->Arduino_IIC_Touch::Value_Information::TOUCH_COORDINATE_X);
  const int32_t touchY = FT3168->IIC_Read_Device_Value(FT3168->Arduino_IIC_Touch::Value_Information::TOUCH_COORDINATE_Y);
  xSemaphoreGiveRecursive(i2c_mutex);
  if (touchX < 0 || touchX >= screenWidth || touchY < 0 || touchY >= screenHeight) {
    if (!touchContactActive) return; // Ignore a bad first point; no gesture was acquired.
    // Bridge brief coordinate noise only while the count still confirms contact.
    // Bound both the number of samples and their age; never extend a stale point forever.
    if (++touchBadCoordinates <= 5 && uint32_t(millis()-touchLastGoodAt) <= 50) {
      data->state = LV_INDEV_STATE_PR;
      data->point.x = touchLastX;
      data->point.y = touchLastY;
      return;
    }
    cancelTouchContact("coordinates"); return;
  }
  touchBadCoordinates = 0;
  touchLastX = touchX; touchLastY = touchY; touchLastGoodAt = millis();
  touchContactActive = true;
  logRetrievalTouch();
  data->state = LV_INDEV_STATE_PR;
  data->point.x = touchX;
  data->point.y = touchY;
}


//***************************************************************************************************
void updatePowerDisplay(String powerStr) {
    String displayText = LV_SYMBOL_HOME " " + powerStr + " W";
    lv_label_set_text(ui_labelPowerValue, displayText.c_str());
}


//***************************************************************************************************
void updateEnergyDisplay(String energyStr) {
    String displayText = energyStr;
    lv_label_set_text(ui_labelEnergyValue, displayText.c_str());
}


//***************************************************************************************************
void callbackMqtt(char* topic, byte* payload, unsigned int length) {
    diagnet::inbound(!strcmp(topic, HILO_POWER) ? "power" : !strcmp(topic, HILO_ENERGY) ? "energy" : "other");
    String topicString = topic;
    
    // Safely extract payload
    String payloadString = "";
    for (unsigned int i = 0; i < length; i++) {
        payloadString += (char)payload[i];
    }
    payloadString.trim();
    
    // Image request handling
    if (topicString == MQTT_IMAGE_TOPIC) {
        if (payloadString == "latest") {
            // fromNotification = true: the server publishes this after serving /esp32/new, so
            // the unit that pressed the button gets a notification for the image it already
            // has. The fetcher drops it if an image landed a moment ago.
            // Remote image push disabled. See docs/remote_image_push_disabled.md
            // requestLatestImage(true);
        } else {
            diagnet::imageNotification("ignored_payload");
        }
    }
    // Power handling
    else if (topicString == HILO_POWER) {
        //USBSerial.print("Power: ");
        //USBSerial.println(payloadString);
        updatePowerDisplay(payloadString);
    }
    // Energy handling
    else if (topicString == HILO_ENERGY) {
        //USBSerial.print("Energy: ");
        //USBSerial.println(payloadString);
        updateEnergyDisplay(payloadString);
    }
}


//***************************************************************************************************
// Per-iteration UI/sensor work used by the keep-alive sub-loops in scanForSSID(),
// connectToWiFi(), and the retry delay in attemptWiFiConnection(). Mirrors the
// per-tick essentials of the main loop() so screens the user can navigate to
// before setup() finishes (G-meter, inclinometer) stay live during the WiFi
// retry budget. Excludes MQTT, image-fetcher, and shutdown/sleep checks - those
// only make sense from the real loop() once setup is complete. Rate-limited
// updates share the same global timestamps as loop(), so there is no double-update
// once loop() takes over.
//***************************************************************************************************
void runBackgroundTick() {
  otaVerifyKick();  // Recovery guard on a pending boot (plan 3.11); also covers setup's WiFi loops
  netMainTick();
  if (diagnosticsHealthDue()) {
    DiagnosticsHealth health;
    health.wifi = WiFi.status() == WL_CONNECTED;
    health.mqtt = netIsMqttConnected();
    health.rssi = health.wifi ? WiFi.RSSI() : 0;
    health.usbPower = vbusPresent;
    health.battery = batteryConnected;
    health.batteryMv = batteryConnected ? uint16_t(batteryVoltage * 1000.0f) : 0;
    lv_obj_t* screen = lv_scr_act();
    health.screen = screen == ui_Screen1 ? 1 : screen == ui_Screen2 ? 2 :
                    screen == ui_Screen3 ? 3 : screen == ui_InclinometerScreen ? 4 : 0;
    health.live = videoStreamActive();
    health.image = imageFetcherIsBusy() && !health.live;
    health.moving = g_isCurrentlyMoving;
    diagnet::health(health);
    netMqttHealth(health);
    diagop::health(health);
    diagnosticsUpdateHealth(health);
  }
  updateImuData();
  updateMotionState();
  lv_obj_t* observedScreen = lv_scr_act();
  diagop::observe(observedScreen == ui_Screen1 ? 1 : observedScreen == ui_Screen2 ? 2 :
    observedScreen == ui_Screen3 ? 3 : observedScreen == ui_InclinometerScreen ? 4 :
    observedScreen == ui_calibrationScreen ? 5 : 0, vbusPresent, g_isCurrentlyMoving);
  updateGMeterDisplay(imuGetAccelInertialVert(), imuGetAccelInertialHoriz());

  if (millis() - lastBatteryUpdate >= 200) {
    lastBatteryUpdate = millis();
    updateBatteryInfo();
    updateMotionStatusUI();
    updateBatteryInfoUI();
  }

  if (millis() - lastConnectionUpdate >= 1000) {
    lastConnectionUpdate = millis();
    updateConnectionStatusUI();
  }

  unsigned long current_millis = millis();
  if (current_millis - last_inclinometer_display_update >= INCLINOMETER_DISPLAY_INTERVAL) {
    updateInclinometerDisplay();
    last_inclinometer_display_update = current_millis;
  }

  logRetrievalTick(); // Also service idle/link exits inside Wi-Fi recovery keep-alive.
  logRetrievalUiTick();
  { diagmqtt::Call service(diagmqtt::Service::Ui); lv_timer_handler(); }
}


//***************************************************************************************************
//***************************************************************************************************
// Main-task only. Priority roles select network numbers, never broker role indices.
int joinedMqttNetwork(const String& joined) {
  if (!joined.length()) return 0;
  if (primarySsid && joined == primarySsid) return primaryNetworkNum;
  if (secondarySsid && joined == secondarySsid) return secondaryNetworkNum;
  return 0;
}
bool configureMqttFromJoinedWifi(int requested, bool initial) {
  if (g_mqttConfiguredFromWifi) return true;
  int actual=0;
  if (WiFi.status() == WL_CONNECTED) {
    const String joined=WiFi.SSID();
    actual=joinedMqttNetwork(joined);
    if (WiFi.status() != WL_CONNECTED) actual=0;
  }
  // Coalesce unchanged outcomes (including repeated unknown/empty association).
  static int lastActual=-1, lastRequested=-1;
  static bool lastInitial=false;
  if (actual!=lastActual || requested!=lastRequested || initial!=lastInitial) {
    diagnet::event("MQTT_PROFILE_SELECT",
      "source=%s requested=%d actual=%d result=%s mismatch=%u",
      initial ? "initial" : "late",requested,actual,
      actual ? "configured" : "deferred",requested!=0 && actual!=0 && requested!=actual);
    lastActual=actual; lastRequested=requested; lastInitial=initial;
  }
  if (!actual) return false;
  netConfigureMqttClient(actual);
  g_mqttConfiguredFromWifi=true;
  return true;
}

bool connectToWiFi(int connection) {      // connection is either 1 for wifi1 or 2 for wifi2
  bool connected = false;
  char context[48]; snprintf(context, sizeof(context), "connection=%d", connection);
  diagnet::Span association("wifi_wait", diag::Phase::WifiSetup, context);

  USBSerial.println("Connecting to WiFi");

  for (int i = 0; i < 30 && !connected; i++) {   // Loop for a maximum of 6 seconds, 12
      USBSerial.print(".");
      runBackgroundTick();      // Keep IMU, G-meter, inclinometer, battery, and LVGL alive

      delay(500);
      
      // Check WiFi status and print detailed status messages
      wl_status_t wifiStatus = WiFi.status();
      
      switch (wifiStatus) {
        case WL_IDLE_STATUS:
          USBSerial.println("WiFi is idle, waiting for connection...");
          break;
        case WL_NO_SSID_AVAIL:
          USBSerial.println("Specified SSID not available.");
          break;
        case WL_CONNECT_FAILED:
          USBSerial.println("Connection failed. Check credentials or signal strength.");
          break;
        case WL_CONNECTION_LOST:
          USBSerial.println("Connection lost, retrying...");
          break;
        case WL_DISCONNECTED:
          USBSerial.println("WiFi disconnected, attempting to reconnect...");
          break;
        case WL_CONNECTED:
          connected = true;
          break;
        default:
          USBSerial.println("Unknown WiFi status.");
          break;
      }
  }

  association.end(connected, int(WiFi.status()));
  if (connected) {
    USBSerial.println("");
    USBSerial.println("WiFi connected.");
    USBSerial.print("SSID: ");
    USBSerial.println(WiFi.SSID());    
    USBSerial.println("IP: " + WiFi.localIP().toString());

      // Disable Wi-Fi Power Save for stability
      WiFi.setSleep(false);
      USBSerial.println("INFO: Wi-Fi Power Save disabled for stability.");

      if (configureMqttFromJoinedWifi(connection, true)) netCheckMqtt();
  } else {
    USBSerial.println("Failed to connect to WiFi.");
  }

  return connected;
}


//***************************************************************************************************
/**
 * @brief Scans for a specific WiFi SSID in a non-blocking way.
 *
 * This function uses an asynchronous WiFi scan. It starts the scan and then enters
 * a loop that continuously updates the UI and motion state while waiting for the
 * scan to complete. This prevents the UI from freezing for several seconds.
 *
 * @param ssid The name of the WiFi network to search for.
 * @return true if the SSID was found, false otherwise or if the scan times out.
 */
bool scanForSSID(const char* ssid) {
  char context[48]; snprintf(context, sizeof(context), "profile=%s", diagnet::profile(ssid));
  diagnet::Span scan("wifi_scan", diag::Phase::WifiSetup, context);
  USBSerial.print("Starting non-blocking scan for SSID: ");
  USBSerial.println(ssid);

  // Start an ASYNCHRONOUS scan. This function returns immediately.
  WiFi.scanNetworks(true);

  unsigned long startTime = millis();
  const unsigned long SCAN_TIMEOUT = 4000; // 10-second timeout for the scan 10000

  // This is our "keep-alive" loop that runs while the scan is in progress.
  // WiFi.scanComplete() returns -1 while scanning.
  while (WiFi.scanComplete() == -1) {

    // --- KEEP UI AND SENSORS ALIVE ---
    runBackgroundTick();

    // Check if the scan has timed out
    if (millis() - startTime > SCAN_TIMEOUT) {
      USBSerial.println("\nWiFi scan timed out!");
      scan.end(false, -1); // timed out while scan still reported running
      WiFi.scanDelete(); // Clean up the scan results
      return false;
    }

    delay(50); // Wait a short moment to prevent this loop from hogging the CPU
  }

  // The scan is now complete. Let's check the results.
  int numNetworks = WiFi.scanComplete();
  USBSerial.print("\nScan complete. Found ");
  USBSerial.print(numNetworks);
  USBSerial.println(" networks.");

  bool ssidFound = false;
  for (int i = 0; i < numNetworks; i++) {
    if (WiFi.SSID(i) == ssid) {
      ssidFound = true;
      break;
    }
  }

  scan.end(ssidFound, numNetworks);
  // Clean up the memory used by the scan results
  WiFi.scanDelete();

  if (ssidFound) {
    USBSerial.println("Specified SSID found.");
  } else {
    USBSerial.println("Specified SSID not found.");
  }
  
  return ssidFound;
}


//***************************************************************************************************
// The optimized function now uses the generic 'secondary' variables
void trySecondSSID(int lastAttemptedConnection) {
    USBSerial.print("Attempting to connect to secondary network: ");
    USBSerial.println(secondarySsid);

    if (scanForSSID(secondarySsid)) {
        USBSerial.println("SSID found. Attempting to connect...");
        
        WiFi.disconnect(true); // Ensure clean state before new attempt
        delay(10);    // was ok at 1000

        diagnet::event("WIFI_BEGIN", "profile=secondary source=explicit_retry");
        WiFi.begin(secondarySsid, secondaryPassword);
        wifiTuningApply("explicit_retry");  // Beacon timeout, after every WiFi start (plan 3.2)
        if (connectToWiFi(secondaryNetworkNum)) {
            USBSerial.print("Successfully connected to Wi-Fi network: ");
            USBSerial.println(secondarySsid);
        } else {
            USBSerial.println("Failed to connect to both Wi-Fi networks.");
        }
    } else {
        USBSerial.print("SSID '");
        USBSerial.print(secondarySsid);
        USBSerial.println("' not found in scan.");
        USBSerial.println("Failed to connect to both Wi-Fi networks.");
    }
}


//***************************************************************************************************
/**
 * @brief Attempts to connect to WiFi networks with retry logic based on power source.
 *
 * When USB power is present (vbusPresent == true):
 *   - Retries WiFi connection up to 5 times with delays between attempts
 *   - Updates UI with retry count and status
 *   - After 5 failed attempts, returns false and lets the device run in
 *     local-only mode (G-meter / inclinometer). The radio's background
 *     auto-reconnect remains active.
 *   - If USB is lost during retries, falls through to the battery-only branch.
 *
 * When on battery power only (vbusPresent == false):
 *   - Makes 2 connection attempts (primary and secondary networks)
 *   - If both fail, initiates shutdown to conserve battery
 *
 * @return true if WiFi connection was successful, false otherwise
 */
bool attemptWiFiConnection() {
    diagnet::Span wifiSetup("wifi_setup", diag::Phase::WifiSetup);
    const int MAX_RETRIES = 5;  // Maximum number of retry attempts
    int retryCount = 0;
    bool connected = false;
    
    // Initial UI state before starting connection
    setConnectionStatusLabels("Connecting...", 0xFFFFFF); // White
    // Force a refresh to show "Connecting..." immediately
    for (int i = 0; i < 5; i++) { { diagmqtt::Call service(diagmqtt::Service::Ui); lv_timer_handler(); } delay(5); }
    
    while (!connected && retryCount < MAX_RETRIES) {  // MODIFIED: Added retry limit check
        retryCount++;
        diagnet::event("WIFI_RETRY", "source=setup attempt=%d usb_power=%u", retryCount, vbusPresent);
        
        // Update UI with retry count if this is a retry
        if (retryCount > 1) {
            char statusBuffer[32];
            snprintf(statusBuffer, sizeof(statusBuffer), "Retry %d/%d...", retryCount - 1, MAX_RETRIES - 1);  // MODIFIED: Show x/5 format
            setConnectionStatusLabels(statusBuffer, 0xFFB700); // Orange
            for (int i = 0; i < 5; i++) { { diagmqtt::Call service(diagmqtt::Service::Ui); lv_timer_handler(); } delay(5); }
            
            USBSerial.print("WiFi Connection Retry #");
            USBSerial.print(retryCount - 1);
            USBSerial.print(" of ");
            USBSerial.println(MAX_RETRIES - 1);
        }
        
        // Try primary network
        USBSerial.print("Attempting to connect to primary network: ");
        USBSerial.println(primarySsid);
        
        if (scanForSSID(primarySsid)) {
            diagnet::event("WIFI_BEGIN", "profile=primary source=setup");
            WiFi.begin(primarySsid, primaryPassword);
            wifiTuningApply("setup");  // Beacon timeout, after every WiFi start (plan 3.2)
            if (connectToWiFi(primaryNetworkNum)) {
                USBSerial.println("Connection successful!");
                connected = true;
                break;
            } else {
                USBSerial.println("Primary network found, but connection failed.");
            }
        } else {
            USBSerial.println("Primary network not found in scan.");
        }
        
        // If primary failed, try secondary network
        if (!connected) {
            trySecondSSID(primaryNetworkNum); // Attempt fallback
            
            // Check if secondary connection succeeded
            if (WiFi.status() == WL_CONNECTED) {
                connected = true;
                break;
            }
        }
        
        // --- CRITICAL: Check power source after failed attempt ---
        updatePowerStatus(); // Refresh vbusPresent status
        
        // Not on an unconfirmed new image: powering off before its 60 s check would make the
        // bootloader discard it at the next power-up (code review #7).
        if (!vbusPresent && !otaVerifyPending()) {
            // Battery power only - shutdown after failed attempts
            USBSerial.println("Battery power only and WiFi connection failed.");
            USBSerial.println("Initiating shutdown to conserve battery...");
            
            // Update UI before shutdown
            setConnectionStatusLabels("No WiFi - Shutdown", 0xFF0000); // Red
            for (int i = 0; i < 5; i++) { { diagmqtt::Call service(diagmqtt::Service::Ui); lv_timer_handler(); } delay(5); }
            
            delay(2000); // Show message briefly
            wifiSetup.end(false, int(WiFi.status()));
            goToShutdown(); // This function does not return
            
            // Code should never reach here, but just in case:
            return false;
        }
        
        // --- Check if max retries reached ---
        // On USB power, instead of shutting down we fall back to local-only mode
        // (G-meter / inclinometer keep working). The radio's auto-reconnect remains
        // active in the background, so WiFi may come up later in the session.
        if (retryCount >= MAX_RETRIES) {
            USBSerial.println("Maximum retry attempts reached. Continuing in local-only mode (USB powered).");

            setConnectionStatusLabels("No WiFi", 0xFF0000); // Red
            for (int i = 0; i < 5; i++) { { diagmqtt::Call service(diagmqtt::Service::Ui); lv_timer_handler(); } delay(5); }

            wifiSetup.end(false, int(WiFi.status()));
            return false;
        }
        
        // --- USB Power Present - Setup for retry ---
        USBSerial.print("USB power present. Waiting ");
        USBSerial.print(WIFI_RETRY_DELAY_MS / 1000);
        USBSerial.println(" seconds before retry...");
        
        // Non-blocking delay that keeps UI responsive
        unsigned long delayStart = millis();
        while (millis() - delayStart < WIFI_RETRY_DELAY_MS) {
            runBackgroundTick();

            // Refresh vbusPresent right before the check (runBackgroundTick only
            // calls updateBatteryInfo, which calls updatePowerStatus, every 200 ms).
            updatePowerStatus();
            if (!vbusPresent) {
                USBSerial.println("USB power removed during retry delay. Next attempt will be final.");
                break; // Exit delay early, will check vbusPresent again at loop start
            }

            delay(100); // Small delay to prevent tight loop
        }
        
        // Clean up WiFi state before next attempt
        WiFi.disconnect(true);
        delay(100);
    }
    
    wifiSetup.end(connected, int(WiFi.status()));
    return connected;
}


//***************************************************************************************************
// 1 s countdowns before calibration sampling. One flag per button; OTA pauses while either runs
// (plan 3.10, v5 G).
static bool gravityStabilizing = false;
static bool forwardStabilizing = false;
bool calibrationCountdownPending() { return gravityStabilizing || forwardStabilizing; }

//***************************************************************************************************
// GRAVITY TIMER CALLBACK
// ===========================================================
void onGravityTimerExpired(lv_timer_t * timer) {
    bool* pIsStabilizing = (bool*)timer->user_data;
    if (pIsStabilizing) *pIsStabilizing = false;
    
    // Start Logic
    calibStartGravity();
    
    // UI Update: Active Sampling
    lv_label_set_text(ui_calibStatusLabel, "Sampling... Do not move");
    lv_obj_set_style_text_color(ui_calibStatusLabel, lv_color_hex(0x00BFFF), LV_PART_MAIN); // Deep Sky Blue
    lv_bar_set_value(ui_calibProgressBar, 0, LV_ANIM_OFF);
    
    USBSerial.println("[UI] Stabilization complete. Sampling started.");
}


//***************************************************************************************************
// GRAVITY BUTTON EVENT HANDLER
// ===========================================================
void gravityCalButton_event_handler(lv_event_t * e) {
    lv_event_code_t code = lv_event_get_code(e);
    bool& isStabilizing = gravityStabilizing;

    if (code == LV_EVENT_CLICKED) {
        if (isStabilizing) return;
        if (otaActive()) return;  // No calibration start during a firmware update

        CalibState cs = calibGetState();
        if (cs == CALIB_GRAVITY_SAMPLING || 
            cs == CALIB_FORWARD_SAMPLING || 
            cs == CALIB_READY_TO_COMPUTE) {
            return; 
        }

        isStabilizing = true;
        
        // UI Update: Immediate Feedback
        lv_label_set_text(ui_calibStatusLabel, "Stabilizing... Keep Still");
        lv_obj_set_style_text_color(ui_calibStatusLabel, lv_color_hex(0xFFB700), LV_PART_MAIN); // Orange
        
        USBSerial.println("[UI] Gravity Button: Waiting 1s...");

        lv_timer_t * timer = lv_timer_create(onGravityTimerExpired, 1000, &isStabilizing);
        lv_timer_set_repeat_count(timer, 1);
    }
}


//***************************************************************************************************
// FORWARD TIMER CALLBACK
// ===========================================================
void onForwardTimerExpired(lv_timer_t * timer) {
    bool* pIsStabilizing = (bool*)timer->user_data;
    if (pIsStabilizing) *pIsStabilizing = false;
    
    // Start Logic
    calibStartForward();
    
    // UI Update: Active Sampling
    lv_label_set_text(ui_calibStatusLabel, "ACCELERATE NOW!");
    lv_obj_set_style_text_color(ui_calibStatusLabel, lv_color_hex(0x00BFFF), LV_PART_MAIN); // Deep Sky Blue
    lv_bar_set_value(ui_calibProgressBar, 0, LV_ANIM_OFF);
    
    USBSerial.println("[UI] Forward Sampling started.");
}


// ===========================================================
// FORWARD BUTTON EVENT HANDLER
// ===========================================================
void forwardCalButton_event_handler(lv_event_t * e) {
    lv_event_code_t code = lv_event_get_code(e);
    bool& isStabilizing = forwardStabilizing;

    if (code == LV_EVENT_CLICKED) {
        if (isStabilizing) return;
        if (otaActive()) return;  // No calibration start during a firmware update

        CalibState cs = calibGetState();
        if (cs == CALIB_GRAVITY_SAMPLING || 
            cs == CALIB_FORWARD_SAMPLING || 
            cs == CALIB_READY_TO_COMPUTE) {
            return;
        }

        // PREREQUISITE CHECK
        if (!calibHasGravity()) {
            // UI Update: Error Feedback
            lv_label_set_text(ui_calibStatusLabel, "Error: Do Gravity Step First!");
            lv_obj_set_style_text_color(ui_calibStatusLabel, lv_color_hex(0xFF0000), LV_PART_MAIN); // Red
            USBSerial.println("[UI] Error: Missing Gravity Data.");
            return;
        }

        isStabilizing = true;
        
        // UI Update: Immediate Feedback
        lv_label_set_text(ui_calibStatusLabel, "Get Ready... Accel in 1s");
        lv_obj_set_style_text_color(ui_calibStatusLabel, lv_color_hex(0xFFB700), LV_PART_MAIN); // Orange
        
        USBSerial.println("[UI] Forward Button: Waiting 1s...");

        lv_timer_t * timer = lv_timer_create(onForwardTimerExpired, 1000, &isStabilizing);
        lv_timer_set_repeat_count(timer, 1);
    }
}


//***************************************************************************************************
void updateCalibration() {
  static CalibState prevCalibState = CALIB_IDLE;
  CalibState currentState = calibGetState();

  // ---------------------------------------------------------
  // 1. HANDLE STATE TRANSITIONS (Success/Failure)
  // ---------------------------------------------------------
  if (currentState != prevCalibState) {
      
      // --- CASE 1: Gravity Calibration Finished ---
      if (prevCalibState == CALIB_GRAVITY_SAMPLING && currentState == CALIB_IDLE) {
          if (calibHasGravity()) {
              calibSaveGravityToNvs(); 
              USBSerial.println("[Main] Gravity/Scale Saved!");
              
              // UI Success
              lv_label_set_text(ui_calibStatusLabel, "Gravity Step Complete!");
              lv_obj_set_style_text_color(ui_calibStatusLabel, lv_color_hex(0x00FF00), LV_PART_MAIN); // Green
              lv_bar_set_value(ui_calibProgressBar, 100, LV_ANIM_ON);
          }
      }

      // --- CASE 2: Forward Calibration Finished ---
      else if (currentState == CALIB_READY_TO_COMPUTE) {
          if (calibComputeRotation()) {
              calibSaveRotationToNvs(); 
              USBSerial.println("[Main] Rotation Saved!");
              
              // UI Success
              lv_label_set_text(ui_calibStatusLabel, "Calibration Success!");
              lv_obj_set_style_text_color(ui_calibStatusLabel, lv_color_hex(0x00FF00), LV_PART_MAIN); // Green
              lv_bar_set_value(ui_calibProgressBar, 100, LV_ANIM_ON);
          } else {
              USBSerial.println("[Main] Computation Failed.");
              // UI Logic Error
              lv_label_set_text(ui_calibStatusLabel, "Computation Failed");
              lv_obj_set_style_text_color(ui_calibStatusLabel, lv_color_hex(0xFF0000), LV_PART_MAIN); // Red
              lv_bar_set_value(ui_calibProgressBar, 0, LV_ANIM_OFF);
          }
          // The computation leaves DONE or ERROR; record it so CASE 3 does not
          // replace "Computation Failed" on the next pass.
          currentState = calibGetState();
      } 
      
      // --- CASE 3: Error Occurred ---
      else if (currentState == CALIB_ERROR) {
            USBSerial.println("[Main] Calibration Error.");
            
            // UI Error
            lv_label_set_text(ui_calibStatusLabel, "Calibration Failed - Try Again");
            lv_obj_set_style_text_color(ui_calibStatusLabel, lv_color_hex(0xFF0000), LV_PART_MAIN); // Red
            lv_bar_set_value(ui_calibProgressBar, 0, LV_ANIM_OFF);
      }

      prevCalibState = currentState;
  }
  
  // ---------------------------------------------------------
  // 2. HANDLE PROGRESS BAR (Continuous Update)
  // ---------------------------------------------------------
  // Simplified: Let the library do the math!
  if (currentState == CALIB_GRAVITY_SAMPLING || currentState == CALIB_FORWARD_SAMPLING) {
      uint8_t percent = calibGetProgressPercent();
      lv_bar_set_value(ui_calibProgressBar, percent, LV_ANIM_OFF);
  }
}


//***************************************************************************************************
void updateGMeterDisplay(float vert, float horiz) {
  // Calculate center and radius
  int center_x = WIDTH_DISPLAY / 2;   // 224
  int center_y = HEIGHT_DISPLAY / 2;  // 184
  int radius = HEIGHT_DISPLAY / 2;    // 184
  
  // Calculate raw display coordinates (may be outside circle)
  // Invert horiz and vert signs for inertial display
  int x_raw = center_x - (int)((WIDTH_DISPLAY * -horiz) / (2.0 * G_SCALE_DISPLAY));
  int y_raw = center_y - (int)((HEIGHT_DISPLAY * -vert) / (2.0 * G_SCALE_DISPLAY));
  
  // Calculate distance from center
  float dx = x_raw - center_x;
  float dy = y_raw - center_y;
  float distance = sqrt(dx * dx + dy * dy);
  
  // Constrain to circle boundary if outside
  int x_display, y_display;
  if (distance > radius) {
    // Scale back to circle edge, preserving direction
    float scale = radius / distance;
    x_display = center_x + (int)(dx * scale);
    y_display = center_y + (int)(dy * scale);
  } else {
    // Inside circle, use raw position
    x_display = x_raw;
    y_display = y_raw;
  }
  
  // Update G-meter dot position (only if on Screen3 and dot exists)
  if (lv_scr_act() == ui_Screen3 && ui_gMeterDot != NULL) {
    lv_obj_set_pos(ui_gMeterDot, x_display - 15, y_display - 15);  // Center 30px dot
    
    // Detect if position changed significantly (> 2 pixels)
    bool position_changed = (abs(x_display - last_x_display) > 1) || 
                           (abs(y_display - last_y_display) > 1);
    
    if (position_changed) {
      // Position changed - update trail
      last_position_change_time = millis();
      
      // Shift trail position history (newest to oldest)
      for (int i = TRAIL_LENGTH - 1; i > 0; i--) {
        trail_pos_x[i] = trail_pos_x[i - 1];
        trail_pos_y[i] = trail_pos_y[i - 1];
      }
      trail_pos_x[0] = last_x_display;
      trail_pos_y[0] = last_y_display;
      
      // Update trail dot positions and set full opacity
      for (int i = 0; i < TRAIL_LENGTH; i++) {
        if (ui_gMeterTrail[i] != NULL) {
          lv_obj_set_pos(ui_gMeterTrail[i], trail_pos_x[i] - 10, trail_pos_y[i] - 10);  // Center 20px dot
          lv_obj_set_style_bg_opa(ui_gMeterTrail[i], trail_opacity[i] * 255 / 100, LV_PART_MAIN);
        }
      }
      
      // Store current position for next comparison
      last_x_display = x_display;
      last_y_display = y_display;
      
    } else {
      // Position hasn't changed - check if we should fade trail
      unsigned long stationary_time = millis() - last_position_change_time;
      
      if (stationary_time > 500) {  // Start fading after 500ms of being stationary
        // Calculate fade factor (0.0 to 1.0)
        float fade_duration = 700.0;  // Fade over 700ms
        float fade_progress = min(1.0f, (stationary_time - 500) / fade_duration);
        
        // Fade out trail dots
        for (int i = 0; i < TRAIL_LENGTH; i++) {
          if (ui_gMeterTrail[i] != NULL) {
            int current_opacity = trail_opacity[i] * (1.0 - fade_progress);
            lv_obj_set_style_bg_opa(ui_gMeterTrail[i], current_opacity * 255 / 100, LV_PART_MAIN);
          }
        }
      }
    }

    // ================================================================
    //   PEAK-HOLD G-FORCE (adjustable interval)
    // ================================================================
    const unsigned long GMETER_PEAK_INTERVAL_MS = 2000;   // 1 second

    // Static state (retains value between calls)
    static unsigned long last_peak_update_time = 0;
    static float peak_g = 0.0f;

    // Compute horizontal-plane G magnitude
    float g_current = sqrtf(vert * vert + horiz * horiz);

    // Track peak value inside interval
    if (g_current > peak_g)
        peak_g = g_current;

    // Update every GMETER_PEAK_INTERVAL_MS
    unsigned long now = millis();
    if (now - last_peak_update_time >= GMETER_PEAK_INTERVAL_MS) {
        last_peak_update_time = now;

        // Update label
        char g_text[16];
        snprintf(g_text, sizeof(g_text), "%.02f", peak_g);
        lv_label_set_text(ui_screen3braking, g_text);

        // Reset for next window
        peak_g = 0.0f;
    }

  }
}


//***************************************************************************************************
// ========== INCLINOMETER FUNCTIONS ==========
//***************************************************************************************************
// Event handler for Inclinometer/Calibration Screen
// Resets the calibration UI when the user enters the screen
void screenInclinometer_event_handler(lv_event_t * e) {
    lv_event_code_t code = lv_event_get_code(e);

    if (code == LV_EVENT_SCREEN_LOADED) {
        // Only reset if we are NOT currently in the middle of a calibration
        // (Just in case the user somehow switched screens during the 5s wait)
        CalibState cs = calibGetState();
        
        if (cs == CALIB_IDLE || cs == CALIB_DONE || cs == CALIB_ERROR) {
            USBSerial.println("Calibration Screen Loaded: Resetting UI elements");
            
            // Reset Label to Neutral
            lv_label_set_text(ui_calibStatusLabel, "Ready to Calibrate");
            lv_obj_set_style_text_color(ui_calibStatusLabel, lv_color_hex(0xFFFFFF), LV_PART_MAIN); // White
            
            // Reset Progress Bar
            lv_bar_set_value(ui_calibProgressBar, 0, LV_ANIM_OFF);
        }
    }
}

//***************************************************************************************************
void updateInclinometerDisplay() {
  // Only update if the inclinometer screen is active
  if (lv_scr_act() != ui_InclinometerScreen) return;
  
  unsigned long start_time = millis();

  // Only update if inclinometer is initialized
  if (!inclinometer_initialized) return;
  
  // Static variables to remember last displayed values
  static char last_pitch_str[20] = "";
  static char last_roll_str[20] = "";
  static float last_pitch_rotation = 0.0;
  static float last_roll_rotation = 0.0;
  
  // Format pitch string (no leading zero)
  char pitch_str[20];
  int pitch_int = abs((int)pitch_angle);
  int pitch_dec = (int)(abs(pitch_angle) * 10) % 10;
  char pitch_sign = (pitch_angle >= 0) ? '+' : '-';
  sprintf(pitch_str, "%c%d.%d°", pitch_sign, pitch_int, pitch_dec);  // Changed %02d to %d
  
  // Only update label if text changed
  if (strcmp(pitch_str, last_pitch_str) != 0) {
    lv_label_set_text(ui_PitchLabel, pitch_str);
    strcpy(last_pitch_str, pitch_str);
  }
  
  // Only update image rotation if changed by more than 1 degree
  if (abs(pitch_angle - last_pitch_rotation) > 1.0) {
    lv_img_set_angle(ui_PitchCarImage, (int16_t)(pitch_angle * 10));
    last_pitch_rotation = pitch_angle;
  }
  
  // Format roll string (no leading zero)
  char roll_str[20];
  int roll_int = abs((int)roll_angle);
  int roll_dec = (int)(abs(roll_angle) * 10) % 10;
  char roll_sign = (roll_angle >= 0) ? '+' : '-';
  sprintf(roll_str, "%c%d.%d°", roll_sign, roll_int, roll_dec);  // Changed %02d to %d
  
  // Only update label if text changed
  if (strcmp(roll_str, last_roll_str) != 0) {
    lv_label_set_text(ui_RollLabel, roll_str);
    strcpy(last_roll_str, roll_str);
  }
  
  // Only update image rotation if changed by more than 1 degree
  if (abs(roll_angle - last_roll_rotation) > 1.0) {
    lv_img_set_angle(ui_RollCarImage, (int16_t)(roll_angle * 10));
    last_roll_rotation = roll_angle;
  }
  unsigned long end_time = millis();
  unsigned long duration = end_time - start_time;
  if (duration > 10) {  // Only print if took more than 10ms
    Serial.print("Display update took: ");
    Serial.print(duration);
    Serial.println(" ms");
  }
}


//***************************************************************************************************
void Arduino_IIC_Touch_Interrupt(void) {
  if (FT3168) { // Safety check: ensure object exists before using it
    FT3168->IIC_Interrupt_Flag = true;
  }
}


//***************************************************************************************************
void adcOn() {
  if (i2c_mutex && xSemaphoreTakeRecursive(i2c_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
    pmic.enableTemperatureMeasure();
    pmic.enableBattDetection();
    pmic.enableVbusVoltageMeasure();
    pmic.enableBattVoltageMeasure();
    pmic.enableSystemVoltageMeasure();
    xSemaphoreGiveRecursive(i2c_mutex);  
  }
  adc_switch = true;
}


//***************************************************************************************************
void adcOff() {
  if (i2c_mutex && xSemaphoreTakeRecursive(i2c_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
    pmic.disableTemperatureMeasure();
    pmic.disableBattDetection();
    pmic.disableVbusVoltageMeasure();
    pmic.disableBattVoltageMeasure();
    pmic.disableSystemVoltageMeasure();
    xSemaphoreGiveRecursive(i2c_mutex);  
  }
  adc_switch = false;
}


//***************************************************************************************************
// Fresh VBUS reading for the OTA module: 1 present, 0 absent, -1 unknown. pmic.isVbusIn() hides
// I2C errors (a failed read looks like a set bit), so read both status registers directly
// (plan 3.3). Main task only, like every i2c_mutex user.
int readVbusChecked() {
  if (!i2c_mutex || xSemaphoreTakeRecursive(i2c_mutex, pdMS_TO_TICKS(20)) != pdTRUE) return -1;
  const int status1 = pmic.readRegister(XPOWERS_AXP2101_STATUS1);
  const int status2 = pmic.readRegister(XPOWERS_AXP2101_STATUS2);
  xSemaphoreGiveRecursive(i2c_mutex);
  if (status1 < 0 || status2 < 0) return -1;
  const bool vbusGood = status1 & (1 << 5);
  const bool vbusIn = (status2 & (1 << 3)) == 0;
  return vbusGood && vbusIn ? 1 : 0;
}


//***************************************************************************************************
void updatePowerStatus() {
  static bool prevVbusPresent = false;  // Track previous state to detect transitions
  
  // START MUTEX PROTECTION
  if (i2c_mutex && xSemaphoreTakeRecursive(i2c_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      vbusPresent = pmic.isVbusIn();
      batteryConnected = pmic.isBatteryConnect();
      xSemaphoreGiveRecursive(i2c_mutex);
  }

  // Detect USB connection (wasn't present, now is)
  if (vbusPresent && !prevVbusPresent) {
    usbWasEverPresent = true;
    usbDisconnectedTime = 0;  // Reset disconnect timer
    allowSleep = false;  // Prevent sleeping when USB is present
    USBSerial.println("USB Power Connected - Sleep disabled");
  }
  
  // Detect USB disconnection (was present, now isn't)
  if (!vbusPresent && prevVbusPresent && usbWasEverPresent) {
    logRetrievalExit("usb_power_lost"); // Main task: immediate on observed VBUS loss.
    usbDisconnectedTime = millis();  // Record when USB was lost
    allowSleep = true;  // ADD THIS LINE - Enable sleep after USB loss
    USBSerial.println("USB Power Disconnected - Starting grace period with motion monitoring");
  }
  
  prevVbusPresent = vbusPresent;  // Save current state for next comparison
}


//***************************************************************************************************
void updateBatteryInfo() {
  updatePowerStatus();

  // START MUTEX PROTECTION for the rest
  if (i2c_mutex && xSemaphoreTakeRecursive(i2c_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
    if (adc_switch) {
      batteryVoltage = pmic.getBattVoltage() / 1000.0; // Convert to volts

      if (batteryVoltage < 2.4) {
        batteryConnected = false;
      }

      if (batteryConnected) {
        int battPercent = pmic.getBatteryPercent();
        batteryPercent = String(battPercent) + "%";
      } else {
        batteryVoltage = 0.0; // Clean up the display value for the "No Battery" case.
        batteryPercent = "N/A";
      }
    } else {
      // If ADC is off, assume no battery connection.
      batteryConnected = false;
      batteryVoltage = 0.0;
      batteryPercent = "N/A";
    }
    xSemaphoreGiveRecursive(i2c_mutex);
  }
}


//***************************************************************************************************
// One composer for the voltage label: the battery voltage, plus the IP while the update page is
// reachable ("4.11V - 172.20.10.2"), the IP alone without a battery (OTA plan 3.9). Runs on every
// call, outside updateBatteryInfoUI()'s early return, so IP and listener changes show at once.
static void updateVoltageLabel() {
  static float shownVoltage = -1.0f;
  static char shown[40] = "\x01";  // Never equal to the first composition
  if (fabsf(batteryVoltage - shownVoltage) > 0.01f) shownVoltage = batteryVoltage;
  const char* ip = otaVisibleIp();
  char text[40];
  if (batteryConnected && ip) snprintf(text, sizeof(text), "%.2fV - %s", shownVoltage, ip);
  else if (batteryConnected) snprintf(text, sizeof(text), "%.2fV", shownVoltage);
  else snprintf(text, sizeof(text), "%s", ip ? ip : "");
  if (strcmp(text, shown)) {
    strcpy(shown, text);
    lv_label_set_text(ui_labelBatteryVoltage, text);
  }
}


//***************************************************************************************************
/**
 * @brief Updates the LVGL labels with the latest battery information.
 *
 * This function should be called repeatedly. It efficiently checks for changes
 * in the battery state and only updates the UI labels when necessary.
 *
 * Assumes you have created the following labels in SquareLine Studio:
 * - ui_labelBatteryPercent
 * - ui_labelBatteryVoltage
 * - ui_labelBatteryStatus
 */
void updateBatteryInfoUI() {
  // Static variables to store the previous state sent to the UI.
  static String prevUiPercent = "";
  static String prevUiStatus = "";

  updateVoltageLabel();

  // Get the current charging state with mutex protection
  bool isCharging = false;
  if (i2c_mutex && xSemaphoreTakeRecursive(i2c_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      isCharging = pmic.isCharging();
      xSemaphoreGiveRecursive(i2c_mutex);
  }
  
  String currentStatus = "";

  // Determine the current status string.
  if (batteryConnected) {
    if (isCharging) {
      currentStatus = "Charging";
    } else {
      currentStatus = "On Battery";
    }
  } else {
    if (vbusPresent) {
      currentStatus = "USB Power";
    } else {
      currentStatus = "No Power";
    }
  }

  // Check if any UI-relevant value has changed.
  bool uiShouldUpdate = (batteryPercent != prevUiPercent) ||
                        (currentStatus != prevUiStatus);

  // If nothing has changed, exit the function early.
  if (!uiShouldUpdate) {
    return;
  }

  // --- Logic to update the UI labels based on the new state ---

  // Update battery Label with icon
  if (batteryPercent != prevUiPercent) {
      if (batteryConnected) {
          // Determine which battery icon to use based on percentage
          const char* batteryIcon;
          int percent = batteryPercent.substring(0, batteryPercent.length() - 1).toInt(); // Remove '%' and convert
          
          if (percent >= 80) {
              batteryIcon = LV_SYMBOL_BATTERY_FULL;
          } else if (percent >= 60) {
              batteryIcon = LV_SYMBOL_BATTERY_3;
          } else if (percent >= 40) {
              batteryIcon = LV_SYMBOL_BATTERY_2;
          } else if (percent >= 20) {
              batteryIcon = LV_SYMBOL_BATTERY_1;
          } else {
              batteryIcon = LV_SYMBOL_BATTERY_EMPTY;
          }
          
          String displayText = String(batteryIcon);
          lv_label_set_text(ui_batText, displayText.c_str());
          lv_label_set_text(ui_labelBatteryPercent, batteryPercent.c_str());
      } else {
          lv_label_set_text(ui_batText, LV_SYMBOL_BATTERY_EMPTY);
          lv_label_set_text(ui_labelBatteryPercent, ""); // Show placeholder if no battery
      }

      prevUiPercent = batteryPercent;
  }

  // Voltage label: updateVoltageLabel() above

  // Update Status Label and Color
  if (currentStatus != prevUiStatus) {
    lv_label_set_text(ui_labelBatteryStatus, currentStatus.c_str());
    if (currentStatus == "Charging") {
      lv_obj_set_style_text_color(ui_labelBatteryStatus, lv_color_hex(0x00FF00), LV_PART_MAIN); // Green
    } else if (currentStatus == "USB Power") {
      lv_obj_set_style_text_color(ui_labelBatteryStatus, lv_color_hex(0x00FFFF), LV_PART_MAIN); // Cyan
    } else {
      lv_obj_set_style_text_color(ui_labelBatteryStatus, lv_color_hex(0xFFFFFF), LV_PART_MAIN); // White (Default)
    }
    prevUiStatus = currentStatus;
  }
}


//***************************************************************************************************
/**
 * @brief Updates the connection status label on the UI.
 *
 * Checks the current state of WiFi and MQTT and updates a dedicated label
 * with concise, color-coded status messages. It only redraws the label
 * when the connection state actually changes.
 * All three SquareLine labels are created by ui_init() and kept for the boot.
 */
void updateConnectionStatusUI() {
    static int prev_wifi_status = -1;
    static bool prev_mqtt_status = false;

    if (otaActive()) return;  // MQTT is stopped on purpose during a firmware update

    // Get the current status
    int current_wifi_status = WiFi.status();
    bool current_mqtt_status = netIsMqttConnected();

    // Exit early if nothing has changed
    if (current_wifi_status == prev_wifi_status && current_mqtt_status == prev_mqtt_status) {
        return;
    }

    // Log visible connection transitions once; the serial monitor supplies timestamps.
    // Ignore changes between disconnected Wi-Fi status codes to avoid repeated OFFLINE lines.
    if (prev_wifi_status == -1 ||
        (current_wifi_status == WL_CONNECTED) != (prev_wifi_status == WL_CONNECTED) ||
        current_mqtt_status != prev_mqtt_status) {
        diagnet::event("UI_CONNECTION", "color=%s wifi=%u mqtt=%u source=label_update",
          current_mqtt_status ? "green" : current_wifi_status == WL_CONNECTED ? "orange" : "red",
          current_wifi_status == WL_CONNECTED, current_mqtt_status);
        const uint16_t port = netGetActivePort();
        USBSerial.printf("[NET] WiFi=%s | MQTT=%s\n",
                         current_wifi_status == WL_CONNECTED ? "CONNECTED" : "OFFLINE",
                         current_mqtt_status ? ((port == 9735 || port == 8883) ? "REMOTE CONNECTED" : "LOCAL CONNECTED")
                                             : "DISCONNECTED");
    }

    // --- A change was detected, update the label ---
    if (current_mqtt_status) {
        // Best case: MQTT is online
        uint16_t activePort = netGetActivePort();
        
        // If using secure port (9735), we are effectively Remote (even if on Connection 1 in CAR mode)
        if (activePort == 9735 || activePort == 8883) {
             setConnectionStatusLabels("MQTT Remote", 0x00FF00);
        } else {
             setConnectionStatusLabels("MQTT Local", 0x00FF00);
        }
    } else if (current_wifi_status == WL_CONNECTED) {
        // Good case: WiFi is connected, but MQTT is not (or is trying)
        setConnectionStatusLabels("WiFi Connected", 0xFFB700); // Orange
    } else {
        // Worst case: No WiFi connection
        setConnectionStatusLabels("Offline", 0xFF0000); // Red
    }

    // Save the current state for the next check
    prev_wifi_status = current_wifi_status;
    prev_mqtt_status = current_mqtt_status;
}


//***************************************************************************************************
/**
 * @brief Updates the visibility of the motion icon on the UI.
 *
 * Reads the global 'g_isCurrentlyMoving' variable and shows or hides the
 * 'ui_labelMotionIcon' accordingly. Uses a static variable to only
 * change the UI when the motion state changes.
 */
void updateMotionStatusUI() {
    static bool prev_is_moving_state = false;

    // Exit early if the state hasn't changed
    if (g_isCurrentlyMoving == prev_is_moving_state) {
        return;
    }

    if (g_isCurrentlyMoving) {
        // Show the icon if moving
        lv_obj_clear_flag(ui_labelMotionIcon, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(ui_labelMotionIcon2, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(ui_labelMotionIcon3, LV_OBJ_FLAG_HIDDEN);
    } else {
        // Hide the icon if not moving
        lv_obj_add_flag(ui_labelMotionIcon, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(ui_labelMotionIcon2, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(ui_labelMotionIcon3, LV_OBJ_FLAG_HIDDEN);
    }

    // Save the new state for the next check
    prev_is_moving_state = g_isCurrentlyMoving;
}


//***************************************************************************************************
/**
 * @brief LVGL event handler to reset the inactivity timer.
 *
 * This function is called by LVGL whenever the screen is pressed. Its sole
 * purpose is to update the 'lastActivityTime' global variable, which is
 * used to detect user inactivity for triggering deep sleep.
 * @param e Pointer to the LVGL event data.
 */
void activity_event_handler(lv_event_t * e) {
    USBSerial.println("Screen touched, resetting inactivity timer.");
    lastActivityTime = millis();
}


//***************************************************************************************************
void goToDeepSleep() {
  otaPowerDown();  // Safe no-op before otaInit()
  logRetrievalUiPowerDown();
  netShutdown();
  diagnet::event("POWER_DECISION", "action=sleep moving=%u usb=%u idle_ms=%lu", g_isCurrentlyMoving, vbusPresent, millis()-lastActivityTime);
  USBSerial.println("Preparing to enter Deep Sleep...");

  // --- Display "Sleeping..." message on the UI ---
  setConnectionStatusLabels("Sleeping...", 0xFFB700); // Orange

  // Force LVGL to redraw the screen with the new message NOW.
  for (int i = 0; i < 5; i++) {
      { diagmqtt::Call service(diagmqtt::Service::Ui); lv_timer_handler(); }
      delay(5);
  }

  // Fit SD close (at most 500 ms) inside the existing one-second display interval.
  const uint32_t closeStarted = millis();
  diagnosticsClose(true);
  const uint32_t closeElapsed = millis() - closeStarted;
  if (closeElapsed < 1000) delay(1000 - closeElapsed);

  USBSerial.println("Entering Deep Sleep (4 mA mode)... Touch screen to wake.");
  
  adcOff();
  
  FT3168->IIC_Write_Device_State(FT3168->Arduino_IIC_Touch::Device::TOUCH_POWER_MODE,
                                 FT3168->Arduino_IIC_Touch::Device_Mode::TOUCH_POWER_MONITOR);
  
  gfx->displayOff();
  
  pmic.disableALDO1(); 
  pmic.disableALDO2(); 
  pmic.disableBLDO1();

  Wire.end();

  esp_sleep_enable_ext0_wakeup((gpio_num_t)TP_INT, 0);
  delay(100);
  esp_deep_sleep_start();
}


//***************************************************************************************************
void goToShutdown() {
  otaPowerDown();  // Safe no-op before otaInit()
  logRetrievalUiPowerDown();
  netShutdown();
  diagnet::event("POWER_DECISION", "action=shutdown moving=%u usb=%u idle_ms=%lu", g_isCurrentlyMoving, vbusPresent, millis()-lastActivityTime);
  USBSerial.println("Preparing to shut down...");

  // --- Display "Shutdown..." message on the UI ---
  setConnectionStatusLabels("Shutdown...", 0xFF0000); // Red
  
  // Hide the motion icon as it's no longer relevant
  lv_obj_add_flag(ui_labelMotionIcon, LV_OBJ_FLAG_HIDDEN);
  lv_obj_add_flag(ui_labelMotionIcon2, LV_OBJ_FLAG_HIDDEN);
  lv_obj_add_flag(ui_labelMotionIcon3, LV_OBJ_FLAG_HIDDEN);

  // Force LVGL to redraw the screen immediately
  for (int i = 0; i < 5; i++) {
      { diagmqtt::Call service(diagmqtt::Service::Ui); lv_timer_handler(); }
      delay(5);
  }

  // Close centrally before radio, peripherals and SD rails go down.
  const uint32_t closeStarted = millis();
  diagnosticsClose(false);
  const uint32_t closeElapsed = millis() - closeStarted;
  if (closeElapsed < 1000) delay(1000 - closeElapsed);

  USBSerial.println("Shutting down completely... Press PWR button to start.");

  gfx->displayOff();  

  USBSerial.println("Attempting PMIC shutdown...");
  USBSerial.flush();

  // 2. Power down the WiFi radio.
  USBSerial.println("Turning off WiFi radio...");
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  delay(500); 

  // 3. Command all I2C peripherals to enter their lowest power state.
  USBSerial.println("Putting I2C peripherals to sleep...");
  if (FT3168) {
      FT3168->IIC_Write_Device_State(Arduino_IIC_Touch::Device::TOUCH_POWER_MODE,
                                     Arduino_IIC_Touch::Device_Mode::TOUCH_POWER_HIBERNATE);
  }

  qmi.disableAccelerometer();
  qmi.disableGyroscope();
  delay(50);

  // 4. Power down internal MCU systems.
  adcOff();
  
  // 5. Clear all pending interrupt flags in the PMIC.
  USBSerial.println("Clearing PMIC IRQ status...");
  pmic.clearIrqStatus();
  delay(50);

  // 6. Disable ALL power rails controlled by the PMIC.
  pmic.disableALDO1(); 
  pmic.disableALDO2(); 
  pmic.disableALDO3();
  pmic.disableBLDO1();
 
  delay(100);
  
  // 7. Finally, command the shutdown.
  pmic.shutdown();

  // The code should NEVER reach this point.
  while(1) {
    delay(1000);
    USBSerial.println("Shutdown failed. System is stuck.");
  }
}

// IMU helper moved to src/imu/imu_module.cpp


// IMU MQTT publisher moved to src/imu/imu_module.cpp





// =============================================================
// MQTT BRIDGE (Connects Library to Main Sketch)
// =============================================================
void myCalibMqttSender(const char* topic, const char* payload) {
  // Only send if we have an active connection
  if (netIsMqttConnected()) {
    const bool queued = netPublish(topic,payload,"calibration","report");
    USBSerial.print(queued ? "[MQTT] Calibration queued: " : "[MQTT] Calibration queue refused: ");
    USBSerial.println(payload);
  } else {
    diagnet::event("MQTT_PUBLISH", "category=calibration result=skipped reason=not_connected");
    USBSerial.println("[MQTT] Skipped calibration send (Not connected).");
  }
}


/****************************************************************************************************
 * INITIALIZATION HELPER FUNCTIONS
 *
 * Initialize PMIC (AXP2101) - Power Management IC
 * Configures charging, voltage rails, and ADC
 */
void initPMIC() {
    g_pmicOk = pmic.init();
    if (!g_pmicOk) {
        USBSerial.println("ERROR: PMIC AXP2101 failed to initialize!");
    } else {
        USBSerial.println("PMIC init OK.");
    }

    // This is required to clear stale hardware flags inside the PMIC after a
    // warm boot from full shutdown. It is harmless on other boot types.
    USBSerial.println("Performing full ADC subsystem reset to ensure clean state...");
    adcOff();
    delay(50); 
    adcOn();
    delay(150); // A longer delay to allow the ADC system to fully stabilize.
    
    // Enable voltage rails
    pmic.enableALDO1(); 
    pmic.enableALDO2(); 
    pmic.enableBLDO1(); 
    pmic.enableALDO3();
    
    USBSerial.println("PMIC initialization complete");
}

/****************************************************************************************************
 * Initialize I/O Expander (TCA9554)
 * Sets up GPIO pins for LCD control
 */
void initIOExpander() {
#if COMPANION_ADAFRUIT_EXPANDER
    // Wire is already initialized by setup(). Preserve address, reset pins and timing.
    if (!expander->begin(0x20, &Wire)) {
        USBSerial.println("ERROR: Adafruit XCA9554 initialization failed at 0x20");
        // Do not continue to the display with its reset controller unavailable.
        for (;;) delay(1000);
    }
#else
    // This is creating an error with the pin parameters from the I/O Expander constructor
    // But after extensive testing, it works correctly at runtime.
    expander = new EXAMPLE_CHIP_CLASS(TCA95xx_8bit,
                                      (i2c_port_t)0, ESP_IO_EXPANDER_I2C_TCA9554_ADDRESS_000,
                                      IIC_SCL, IIC_SDA);
    
    expander->init();
    expander->begin();
#endif
    
    // Configure pins for LCD control
    expander->pinMode(0, OUTPUT);
    expander->pinMode(1, OUTPUT);
    expander->pinMode(2, OUTPUT);
    
    // Reset sequence
    expander->digitalWrite(0, LOW);
    expander->digitalWrite(1, LOW);
    expander->digitalWrite(2, LOW);
    delay(20);
    expander->digitalWrite(0, HIGH);
    expander->digitalWrite(1, HIGH);
    expander->digitalWrite(2, HIGH);
}

/****************************************************************************************************
 * Initialize Touch Controller (FT3168)
 * Sets up I2C communication with capacitive touch panel
 */
void initTouch() {
    IIC_Bus = std::make_shared<Arduino_HWIIC>(IIC_SDA, IIC_SCL, &Wire);
    FT3168 = std::make_unique<Arduino_FT3x68>(IIC_Bus, FT3168_DEVICE_ADDRESS, DRIVEBUS_DEFAULT_VALUE, TP_INT, Arduino_IIC_Touch_Interrupt);
    while (FT3168->begin() == false) {
      USBSerial.println("ERROR: FT3168 initialization fail");
      delay(2000);
    }
    
    FT3168->IIC_Write_Device_State(FT3168->Arduino_IIC_Touch::Device::TOUCH_POWER_MODE,
                                  FT3168->Arduino_IIC_Touch::Device_Mode::TOUCH_POWER_ACTIVE);
}

/****************************************************************************************************
 * Initialize Display Hardware
 * Sets up display controller and basic configuration
 */
void initDisplay() {
    g_displayOk = gfx->begin(DISPLAY_QSPI_HZ);
    if (!g_displayOk) {
      USBSerial.printf("ERROR: Display initialization failed at %ld Hz QSPI\n",
                       static_cast<long>(DISPLAY_QSPI_HZ));
    } else {
      USBSerial.printf("Display: QSPI clock %ld Hz\n",
                       static_cast<long>(DISPLAY_QSPI_HZ));
    }

    gfx->fillScreen(RGB565_BLACK);
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 3, 11)
    static_cast<Arduino_SH8601*>(gfx)->setBrightness(150);
#else
    gfx->Display_Brightness(150);
#endif
}

/****************************************************************************************************
 * Initialize LVGL Graphics Library
 * Sets up display buffers, input devices, timers, and loads UI
 */
void initLVGL() {
    // 1. Initialize the LVGL library itself
    lv_init();

    // 2. Initialize the display driver
    lv_disp_draw_buf_init(&draw_buf, buf, NULL, screenWidth * screenHeight / 10);

    // Initialize the display
    static lv_disp_drv_t disp_drv;
    lv_disp_drv_init(&disp_drv);
    disp_drv.hor_res = screenWidth;
    disp_drv.ver_res = screenHeight;
    disp_drv.flush_cb = my_disp_flush;
    disp_drv.draw_buf = &draw_buf;
    disp_drv.sw_rotate = 1;
    disp_drv.rotated = LV_DISP_ROT_90;
    lv_disp_t * disp = lv_disp_drv_register(&disp_drv);

    // Initialize the input device driver
    static lv_indev_drv_t indev_drv;
    lv_indev_drv_init(&indev_drv);
    indev_drv.type = LV_INDEV_TYPE_POINTER;
    indev_drv.read_cb = my_touchpad_read;
    lv_indev_drv_register(&indev_drv);

    // Create LVGL tick timer
    const esp_timer_create_args_t lvgl_tick_timer_args = {
        .callback = &increase_lvgl_tick,
        .name = "lvgl_tick"
    };

    esp_timer_handle_t lvgl_tick_timer = NULL;
    if (esp_timer_create(&lvgl_tick_timer_args, &lvgl_tick_timer) != ESP_OK) {
        USBSerial.println("ERROR: Failed to create LVGL tick timer");
    }
    
    if (esp_timer_start_periodic(lvgl_tick_timer, LVGL_TICK_PERIOD_MS * 1000) != ESP_OK) {
        USBSerial.println("ERROR: Failed to start LVGL tick timer");
    }

    // Load UI from SquareLine Studio
    ui_init();

    USBSerial.println("LVGL initialization complete");
}

/****************************************************************************************************
 * Initialize UI Event Handlers and Components
 * Registers button callbacks and configures UI elements
 */
// Observation only: generated callbacks continue to own navigation.
static void diagnosticNavigationEvent(lv_event_t* e) {
    lv_obj_t* target = lv_event_get_target(e);
    const char* button = target == ui_Button1 ? "button1" : target == ui_Button3 ? "button3" :
      target == ui_Button4 ? "button4" : target == ui_Button5 ? "button5" : "button6";
    diagnet::event("UI_ACTION", "action=navigate button=%s result=processed", button);
}

void initUIHandlers() {
    lv_obj_add_event_cb(ui_Button1, diagnosticNavigationEvent, LV_EVENT_CLICKED, NULL);
    lv_obj_add_event_cb(ui_Button3, diagnosticNavigationEvent, LV_EVENT_CLICKED, NULL);
    lv_obj_add_event_cb(ui_Button4, diagnosticNavigationEvent, LV_EVENT_CLICKED, NULL);
    lv_obj_add_event_cb(ui_Button5, diagnosticNavigationEvent, LV_EVENT_CLICKED, NULL);
    lv_obj_remove_event_cb(ui_Button6, ui_event_Button6);
    lv_obj_add_event_cb(ui_Button6, logRetrievalUiEntryEvent, LV_EVENT_ALL, NULL);

    // Button event handlers are intentionally NOT registered here.
    //
    // The SquareLine-generated wrappers already dispatch to them on LV_EVENT_CLICKED:
    // ui_event_ButtonLatest / ButtonNew / ButtonBack / ButtonGmeter in ui_Screen1.c, and
    // ui_event_gravityCalButton / forwardCalButton in ui_calibrationScreen.c. Registering
    // them a second time fired every handler twice per tap — for the image buttons that
    // meant running prepareForRequest() and a full-screen lv_refr_now() twice for one
    // press. If a future SquareLine regeneration drops those CALL_FUNCTION events, the
    // buttons go dead — re-add lv_obj_add_event_cb() lines here rather than editing the
    // generated files.
    USBSerial.println("  Button event handlers provided by SquareLine wrappers");

    // Attach Screen 2 event handler for image loading
    lv_obj_add_event_cb(ui_Screen2, screen2_event_handler, LV_EVENT_ALL, NULL);
    lv_obj_add_event_cb(ui_Screen3, screen3_event_handler, LV_EVENT_ALL, NULL);
    lv_obj_add_event_cb(ui_InclinometerScreen, screenInclinometer_event_handler, LV_EVENT_SCREEN_LOADED, NULL);
    USBSerial.println("  Screen event handlers registered");

    // Screen memory event handlers - persist active screen to NVS
    lv_obj_add_event_cb(ui_Screen1, screenMemoryEventHandler, LV_EVENT_SCREEN_LOADED, NULL);
    lv_obj_add_event_cb(ui_Screen3, screenMemoryEventHandler, LV_EVENT_SCREEN_LOADED, NULL);
    lv_obj_add_event_cb(ui_InclinometerScreen, screenMemoryEventHandler, LV_EVENT_SCREEN_LOADED, NULL);
    // Pause preference timing during temporary screens, including remote Live.
    lv_obj_add_event_cb(ui_Screen2, screenMemoryEventHandler, LV_EVENT_SCREEN_LOADED, NULL);
    lv_obj_add_event_cb(ui_calibrationScreen, screenMemoryEventHandler, LV_EVENT_SCREEN_LOADED, NULL);
    USBSerial.println("  Screen memory event handlers registered");  

    // Initialize the Motion Icon Label
    lv_label_set_text(ui_labelMotionIcon, LV_SYMBOL_CHARGE);
    lv_obj_set_style_text_font(ui_labelMotionIcon, &lv_font_montserrat_24, 0);
    lv_obj_add_flag(ui_labelMotionIcon, LV_OBJ_FLAG_HIDDEN);  // Start hidden

    lv_label_set_text(ui_labelMotionIcon2, LV_SYMBOL_CHARGE);
    lv_obj_set_style_text_font(ui_labelMotionIcon2, &lv_font_montserrat_24, 0);
    lv_obj_add_flag(ui_labelMotionIcon2, LV_OBJ_FLAG_HIDDEN);  // Start hidden  
    
    lv_label_set_text(ui_labelMotionIcon3, LV_SYMBOL_CHARGE);
    lv_obj_set_style_text_font(ui_labelMotionIcon3, &lv_font_montserrat_24, 0);
    lv_obj_add_flag(ui_labelMotionIcon3, LV_OBJ_FLAG_HIDDEN);  // Start hidden     
    
    USBSerial.println("  Motion icon configured");

    // Room for "4.11V - <IP>" between the percent label and the motion icon (OTA plan 3.9).
    // Runtime alignment only; the SquareLine files are unchanged.
    lv_obj_align(ui_labelBatteryVoltage, LV_ALIGN_LEFT_MID, 160, -167);

    // --- Override default Back Button behavior ---
    // Remove the default generated event handler
    lv_obj_remove_event_cb(ui_Button2, ui_event_Button2);
    // Add our custom handler that respects ui_previous_screen
    lv_obj_add_event_cb(ui_Button2, custom_buttonBack_event_handler, LV_EVENT_CLICKED, NULL);
    USBSerial.println("  Button 2 (Back) custom handler registered");
}


/****************************************************************************************************
 * Check and initialize PSRAM
 * @return true if PSRAM available, false otherwise
 */
bool initPSRAM() {
    if (psramFound()) {
        USBSerial.println("PSRAM found: " + String(ESP.getPsramSize() / 1024 / 1024) + "MB");
        return true;
    } else {
        USBSerial.println("FATAL: PSRAM not found - cannot continue");
        return false;
    }
}

/****************************************************************************************************
 * Initialize IMU/Motion Sensor (QMI8658)
 * Configures accelerometer and Wake-on-Motion
 */
// IMU functions moved to src/imu/imu_module.cpp

/****************************************************************************************************
 * Initialize Battery Monitoring
 * Reads initial battery state and configures sleep policy
 */
void initBattery() {
    // Get initial battery readings
    updateBatteryInfo();
    
    // Set sleep policy based on initial power state
    allowSleep = !vbusPresent;
    if (allowSleep) {
        USBSerial.println("Starting on battery - sleep enabled after inactivity");
    } else {
        USBSerial.println("USB power detected - sleep disabled");
    }
    
}

/****************************************************************************************************
 * Update UI with initial sensor data
 * Must be called after battery and IMU initialization
 */
void updateInitialUI() {
    // Update UI with all sensor data
    updateBatteryInfoUI();
    updateMotionStatusUI();
    
    // Force a complete screen refresh before WiFi connection
    USBSerial.println("Forcing full UI refresh before WiFi connection...");
    for (int i = 0; i < 15; i++) {
        { diagmqtt::Call service(diagmqtt::Service::Ui); lv_timer_handler(); }
        delay(5);
    }
}

/****************************************************************************************************
 * Configure WiFi Network Priority
 * Sets primary and secondary network based on WIFI_PRIORITY
 */
void configureWiFiPriority() {  
    #if WIFI_PRIORITY == 1
        primarySsid = ssid1;
        primaryPassword = password1;
        primaryNetworkNum = 1;
        
        secondarySsid = ssid2;
        secondaryPassword = password2;
        secondaryNetworkNum = 2;
    #elif WIFI_PRIORITY == 2
        primarySsid = ssid2;
        primaryPassword = password2;
        primaryNetworkNum = 2;

        secondarySsid = ssid1;
        secondaryPassword = password1;
        secondaryNetworkNum = 1;
    #else
        #error "Invalid WIFI_PRIORITY defined. Please choose 1 or 2."
    #endif
}

/****************************************************************************************************
 * Initialize WiFi Connection
 * Attempts connection with fallback to secondary network
 * 
 * IMPORTANT: The following must be done in setup() BEFORE calling this function:
 * 1. WiFi.mode(WIFI_OFF) - to disable WiFi radio during hardware init
 * 2. configureWiFiPriority() - to set primary/secondary network variables
 */
void initWiFi() {
    USBSerial.println("--- Initializing WiFi ---");

    // Attempt connection (network priority was already configured in setup).
    // On battery, attemptWiFiConnection() shuts the device down if both networks
    // fail and never returns. On USB, it returns false after the retry budget
    // is exhausted so we can continue in local-only mode.
    bool ok = attemptWiFiConnection();

    if (ok) {
        USBSerial.println("WiFi connection established successfully.");
        USBSerial.println("Allowing network stack to stabilize...");
        for (int i = 0; i < 10; i++) {
            runBackgroundTick();
            delay(200);
        }
    } else {
        USBSerial.println("WiFi unavailable; running in local-only mode.");
    }

    USBSerial.println("WiFi initialization complete");
}

/****************************************************************************************************
 * Initialize MQTT Connection
 * Attempts initial connection with retry logic
 */
void initMQTT() {
    diagnet::Span mqttSetup("mqtt_setup", diag::Phase::MqttSetup);
    USBSerial.println("--- Initializing MQTT ---");
    
    if (WiFi.status() != WL_CONNECTED) {
        USBSerial.println("WARNING: Cannot initialize MQTT - WiFi not connected");
        mqttSetup.end(false, netMqttState());
        return;  // Exit early - no point trying MQTT without WiFi
    }
    
    USBSerial.println("Attempting initial MQTT connection...");
    
    for (int i = 0; i < 3; i++) {
        netCheckMqtt(true);  // Dispatch; all network work stays on the owner.
        while (netMqttBusy()) {
            runBackgroundTick(); delay(10);
            // Never hold setup forever waiting for a stuck native worker operation.
            if (netMqttFaulted()) break;
        }
        netMainTick(); // Adopt a completion that arrived between busy checks.
        
        if (netIsMqttConnected()) {
            USBSerial.println("Initial MQTT connection successful!");
            mqttSetup.end(true, netMqttState());
            return;  // Exit function immediately on success
        }
        
        USBSerial.print("MQTT attempt ");
        USBSerial.print(i + 1);
        USBSerial.println(" failed, retrying...");
        
        if (i < 2) {  // Don't delay after last attempt
            // 3 second delay between attempts
            for (int j = 0; j < 300; j++) {
                runBackgroundTick();
                delay(10);
            }
        }
    }
    
    mqttSetup.end(false, netMqttState());
    USBSerial.println("Initial MQTT connection failed - will retry in loop");
}

/****************************************************************************************************
 * Finalize Setup
 * Updates UI with final status and prepares for main loop
 */
void finalizeSetup() {
    // Update connection status UI
    updateConnectionStatusUI();
    
    // Final UI refresh
    for (int i = 0; i < 5; i++) { 
        { diagmqtt::Call service(diagmqtt::Service::Ui); lv_timer_handler(); }
        delay(5); 
    }
    
    // Set initial activity timestamp
    lastActivityTime = millis();
    
    // Repeat the boot banner here. The one at the top of setup() prints before
    // USB CDC has attached, so it is invisible unless the monitor was already
    // open across a reset. This copy lands after WiFi and MQTT are up, which is
    // when the monitor is realistically watching.
    USBSerial.printf("--- Setup complete: CPU %u MHz | heap %u | PSRAM %u ---\n\n",
                     getCpuFrequencyMhz(), ESP.getFreeHeap(), ESP.getFreePsram());
}


//***************************************************************************************************
//***************************************************************************************************
void setup() {
  otaVerifyArmGuard();  // Before any other init: a hang on a new image still rolls back (3.11)
  USBSerial.begin(115200);
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 3, 11)
  // A plugged-in PC can stop reading while HWCDC still reports connected.
  // The installed 3.3.11 driver retries a full TX buffer up to 20 times.
  // Limit each wait to 1 ms (about 20 ms without progress, instead of 2 s).
  // Debug output may be dropped; the paced log protocol checks every write.
  USBSerial.setTxTimeoutMs(1);
#endif
  USBSerial.printf("[BUILD] fw=%s core=%s expander=%s\n", FW_BUILD,
                   ESP_ARDUINO_VERSION_STR,
                   COMPANION_ADAFRUIT_EXPANDER ? "Adafruit_XCA9554" : "ESP32_IO_Expander");

  // Boot banner. The CPU frequency is logged deliberately: the profile changed
  // from 80 to 240 MHz for the live video feed, and this is how you confirm the
  // running firmware actually has it rather than assuming it built and flashed.
  delay(200);  // let USB CDC attach so the banner is not lost
  USBSerial.printf("\n=== Companion boot === CPU %u MHz | heap %u | PSRAM %u\n",
                   getCpuFrequencyMhz(), ESP.getFreeHeap(), ESP.getFreePsram());

  diagnosticsProbeInit();  // Identical probes retained for the Stage 1 comparison.
  diagnosticsInitEarly();  // Internal-stack NVS and RTC capture; no SD access here.
  otaVerifyEarly();        // Rollback history and expected slot (guard armed at the top of setup)
  // Build tag on the SD log, whether or not OTA is enabled (code review #10).
  diagnet::event("OTA_BUILD", "version=\"%s\" slot=%s", FW_BUILD, otaVerifyRunningSlot());
#if OTA_TEST_HANG
  // Plan test 18 only, never in a normal build: freeze in setup() with no guard kick. The
  // recovery guard must restart the board within 90 s and the bootloader roll back.
  USBSerial.println("[TEST] OTA_TEST_HANG: frozen in setup()");
  for (;;) delay(1000);
#endif

  // delay(3000); // Allow time for Serial to initialize and see debug messages
  i2c_mutex = xSemaphoreCreateRecursiveMutex();

  esp_sleep_wakeup_cause_t wakeReason = esp_sleep_get_wakeup_cause();

  if (wakeReason == ESP_SLEEP_WAKEUP_EXT0) {
    // This is a Deep Sleep Wake. The ESP32's I2C driver is stuck.
    // We MUST reset it to prevent the "i2c driver install error".
    USBSerial.println("Deep Sleep Wake detected. Performing I2C driver reset...");
    Wire.end();
    delay(10);
  }
  // For any other type of boot (Cold or Shutdown), we DO NOT call Wire.end().

  Wire.begin(IIC_SDA, IIC_SCL);
  // Set I2C timeout to 50 milliseconds. 
  // If a sensor hangs, Wire will return an error instead of freezing the code.
  Wire.setTimeOut(50); 
  delay(50); 
  
  // Debug delay to allow printing to serial monitor.  Comment out for production.
  // delay(900); // Allow time for hardware to stabilize

  USBSerial.println("\n--- Board is starting up ---");
  
  WiFi.mode(WIFI_OFF);

  initPMIC(); // Initialize PMIC - critical for power management
  
  initIOExpander(); // Initialize I/O Expander - needed for display control

  initTouch();  // Initialize Touch Controller

  initDisplay();  // Initialize Display Hardware

  initLVGL(); // Initialize LVGL

  initUIHandlers(); // Initialize UI Event Handlers

  // Initialize screen memory - restores last active screen from NVS
  ScreenMemoryConfig screenMemCfg{
    &ui_Screen1,
    &ui_Screen3,
    &ui_InclinometerScreen,
    ui_Screen1_screen_init,
    ui_Screen3_screen_init,
    ui_InclinometerScreen_screen_init
  };
  screenMemoryInit(screenMemCfg);

  // Check PSRAM availability
  if (!initPSRAM()) {
      USBSerial.println("FATAL: PSRAM not available - cannot continue");
      while(1) { delay(1000); }
  }  

  ImageFetcherConfig imageCfg{
    screenWidth,
    screenHeight,
    ui_Screen1,
    ui_Screen2,
    ui_Screen3,
    ui_InclinometerScreen,
    ui_imgScreen2Background
  };
  imageFetcherInit(imageCfg);

  // Live video feed, triggered by the Screen1 camera button and by a motion push.
  // Shares Screen2 with the still images. See docs/live_video_feed_port.md.
  VideoStreamConfig videoCfg{
    screenWidth,
    screenHeight,
    ui_Screen1,
    ui_Screen2,
    ui_imgScreen2Background
  };
  videoStreamInit(videoCfg);

  NetTopics netTopics{
    nullptr,  // Remote image push disabled; was MQTT_IMAGE_TOPIC. See docs/remote_image_push_disabled.md
    HILO_POWER,
    HILO_ENERGY
  };
  // Immutable configuration; MQTT transports and client are private to the worker.
  NetConfig netCfg{
    SERVER1,
    SERVERPORT1,
    SERVER2,
    SERVERPORT2,
    ca_cert,
    callbackMqtt,
    netTopics,
    MOTION_TOPIC,
    IMU_TOPIC
  };
  netInit(netCfg);

  initIMU();  // Initialize IMU/Motion Sensor  
  otaVerifySetHealth(g_pmicOk, g_displayOk, true);  // initIMU() halts on failure

  initBattery();  // Initialize Battery Monitoring

  updateInitialUI();  // Update UI with initial sensor data

  configureWiFiPriority();  // Configure WiFi priority (must be done before initWiFi)
  diagnet::init(primarySsid, primaryNetworkNum, secondarySsid, secondaryNetworkNum);

  // Let display and hardware allocations settle before the SD writer is allocated.
  // Early event capture is already active; mounting still does not wait for Wi-Fi.
  diagnosticsStart();
  // Before the first STA start: the core stores WIFI_PS_NONE and applies it at every start,
  // including late-retry boots that never reach connectToWiFi() (plan 3.4).
  WiFi.setSleep(false);
  initWiFi(); // Initialize WiFi (failure handling in attemptWiFiConnection)

  // Capture boot-time WiFi state so the loop can later detect a "WiFi came up
  // after a failed boot" transition (see Task 2.5 in loop()).
  g_wifiUpAtBoot = (WiFi.status() == WL_CONNECTED);

  if (g_wifiUpAtBoot) {
    initMQTT(); // Initialize MQTT (will retry in loop if needed)
  } else {
    diagnet::event("MQTT_SETUP_SKIP", "reason=wifi_offline");
    USBSerial.println("Skipping MQTT init - no WiFi at boot. Forcing G-meter screen.");
    // Override whatever screen_memory restored: Dashboard is empty without MQTT,
    // so land on the G-meter which works offline.
    if (ui_Screen3) {
      lv_disp_load_scr(ui_Screen3);
    }
  }

  reinitializeMotionBaseline();  

  finalizeSetup();
  diagnosticsSetupComplete();
  logRetrievalUiInit(); // Build once and arm panel entry only after setup.

  OtaConfig otaCfg{
    OTA_USERNAME,
    OTA_PASSWORD,
#ifdef CAR
    true,
#else
    false,
#endif
    FW_BUILD
  };
  otaInit(otaCfg);
  otaVerifySetupComplete(); // The 60 s health window starts now
}


//***************************************************************************************************
//***************************************************************************************************
void loop() {
  diagop::Loop diagnosticLoop;
  static bool shutdownInitiated = false;

#if OTA_TEST_CRASH
  // Plan test 16 only, never in a normal build (set with --build-property, see the plan):
  // a crash 10 s into loop(), before the 60 s health check confirms this image.
  static const uint32_t crashAtMs = millis() + 10000;
  if (millis() >= crashAtMs) {
    USBSerial.println("[TEST] OTA_TEST_CRASH: abort() before the image is confirmed");
    USBSerial.flush();
    abort();
  }
#endif

  // --- GATEKEEPER: Check for shutdown FIRST ---
  if (shutdownInitiated) {
    delay(1);
    return; // Exit the loop immediately.
  }

  { diagop::Block span("serial_commands"); netBenchLoop(); }  // Serial commands, including while WiFi is down.
  diagnosticsUsbMainTick();
  // Evaluate after commands so an accepted download excludes this turn's IMU sample.
  diagnosticsProbeNormalUpdate(!imageFetcherIsBusy() && !videoStreamActive() && !diagnosticsUsbTransferActive());

  // --- Task 1: Per-tick UI / sensor work (shared with boot-time keep-alive) ---
  // runBackgroundTick covers IMU read, motion state, G-meter dot, motion icon,
  // battery (200 ms), connection-status label (1 s), inclinometer (500 ms),
  // and lv_timer_handler. Anything that should also run during the WiFi-retry
  // phase of setup() belongs in runBackgroundTick, not here.
  runBackgroundTick();
  { diagop::Block span("calibration"); updateCalibration(); }  // Calibration UI logic (only has effect on the calibration screen)
  otaVerifyKick();
  otaVerifyLoop();
  otaLoop();  // After LVGL and calibration (plan 3.10). Never in runBackgroundTick().

  // --- Task 2-pre: Periodic WiFi retry when boot connection failed ---
  // attemptWiFiConnection() gates WiFi.begin() on a successful async scan, so
  // when the AP (e.g. iPhone hotspot) is off at boot, no association is ever
  // attempted and ESP32's built-in auto-reconnect has nothing to re-issue.
  // To recover when the AP appears later, we re-issue WiFi.begin() ourselves
  // every WIFI_RETRY_INTERVAL_MS, alternating primary/secondary so HOME mode
  // recovers regardless of which network comes back first. WiFi.begin() is
  // non-blocking (~10 ms), so the UI is unaffected.
  if (!g_wifiUpAtBoot && WiFi.status() != WL_CONNECTED && !otaActive()) {
    static unsigned long lastWifiRetryTime = 0;
    static bool tryPrimaryNext = true;
    constexpr unsigned long WIFI_RETRY_INTERVAL_MS = 30000;  // 30 s

    if (millis() - lastWifiRetryTime > WIFI_RETRY_INTERVAL_MS) {
      if (tryPrimaryNext) {
        USBSerial.print("Retrying WiFi (primary): ");
        USBSerial.println(primarySsid);
        diagnet::event("WIFI_BEGIN", "profile=primary source=late_retry");
        WiFi.begin(primarySsid, primaryPassword);
        wifiTuningApply("late_retry");
      } else {
        USBSerial.print("Retrying WiFi (secondary): ");
        USBSerial.println(secondarySsid);
        diagnet::event("WIFI_BEGIN", "profile=secondary source=late_retry");
        WiFi.begin(secondarySsid, secondaryPassword);
        wifiTuningApply("late_retry");
      }
      tryPrimaryNext = !tryPrimaryNext;
      lastWifiRetryTime = millis();
    }
  }

  // Configure once after a late link or deferred initial SSID selection.
  if (!g_mqttConfiguredFromWifi && WiFi.status() == WL_CONNECTED && !otaActive()) {
    configureMqttFromJoinedWifi(0, false);
  }

  // --- Task 2: Handle MQTT communications if connected ---
  if (WiFi.status() == WL_CONNECTED) {
    netObserveRetryPolicy(imageFetcherIsBusy() || videoStreamActive());

    // DNS runs on the worker; the main-task lease arbitrates TLS against media.
    if (!imageFetcherIsBusy() && !videoStreamActive()) {
      netCheckMqtt();   // Stable-session loss is prompt; failures retain 15 s backoff.
    }
  } else {
    netObserveRetryPolicy(imageFetcherIsBusy() || videoStreamActive());
  }

  // --- Task 3: Process HTTP response if in progress
  imageFetcherLoop();

  // Drives the live video feed
  videoStreamLoop();

  // --- Task 4b: Screen Memory Update (30s debounce for NVS save) ---
  if (!otaActive()) { diagop::Block span("screen_nvs"); screenMemoryUpdate(); }  // No NVS write during an update

  // --- Task 8: Transmit motion MQTT if connected ---
  if (ENABLE_MOTION_MQTT && g_isCurrentlyMoving && netIsMqttConnected()) {
    if (millis() - lastMotionTXTime > MOTION_TIMEOUT) {
      netPublish(MOTION_TOPIC,"1","motion","periodic");
      lastMotionTXTime = millis();
      USBSerial.println("Queue motion MQTT: Moving (periodic)");
    }
  }

  // --- Task 9: Send IMU data via MQTT
  unsigned long currentMillis = millis();
  if (currentMillis - lastImuPrintTime >= IMU_PRINT_INTERVAL) {
    lastImuPrintTime = currentMillis;
    readImuData();
  }

  #ifndef TEST_POWER
  // In normal operation mode - check for inactivity to trigger sleep/shutdown 

  // --- Task 10: Check for user inactivity to trigger deep sleep if allowed to sleep ---
  if (millis() - lastActivityTime > INACTIVITY_TIMEOUT && allowSleep && !otaActive() && !otaVerifyPending()) {
      
      if (usbWasEverPresent && !vbusPresent) {
          // USB was present and now lost - apply grace period logic
          if (!g_isCurrentlyMoving) {
              unsigned long timeSinceUsbLoss = millis() - usbDisconnectedTime;
              if (timeSinceUsbLoss > USB_GRACE_PERIOD) {
                  // Grace period expired, no touch, and stationary - shutdown
                  shutdownInitiated = true;
                  goToShutdown();
              }
              // If grace period not expired yet, do nothing (stay awake)
          }
          // If still moving, do nothing (stay awake)
          
      } else {
          // Normal battery-only operation (USB never connected)
          // Check motion state to decide sleep vs shutdown
          if (!g_isCurrentlyMoving) {
              // No touch for 30s AND stationary → SHUTDOWN to save max power
              shutdownInitiated = true;
              goToShutdown();
          } else {
              // No touch for 30s BUT still moving → SLEEP for quick wake
              goToDeepSleep();
          }
      }
  }

  #else
  // In TEST_POWER mode - with USB power and no battery to test power states
  // --- Task 10: Check for user inactivity to trigger deep sleep or shutdown ---
  if (millis() - lastActivityTime > INACTIVITY_TIMEOUT && !otaActive() && !otaVerifyPending()) {
      if (!g_isCurrentlyMoving) {
          // No touch for 30s AND stationary → SHUTDOWN to save max power
          shutdownInitiated = true;
          goToShutdown();   // 1 mA power consumption wake up by button
      } else {
          // No touch for 30s BUT still moving → SLEEP for quick wake
          goToDeepSleep();  // 5 mA power consumption wake up by touch
      }      
  }

  #endif

  delay(1); // A small delay to yield time to other tasks.
}