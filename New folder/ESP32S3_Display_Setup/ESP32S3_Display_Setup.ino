#include <Arduino.h>
#include <LovyanGFX.hpp>
#include <Preferences.h>
#include <SPI.h>
#include <Wire.h>
#include <Adafruit_INA219.h>
#include <XPT2046_Touchscreen.h>
#include <PZEM004Tv30.h>
#include <esp_system.h>
#include <esp_wifi.h>
#include <WiFi.h>
#include <WebSocketsClient.h>
#include <ArduinoJson.h>

// --- TYPE YOUR WI-FI DETAILS HERE ---
const char* ssid = "Kushagra";
const char* password = "123456789";
const char* server_ip = "10.142.36.229"; // SCADA Dashboard Node.js server IPv4
// ------------------------------------

WebSocketsClient webSocket;
uint32_t lastSocketUpdate = 0;

// =====================================================
// ECONOMIC ARBITRAGE & SIMULATION TRACKING
// =====================================================
float total_savings_inr = 0.0;
const float RATE_PER_KWH = 8.0; // ₹8 per unit
unsigned long last_calc_time = 0;
float dummy_ac_load_w = 46.0;
float est_heatsink_temp_c = 25.0;

// Forward declarations for SCADA networking functions
void setupWiFiAndSockets();
void sendTelemetryToDashboard();

// =====================================================
// POWERLAY - ESP32-S3 SOLAR MPPT CONTROLLER
// Boot Screen, Solar Monitoring & Solar Settings
// Resolution: 320 x 240 Landscape (ST7789 2.8" SPI TFT)
// Touch Controller: HR2046 (XPT2046 Compatible)
// Sensor: INA219 I2C High-Side Voltage/Current Monitor
// =====================================================

// =====================================================
// HR2046 TOUCH CONTROLLER PINOUT & CALIBRATION
// =====================================================
#define TOUCH_CS_PIN    10
#define TOUCH_IRQ_PIN   14
#define TOUCH_SCLK_PIN  12
#define TOUCH_MOSI_PIN  11
#define TOUCH_MISO_PIN  13

// =====================================================
// DUAL INA219 I2C SENSORS PINOUT & ADDRESSES
// =====================================================
#define I2C_SDA_PIN         8     // Verified conflict-free GPIO8 for SDA
#define I2C_SCL_PIN         9     // Verified conflict-free GPIO9 for SCL
#define INA219_ADDR_INPUT   0x40  // Solar Input INA219 address (A0=GND, A1=GND)
#define INA219_ADDR_OUTPUT  0x41  // MPPT Converter Output INA219 address (A0=VS+, A1=GND)
#define INA219_I2C_ADDR     0x40  // Legacy alias for Solar Input sensor

// =====================================================
// 3S BATTERY VOLTAGE SENSING PINOUT (ADC1 CHANNELS)
// Circuit: Resistor divider 2:1 ratio (ADC Voltage x 2)
// Free ADC1 Pins: GPIO 1 (CH0), GPIO 6 (CH5), GPIO 7 (CH6)
// =====================================================
#define BATT_C1_PIN     1   // GPIO 1 -> ADC1_CH0 (Cell 1 Tap)
#define BATT_C2_PIN     6   // GPIO 6 -> ADC1_CH5 (Cell 2 Tap)
#define BATT_C3_PIN     7   // GPIO 7 -> ADC1_CH6 (Cell 3 Tap)
#define BATT_C4_PIN     3   // GPIO 3 -> ADC1_CH2 (Cell 4 Tap for 4S monitoring)

// Stacked Battery Cell Resistor Divider Multipliers:
// Calibrated with factor 2.32 so a ~4.0V Li-ion cell reads precisely ~3.98V (1.718V * 2.32 = ~3.98V)
#define BATT_DIVIDER_RATIO_C1   2.32f   // Tap 1 (Cell 1, 0..4.2V Tap: Multiplier = 2.32x)
#define BATT_DIVIDER_RATIO_C2   4.64f   // Tap 2 (Cell 1+2, 0..8.4V Tap: Multiplier = 4.64x, or 2.32x if direct)
#define BATT_DIVIDER_RATIO_C3   6.96f   // Tap 3 (3S Total, 0..12.6V Tap: Multiplier = 6.96x, or 2.32x if direct)
#define BATT_DIVIDER_RATIO_C4   9.28f   // Tap 4 (4S Total, 0..16.8V Tap: Multiplier = 9.28x, or 2.32x if direct)

// =====================================================
// 1-CHANNEL LOAD / BATTERY PROTECTION RELAY
// Physically disconnects battery/load during settings setup
// =====================================================
#define BATT_RELAY_PIN      21  // GPIO 21: 1-channel battery isolation relay
#define RELAY_PIN           BATT_RELAY_PIN // Backwards-compatible alias
#define RELAY_CONNECTED     LOW // Relay energized / closed (Battery connected)
#define RELAY_DISCONNECTED  HIGH// Relay de-energized / open (Safe disconnected state)

// =====================================================
// PZEM-004T V3.0 AC SENSOR PINOUT & UART CONFIGURATION
// Dedicated Hardware UART: UART1 (Serial1) @ 9600 baud, 8N1
// Free GPIOs selected from DevKitC-1 audit:
//   - GPIO 18 -> PZEM RX PIN (ESP32 RX <- PZEM TX via 5V-to-3.3V divider)
//   - GPIO 15 -> PZEM TX PIN (ESP32 TX -> PZEM RX direct 3.3V logic)
// (GPIO 16 & GPIO 17 strictly preserved for Buck CV/CC PWM)
// =====================================================
#define PZEM_RX_PIN     18  // ESP32 RX <- PZEM TX (Use 5V-to-3.3V divider or level shifter)
#define PZEM_TX_PIN     15  // ESP32 TX -> PZEM RX (3.3V logic drives optocoupler)
#define PZEM_BAUD       9600

// =====================================================
// BUCK CONVERTER CV/CC PWM CONTROL SIGNALS (LEDC)
// Dedicated ESP32-S3 LEDC Channels:
//   - GPIO 16 -> CV (Constant Voltage) PWM control signal (LEDC Ch 0)
//   - GPIO 17 -> CC (Constant Current) PWM control signal (LEDC Ch 1)
// Frequency: 20 kHz, Resolution: 10-bit [0 .. 1023]
// Safe Boot State: Inactive / Output LOW / 0% Duty Cycle
// Target Chemistry: 3S Li-ion (12.60 V max charging cut-off)
// =====================================================
#define PIN_CV_PWM            16    // GPIO 16: Constant Voltage (CV) Control Signal
#define PIN_CC_PWM            17    // GPIO 17: Constant Current (CC) Control Signal
#define PWM_FREQ_HZ           20000 // 20 kHz PWM Frequency
#define PWM_RESOLUTION_BITS   10    // 10-bit resolution: Range [0 .. 1023]
#define PWM_MAX_DUTY          1023  // 100% duty cycle maximum
#define PWM_SAFE_BENCH_DUTY   512   // Safe clamp during initial bench testing (50%)
#define PWM_CV_CHANNEL        0     // LEDC Channel 0
#define PWM_CC_CHANNEL        1     // LEDC Channel 1

// Hardware Protective Safety Thresholds (3S Li-ion Chemistry & 10W Panel)
#define BATT_3S_MAX_VOLTAGE   12.60f // 3S Li-ion nominal max charging cutoff (4.20V / cell)
#define BATT_3S_TRIP_VOLTAGE  12.65f // Protective Overvoltage Trip (OVP) cut-off
#define PANEL_10W_MAX_CURRENT 0.60f  // 10W solar panel short-circuit current Isc
#define BATT_3S_TRIP_CURRENT  1.20f  // Protective Overcurrent Trip (OCP) cut-off

// Solar Input Safeguards (10W Shridhar Energy: Voc 21.6V, Vmp 17.5V, Isc 0.60A, Imp 0.57A)
#define SOLAR_FLOOR_VOLTAGE       11.0f  // Active input floor threshold (V)
#define SOLAR_RECOVERY_VOLTAGE    13.0f  // Recovery hysteresis threshold (V)
#define PWM_MIN_DUTY              10     // Minimum operating PWM counts (~1% of 1023)

// CV-First Regulation & Gradual CC Ramping Tuning Parameters
#define CV_REGULATION_DEADBAND_V   0.03f  // ±30 mV regulation band around target Vout
#define CV_STABLE_BAND_V           0.05f  // ±50 mV window required to consider CV stable
#define CV_STABLE_DEBOUNCE_MS      300    // Debounce duration (ms) Vout must remain stable before CC ramps
#define CC_RAMP_INTERVAL_MS        100    // Time interval (ms) between CC reference increment steps
#define CV_ADJUST_INTERVAL_MS      60     // Time interval (ms) for CV loop adjustments

#define DEBUG_TOUCH     1  // Set to 1 for Serial Monitor touch & navigation telemetry

// Measured 4-corner calibration points (Rotation 1: 320x240 landscape):
// Top-Left:     Raw X = 348,  Raw Y = 465  -> Screen (0, 0)
// Top-Right:    Raw X = 3682, Raw Y = 350  -> Screen (319, 0)
// Bottom-Right: Raw X = 3591, Raw Y = 3561 -> Screen (319, 239)
// Bottom-Left:  Raw X = 301,  Raw Y = 3557 -> Screen (0, 239)
struct TouchCalibrationData {
  int16_t raw_tl_x;  // Top-Left Raw X (348)
  int16_t raw_tl_y;  // Top-Left Raw Y (465)
  int16_t raw_tr_x;  // Top-Right Raw X (3682)
  int16_t raw_tr_y;  // Top-Right Raw Y (350)
  int16_t raw_br_x;  // Bottom-Right Raw X (3591)
  int16_t raw_br_y;  // Bottom-Right Raw Y (3561)
  int16_t raw_bl_x;  // Bottom-Left Raw X (301)
  int16_t raw_bl_y;  // Bottom-Left Raw Y (3557)

  int16_t min_z;     // Minimum valid pressure threshold (filters noise / open circuits)
  int16_t max_z;     // Maximum valid pressure threshold
};

const TouchCalibrationData TOUCH_CALIB = {
  348,  465,   // Top-Left: Screen (0, 0)
  3682, 350,   // Top-Right: Screen (319, 0)
  3591, 3561,  // Bottom-Right: Screen (319, 239)
  301,  3557,  // Bottom-Left: Screen (0, 239)
  100,  3900   // Valid pressure range [Z_min, Z_max] (100 threshold ensures gentle finger taps register)
};

// Instantiate touch controller on dedicated CS and IRQ pins
XPT2046_Touchscreen ts(TOUCH_CS_PIN, TOUCH_IRQ_PIN);

// =====================================================
// PERSISTENT SOLAR SETTINGS DATA STRUCTURE & PROTOTYPES
// (Placed at file top so Arduino preprocessor recognizes type)
// =====================================================

struct SolarSettings {
  // 1. Solar Output Thresholds
  float vin_min;         // Min input voltage threshold (V) [10.0 - 30.0]
  float vin_max;         // Max input voltage threshold (V) [15.0 - 60.0]
  float iin_max;         // Max permitted input current (A) [1.0 - 20.0]
  float pin_min;         // Min power threshold for MPPT (W) [1.0 - 50.0]

  // 2. MPPT Algorithm Configuration
  uint8_t algorithm;     // 0: P&O (Perturb & Observe), 1: Incremental Conductance (UI only)
  uint16_t interval_ms;  // MPPT update interval (ms) [10 - 1000]
  float step_size;       // Perturbation step size (%) [0.1 - 5.0]

  // 3. Converter Output Thresholds
  uint8_t batt_cells;    // Configured battery cells: 1 (1S), 2 (2S), 3 (3S), 4 (4S) [1 - 4]
  float vout_target;     // Target output voltage (V) [10.0 - 30.0]
  float iout_max;        // Max output current (A) [0.5 - 15.0]
  float pout_max;        // Max output power (W) [10.0 - 400.0]
  bool vout_configured;  // Unconfigured until verified with actual battery/load

  // 4. Measurement Calibration
  float vin_scale;       // Solar voltage scale factor [0.500 - 2.000]
  float vin_offset;      // Solar voltage offset (V) [-5.00 - +5.00]
  float iin_scale;       // Solar current scale factor [0.500 - 2.000]
  float iin_offset;      // Solar current offset (A) [-5.00 - +5.00]
  float vout_scale;      // Output voltage scale factor [0.500 - 2.000]
  float vout_offset;     // Output voltage offset (V) [-5.00 - +5.00]
  float iout_scale;      // Output current scale factor [0.500 - 2.000]
  float iout_offset;     // Output current offset (A) [-5.00 - +5.00]
};

// =====================================================
// BUCK CONVERTER CV/CC & P&O MPPT DATA MODEL & ENUMS
// (Placed at file top so Arduino preprocessor recognizes types)
// =====================================================

enum MPPTState {
  MPPT_STATE_STOPPED       = 0, // Safe boot/standby state: PWM 0% duty, no switching
  MPPT_STATE_STARTING      = 1, // Pre-flight checks passed, ramping soft-start
  MPPT_STATE_TRACKING      = 2, // Active Perturb & Observe closed-loop tracking
  MPPT_STATE_CURRENT_LIMIT = 3, // Output current limiting active (Iout >= iout_max)
  MPPT_STATE_LOW_POWER     = 4, // Insufficient solar power (Pin < pin_min or Vin < vin_min)
  MPPT_STATE_FAULT         = 5, // Protection tripped: PWM killed, fault latched
  MPPT_STATE_MANUAL        = 6, // Manual CV/CC PWM bench testing mode (e.g. V190 -> 5.4V)
  MPPT_STATE_CV_HOLD       = 7  // Constant Voltage / Absorption holding mode (Vout at target)
};

// Aliases for seamless backward compatibility
typedef MPPTState ConverterControlState;
#define CONV_DISABLED      MPPT_STATE_STOPPED
#define CONV_READY         MPPT_STATE_STOPPED
#define CONV_STARTING      MPPT_STATE_STARTING
#define CONV_ACTIVE        MPPT_STATE_TRACKING
#define CONV_TRACKING      MPPT_STATE_TRACKING
#define CONV_CURRENT_LIMIT MPPT_STATE_CURRENT_LIMIT
#define CONV_LOW_POWER     MPPT_STATE_LOW_POWER
#define CONV_FAULT         MPPT_STATE_FAULT
#define CONV_MANUAL        MPPT_STATE_MANUAL
#define CONV_CV_HOLD       MPPT_STATE_CV_HOLD

enum FaultReason {
  FAULT_NONE           = 0,
  FAULT_INPUT_UVLO     = 1, // Vin < vin_min
  FAULT_INPUT_OVLO     = 2, // Vin > vin_max
  FAULT_INPUT_OCP      = 3, // Iin > iin_max
  FAULT_OUTPUT_OVP     = 4, // Vout >= dynamic trip ceiling
  FAULT_OUTPUT_OCP     = 5, // Iout >= hard trip limit
  FAULT_OUTPUT_OPP     = 6, // Pout > pout_max
  FAULT_SENSOR_LOST    = 7, // INA219 0x40 or 0x41 lost / offline / invalid
  FAULT_PWM_FAIL       = 8, // LEDC PWM driver initialization failed
  FAULT_EMERGENCY_STOP = 9, // Commanded by user
  // Legacy aliases
  FAULT_OVERVOLTAGE    = 4,
  FAULT_OVERCURRENT    = 5,
  FAULT_UNDERVOLTAGE   = 1
};

struct ConverterControl {
  MPPTState state;          // Current controller state
  FaultReason faultReason;  // Active fault latch reason
  uint16_t cvDuty;          // Current CV PWM duty (0 to 1023, 10-bit)
  uint16_t ccDuty;          // Current CC PWM duty (0 to 1023, 10-bit)
  int8_t cvPolarity;        // +1 (Normal: +duty increases buck load) or -1 (Inverted)
  int8_t pnoDirection;      // P&O perturbation direction (+1 or -1)
  float prevPin;            // Previous valid solar input power (W)
  float prevVin;            // Previous valid solar input voltage (V)
  float targetVoltageV;     // Clamped to 12.60 V max for 3S Li-ion
  float targetCurrentA;     // Configured limit (e.g. 0.60 A for 10W panel)
  bool enabled;             // false at boot, true when user starts MPPT
  uint32_t lastMpptRunMs;   // Timer for P&O interval_ms execution
  uint32_t lastDiagLogMs;   // Periodic Serial telemetry timer
  uint32_t lastStateChangeMs;// Timestamp of last state change
  uint16_t startingRampStep;// Soft-start ramp step counter
  uint32_t lastSoftStartMs; // Timer for soft-start step execution
  float holdPin;            // Baseline solar power when CV hold engaged
  float holdVin;            // Baseline solar voltage when CV hold engaged
  float trackedVoc;         // Highest observed open-circuit / unloaded solar voltage
  bool mppLocked;           // True when optimal MPP has been found & locked
  uint16_t optimalCvDuty;   // Locked optimal CV duty cycle
  float lockedMppPowerW;    // Baseline solar power at MPP lock time
  uint32_t cvStableStartMs; // Timestamp when Vout entered and remained in stable regulation band
  uint32_t lastCcRampMs;    // Timer for gradual CC reference ramp step
  uint32_t lastCvAdjustMs;  // Timer for CV output voltage regulation step
};

// Function prototypes to avoid Arduino preprocessor hoisting issues
const char* getConverterStateStr(MPPTState st);
const char* getFaultReasonStr(FaultReason r);
void setFactoryDefaults(SolarSettings &s);
bool validateSettings(const SolarSettings &s, String &errMsg);
bool saveSettings(const SolarSettings &s);
void loadSettings();
void mapTouchToScreen(int rawX, int rawY, int &scrX, int &scrY);
void processTouchInput();
void initTouch();
void printResetReason();
bool initSolarSensor();
bool configureINA219Sensor(uint8_t addr);
uint8_t readINA219Reg16(uint8_t addr, uint8_t regAddr, uint16_t &outVal);
uint8_t writeINA219Reg16(uint8_t addr, uint8_t regAddr, uint16_t val);
uint8_t readINA219Reg16(uint8_t regAddr, uint16_t &outVal);
uint8_t writeINA219Reg16(uint8_t regAddr, uint16_t val);
bool updateSolarMeasurements();
void updateMonitoringSolarValues(bool forceRedraw = false);
void drawBatteryMonitoringScreen();
void updateMonitoringBatteryValues(bool forceRedraw = false);
void drawBattSettingsScreen();
void drawACMonitoringScreen();
void updateMonitoringACValues(bool forceRedraw = false);
void drawLoadManagementScreen();
void updateLoadManagementValues(bool forceRedraw = false);
void initBatterySensors();
void updateBatteryMeasurements();
float readCellVoltage(uint8_t pin);
float readAdcPinVoltage(uint8_t pin);
bool initACSensor();
void updateACMeasurements();
void initConverterPWM();
void disableConverterPWM(uint8_t reason = 0);
void enableConverterPWM();
void startMPPT();
void stopMPPT();
void resetConverterFault();
void setConverterCVDuty(int duty);
void setConverterCCDuty(int duty);
void updateConverterControl();
void runPerturbAndObserve();
void printConverterDiagnostics();
float getSolarVoltageFloor();
float getEffectiveCurrentLimit();
float getEffectiveVoltageTarget();
uint16_t getNominalCcDuty(float iLimit);
uint16_t getEffectiveMaxCcDuty(float iLimit);

enum AppScreen {
  SCREEN_BOOT,
  SCREEN_MONITOR,
  SCREEN_BATTERY,
  SCREEN_AC,
  SCREEN_LOAD,
  SCREEN_SETTINGS,
  SCREEN_BATT_SETTINGS
};

// =====================================================
// [PRESERVED HARDWARE CONFIGURATION - DO NOT MODIFY]
// =====================================================
class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ST7789 panel;
  lgfx::Bus_SPI bus;

public:
  LGFX() {
    auto bcfg = bus.config();

    bcfg.spi_host = SPI2_HOST;
    bcfg.spi_mode = 0;
    bcfg.freq_write = 20000000;
    bcfg.freq_read = 10000000;
    bcfg.spi_3wire = false;  // Full-duplex SPI with MISO enabled for shared touch controller
    bcfg.use_lock = true;
    bcfg.pin_sclk = 12;
    bcfg.pin_mosi = 11;
    bcfg.pin_miso = 13;      // GPIO 13 shared MISO (HR2046 DOUT)
    bcfg.pin_dc = 2;

    bus.config(bcfg);
    panel.setBus(&bus);

    auto pcfg = panel.config();

    pcfg.pin_cs = 5;
    pcfg.pin_rst = 4;
    pcfg.pin_busy = -1;
    pcfg.panel_width = 240;
    pcfg.panel_height = 320;
    pcfg.offset_x = 0;
    pcfg.offset_y = 0;
    pcfg.offset_rotation = 0;
    pcfg.invert = false;
    pcfg.rgb_order = false;  // Preserved color order setting
    pcfg.dlen_16bit = false;
    pcfg.bus_shared = true;

    panel.config(pcfg);
    setPanel(&panel);
  }
};

LGFX tft;

// =====================================================
// RGB565 COLOR DEFINITIONS & HELPERS
// =====================================================
inline uint16_t color565(uint8_t r, uint8_t g, uint8_t b) {
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

#define COLOR_WHITE        0xFFFF
#define COLOR_BLACK        0x0000
#define COLOR_ORANGE       0xFC60  // RGB(255, 140, 0) - Solar Output & Brand Accent
#define COLOR_TRACK_BG     0x08A6  // Deep dark navy track background
#define COLOR_TRACK_BORDER 0x5D3B  // Crisp light ice-blue track border

// New UI Palette (Dark Navy, Cyan, Green, Slate, Vivid Blue)
#define COLOR_BG_NAVY      0x08A4  // RGB(8, 18, 36) Deep Navy Dashboard BG
#define COLOR_CARD_BG      0x0948  // RGB(10, 20, 42) Card Container BG
#define COLOR_CARD_BORDER  0x2210  // RGB(35, 65, 110) Card Outline
#define COLOR_VIVID_BLUE   0x03FF  // RGB(0, 127, 255) Vivid Bright Blue Separator & Outlines
#define COLOR_ORANGE_YEL   0xFDC0  // RGB(255, 184, 0) Bright Amber-Orange Solar Output
#define COLOR_CYAN_ACCENT  0x067F  // RGB(0, 205, 255) MPPT Output Accent
#define COLOR_GREEN_ACCENT 0x074C  // RGB(0, 230, 110) Status & Efficiency Accent
#define COLOR_TEXT_MUTED   0x9CF3  // RGB(155, 180, 205) Label / Unit Gray-Blue
#define COLOR_ALERT_RED    0xD945  // RGB(215, 45, 45) Warning / Reset

// =====================================================
// [PRESERVED BOOT SCREEN LOGIC - UNCHANGED]
// =====================================================

const int PROGRESS_BAR_X = 40;
const int PROGRESS_BAR_Y = 160;
const int PROGRESS_BAR_WIDTH = 240;
const int PROGRESS_BAR_HEIGHT = 16;
const int PROGRESS_BAR_RADIUS = 5;

inline uint16_t getGradientColor(int y) {
  if (y < 0) y = 0;
  if (y > 239) y = 239;
  uint8_t r = 8 + (16 * y) / 239;
  uint8_t g = 16 + (52 * y) / 239;
  uint8_t b = 48 + (100 * y) / 239;
  return color565(r, g, b);
}

void drawBackground() {
  for (int y = 0; y < 240; y++) {
    tft.drawFastHLine(0, y, 320, getGradientColor(y));
  }
}

void drawBackgroundBand(int startY, int h) {
  int endY = startY + h;
  if (endY > 240) endY = 240;
  for (int y = startY; y < endY; y++) {
    tft.drawFastHLine(0, y, 320, getGradientColor(y));
  }
}

void drawLogoEmblem(int cx, int cy) {
  const int r = 18;

  tft.drawCircle(cx, cy, r, COLOR_ORANGE);
  tft.drawCircle(cx, cy, r - 1, COLOR_ORANGE);

  tft.drawFastVLine(cx, cy - r - 3, 3, COLOR_ORANGE);
  tft.drawFastVLine(cx, cy + r + 1, 3, COLOR_ORANGE);
  tft.drawFastHLine(cx - r - 3, cy, 3, COLOR_ORANGE);
  tft.drawFastHLine(cx + r + 1, cy, 3, COLOR_ORANGE);

  tft.fillTriangle(cx + 2, cy - 11, cx + 7, cy - 11, cx - 2, cy + 1, COLOR_ORANGE);
  tft.fillTriangle(cx + 2, cy - 11, cx - 2, cy + 1, cx - 6, cy - 1, COLOR_ORANGE);
  tft.fillTriangle(cx - 2, cy + 1, cx + 5, cy, cx + 1, cy + 3, COLOR_ORANGE);
  tft.fillTriangle(cx + 5, cy, cx - 4, cy + 11, cx + 0, cy + 3, COLOR_ORANGE);
  tft.fillTriangle(cx + 0, cy + 3, cx - 4, cy + 11, cx - 4, cy + 3, COLOR_ORANGE);

  tft.drawFastHLine(cx - 12, cy - 4, 4, COLOR_ORANGE);
  tft.drawFastHLine(cx + 9, cy + 4, 4, COLOR_ORANGE);
}

void drawWordmark(int x, int y) {
  tft.setTextSize(3);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(x, y);
  tft.print("POWERLAY");
  tft.setCursor(x + 1, y);
  tft.print("POWERLAY");
}

void drawVersionText(int x, int y) {
  tft.setTextSize(1);
  tft.setTextColor(COLOR_ORANGE);
  tft.setCursor(x, y);
  tft.print("VERSION 1.0");
}

void drawStatusText(const char *status) {
  const int statusY = 114;
  const int statusHeight = 20;

  drawBackgroundBand(statusY - 2, statusHeight);

  tft.setTextSize(2);
  tft.setTextColor(COLOR_ORANGE);

  int textWidth = tft.textWidth(status);
  int x = (320 - textWidth) / 2;
  if (x < 0) x = 0;

  tft.setCursor(x, statusY);
  tft.print(status);
}

void drawProgressBarTrack() {
  tft.fillRoundRect(PROGRESS_BAR_X, PROGRESS_BAR_Y, PROGRESS_BAR_WIDTH, PROGRESS_BAR_HEIGHT, PROGRESS_BAR_RADIUS, COLOR_TRACK_BG);
  tft.drawRoundRect(PROGRESS_BAR_X, PROGRESS_BAR_Y, PROGRESS_BAR_WIDTH, PROGRESS_BAR_HEIGHT, PROGRESS_BAR_RADIUS, COLOR_TRACK_BORDER);
}

void updateProgressBar(int progress) {
  if (progress < 0) progress = 0;
  if (progress > 100) progress = 100;

  int innerX = PROGRESS_BAR_X + 2;
  int innerY = PROGRESS_BAR_Y + 2;
  int innerW = PROGRESS_BAR_WIDTH - 4;
  int innerH = PROGRESS_BAR_HEIGHT - 4;

  int fillW = (innerW * progress) / 100;

  if (fillW > 0) {
    int r = 3;
    if (r > fillW / 2) r = fillW / 2;
    tft.fillRoundRect(innerX, innerY, fillW, innerH, r, COLOR_ORANGE);
  }
}

void animateProgressBar() {
  for (int p = 0; p <= 100; p++) {
    updateProgressBar(p);
    delay(15);
  }
  drawStatusText("SYSTEM READY");
}

void drawBootScreen() {
  drawBackground();
  drawLogoEmblem(82, 50);
  drawWordmark(117, 39);
  drawVersionText(117, 68);
  drawStatusText("INITIALIZING...");
  drawProgressBarTrack();
}

void initDisplay() {
  tft.init();
  tft.setRotation(1);
}

// =====================================================
// PERSISTENT SOLAR SETTINGS STORAGE INSTANCES & NVS
// =====================================================

SolarSettings activeSettings;  // Stored active settings
SolarSettings editSettings;    // Working copy during settings adjustment

Preferences prefs;
const char* PREFS_NAMESPACE = "solar_mppt";

void setFactoryDefaults(SolarSettings &s) {
  // Safe default bounds based on 10W Solar Panel (17.5V Vmp, 21.6V Voc) and 3S Li-ion Battery (12.6V max)
  // vin_min is set to 14.0V to satisfy buck-converter topology consistency (vin_min > vout_target, 14.0V > 12.6V)
  s.vin_min = 14.0f;
  s.vin_max = 50.0f;
  s.iin_max = 1.0f;
  s.pin_min = 1.0f;

  s.algorithm = 0;          // 0: P&O (Active MPPT)
  s.interval_ms = 150;      // 150ms interval (sufficient settling time for LC filter & INA219)
  s.step_size = 0.5f;       // 0.5% duty step

  s.batt_cells = 3;         // Default: 3S Li-ion configuration
  s.vout_target = 12.6f;    // 12.6V 3S Li-ion max charging cutoff (4.2V/cell)
  s.iout_max = 0.6f;        // 0.6A max (10W solar panel / 2500mAh 3S pack safe charge)
  s.pout_max = 10.0f;       // 10W panel max rating
  s.vout_configured = false;// Marked unconfigured until hardware verified

  s.vin_scale = 1.000f;
  s.vin_offset = 0.00f;
  s.iin_scale = 1.000f;
  s.iin_offset = 0.00f;
  s.vout_scale = 1.000f;
  s.vout_offset = 0.00f;
  s.iout_scale = 1.000f;
  s.iout_offset = 0.00f;
}

void loadSettings() {
  prefs.begin(PREFS_NAMESPACE, true); // Read-only mode
  size_t storedSize = prefs.getBytesLength("cfg");
  if (storedSize == sizeof(SolarSettings)) {
    SolarSettings loaded;
    prefs.getBytes("cfg", &loaded, sizeof(SolarSettings));
    String err;
    if (validateSettings(loaded, err)) {
      activeSettings = loaded;
      Serial.println("[NVS] Loaded valid SolarSettings from NVS");
      Serial.printf("[NVS] Configuration: %dS cells | Vout_target: %.2fV | Dynamic OVP: %.2fV\n",
                    activeSettings.batt_cells, activeSettings.vout_target, activeSettings.vout_target + 0.25f);
    } else {
      Serial.printf("[NVS] WARNING: Stored settings failed validation (%s). Retaining NVS intact, loading safe defaults in memory.\n", err.c_str());
      setFactoryDefaults(activeSettings);
    }
  } else {
    Serial.println("[NVS] No valid configuration block found. Loading factory defaults.");
    setFactoryDefaults(activeSettings);
  }
  prefs.end();
}

String validationError = "";

bool validateSettings(const SolarSettings &s, String &errMsg) {
  // Functional Settings Validation
  if (s.vout_target < 4.0f || s.vout_target > 30.0f) {
    errMsg = "Vout 4-30V";
    return false;
  }
  if (s.iout_max < 0.5f || s.iout_max > 15.0f) {
    errMsg = "Iout 0.5-15A";
    return false;
  }
  if (s.batt_cells < 1 || s.batt_cells > 4) {
    errMsg = "Cells 1-4S";
    return false;
  }
  errMsg = "";
  return true;
}

bool saveSettings(const SolarSettings &s) {
  if (!validateSettings(s, validationError)) {
    return false;
  }
  prefs.begin(PREFS_NAMESPACE, false); // Read-write
  size_t written = prefs.putBytes("cfg", &s, sizeof(SolarSettings));
  prefs.end();
  if (written == sizeof(SolarSettings)) {
    activeSettings = s;
    validationError = "";
    return true;
  }
  validationError = "NVS Write Error";
  return false;
}

// =====================================================
// SCREEN STATE MANAGEMENT & NAVIGATION
// =====================================================

AppScreen currentScreen = SCREEN_BOOT;
AppScreen previousScreen = SCREEN_MONITOR;
uint32_t lastNavTime = 0; // Navigation guard timestamp
bool isBatteryConnected = false; // Manual battery relay state (false = disconnected/safe, true = connected)
bool settingsChanged = false;
bool settingsSaveNotice = false;
bool confirmDefaultsPrompt = false;

// Forward declarations
void drawSolarMonitoringScreen();
void drawSolarSettingsScreen();
void drawBattSettingsScreen();
void handleTouch(int tx, int ty);

// =====================================================
// UI HITBOX DEFINITIONS (Shared by Rendering & Touch Hit-Testing)
// =====================================================

struct UIRect {
  int16_t x, y, w, h;
  inline bool contains(int px, int py) const {
    return (px >= x && px < (x + w) && py >= y && py < (y + h));
  }
};

// Solar Monitoring Page UI Rectangles
const UIRect RECT_MONITOR_HEADER        = { 0,   0, 320,  42 };
const UIRect RECT_MONITOR_PANEL1_VOLT   = { 4,  46, 153,  35 }; // Solar Output VOLT row
const UIRect RECT_MONITOR_PANEL1_CURR   = { 4,  81, 153,  35 }; // Solar Output CURR row (Y: 81-115)
const UIRect RECT_MONITOR_PANEL1_POWR   = { 4, 116, 153,  48 }; // Solar Output POWR row (Y: 116-163)
const UIRect RECT_MONITOR_PANEL2_VOLT   = { 163, 46, 153, 35 }; // MPPT Output VOLT row
const UIRect RECT_MONITOR_PANEL2_CURR   = { 163, 81, 153, 35 }; // MPPT Output CURR row (Y: 81-115)
const UIRect RECT_MONITOR_PANEL2_POWR   = { 163, 116, 153, 48 }; // MPPT Output POWR row (Y: 116-163)
const UIRect RECT_MONITOR_EFFICIENCY    = { 4, 168, 175,  48 }; // MPPT Efficiency panel
const UIRect RECT_MONITOR_SETTINGS_BTN  = { 185, 168, 131, 48 }; // SOLAR SETTINGS button (shared)
const UIRect RECT_MONITOR_FOOTER        = { 0, 220, 320,  20 }; // Status Footer

// Battery Monitoring Page UI Rectangles
const UIRect RECT_BATT_HEADER           = {   0,   0, 320,  42 };
const UIRect RECT_BATT_PANEL1           = {   4,  46, 153, 118 }; // Battery Pack Panel (Left)
const UIRect RECT_BATT_PANEL2           = { 163,  46, 153, 118 }; // Cell Voltages Panel (Right)
const UIRect RECT_BATT_SOC              = {   4, 168, 175,  48 }; // State of Charge (SOC) Panel
const UIRect RECT_BATT_BACK_BTN         = { 185, 168,  62,  48 }; // Navigation button back to Solar Output
const UIRect RECT_BATT_SETTINGS_BTN     = { 252, 168,  64,  48 }; // Navigation button to Battery Settings
const UIRect RECT_BATT_FOOTER           = {   0, 220, 320,  20 }; // Battery Status Footer

// AC Monitoring Page UI Rectangles
const UIRect RECT_AC_HEADER             = {   0,   0, 320,  42 };
const UIRect RECT_AC_PANEL1             = {   4,  46, 153, 118 }; // AC Output Panel (Left)
const UIRect RECT_AC_PANEL2             = { 163,  46, 153, 118 }; // Grid / Load Panel (Right)
const UIRect RECT_AC_STATUS             = {   4, 168, 175,  48 }; // Inverter Status Panel
const UIRect RECT_AC_BACK_BTN           = { 185, 168, 131,  48 }; // Navigation button back to Battery Monitoring
const UIRect RECT_AC_FOOTER             = {   0, 220, 320,  20 }; // AC Status Footer

// Load Management Page UI Rectangles
const UIRect RECT_LOAD_HEADER           = {   0,   0, 320,  42 };
const UIRect RECT_LOAD_PANEL_RELAYS     = {   4,  46, 312, 118 }; // 3 Priority Relay Channels
const UIRect RECT_LOAD_PANEL_TELEMETRY  = {   4, 168, 175,  48 }; // Solar Power & Battery SOC
const UIRect RECT_LOAD_BACK_BTN         = { 185, 168, 131,  48 }; // Navigation button back to AC Monitoring
const UIRect RECT_LOAD_FOOTER           = {   0, 220, 320,  20 }; // Load Status Footer

// Solar Settings Page UI Rectangles (Single-Page Functional Layout)
const UIRect RECT_SETTINGS_HEADER       = {   0,   0, 320,  28 };
const UIRect RECT_SETTINGS_PANEL        = {   4,  32, 312, 164 };
const UIRect RECT_SETTINGS_BTN_DEFAULTS = {   4, 204, 114,  32 };
const UIRect RECT_SETTINGS_BTN_CANCEL   = { 122, 204,  88,  32 };
const UIRect RECT_SETTINGS_BTN_SAVE     = { 214, 204, 102,  32 };

// Hitbox check with small touch margin for resistive screen (+/- 3px around button):
inline bool isSolarSettingsHit(int x, int y) {
  return (x >= (RECT_MONITOR_SETTINGS_BTN.x - 3) && x <= 319 &&
          y >= (RECT_MONITOR_SETTINGS_BTN.y - 3) && y <= (RECT_MONITOR_SETTINGS_BTN.y + RECT_MONITOR_SETTINGS_BTN.h + 3));
}

inline bool isStartStopBadgeHit(int x, int y) {
  // Hitbox for the top-right operating status badge & touch hint (X: 210 to 319, Y: 0 to 36)
  return (x >= 210 && x <= 319 && y >= 0 && y <= 36);
}

inline bool isBatteryBackHit(int x, int y) {
  return (x >= 180 && x <= 249 && y >= 165 && y <= 218);
}

inline bool isBatterySettingsHit(int x, int y) {
  return (x >= 250 && x <= 319 && y >= 165 && y <= 218);
}

inline bool isACBackHit(int x, int y) {
  return (x >= (RECT_AC_BACK_BTN.x - 3) && x <= 319 &&
          y >= (RECT_AC_BACK_BTN.y - 3) && y <= (RECT_AC_BACK_BTN.y + RECT_AC_BACK_BTN.h + 3));
}

inline bool isLoadBackHit(int x, int y) {
  return (x >= (RECT_LOAD_BACK_BTN.x - 3) && x <= 319 &&
          y >= (RECT_LOAD_BACK_BTN.y - 3) && y <= (RECT_LOAD_BACK_BTN.y + RECT_LOAD_BACK_BTN.h + 3));
}

// UI Element Detector for Telemetry & Diagnostics
const char* detectMonitoringElement(int x, int y) {
  if (currentScreen == SCREEN_MONITOR) {
    if (isStartStopBadgeHit(x, y)) {
      return "START_STOP_BADGE";
    }
    if (isSolarSettingsHit(x, y)) {
      return "SOLAR_SETTINGS";
    }
    if (RECT_MONITOR_PANEL1_CURR.contains(x, y) || RECT_MONITOR_PANEL2_CURR.contains(x, y)) {
      return "CURR";
    }
    if (RECT_MONITOR_PANEL1_VOLT.contains(x, y) || RECT_MONITOR_PANEL2_VOLT.contains(x, y)) {
      return "VOLT";
    }
    if (RECT_MONITOR_PANEL1_POWR.contains(x, y) || RECT_MONITOR_PANEL2_POWR.contains(x, y)) {
      return "POWR";
    }
    if (RECT_MONITOR_EFFICIENCY.contains(x, y)) {
      return "EFFICIENCY";
    }
    if (RECT_MONITOR_HEADER.contains(x, y)) {
      return "HEADER";
    }
    if (RECT_MONITOR_FOOTER.contains(x, y)) {
      return "FOOTER";
    }
  } else if (currentScreen == SCREEN_BATTERY) {
    if (isBatteryBackHit(x, y)) {
      return "BATT_RETURN_BTN";
    }
    if (isBatterySettingsHit(x, y)) {
      return "BATT_SETTINGS_BTN";
    }
    if (RECT_BATT_PANEL1.contains(x, y)) {
      return "BATT_PACK";
    }
    if (RECT_BATT_PANEL2.contains(x, y)) {
      return "BATT_CELLS";
    }
    if (RECT_BATT_SOC.contains(x, y)) {
      return "BATT_SOC";
    }
    if (RECT_BATT_HEADER.contains(x, y)) {
      return "BATT_HEADER";
    }
    if (RECT_BATT_FOOTER.contains(x, y)) {
      return "BATT_FOOTER";
    }
  } else if (currentScreen == SCREEN_BATT_SETTINGS) {
    return "BATT_SETTINGS_PAGE";
  } else if (currentScreen == SCREEN_AC) {
    if (isACBackHit(x, y)) {
      return "AC_RETURN_BTN";
    }
    if (RECT_AC_PANEL1.contains(x, y)) {
      return "AC_PANEL_OUT";
    }
    if (RECT_AC_PANEL2.contains(x, y)) {
      return "AC_PANEL_GRID";
    }
    if (RECT_AC_STATUS.contains(x, y)) {
      return "AC_STATUS";
    }
    if (RECT_AC_HEADER.contains(x, y)) {
      return "AC_HEADER";
    }
    if (RECT_AC_FOOTER.contains(x, y)) {
      return "AC_FOOTER";
    }
  } else if (currentScreen == SCREEN_LOAD) {
    if (isLoadBackHit(x, y)) {
      return "LOAD_RETURN_BTN";
    }
    if (RECT_LOAD_PANEL_RELAYS.contains(x, y)) {
      return "LOAD_RELAYS";
    }
    if (RECT_LOAD_PANEL_TELEMETRY.contains(x, y)) {
      return "LOAD_TELEMETRY";
    }
    if (RECT_LOAD_HEADER.contains(x, y)) {
      return "LOAD_HEADER";
    }
    if (RECT_LOAD_FOOTER.contains(x, y)) {
      return "LOAD_FOOTER";
    }
  }
  return "NONE";
}

// =====================================================
// DUAL INA219 SENSORS: DATA MODEL & INDEPENDENT SENSOR OBJECTS
// =====================================================

// Dedicated Adafruit_INA219 objects for each independent I2C address
Adafruit_INA219 ina219Input(INA219_ADDR_INPUT);    // 0x40: Solar Input Sensor Object
Adafruit_INA219 ina219Output(INA219_ADDR_OUTPUT);  // 0x41: MPPT Converter Output Sensor Object
#define ina219 ina219Input                         // Backward-compatibility alias

bool ina219Connected = false;                      // Legacy alias for inputSensorDetected

// Independent sensor detection flags (rechecked independently at runtime)
bool inputSensorDetected  = false; // Address 0x40: Solar Input INA219
bool outputSensorDetected = false; // Address 0x41: MPPT Converter Output INA219

struct SolarMeasurements {
  float rawVoltageV;            // Raw measured bus voltage + shunt drop (V)
  float rawCurrentA;            // Raw measured shunt current (A)
  float rawPowerW;              // Raw measured power (V_raw * I_raw) (W)
  float solarVoltageV;          // Calibrated panel voltage (V)
  float solarCurrentA;          // Calibrated panel current (A)
  float solarPowerW;            // Calibrated panel power (W) = V * I
  bool sensorAvailable;         // True if sensor is connected and data is valid
  uint32_t lastSuccessfulReadMs;// Millis timestamp of last valid sample
};

SolarMeasurements liveSolar = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, false, 0 };

struct ConverterOutputMeasurements {
  float rawVoltageV;            // Raw measured converter output bus voltage + shunt drop (V)
  float rawCurrentA;            // Raw measured converter output current (A)
  float rawPowerW;              // Raw measured converter output power (W)
  float outputVoltageV;         // Calibrated converter output voltage (V)
  float outputCurrentA;         // Calibrated converter output current (A)
  float outputPowerW;           // Calibrated converter output power (W) = V * I
  bool sensorAvailable;         // True if output sensor is connected and data is valid
  uint32_t lastSuccessfulReadMs;// Millis timestamp of last valid sample
};

ConverterOutputMeasurements liveOutput = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, false, 0 };

// =====================================================
// BATTERY MONITORING DATA MODEL & STATE
// =====================================================

enum BatteryChargingStatus {
  BATT_STATUS_IDLE,
  BATT_STATUS_CHARGING,
  BATT_STATUS_DISCHARGING
};

struct BatteryMeasurements {
  float packVoltageV;      // Total pack voltage (V)
  float packCurrentA;      // Battery pack current (A)
  float packPowerW;        // Battery pack power (W)
  float cellVoltageV[4];   // Individual cell voltages: Cell 1, 2, 3, 4 (V)
  float socPercent;        // State of charge (SOC %)
  BatteryChargingStatus status;
  bool packSensorAvailable;  // True only when dedicated battery pack sensor is connected
  bool cellSensorsAvailable; // True only when valid cell-level measurement hardware is active
};

// Default state: Hardware unconfigured -> UI strictly reports "--.--" / "N/A"
BatteryMeasurements liveBattery = {
  0.0f, 0.0f, 0.0f,
  { 0.0f, 0.0f, 0.0f, 0.0f },
  0.0f,
  BATT_STATUS_IDLE,
  false, // packSensorAvailable = false (no fake values)
  false  // cellSensorsAvailable = false (no fake values)
};

// =====================================================
// AC MONITORING DATA MODEL & STATE
// =====================================================

struct ACMeasurements {
  float acVoltageV;
  float acCurrentA;
  float acPowerW;
  float frequencyHz;
  float powerFactor;
  float energyKWh;
  bool sensorAvailable;
};

// Default state: Hardware unconfigured -> UI strictly reports "--.--" / "N/A"
ACMeasurements liveAC = {
  0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, false
};

// Pointer to PZEM004Tv30 instance (initialized during setup on Serial1)
PZEM004Tv30* pPzem = nullptr;

// =====================================================
// BUCK CONVERTER CV/CC CONTROL STATE INSTANCE
// =====================================================

// Safe startup state: 0% duty cycle, switching inhibited, STOPPED mode
ConverterControl convCtrl = {
  MPPT_STATE_STOPPED,
  FAULT_NONE,
  0,                    // cvDuty = 0
  0,                    // ccDuty = 0
  1,                    // cvPolarity = +1 (Normal polarity: increasing duty increases buck load)
  1,                    // pnoDirection = +1 (Initial perturbation)
  0.0f,                 // prevPin = 0.0W
  0.0f,                 // prevVin = 0.0V
  BATT_3S_MAX_VOLTAGE,  // targetVoltageV = 12.60V
  PANEL_10W_MAX_CURRENT,// targetCurrentA = 0.60A
  false,                // enabled = false (Must not energize at boot)
  0,                    // lastMpptRunMs = 0
  0,                    // lastDiagLogMs = 0
  0,                    // lastStateChangeMs = 0
  0,                    // startingRampStep = 0
  0,                    // lastSoftStartMs = 0
  0.0f,                 // holdPin = 0.0W
  0.0f,                 // holdVin = 0.0V
  21.60f,               // trackedVoc = 21.60V (Default 10W panel Voc)
  false,                // mppLocked = false (Optimal MPP finding not yet locked)
  0,                    // optimalCvDuty = 0
  0.0f,                 // lockedMppPowerW = 0.0W
  0,                    // cvStableStartMs = 0
  0,                    // lastCcRampMs = 0
  0                     // lastCvAdjustMs = 0
};

const char* getConverterStateStr(MPPTState st) {
  switch (st) {
    case MPPT_STATE_STOPPED:       return "STOPPED";
    case MPPT_STATE_STARTING:      return "STARTING";
    case MPPT_STATE_TRACKING:      return "TRACKING";
    case MPPT_STATE_CURRENT_LIMIT: return "CURR_LIM";
    case MPPT_STATE_LOW_POWER:     return "LOW_PWR";
    case MPPT_STATE_FAULT:         return "FAULT";
    case MPPT_STATE_MANUAL:        return "MANUAL";
    case MPPT_STATE_CV_HOLD:       return "CV_HOLD";
    default:                       return "UNKNOWN";
  }
}

const char* getFaultReasonStr(FaultReason r) {
  switch (r) {
    case FAULT_NONE:           return "NONE";
    case FAULT_INPUT_UVLO:     return "INPUT_UVLO (Vin < Vin_min)";
    case FAULT_INPUT_OVLO:     return "INPUT_OVLO (Vin > Vin_max)";
    case FAULT_INPUT_OCP:      return "INPUT_OCP (Iin > Iin_max)";
    case FAULT_OUTPUT_OVP:     return "OUTPUT_OVP (Vout >= Limit)";
    case FAULT_OUTPUT_OCP:     return "OUTPUT_OCP (Iout >= 1.20A)";
    case FAULT_OUTPUT_OPP:     return "OUTPUT_OPP (Pout > Pout_max)";
    case FAULT_SENSOR_LOST:    return "SENSOR_LOST (INA219 Fault/Offline)";
    case FAULT_PWM_FAIL:       return "PWM_INIT_FAILED";
    case FAULT_EMERGENCY_STOP: return "EMERGENCY_STOP";
    default:                   return "UNKNOWN";
  }
}

bool initSolarSensor() {
  Serial.println("\n========================================================");
  Serial.println("  POWERLAY - DUAL INA219 I2C SENSORS INITIALIZATION");
  Serial.println("========================================================");
  Serial.printf("[I2C] Target Pins: SDA=GPIO%d, SCL=GPIO%d | Clock: 100kHz\n", I2C_SDA_PIN, I2C_SCL_PIN);
  Serial.printf("[I2C] Dual Addresses: Input=0x%02X, Output=0x%02X\n", INA219_ADDR_INPUT, INA219_ADDR_OUTPUT);

  // 1. I2C Bus Clean Reset & 9-Clock Recovery Pulse
  // If a sensor was left in an active state from a previous reset, clocking SCL releases the bus.
  pinMode(I2C_SCL_PIN, OUTPUT);
  pinMode(I2C_SDA_PIN, INPUT_PULLUP);
  digitalWrite(I2C_SCL_PIN, HIGH);
  delayMicroseconds(10);
  for (int i = 0; i < 9; i++) {
    digitalWrite(I2C_SCL_PIN, LOW);
    delayMicroseconds(5);
    digitalWrite(I2C_SCL_PIN, HIGH);
    delayMicroseconds(5);
  }
  delay(10);

  // 2. Initialize TwoWire peripheral
  Wire.end(); // Clear any previous peripheral state
  delay(10);
  Wire.setPins(I2C_SDA_PIN, I2C_SCL_PIN);
  bool wireOk = Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 100000);
  Wire.setTimeOut(25); // Prevent any bus hang or watchdog starvation
  delay(20);
  Serial.printf("[I2C] Wire.begin(%d, %d, 100000) -> %s\n", I2C_SDA_PIN, I2C_SCL_PIN, wireOk ? "SUCCESS" : "FAILED");

  // 3. Controlled Diagnostic: Bus scan (addresses 0x01 to 0x7E)
  Serial.println("[I2C SCAN] Scanning addresses 0x01 to 0x7E on Wire instance...");
  int foundCount = 0;
  bool addrInputFound = false;
  bool addrOutputFound = false;

  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    byte err = Wire.endTransmission();
    if (err == 0) {
      Serial.printf("[I2C SCAN]  -> Device detected at address 0x%02X\n", addr);
      foundCount++;
      if (addr == INA219_ADDR_INPUT)  addrInputFound = true;
      if (addr == INA219_ADDR_OUTPUT) addrOutputFound = true;
    } else if (err == 4) {
      Serial.printf("[I2C SCAN]  -> Bus error at address 0x%02X\n", addr);
    }
  }

  Serial.printf("[I2C SCAN] Scan complete: %d device(s) found.\n", foundCount);

  // 4. Retry probes if either target sensor was missed on initial pass
  if (!addrInputFound) {
    for (int retry = 1; retry <= 3; retry++) {
      delay(30);
      Wire.beginTransmission(INA219_ADDR_INPUT);
      if (Wire.endTransmission() == 0) {
        addrInputFound = true;
        Serial.printf("[I2C]  -> Input sensor (0x%02X) ACK received on retry %d\n", INA219_ADDR_INPUT, retry);
        break;
      }
    }
  }
  if (!addrOutputFound) {
    for (int retry = 1; retry <= 3; retry++) {
      delay(30);
      Wire.beginTransmission(INA219_ADDR_OUTPUT);
      if (Wire.endTransmission() == 0) {
        addrOutputFound = true;
        Serial.printf("[I2C]  -> Output sensor (0x%02X) ACK received on retry %d\n", INA219_ADDR_OUTPUT, retry);
        break;
      }
    }
  }

  // 5. Configure Input INA219 (0x40) if detected
  if (addrInputFound) {
    ina219Input.begin(&Wire);
    if (configureINA219Sensor(INA219_ADDR_INPUT)) {
      inputSensorDetected = true;
      ina219Connected = true;
      liveSolar.sensorAvailable = true;
      uint16_t bootCfg = 0, bootCal = 0, bootBus = 0;
      readINA219Reg16(INA219_ADDR_INPUT, 0x00, bootCfg);
      readINA219Reg16(INA219_ADDR_INPUT, 0x05, bootCal);
      readINA219Reg16(INA219_ADDR_INPUT, 0x02, bootBus);
      float vBoot = ((bootBus >> 3) * 4) * 0.001f;
      Serial.printf("[INA219] Input Sensor  (0x%02X): DETECTED - Config: 0x%04X, Cal: 0x%04X, RawBus: 0x%04X (%.2fV)\n",
                    INA219_ADDR_INPUT, bootCfg, bootCal, bootBus, vBoot);
    } else {
      inputSensorDetected = false;
      ina219Connected = false;
      liveSolar.sensorAvailable = false;
      Serial.printf("[INA219] Input Sensor  (0x%02X): ACKed but register config/readback verification failed!\n", INA219_ADDR_INPUT);
    }
  } else {
    inputSensorDetected = false;
    ina219Connected = false;
    liveSolar.sensorAvailable = false;
    Serial.printf("[INA219] Input Sensor  (0x%02X): NOT DETECTED (No ACK)\n", INA219_ADDR_INPUT);
  }

  // 6. Configure Output INA219 (0x41) if detected
  if (addrOutputFound) {
    ina219Output.begin(&Wire);
    if (configureINA219Sensor(INA219_ADDR_OUTPUT)) {
      outputSensorDetected = true;
      liveOutput.sensorAvailable = true;
      uint16_t bootCfg = 0, bootCal = 0, bootBus = 0;
      readINA219Reg16(INA219_ADDR_OUTPUT, 0x00, bootCfg);
      readINA219Reg16(INA219_ADDR_OUTPUT, 0x05, bootCal);
      readINA219Reg16(INA219_ADDR_OUTPUT, 0x02, bootBus);
      float vBoot = ((bootBus >> 3) * 4) * 0.001f;
      Serial.printf("[INA219] Output Sensor (0x%02X): DETECTED - Config: 0x%04X, Cal: 0x%04X, RawBus: 0x%04X (%.2fV)\n",
                    INA219_ADDR_OUTPUT, bootCfg, bootCal, bootBus, vBoot);
    } else {
      outputSensorDetected = false;
      liveOutput.sensorAvailable = false;
      Serial.printf("[INA219] Output Sensor (0x%02X): ACKed but register config/readback verification failed!\n", INA219_ADDR_OUTPUT);
    }
  } else {
    outputSensorDetected = false;
    liveOutput.sensorAvailable = false;
    Serial.printf("[INA219] Output Sensor (0x%02X): NOT DETECTED (No ACK)\n", INA219_ADDR_OUTPUT);
  }

  Serial.println("========================================================\n");

  // Perform initial measurement immediately during setup so data is ready for the first screen render
  updateSolarMeasurements();

  return (inputSensorDetected || outputSensorDetected);
}

void updateMonitoringSolarValues(bool forceRedraw) {
  if (currentScreen != SCREEN_MONITOR) return;

  static float lastV = -999.0f;
  static float lastI = -999.0f;
  static float lastP = -999.0f;
  static bool lastAvailable = false;
  static bool lastInputDetected = false;

  static float lastOutV = -999.0f;
  static float lastOutI = -999.0f;
  static float lastOutP = -999.0f;
  static bool lastOutAvailable = false;
  static bool lastOutputDetected = false;

  static float lastEffVal = -999.0f;

  if (forceRedraw) {
    lastV = -999.0f;
    lastI = -999.0f;
    lastP = -999.0f;
    lastAvailable = !liveSolar.sensorAvailable;
    lastInputDetected = !inputSensorDetected;

    lastOutV = -999.0f;
    lastOutI = -999.0f;
    lastOutP = -999.0f;
    lastOutAvailable = !liveOutput.sensorAvailable;
    lastOutputDetected = !outputSensorDetected;

    lastEffVal = -999.0f;
  }

  const int PANEL1_X = 4, PANEL1_Y = 46;
  const int PANEL2_X = 163, PANEL2_Y = 46;
  const int r1_y = PANEL1_Y + 27; // 73
  const int r2_y = PANEL1_Y + 62; // 108
  const int r3_y = PANEL1_Y + 97; // 143

  // 1. Solar Input (Panel 1) Values: Only show numerical values when sensor is detected AND data valid
  char vStr[8], iStr[8], pStr[8];
  if (inputSensorDetected && liveSolar.sensorAvailable) {
    snprintf(vStr, sizeof(vStr), "%5.2f", liveSolar.solarVoltageV);
    snprintf(iStr, sizeof(iStr), "%5.2f", liveSolar.solarCurrentA);
    snprintf(pStr, sizeof(pStr), "%5.2f", liveSolar.solarPowerW);
  } else {
    strcpy(vStr, "--.--");
    strcpy(iStr, "--.--");
    strcpy(pStr, "--.--");
  }

  bool panel1Changed = forceRedraw ||
                       (liveSolar.sensorAvailable != lastAvailable) ||
                       (inputSensorDetected != lastInputDetected) ||
                       (liveSolar.sensorAvailable && (
                         (fabs(liveSolar.solarVoltageV - lastV) >= 0.01f) ||
                         (fabs(liveSolar.solarCurrentA - lastI) >= 0.01f) ||
                         (fabs(liveSolar.solarPowerW - lastP) >= 0.01f)
                       ));

  if (panel1Changed) {
    lastV = liveSolar.solarVoltageV;
    lastI = liveSolar.solarCurrentA;
    lastP = liveSolar.solarPowerW;
    lastAvailable = liveSolar.sensorAvailable;
    lastInputDetected = inputSensorDetected;

    tft.setTextSize(2);

    // Row 1: Voltage Value
    tft.fillRect(PANEL1_X + 58, r1_y - 1, 64, 18, COLOR_CARD_BG);
    tft.setTextColor(COLOR_WHITE);
    tft.setCursor(PANEL1_X + 60, r1_y);
    tft.print(vStr);

    // Row 2: Current Value
    tft.fillRect(PANEL1_X + 58, r2_y - 1, 64, 18, COLOR_CARD_BG);
    tft.setTextColor(COLOR_WHITE);
    tft.setCursor(PANEL1_X + 60, r2_y);
    tft.print(iStr);

    // Row 3: Power Value
    tft.fillRect(PANEL1_X + 58, r3_y - 1, 64, 18, COLOR_CARD_BG);
    tft.setTextColor(COLOR_WHITE);
    tft.setCursor(PANEL1_X + 60, r3_y);
    tft.print(pStr);
  }

  // 2. MPPT Output (Panel 2) Values: Only show numerical values when sensor is detected AND data valid
  char outVStr[8], outIStr[8], outPStr[8];
  if (outputSensorDetected && liveOutput.sensorAvailable) {
    snprintf(outVStr, sizeof(outVStr), "%5.2f", liveOutput.outputVoltageV);
    snprintf(outIStr, sizeof(outIStr), "%5.2f", liveOutput.outputCurrentA);
    snprintf(outPStr, sizeof(outPStr), "%5.2f", liveOutput.outputPowerW);
  } else {
    strcpy(outVStr, "--.--");
    strcpy(outIStr, "--.--");
    strcpy(outPStr, "--.--");
  }

  bool panel2Changed = forceRedraw ||
                       (liveOutput.sensorAvailable != lastOutAvailable) ||
                       (outputSensorDetected != lastOutputDetected) ||
                       (liveOutput.sensorAvailable && (
                         (fabs(liveOutput.outputVoltageV - lastOutV) >= 0.01f) ||
                         (fabs(liveOutput.outputCurrentA - lastOutI) >= 0.01f) ||
                         (fabs(liveOutput.outputPowerW - lastOutP) >= 0.01f)
                       ));

  if (panel2Changed) {
    lastOutV = liveOutput.outputVoltageV;
    lastOutI = liveOutput.outputCurrentA;
    lastOutP = liveOutput.outputPowerW;
    lastOutAvailable = liveOutput.sensorAvailable;
    lastOutputDetected = outputSensorDetected;

    tft.setTextSize(2);

    // Row 1: Voltage Value
    tft.fillRect(PANEL2_X + 58, r1_y - 1, 64, 18, COLOR_CARD_BG);
    tft.setTextColor(COLOR_WHITE);
    tft.setCursor(PANEL2_X + 60, r1_y);
    tft.print(outVStr);

    // Row 2: Current Value
    tft.fillRect(PANEL2_X + 58, r2_y - 1, 64, 18, COLOR_CARD_BG);
    tft.setTextColor(COLOR_WHITE);
    tft.setCursor(PANEL2_X + 60, r2_y);
    tft.print(outIStr);

    // Row 3: Power Value
    tft.fillRect(PANEL2_X + 58, r3_y - 1, 64, 18, COLOR_CARD_BG);
    tft.setTextColor(COLOR_WHITE);
    tft.setCursor(PANEL2_X + 60, r3_y);
    tft.print(outPStr);
  }

  // 3. Independent Sensor Status Rows, MPPT Status & Efficiency (Bottom Left Card: X: 4 to 178, Y: 168 to 216)
  const int EFF_X = 4, EFF_Y = 168, EFF_W = 175, EFF_H = 48;

  // 0. Update Top Right Status Badge and touch hint if convCtrl.state changed
  static MPPTState lastRenderedConvState = (MPPTState)-1;
  if (forceRedraw || convCtrl.state != lastRenderedConvState) {
    lastRenderedConvState = convCtrl.state;
    const int BADGE_X = 222, BADGE_Y = 3, BADGE_W = 94, BADGE_H = 18;
    uint16_t badgeBorder = COLOR_TEXT_MUTED;
    uint16_t badgeBg = color565(14, 24, 40);
    const char* badgeText = "STOPPED";
    const char* hintText = "[TAP:START] >";

    switch (convCtrl.state) {
      case MPPT_STATE_STOPPED:
        badgeBorder = COLOR_TEXT_MUTED;
        badgeBg = color565(14, 24, 40);
        badgeText = "STOPPED";
        hintText = "[TAP:START] >";
        break;
      case MPPT_STATE_STARTING:
        badgeBorder = COLOR_ORANGE_YEL;
        badgeBg = color565(36, 28, 10);
        badgeText = "STARTING";
        hintText = "[TAP:STOP ] >";
        break;
      case MPPT_STATE_TRACKING:
        badgeBorder = COLOR_GREEN_ACCENT;
        badgeBg = color565(5, 36, 18);
        badgeText = "TRACKING";
        hintText = "[TAP:STOP ] >";
        break;
      case MPPT_STATE_CV_HOLD:
        badgeBorder = COLOR_GREEN_ACCENT;
        badgeBg = color565(5, 36, 18);
        badgeText = "CV_HOLD";
        hintText = "[TAP:STOP ] >";
        break;
      case MPPT_STATE_CURRENT_LIMIT:
        badgeBorder = COLOR_ORANGE_YEL;
        badgeBg = color565(36, 20, 8);
        badgeText = "CURR_LIM";
        hintText = "[TAP:STOP ] >";
        break;
      case MPPT_STATE_LOW_POWER:
        badgeBorder = color565(180, 180, 80);
        badgeBg = color565(28, 28, 14);
        badgeText = "LOW_PWR";
        hintText = "[TAP:STOP ] >";
        break;
      case MPPT_STATE_FAULT:
        badgeBorder = COLOR_ALERT_RED;
        badgeBg = color565(48, 10, 10);
        badgeText = "FAULT!";
        hintText = "[TAP:RESET] >";
        break;
      case MPPT_STATE_MANUAL:
        badgeBorder = COLOR_CYAN_ACCENT;
        badgeBg = color565(10, 30, 50);
        badgeText = "MANUAL";
        hintText = "[TAP:STOP ] >";
        break;
    }

    tft.drawRect(BADGE_X, BADGE_Y, BADGE_W, BADGE_H, badgeBorder);
    tft.fillRect(BADGE_X + 1, BADGE_Y + 1, BADGE_W - 2, BADGE_H - 2, badgeBg);
    tft.setTextColor(badgeBorder);
    int badgeTextX = BADGE_X + (BADGE_W - tft.textWidth(badgeText)) / 2;
    tft.setCursor(badgeTextX, BADGE_Y + 2);
    tft.print(badgeText);

    // Update touch action hint below badge
    tft.fillRect(220, 24, 98, 14, color565(12, 22, 44));
    tft.setTextSize(1);
    tft.setTextColor(COLOR_TEXT_MUTED);
    tft.setCursor(224, 26);
    tft.print(hintText);
  }

  // Efficiency calculation (Only when Pin >= pin_min and both sensors available)
  float currentEff = -1.0f;
  if (inputSensorDetected && liveSolar.sensorAvailable &&
      outputSensorDetected && liveOutput.sensorAvailable &&
      liveSolar.solarPowerW >= activeSettings.pin_min &&
      liveSolar.solarPowerW >= 0.2f) {
    currentEff = (liveOutput.outputPowerW / liveSolar.solarPowerW) * 100.0f;
    if (currentEff > 100.0f) currentEff = 100.0f;
    if (currentEff < 0.0f)   currentEff = 0.0f;
  }

  // Line 1: Efficiency & State
  bool effChanged = forceRedraw || (fabs(currentEff - lastEffVal) >= 0.5f) || (convCtrl.state != lastRenderedConvState);
  if (effChanged) {
    lastEffVal = currentEff;
    tft.fillRect(EFF_X + 2, EFF_Y + 4, EFF_W - 4, 11, COLOR_CARD_BG);
    tft.setTextSize(1);
    tft.setCursor(EFF_X + 6, EFF_Y + 5);
    tft.setTextColor(COLOR_CYAN_ACCENT);
    tft.print("EFF: ");
    if (currentEff >= 0.0f) {
      tft.setTextColor(COLOR_GREEN_ACCENT);
      tft.printf("%4.1f%% ", currentEff);
    } else {
      tft.setTextColor(COLOR_TEXT_MUTED);
      tft.print("--.-% ");
    }
    tft.setTextColor(COLOR_TEXT_MUTED);
    tft.print("| ");
    switch (convCtrl.state) {
      case MPPT_STATE_TRACKING:
        tft.setTextColor(COLOR_GREEN_ACCENT);
        tft.print("TRACKING");
        break;
      case MPPT_STATE_CV_HOLD:
        tft.setTextColor(COLOR_GREEN_ACCENT);
        tft.print("CV_HOLD");
        break;
      case MPPT_STATE_CURRENT_LIMIT:
        tft.setTextColor(COLOR_ORANGE_YEL);
        tft.print("CURR_LIM");
        break;
      case MPPT_STATE_LOW_POWER:
        tft.setTextColor(color565(180, 180, 80));
        tft.print("LOW_PWR");
        break;
      case MPPT_STATE_STARTING:
        tft.setTextColor(COLOR_CYAN_ACCENT);
        tft.print("STARTING");
        break;
      case MPPT_STATE_FAULT:
        tft.setTextColor(COLOR_ALERT_RED);
        tft.print("FAULT");
        break;
      default:
        tft.setTextColor(COLOR_TEXT_MUTED);
        tft.print("STOPPED");
        break;
    }
  }

  // Line 2: CV and CC Duty Commands
  static uint16_t lastRenderedCvDuty = 9999;
  static uint16_t lastRenderedCcDuty = 9999;
  bool dutiesChanged = forceRedraw || (convCtrl.cvDuty != lastRenderedCvDuty) || (convCtrl.ccDuty != lastRenderedCcDuty);
  if (dutiesChanged) {
    lastRenderedCvDuty = convCtrl.cvDuty;
    lastRenderedCcDuty = convCtrl.ccDuty;
    tft.fillRect(EFF_X + 2, EFF_Y + 18, EFF_W - 4, 11, COLOR_CARD_BG);
    tft.setTextSize(1);
    tft.setCursor(EFF_X + 6, EFF_Y + 19);
    tft.setTextColor(COLOR_WHITE);
    tft.printf("CV:%4d (%4.1f%%) | CC:%4d",
               convCtrl.cvDuty, (convCtrl.cvDuty / 1023.0f) * 100.0f, convCtrl.ccDuty);
  }

  // Line 3: Fault Cause (if faulted) or Sensor Health & CV Polarity
  static FaultReason lastRenderedFault = (FaultReason)-1;
  bool line3Changed = forceRedraw || (convCtrl.faultReason != lastRenderedFault) || (convCtrl.state != lastRenderedConvState);
  if (line3Changed) {
    lastRenderedFault = convCtrl.faultReason;
    tft.fillRect(EFF_X + 2, EFF_Y + 32, EFF_W - 4, 11, COLOR_CARD_BG);
    tft.setTextSize(1);
    tft.setCursor(EFF_X + 6, EFF_Y + 33);
    if (convCtrl.state == MPPT_STATE_FAULT) {
      tft.setTextColor(COLOR_ALERT_RED);
      tft.printf("FLT: %-18s", getFaultReasonStr(convCtrl.faultReason));
    } else {
      tft.setTextColor(COLOR_WHITE);
      tft.print("IN:");
      tft.setTextColor(inputSensorDetected ? COLOR_GREEN_ACCENT : COLOR_ALERT_RED);
      tft.print(inputSensorDetected ? "[40:OK] " : "[40:--] ");
      tft.setTextColor(COLOR_WHITE);
      tft.print("OUT:");
      tft.setTextColor(outputSensorDetected ? COLOR_GREEN_ACCENT : COLOR_ALERT_RED);
      tft.print(outputSensorDetected ? "[41:OK]" : "[41:--]");
    }
  }

  // Footer status row update
  static int lastFooterState = -1;
  if (forceRedraw || (int)convCtrl.state != lastFooterState) {
    lastFooterState = (int)convCtrl.state;
    tft.fillRect(6, 225, 275, 12, color565(8, 16, 32));
    tft.setTextSize(1);
    tft.setCursor(6, 227);
    tft.setTextColor(COLOR_CYAN_ACCENT);
    tft.printf("P&O: %-8s | Step:%.1f%% | Int:%dms",
               getConverterStateStr(convCtrl.state),
               activeSettings.step_size,
               activeSettings.interval_ms);
  }
}

void updateMonitoringBatteryValues(bool forceRedraw) {
  if (currentScreen != SCREEN_BATTERY) return;

  static float lastV = -999.0f;
  static float lastI = -999.0f;
  static float lastP = -999.0f;
  static float lastC[4] = { -999.0f, -999.0f, -999.0f, -999.0f };
  static float lastSoc = -999.0f;
  static uint8_t lastCells = 255;

  if (forceRedraw || activeSettings.batt_cells != lastCells) {
    lastV = -999.0f;
    lastI = -999.0f;
    lastP = -999.0f;
    lastSoc = -999.0f;
    for (int i = 0; i < 4; i++) lastC[i] = -999.0f;
    lastCells = activeSettings.batt_cells;
  }

  // Check if readings have changed significantly (>= 0.01V, >= 0.01A, >= 0.05W, >= 0.5% SOC) to minimize display redraws
  bool changed = forceRedraw ||
                 (fabs(liveBattery.packVoltageV - lastV) >= 0.01f) ||
                 (fabs(liveBattery.packCurrentA - lastI) >= 0.01f) ||
                 (fabs(liveBattery.packPowerW - lastP) >= 0.05f) ||
                 (fabs(liveBattery.socPercent - lastSoc) >= 0.5f);
  for (int i = 0; i < 4; i++) {
    if (fabs(liveBattery.cellVoltageV[i] - lastC[i]) >= 0.01f) {
      changed = true;
      break;
    }
  }

  if (!changed) return;

  lastV = liveBattery.packVoltageV;
  lastI = liveBattery.packCurrentA;
  lastP = liveBattery.packPowerW;
  lastSoc = liveBattery.socPercent;
  for (int i = 0; i < 4; i++) {
    lastC[i] = liveBattery.cellVoltageV[i];
  }

  const int PANEL1_X = 4, PANEL1_Y = 46;
  const int PANEL2_X = 163;
  const int r1_y = PANEL1_Y + 27; // 73
  const int r2_y = PANEL1_Y + 62; // 108
  const int r3_y = PANEL1_Y + 97; // 143

  char vStr[8], iStr[8], pStr[8];
  if (liveBattery.packSensorAvailable && liveBattery.packVoltageV > 0.1f) {
    snprintf(vStr, sizeof(vStr), "%5.2f", liveBattery.packVoltageV);
  } else {
    strcpy(vStr, "--.--");
  }

  // Use real-time readings from output INA219 (outputCurrentA and outputPowerW)
  if (liveOutput.sensorAvailable || liveBattery.packSensorAvailable) {
    snprintf(iStr, sizeof(iStr), "%5.2f", liveBattery.packCurrentA);
    snprintf(pStr, sizeof(pStr), "%5.2f", liveBattery.packPowerW);
  } else {
    strcpy(iStr, "--.--");
    strcpy(pStr, "--.--");
  }

  char socStr[8];
  if (liveBattery.packSensorAvailable && liveBattery.packVoltageV > 1.0f) {
    snprintf(socStr, sizeof(socStr), "%3.0f %%", liveBattery.socPercent);
  } else {
    strcpy(socStr, "-- %");
  }

  tft.setTextSize(2);

  // Update Pack Values (Clear numeric box & redraw)
  tft.fillRect(PANEL1_X + 58, r1_y - 1, 64, 18, COLOR_CARD_BG);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL1_X + 60, r1_y);
  tft.print(vStr);

  tft.fillRect(PANEL1_X + 58, r2_y - 1, 64, 18, COLOR_CARD_BG);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL1_X + 60, r2_y);
  tft.print(iStr);

  tft.fillRect(PANEL1_X + 58, r3_y - 1, 64, 18, COLOR_CARD_BG);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL1_X + 60, r3_y);
  tft.print(pStr);

  // Update Cell Values (4 rows: Y = 71, 94, 117, 140)
  for (int i = 0; i < 4; i++) {
    int cell_y = 71 + i * 23;
    tft.fillRect(PANEL2_X + 52, cell_y, 96, 20, COLOR_CARD_BG);

    if (i < activeSettings.batt_cells) {
      if (liveBattery.cellSensorsAvailable && liveBattery.cellVoltageV[i] > 0.05f) {
        char cStr[8];
        snprintf(cStr, sizeof(cStr), "%5.2f", liveBattery.cellVoltageV[i]);
        tft.setTextSize(2);
        tft.setTextColor(COLOR_WHITE);
        tft.setCursor(PANEL2_X + 54, cell_y + 1);
        tft.print(cStr);
        tft.setTextColor(COLOR_CYAN_ACCENT);
        tft.setCursor(PANEL2_X + 122, cell_y + 1);
        tft.print("V");
      } else {
        tft.setTextSize(2);
        tft.setTextColor(COLOR_WHITE);
        tft.setCursor(PANEL2_X + 54, cell_y + 1);
        tft.print("--.--");
        tft.setTextColor(COLOR_CYAN_ACCENT);
        tft.setCursor(PANEL2_X + 122, cell_y + 1);
        tft.print("V");
      }
    } else {
      // Cell not used in this configuration (e.g. Cell 4 in 3S pack)
      tft.setTextSize(2);
      tft.setTextColor(COLOR_TEXT_MUTED);
      tft.setCursor(PANEL2_X + 54, cell_y + 1);
      tft.print(" N/A ");
    }
  }

  // Update SOC Value
  tft.fillRect(4 + 8, 168 + 21, 65, 18, COLOR_CARD_BG);
  tft.setTextColor(COLOR_WHITE);
  tft.setTextSize(2);
  tft.setCursor(4 + 8, 168 + 22);
  tft.print(socStr);

  // Update SOC Status Note
  tft.fillRect(4 + 76, 168 + 25, 96, 14, COLOR_CARD_BG);
  tft.setTextSize(1);
  if (liveBattery.packSensorAvailable && liveBattery.packVoltageV > 1.0f) {
    if (liveBattery.packCurrentA > 0.05f) {
      tft.setTextColor(COLOR_GREEN_ACCENT);
      tft.setCursor(4 + 78, 168 + 26);
      tft.print("[CHARGING]");
    } else {
      tft.setTextColor(COLOR_CYAN_ACCENT);
      tft.setCursor(4 + 78, 168 + 26);
      tft.print("[CONNECTED]");
    }
  } else {
    tft.setTextColor(COLOR_TEXT_MUTED);
    tft.setCursor(4 + 78, 168 + 26);
    tft.print("[DISCONNECTED]");
  }
}

// =====================================================
// 1S - 4S BATTERY VOLTAGE SENSING & CELL CALCULATION
// Stacked Voltage Divider Network & Dynamic Distribution
// =====================================================

void initBatterySensors() {
  analogReadResolution(12); // 12-bit ADC (0 to 4095 counts)
  #if defined(ARDUINO_ARCH_ESP32)
  analogSetAttenuation(ADC_11db); // Full-scale input range ~3.1V - 3.3V
  analogSetPinAttenuation(BATT_C1_PIN, ADC_11db);
  analogSetPinAttenuation(BATT_C2_PIN, ADC_11db);
  analogSetPinAttenuation(BATT_C3_PIN, ADC_11db);
  analogSetPinAttenuation(BATT_C4_PIN, ADC_11db);
  #endif
  pinMode(BATT_C1_PIN, INPUT);
  pinMode(BATT_C2_PIN, INPUT);
  pinMode(BATT_C3_PIN, INPUT);
  pinMode(BATT_C4_PIN, INPUT);

  #if DEBUG_TOUCH
  Serial.printf("[BATT ADC] Voltage Sensing Initialized (1S - 4S Support):\n");
  Serial.printf("           C1: GPIO %d (ADC1_CH0) | Ratio: %.2fx\n", BATT_C1_PIN, BATT_DIVIDER_RATIO_C1);
  Serial.printf("           C2: GPIO %d (ADC1_CH5) | Ratio: %.2fx\n", BATT_C2_PIN, BATT_DIVIDER_RATIO_C2);
  Serial.printf("           C3: GPIO %d (ADC1_CH6) | Ratio: %.2fx\n", BATT_C3_PIN, BATT_DIVIDER_RATIO_C3);
  Serial.printf("           C4: GPIO %d (ADC1_CH2) | Ratio: %.2fx\n", BATT_C4_PIN, BATT_DIVIDER_RATIO_C4);
  #endif
}

float readAdcPinVoltage(uint8_t pin) {
  // Ensure 11dB attenuation is applied for 0..3.3V input range
  #if defined(ARDUINO_ARCH_ESP32)
  analogSetPinAttenuation(pin, ADC_11db);
  #endif

  // Take 16 samples for stable, noise-free measurement
  uint32_t mvSum = 0;
  uint32_t rawSum = 0;
  const int NUM_SAMPLES = 16;
  for (int i = 0; i < NUM_SAMPLES; i++) {
    mvSum += analogReadMilliVolts(pin);
    rawSum += analogRead(pin);
    delayMicroseconds(30);
  }
  float avgMv = (float)mvSum / (float)NUM_SAMPLES;
  float avgRaw = (float)rawSum / (float)NUM_SAMPLES;

  // Primary: Calibrated millivolts using ESP32 factory eFuse curves
  float vPin = avgMv / 1000.0f;

  // Secondary verification: Direct 12-bit counts to voltage conversion (0..4095 -> 0..3.30V)
  // Ensures measurement continues if eFuse calibration returns uncalibrated or saturated zero
  if (vPin < 0.05f && avgRaw > 30.0f) {
    vPin = (avgRaw / 4095.0f) * 3.30f;
  }
  if (vPin < 0.02f) vPin = 0.0f; // Noise suppression clamp

  return vPin;
}

float readCellVoltage(uint8_t pin) {
  // Read physical ADC pin voltage and scale with calibrated factor 2.32
  // (e.g. ~1.718V * 2.32 = ~3.98V)
  float vPin = readAdcPinVoltage(pin);
  float vCell = vPin * BATT_DIVIDER_RATIO_C1; // 2.32f
  return (vCell < 0.05f) ? 0.0f : vCell;
}

void updateBatteryMeasurements() {
  static uint32_t lastBattReadMs = 0;
  uint32_t now = millis();
  // Sample every 200 ms for smooth, responsive and stable display
  if (now - lastBattReadMs < 200) {
    return;
  }
  lastBattReadMs = now;

  uint8_t cells = activeSettings.batt_cells;
  if (cells < 1 || cells > 4) cells = 3;

  // 1. Output INA219 Telemetry Mapping (CURR, POWR)
  // Map directly to real-time readings from output INA219 sensor (liveOutput)
  if (outputSensorDetected && liveOutput.sensorAvailable) {
    liveBattery.packCurrentA = liveOutput.outputCurrentA;
    liveBattery.packPowerW = liveOutput.outputPowerW;
  } else {
    liveBattery.packCurrentA = 0.0f;
    liveBattery.packPowerW = 0.0f;
  }

  // 2. Read physical pin voltages from cumulative series taps
  // Pin 1 = Cell 1 (Tap 1), Pin 2 = Cell 1+2 (Tap 2), Pin 3 = Cell 1+2+3 (Tap 3), Pin 4 = Cell 1+2+3+4 (Tap 4)
  float raw_pin1 = readAdcPinVoltage(BATT_C1_PIN);
  float raw_pin2 = readAdcPinVoltage(BATT_C2_PIN);
  float raw_pin3 = readAdcPinVoltage(BATT_C3_PIN);
  float raw_pin4 = readAdcPinVoltage(BATT_C4_PIN);

  // Derive tap voltages using calibrated divider ratios:
  float tap1 = raw_pin1 * BATT_DIVIDER_RATIO_C1; // 2.32x
  float tap2 = raw_pin2 * BATT_DIVIDER_RATIO_C2; // 4.64x
  float tap3 = raw_pin3 * BATT_DIVIDER_RATIO_C3; // 6.96x
  float tap4 = raw_pin4 * BATT_DIVIDER_RATIO_C4; // 9.28x

  // 3. Convert cumulative series taps into individual cell voltages:
  float cell[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
  cell[0] = tap1;
  cell[1] = tap2 - tap1;
  cell[2] = tap3 - tap2;
  cell[3] = tap4 - tap3;

  // 4. Validate active cell measurements for configured pack (1S..4S):
  // For Li-ion chemistry, a valid connected cell must measure between 1.50V and 4.40V.
  // If any required cell measurement is disconnected, invalid, or stale:
  // display it as unavailable ("--.--") and flag the pack measurement invalid.
  // Do NOT synthesize equal cell voltages from pack voltage!
  bool allCellsValid = true;
  for (int i = 0; i < cells; i++) {
    if (cell[i] < 1.50f || cell[i] > 4.40f) {
      allCellsValid = false;
      break;
    }
  }

  if (allCellsValid) {
    float sumPackV = 0.0f;
    for (int i = 0; i < cells; i++) {
      liveBattery.cellVoltageV[i] = cell[i];
      sumPackV += cell[i];
    }
    // Calculate pack voltage as the sum of the individually measured cell voltages
    liveBattery.packVoltageV = sumPackV;
    liveBattery.cellSensorsAvailable = true;
    liveBattery.packSensorAvailable = true;

    // Estimate State of Charge (SOC %) based on average cell voltage
    float avgCell = sumPackV / (float)cells;
    float soc = ((avgCell - 3.00f) / (4.20f - 3.00f)) * 100.0f;
    if (soc < 0.0f) soc = 0.0f;
    if (soc > 100.0f) soc = 100.0f;
    liveBattery.socPercent = soc;
  } else {
    // Balance tap disconnected, invalid, or stale:
    // Mark unavailable; do NOT synthesize equal voltages from pack voltage.
    for (int i = 0; i < cells; i++) {
      liveBattery.cellVoltageV[i] = 0.0f;
    }
    liveBattery.packVoltageV = 0.0f;
    liveBattery.cellSensorsAvailable = false;
    liveBattery.packSensorAvailable = false;
    liveBattery.socPercent = 0.0f;
  }

  // 5. Inactive cell rows set to 0.0f (rendered as N/A in UI)
  for (int i = cells; i < 4; i++) {
    liveBattery.cellVoltageV[i] = 0.0f;
  }

  // 6. Refresh active UI screen
  if (currentScreen == SCREEN_BATTERY) {
    updateMonitoringBatteryValues();
  } else if (currentScreen == SCREEN_LOAD) {
    updateLoadManagementValues();
  }
}

// =====================================================
// PZEM-004T V3.0 AC ENERGY METER DRIVER & POLLING
// =====================================================

bool initACSensor() {
  Serial.println("\n========================================================");
  Serial.println("  POWERLAY - PZEM-004T V3.0 AC SENSOR INITIALIZATION");
  Serial.println("========================================================");
  Serial.printf("[PZEM] Interface: Hardware UART1 (Serial1) | Baud: %d (8N1)\n", PZEM_BAUD);
  Serial.printf("[PZEM] Pins: RX=GPIO%d (from PZEM TX), TX=GPIO%d (to PZEM RX)\n", PZEM_RX_PIN, PZEM_TX_PIN);

  if (pPzem == nullptr) {
    pPzem = new PZEM004Tv30(Serial1, PZEM_RX_PIN, PZEM_TX_PIN);
  }

  // Initial non-intrusive probe
  float v = pPzem->voltage();
  if (!isnan(v)) {
    liveAC.sensorAvailable = true;
    liveAC.acVoltageV = v;

    float i = pPzem->current();
    liveAC.acCurrentA = isnan(i) ? 0.0f : i;

    float p = pPzem->power();
    liveAC.acPowerW = isnan(p) ? 0.0f : p;

    float e = pPzem->energy();
    liveAC.energyKWh = isnan(e) ? 0.0f : e;

    float f = pPzem->frequency();
    liveAC.frequencyHz = isnan(f) ? 0.0f : f;

    float pf = pPzem->pf();
    liveAC.powerFactor = isnan(pf) ? 0.0f : pf;

    Serial.printf("[PZEM] Sensor Found! Voltage: %.1f V | Current: %.2f A | Freq: %.1f Hz\n",
                  liveAC.acVoltageV, liveAC.acCurrentA, liveAC.frequencyHz);
    return true;
  } else {
    liveAC.sensorAvailable = false;
    liveAC.acVoltageV = 0.0f;
    liveAC.acCurrentA = 0.0f;
    liveAC.acPowerW   = 0.0f;
    liveAC.frequencyHz= 0.0f;
    liveAC.powerFactor= 0.0f;
    liveAC.energyKWh  = 0.0f;
    Serial.println("[PZEM] Sensor offline or unpowered (no response to initial probe).");
    Serial.println("       Display will show '--.--' until PZEM is connected to AC line and UART.");
    return false;
  }
}

void updateACMeasurements() {
  if (pPzem == nullptr) return;

  uint32_t now = millis();
  static uint32_t lastACReadTime = 0;
  static uint8_t acConsecutiveErrors = 0;

  // Adaptive polling interval:
  // - On SCREEN_AC or SCREEN_LOAD: 1000ms when connected; 3000ms when disconnected (prevents UART timeout blocking touch gestures)
  // - On other screens: 4000ms when connected; 6000ms when disconnected
  uint32_t pollInterval;
  if (currentScreen == SCREEN_AC || currentScreen == SCREEN_LOAD) {
    pollInterval = liveAC.sensorAvailable ? 1000 : 3000;
  } else {
    pollInterval = liveAC.sensorAvailable ? 4000 : 6000;
  }

  if (now - lastACReadTime < pollInterval) {
    return;
  }
  lastACReadTime = now;

  float v = pPzem->voltage();
  if (isnan(v)) {
    acConsecutiveErrors++;
    if (acConsecutiveErrors >= 2) {
      if (liveAC.sensorAvailable) {
        liveAC.sensorAvailable = false;
        Serial.println("[PZEM] Sensor communication lost or invalid response. AC Status: OFFLINE.");
      }
      liveAC.acVoltageV = 0.0f;
      liveAC.acCurrentA = 0.0f;
      liveAC.acPowerW   = 0.0f;
      liveAC.frequencyHz= 0.0f;
      liveAC.powerFactor= 0.0f;
      liveAC.energyKWh  = 0.0f;
    }
  } else {
    if (!liveAC.sensorAvailable) {
      Serial.printf("[PZEM] Sensor reconnected! AC Voltage: %.1f V\n", v);
    }
    acConsecutiveErrors = 0;
    liveAC.sensorAvailable = true;
    liveAC.acVoltageV = v;

    float i = pPzem->current();
    liveAC.acCurrentA = isnan(i) ? 0.0f : i;

    float p = pPzem->power();
    liveAC.acPowerW = isnan(p) ? 0.0f : p;

    float e = pPzem->energy();
    liveAC.energyKWh = isnan(e) ? 0.0f : e;

    float f = pPzem->frequency();
    liveAC.frequencyHz = isnan(f) ? 0.0f : f;

    float pf = pPzem->pf();
    liveAC.powerFactor = isnan(pf) ? 0.0f : pf;
  }

  if (currentScreen == SCREEN_AC) {
    updateMonitoringACValues();
  } else if (currentScreen == SCREEN_LOAD) {
    updateLoadManagementValues();
  }
}

// =====================================================
// BUCK CONVERTER CV/CC PWM CONTROL & SAFETY INTERLOCKS
// Hardware: ESP32-S3 LEDC PWM (GPIO 16 CV, GPIO 17 CC)
// Frequency: 40 kHz, 10-bit resolution (0 .. 1023)
// Safe Boot State: Inactive / 0% duty / Switching Inhibited
// Chemistry Target: 3S Li-ion Battery (12.60 V max charging cut-off)
// =====================================================

void initConverterPWM() {
  Serial.println("\n========================================================");
  Serial.println("  POWERLAY - BUCK CONVERTER CV/CC PWM INITIALIZATION");
  Serial.println("========================================================");
  Serial.printf("[LEDC PWM] CV Pin: GPIO %d (Ch %d) | CC Pin: GPIO %d (Ch %d)\n",
                PIN_CV_PWM, PWM_CV_CHANNEL, PIN_CC_PWM, PWM_CC_CHANNEL);
  Serial.printf("[LEDC PWM] Frequency: %d Hz | Resolution: %d-bit (0-%d)\n",
                PWM_FREQ_HZ, PWM_RESOLUTION_BITS, PWM_MAX_DUTY);

  // 1. Configure pins as GPIO outputs and force LOW immediately to prevent glitching
  pinMode(PIN_CV_PWM, OUTPUT);
  pinMode(PIN_CC_PWM, OUTPUT);
  digitalWrite(PIN_CV_PWM, LOW);
  digitalWrite(PIN_CC_PWM, LOW);

  // 2. Attach LEDC channels using ESP32 Arduino Core 3.x API
  ledcAttachChannel(PIN_CV_PWM, PWM_FREQ_HZ, PWM_RESOLUTION_BITS, PWM_CV_CHANNEL);
  ledcAttachChannel(PIN_CC_PWM, PWM_FREQ_HZ, PWM_RESOLUTION_BITS, PWM_CC_CHANNEL);

  // 3. Ensure 0% duty cycle on both channels
  ledcWriteChannel(PWM_CV_CHANNEL, 0);
  ledcWriteChannel(PWM_CC_CHANNEL, 0);

  // 4. Initialize control state data structure
  convCtrl.state = CONV_DISABLED;
  convCtrl.faultReason = FAULT_NONE;
  convCtrl.cvDuty = 0;
  convCtrl.ccDuty = 0;
  convCtrl.targetVoltageV = activeSettings.vout_target;
  convCtrl.targetCurrentA = fminf(activeSettings.iout_max, PANEL_10W_MAX_CURRENT);
  convCtrl.enabled = false;
  convCtrl.lastDiagLogMs = millis();
  convCtrl.lastStateChangeMs = millis();
  convCtrl.mppLocked = false;
  convCtrl.optimalCvDuty = 0;
  convCtrl.lockedMppPowerW = 0.0f;

  Serial.println("[LEDC PWM] Safe Startup: CV & CC duty cycles set to 0 (0.0%).");
  Serial.println("[LEDC PWM] Converter Status: DISABLED (Active switching inhibited).");
  Serial.printf("[LEDC PWM] Safety Limit (%dS): Target %.2f V | Overvoltage Cutoff: %.2f V\n",
                activeSettings.batt_cells, activeSettings.vout_target, activeSettings.vout_target + 0.25f);
  Serial.println("========================================================\n");
}

void disableConverterPWM(uint8_t reason) {
  // Immediately kill PWM output duty on hardware channels
  ledcWriteChannel(PWM_CV_CHANNEL, 0);
  ledcWriteChannel(PWM_CC_CHANNEL, 0);
  convCtrl.cvDuty = 0;
  convCtrl.ccDuty = 0;
  convCtrl.enabled = false;
  convCtrl.mppLocked = false;
  convCtrl.optimalCvDuty = 0;
  convCtrl.lockedMppPowerW = 0.0f;

  if (reason != FAULT_NONE) {
    convCtrl.state = MPPT_STATE_FAULT;
    convCtrl.faultReason = (FaultReason)reason;
    convCtrl.lastStateChangeMs = millis();
    Serial.printf("\n[MPPT PROTECTION TRIP] Converter shut down to FAULT! Reason: %s (PWM Duty -> 0)\n",
                  getFaultReasonStr((FaultReason)reason));
  } else {
    convCtrl.state = MPPT_STATE_STOPPED;
    convCtrl.faultReason = FAULT_NONE;
    convCtrl.lastStateChangeMs = millis();
    Serial.println("\n[MPPT STANDBY] Converter stopped / Standby (PWM Duty -> 0).");
  }
}

void stopMPPT() {
  disableConverterPWM(FAULT_NONE);
}

void startMPPT() {
  if (convCtrl.state == MPPT_STATE_FAULT) {
    Serial.printf("[MPPT ERROR] Cannot start: Controller is in FAULT state (%s). Tap badge or send 'R' to reset fault latch.\n",
                  getFaultReasonStr(convCtrl.faultReason));
    return;
  }

  // Prevent unwanted state resets if the controller is already running in active states
  if (convCtrl.state == MPPT_STATE_TRACKING || convCtrl.state == MPPT_STATE_CV_HOLD ||
      convCtrl.state == MPPT_STATE_CURRENT_LIMIT || convCtrl.state == MPPT_STATE_STARTING) {
    Serial.printf("[MPPT] Controller is already active in state: %s. Preserving active charging loop.\n",
                  getConverterStateStr(convCtrl.state));
    return;
  }

  // Pre-flight check 1: Input Sensor Health (Bypassed for bench tests: warn only if absent)
  if (!inputSensorDetected || !liveSolar.sensorAvailable) {
    Serial.println("[MPPT WARN] Solar Input INA219 (0x40) offline or not detected. Bypassing input check for bench test.");
  }

  // Pre-flight check 2: Output Sensor Health (Required to monitor and protect battery)
  if (!outputSensorDetected || !liveOutput.sensorAvailable) {
    Serial.println("[MPPT ERROR] Pre-flight FAILED: Converter Output INA219 (0x41) is NOT detected or offline!");
    return;
  }

  // Pre-flight check 3: Valid and plausible measurements
  if (isnan(liveOutput.outputVoltageV)) {
    Serial.println("[MPPT ERROR] Pre-flight FAILED: Output sensor reading is NaN or uninitialized!");
    return;
  }

  // Pre-flight check 4: Dynamic Hard Overvoltage Protection (Target + 20% ceiling)
  float targetV = getEffectiveVoltageTarget();
  float hardOvpTrip = fmaxf(targetV * 1.20f, targetV + 0.80f);
  if (liveOutput.outputVoltageV >= hardOvpTrip) {
    Serial.printf("[MPPT ERROR] Pre-flight FAILED: Output voltage (%.2fV) exceeds safety ceiling (%.2fV = Target %.2fV + 20%%)!\n",
                  liveOutput.outputVoltageV, hardOvpTrip, targetV);
    return;
  }

  // Pre-flight check 5: Battery connection & cell voltage limit check
  if (liveBattery.cellSensorsAvailable) {
    for (int i = 0; i < activeSettings.batt_cells; i++) {
      if (liveBattery.cellVoltageV[i] >= 4.25f) {
        Serial.printf("[MPPT ERROR] Pre-flight FAILED: Cell %d voltage (%.2fV) exceeds 4.25V maximum cell cutoff!\n",
                      i + 1, liveBattery.cellVoltageV[i]);
        return;
      }
    }
  }

  // Pre-flight checks 5 & 6 (vin_max and vin_min low-power checks) are BYPASSED for bench testing.
  // Input voltage thresholds will not prevent the converter from running.

  // Ensure battery relay is engaged so operation is not immediately stopped
  if (!isBatteryConnected) {
    isBatteryConnected = true;
    digitalWrite(BATT_RELAY_PIN, LOW);
    Serial.println("[RELAY] Battery relay engaged (LOW) for MPPT operation.");
  }

  // Synchronize target voltage and unified current limit with verified helpers
  convCtrl.targetVoltageV = targetV;
  convCtrl.targetCurrentA = getEffectiveCurrentLimit();
  if (liveSolar.sensorAvailable && liveSolar.solarVoltageV > 10.0f) {
    convCtrl.trackedVoc = fmaxf(convCtrl.trackedVoc, liveSolar.solarVoltageV);
  }

  // All pre-flight checks passed: Enter STARTING state for soft-start ramp
  convCtrl.enabled = true;
  convCtrl.state = MPPT_STATE_STARTING;
  convCtrl.faultReason = FAULT_NONE;
  convCtrl.cvDuty = 0;
  convCtrl.ccDuty = PWM_MIN_DUTY; // Start CC current-limit reference at minimum safe configured value (10 counts)
  ledcWriteChannel(PWM_CV_CHANNEL, convCtrl.cvDuty);
  ledcWriteChannel(PWM_CC_CHANNEL, convCtrl.ccDuty);
  convCtrl.startingRampStep = 0;
  convCtrl.lastSoftStartMs = millis();
  convCtrl.lastMpptRunMs = millis();
  convCtrl.lastStateChangeMs = millis();
  convCtrl.cvStableStartMs = 0;
  convCtrl.lastCcRampMs = millis();
  convCtrl.lastCvAdjustMs = millis();
  convCtrl.pnoDirection = +1;
  convCtrl.prevPin = (liveSolar.sensorAvailable && (millis() - liveSolar.lastSuccessfulReadMs <= 2500)) ? liveSolar.solarPowerW : 0.0f;
  convCtrl.prevVin = (liveSolar.sensorAvailable && (millis() - liveSolar.lastSuccessfulReadMs <= 2500)) ? liveSolar.solarVoltageV : 0.0f;
  convCtrl.mppLocked = false;
  convCtrl.optimalCvDuty = 0;
  convCtrl.lockedMppPowerW = 0.0f;

  Serial.println("\n********************************************************");
  Serial.println("  POWERLAY MPPT CONTROLLER: STARTING (SOFT-START RAMP)");
  Serial.println("********************************************************");
  Serial.printf("  - Solar Panel: 10W (Vmp 17.5V, Voc 21.6V, Imp 0.57A)\n");
  Serial.printf("  - Configuration: %dS | Target Vout: %.2f V | Hard OVP Trip: %.2f V\n",
                activeSettings.batt_cells, targetV, hardOvpTrip);
  Serial.printf("  - Live Vin: %.2f V | Live Vout: %.2f V\n",
                liveSolar.sensorAvailable ? liveSolar.solarVoltageV : 0.0f, liveOutput.outputVoltageV);
  Serial.printf("  - Initial CV Duty: 0 (0%%) | Soft-start ramping to tracking...\n");
  Serial.printf("  - P&O Interval: %d ms | Step Size: %.1f%%\n",
                activeSettings.interval_ms, activeSettings.step_size);
  Serial.println("********************************************************\n");
}

void enableConverterPWM() {
  startMPPT();
}

void resetConverterFault() {
  convCtrl.faultReason = FAULT_NONE;
  convCtrl.cvDuty = 0;
  convCtrl.ccDuty = 0;
  convCtrl.mppLocked = false;
  convCtrl.optimalCvDuty = 0;
  convCtrl.lockedMppPowerW = 0.0f;
  ledcWriteChannel(PWM_CV_CHANNEL, 0);
  ledcWriteChannel(PWM_CC_CHANNEL, 0);
  convCtrl.enabled = false;
  convCtrl.state = MPPT_STATE_STOPPED;
  convCtrl.lastStateChangeMs = millis();
  Serial.println("[MPPT] Fault latch CLEARED. Controller returned to STOPPED / STANDBY state.");
}

void setConverterCVDuty(int duty) {
  if (convCtrl.state == MPPT_STATE_FAULT) {
    Serial.printf("[PWM ERROR] Cannot set CV duty: In FAULT state (%s). Send 'R' to reset.\n",
                  getFaultReasonStr(convCtrl.faultReason));
    return;
  }
  if (duty < 0) duty = 0;
  if (duty > PWM_MAX_DUTY) duty = PWM_MAX_DUTY;

  convCtrl.cvDuty = (uint16_t)duty;
  convCtrl.mppLocked = false;
  if (duty > 0 || convCtrl.ccDuty > 0) {
    convCtrl.state = MPPT_STATE_MANUAL;
    convCtrl.enabled = true;
  } else {
    convCtrl.state = MPPT_STATE_STOPPED;
    convCtrl.enabled = false;
  }

  ledcWriteChannel(PWM_CV_CHANNEL, convCtrl.cvDuty);
  Serial.printf("CV PWM set to %d / 1023 (%.1f%% duty) | Vout=%.3f V | Iout=%.1f mA\n",
                convCtrl.cvDuty, (convCtrl.cvDuty / 1023.0f) * 100.0f,
                liveOutput.outputVoltageV, liveOutput.outputCurrentA * 1000.0f);
  if (currentScreen == SCREEN_MONITOR) updateMonitoringSolarValues(true);
}

void setConverterCCDuty(int duty) {
  if (convCtrl.state == MPPT_STATE_FAULT) {
    Serial.printf("[PWM ERROR] Cannot set CC duty: In FAULT state (%s). Send 'R' to reset.\n",
                  getFaultReasonStr(convCtrl.faultReason));
    return;
  }
  if (duty < 0) duty = 0;
  if (duty > PWM_MAX_DUTY) duty = PWM_MAX_DUTY;

  convCtrl.ccDuty = (uint16_t)duty;
  convCtrl.mppLocked = false;
  if (convCtrl.cvDuty > 0 || duty > 0) {
    convCtrl.state = MPPT_STATE_MANUAL;
    convCtrl.enabled = true;
  } else {
    convCtrl.state = MPPT_STATE_STOPPED;
    convCtrl.enabled = false;
  }

  ledcWriteChannel(PWM_CC_CHANNEL, convCtrl.ccDuty);
  Serial.printf("CC PWM set to %d / 1023 (%.1f%% duty) | Vout=%.3f V | Iout=%.1f mA\n",
                convCtrl.ccDuty, (convCtrl.ccDuty / 1023.0f) * 100.0f,
                liveOutput.outputVoltageV, liveOutput.outputCurrentA * 1000.0f);
  if (currentScreen == SCREEN_MONITOR) updateMonitoringSolarValues(true);
}

float getSolarVoltageFloor() {
  return SOLAR_FLOOR_VOLTAGE;
}

float getSolarRecoveryVoltage() {
  return SOLAR_RECOVERY_VOLTAGE;
}

float getEffectiveCurrentLimit() {
  // 1. User configured limit from activeSettings
  float userLimit = activeSettings.iout_max;
  if (userLimit <= 0.0f) userLimit = 0.60f; // Safe fallback

  // 2. Solar panel continuous output current capacity:
  // 10W Shridhar Energy panel: Vmp = 17.5V, Imp = 0.57A, Isc = 0.60A.
  // Maximum physically deliverable continuous converter output current into 3S (11.5-12.6V) or 4S (14.0-16.8V):
  // P_max = 10W. Assuming 85% converter efficiency, P_out_max = 8.5W.
  // At 11.5V min pack voltage: 8.5W / 11.5V = 0.74A.
  // At 12.6V 3S target: 8.5W / 12.6V = 0.67A.
  // At 16.8V 4S target: 8.5W / 16.8V = 0.51A.
  // Derived conservative continuous limit from 10W panel rating:
  float panelCapLimit = (activeSettings.batt_cells >= 4) ? 0.60f : 0.75f;

  // 3. Hardware converter continuous thermal rating for bench DevKit setup:
  const float CONVERTER_HARDWARE_LIMIT = 2.00f;

  // 4. Cell safe continuous charging limit:
  // For standard 18650 Li-ion cells (typically 2000-2600mAh), conservative 0.3C rate is ~0.75A.
  const float CELL_SAFE_CHARGE_LIMIT = 1.50f;

  // Effective limit is the strict minimum across all safety bounds
  float effLimit = userLimit;
  if (effLimit > panelCapLimit) {
    effLimit = panelCapLimit;
  }
  if (effLimit > CONVERTER_HARDWARE_LIMIT) {
    effLimit = CONVERTER_HARDWARE_LIMIT;
  }
  if (effLimit > CELL_SAFE_CHARGE_LIMIT) {
    effLimit = CELL_SAFE_CHARGE_LIMIT;
  }
  if (effLimit < 0.20f) {
    effLimit = 0.20f;
  }
  return effLimit;
}

float getEffectiveVoltageTarget() {
  uint8_t cells = activeSettings.batt_cells;
  if (cells < 1 || cells > 4) cells = 3;

  float targetV = activeSettings.vout_target;

  // Verify voltage against cell chemistry limits (3.0V to 4.25V per cell for Li-ion)
  float minSafeV = (float)cells * 3.00f;
  float maxSafeV = (float)cells * 4.25f;

  if (targetV <= 0.0f || targetV > maxSafeV || targetV < minSafeV) {
    targetV = (float)cells * 4.20f; // Safe 4.20V / cell default (12.60V for 3S, 16.80V for 4S)
  }
  return targetV;
}

// Returns the nominal CC PWM duty cycle corresponding to a given current limit (A)
// Based on 10-bit PWM (0..1023) mapped to converter hardware full-scale rating (2.00A)
uint16_t getNominalCcDuty(float iLimit) {
  if (iLimit <= 0.0f) iLimit = 0.60f;
  const float FULL_SCALE_AMPS = 2.00f; // Hardware rating of DevKit buck converter current sense
  float duty = (iLimit / FULL_SCALE_AMPS) * (float)PWM_MAX_DUTY;
  if (duty < (float)PWM_MIN_DUTY) duty = (float)PWM_MIN_DUTY;
  if (duty > (float)PWM_SAFE_BENCH_DUTY) duty = (float)PWM_SAFE_BENCH_DUTY;
  return (uint16_t)roundf(duty);
}

// Returns the anti-windup ceiling for CC PWM duty cycle.
// Provides a calibrated +15% dynamic headroom above nominal duty for analog circuit tolerances,
// strictly bounded by PWM_SAFE_BENCH_DUTY (512 counts = 50% duty).
// Under no circumstances can CC duty exceed this ceiling, preventing saturation at 1023.
uint16_t getEffectiveMaxCcDuty(float iLimit) {
  uint16_t nominal = getNominalCcDuty(iLimit);
  uint16_t ceiling = (uint16_t)roundf((float)nominal * 1.15f);
  if (ceiling > PWM_SAFE_BENCH_DUTY) {
    ceiling = PWM_SAFE_BENCH_DUTY;
  }
  if (ceiling < (PWM_MIN_DUTY + 20)) {
    ceiling = PWM_MIN_DUTY + 20;
  }
  return ceiling;
}

// Deprecated: Perturb & Observe algorithm removed from normal charging operation.
// Normal charging operates via deterministic CV-first closed-loop regulation
// with debounced gradual CC reference ramping in updateConverterControl().
// Function retained as an inert stub to preserve interface compatibility.
void runPerturbAndObserve() {
  // Inert stub: no duty perturbation or state changes performed.
}

void updateConverterControl() {
  uint32_t now = millis();

  // =========================================================================
  // PRIORITY 1: CRITICAL PROTECTION SUPERVISOR (Runs unconditionally)
  // =========================================================================

  // Check 1: Missing or lost sensors while active or starting (bypassed in MPPT_STATE_MANUAL bench test)
  if (convCtrl.state != MPPT_STATE_STOPPED && convCtrl.state != MPPT_STATE_FAULT && convCtrl.state != MPPT_STATE_MANUAL) {
    if (!isBatteryConnected) {
      stopMPPT();
      return;
    }

    // Output sensor is strictly required to protect battery from overcharge
    if (!outputSensorDetected) {
      disableConverterPWM(FAULT_SENSOR_LOST);
      return;
    }

    // Check 2: Stale measurement timeout (>3000 ms since last valid reading on output sensor)
    if (now - liveOutput.lastSuccessfulReadMs > 3000) {
      disableConverterPWM(FAULT_SENSOR_LOST);
      return;
    }

    // Check 3: Output Hard Overvoltage Protection (Emergency OVP Trip)
    // Dynamic hard cutoff: only trip emergency shutdown if voltage dangerously exceeds target by >= 20%
    float targetV = getEffectiveVoltageTarget();
    float hardOvpTrip = fmaxf(targetV * 1.20f, targetV + 0.80f);
    if (liveOutput.outputVoltageV >= hardOvpTrip) {
      Serial.printf("\n[HARD SAFETY TRIP] Output voltage (%.2fV) dangerously exceeded ceiling (%.2fV = Target %.2fV + 20%%)! Disabling PWM.\n",
                    liveOutput.outputVoltageV, hardOvpTrip, targetV);
      disableConverterPWM(FAULT_OUTPUT_OVP);
      return;
    }

    // Check 4: Output Hard Overcurrent Protection (Emergency Hardware Short-Circuit Trip)
    // Instead of hair-trigger cutoff, hard trip is reserved for severe short circuits (>= 3.0A or 2x effective limit)
    // Normal overcurrent is handled smoothly by software Constant Current (CC) regulation without tripping FAULT
    float hardOcpTrip = fmaxf(getEffectiveCurrentLimit() * 2.0f, 3.0f);
    if (liveOutput.outputCurrentA >= hardOcpTrip) {
      Serial.printf("\n[HARD SAFETY TRIP] Output current (%.2fA) exceeded short-circuit limit (%.2fA)! Disabling PWM.\n",
                    liveOutput.outputCurrentA, hardOcpTrip);
      disableConverterPWM(FAULT_OUTPUT_OCP);
      return;
    }

    // Checks 5 (FAULT_INPUT_OVLO), 6 (FAULT_INPUT_OCP), and 7 (FAULT_OUTPUT_OPP)
    // are intentionally bypassed for bench testing.
  }

  // =========================================================================
  // PRIORITY 2: STATE MACHINE EXECUTION
  // =========================================================================

  switch (convCtrl.state) {
    case MPPT_STATE_STOPPED:
      // Standby state: ensure PWM remains 0%
      if (convCtrl.cvDuty != 0 || convCtrl.ccDuty != 0) {
        convCtrl.cvDuty = 0;
        convCtrl.ccDuty = 0;
        ledcWriteChannel(PWM_CV_CHANNEL, 0);
        ledcWriteChannel(PWM_CC_CHANNEL, 0);
      }
      break;

    case MPPT_STATE_MANUAL: {
      // Manual bench testing mode: Maintain manual CV & CC PWM duties commanded via Serial (e.g. V190 -> 5.4V)
      // Safety supervision remains active for output OVP and emergency OCP
      float targetV = (activeSettings.vout_target > 0.0f) ? activeSettings.vout_target : 12.60f;
      float hardOvpTrip = fmaxf(targetV * 1.20f, targetV + 0.80f);
      float hardOcpTrip = fmaxf(activeSettings.iout_max * 2.0f, 3.0f);
      if (liveOutput.sensorAvailable && liveOutput.outputVoltageV >= hardOvpTrip) {
        Serial.printf("\n[SAFETY TRIP] Output voltage (%.2fV) reached safety limit (%.2fV)! Disabling PWM.\n",
                      liveOutput.outputVoltageV, hardOvpTrip);
        disableConverterPWM(FAULT_OUTPUT_OVP);
        break;
      }
      if (liveOutput.sensorAvailable && liveOutput.outputCurrentA >= hardOcpTrip) {
        Serial.printf("\n[SAFETY TRIP] Output current (%.2fA) reached cutoff (%.2fA)! Disabling PWM.\n",
                      liveOutput.outputCurrentA, hardOcpTrip);
        disableConverterPWM(FAULT_OUTPUT_OCP);
        break;
      }
      // Re-assert PWM duties to ensure channel consistency
      ledcWriteChannel(PWM_CV_CHANNEL, convCtrl.cvDuty);
      ledcWriteChannel(PWM_CC_CHANNEL, convCtrl.ccDuty);
      break;
    }

    case MPPT_STATE_STARTING: {
      // Soft-start ramp: smoothly increment CV duty every 50ms up to 50 counts
      // CC duty is held at PWM_MIN_DUTY (10 counts) during soft start
      if (now - convCtrl.lastSoftStartMs >= 50) {
        convCtrl.lastSoftStartMs = now;
        convCtrl.startingRampStep++;

        // Increase CV duty by 5 counts per step
        int targetDuty = convCtrl.startingRampStep * 5;
        if (targetDuty > 50) targetDuty = 50;

        float targetV = getEffectiveVoltageTarget();
        float iLimit  = getEffectiveCurrentLimit();
        // Check if output voltage already reached target during soft-start
        if (liveOutput.outputVoltageV >= targetV) {
          // Output voltage reached target: enter CV_HOLD mode immediately
          convCtrl.state = MPPT_STATE_CV_HOLD;
          convCtrl.lastStateChangeMs = now;
          convCtrl.holdPin = (liveSolar.sensorAvailable && (now - liveSolar.lastSuccessfulReadMs <= 2500)) ? liveSolar.solarPowerW : 0.0f;
          convCtrl.holdVin = (liveSolar.sensorAvailable && (now - liveSolar.lastSuccessfulReadMs <= 2500)) ? liveSolar.solarVoltageV : 0.0f;
          Serial.println("[MPPT] Soft-start reached target Vout. Transitioning to CV_HOLD.");
          break;
        }

        // Solar Input Collapse Prevention during soft-start:
        // If panel voltage drops to/below SOLAR_RECOVERY_VOLTAGE (13.0V),
        // stop incrementing duty immediately and hand off smoothly to TRACKING.
        if (liveSolar.sensorAvailable && (now - liveSolar.lastSuccessfulReadMs <= 2500) && liveSolar.solarVoltageV > 0.0f) {
          if (liveSolar.solarVoltageV <= SOLAR_RECOVERY_VOLTAGE) {
            convCtrl.prevPin = liveSolar.solarPowerW;
            convCtrl.prevVin = liveSolar.solarVoltageV;
            convCtrl.cvStableStartMs = 0;
            convCtrl.lastCcRampMs = now;
            convCtrl.lastCvAdjustMs = now;
            convCtrl.state = MPPT_STATE_TRACKING;
            convCtrl.lastStateChangeMs = now;
            Serial.printf("[MPPT Soft-Start] Panel reached load boundary (Vin=%.2fV <= 13.0V). Handing off to TRACKING at duty=%d.\n",
                          liveSolar.solarVoltageV, convCtrl.cvDuty);
            break;
          }
        }

        convCtrl.cvDuty = (uint16_t)targetDuty;
        ledcWriteChannel(PWM_CV_CHANNEL, convCtrl.cvDuty);

        // Check if output current exceeded limit during soft-start
        if (liveOutput.outputCurrentA >= iLimit) {
          convCtrl.state = MPPT_STATE_CURRENT_LIMIT;
          convCtrl.lastStateChangeMs = now;
          break;
        }

        // Once initial soft-start ramp completes (10 steps = 500ms, duty = 50)
        if (convCtrl.startingRampStep >= 10) {
          convCtrl.prevPin = (liveSolar.sensorAvailable && (now - liveSolar.lastSuccessfulReadMs <= 2500)) ? liveSolar.solarPowerW : 0.0f;
          convCtrl.prevVin = (liveSolar.sensorAvailable && (now - liveSolar.lastSuccessfulReadMs <= 2500)) ? liveSolar.solarVoltageV : 0.0f;
          convCtrl.cvStableStartMs = 0;
          convCtrl.lastCcRampMs = now;
          convCtrl.lastCvAdjustMs = now;
          convCtrl.state = MPPT_STATE_TRACKING;
          convCtrl.lastStateChangeMs = now;
          Serial.println("[MPPT] Soft-start complete. Engaging TRACKING state.");
        }
      }
      break;
    }

    case MPPT_STATE_TRACKING: {
      float targetV   = getEffectiveVoltageTarget();
      float iLimit    = getEffectiveCurrentLimit();
      float iMeas     = liveOutput.outputCurrentA;
      float vMeas     = liveOutput.outputVoltageV;
      bool solarFresh = (liveSolar.sensorAvailable && (now - liveSolar.lastSuccessfulReadMs <= 2500));
      float vIn       = solarFresh ? liveSolar.solarVoltageV : 0.0f;
      uint16_t maxCc  = getEffectiveMaxCcDuty(iLimit);

      // 1. CV target check: If Vout >= targetV, transition to CV_HOLD
      if (vMeas >= targetV) {
        convCtrl.state = MPPT_STATE_CV_HOLD;
        convCtrl.lastStateChangeMs = now;
        convCtrl.holdPin = solarFresh ? liveSolar.solarPowerW : 0.0f;
        convCtrl.holdVin = solarFresh ? liveSolar.solarVoltageV : 0.0f;
        // Anti-windup clamp on entering CV_HOLD: enforce valid CC safety limit
        if (convCtrl.ccDuty > maxCc) {
          convCtrl.ccDuty = maxCc;
          ledcWriteChannel(PWM_CC_CHANNEL, convCtrl.ccDuty);
        }
        Serial.printf("[MPPT CC-CV] Vout (%.2fV) reached target (%.2fV). Transitioning TRACKING -> CV_HOLD (ccDuty=%d).\n",
                      vMeas, targetV, convCtrl.ccDuty);
        break;
      }

      // 2. CC loop coordination check: If Iout >= iLimit, engage dedicated dynamic CURRENT_LIMIT
      if (iMeas >= iLimit) {
        convCtrl.state = MPPT_STATE_CURRENT_LIMIT;
        convCtrl.lastStateChangeMs = now;
        Serial.printf("[MPPT CC] Iout (%.2fA) reached limit (%.2fA). Engaging dynamic CC regulation.\n",
                      iMeas, iLimit);
        break;
      }

      // ---------------------------------------------------------------------
      // LOOP 1: CV OUTPUT VOLTAGE REGULATION LOOP (GPIO 16)
      // Executes every CV_ADJUST_INTERVAL_MS (60ms).
      // Regulates measured converter output voltage to targetV with floor awareness.
      // ---------------------------------------------------------------------
      if (now - convCtrl.lastCvAdjustMs >= CV_ADJUST_INTERVAL_MS) {
        convCtrl.lastCvAdjustMs = now;

        if (liveOutput.sensorAvailable && (now - liveOutput.lastSuccessfulReadMs <= 2500)) {
          // Input voltage floor protection: step down CV duty if solar panel collapsing
          if (solarFresh && vIn > 0.0f && vIn < SOLAR_FLOOR_VOLTAGE) {
            if (convCtrl.cvDuty > PWM_MIN_DUTY) {
              convCtrl.cvDuty--;
              ledcWriteChannel(PWM_CV_CHANNEL, convCtrl.cvDuty);
            }
          } else if (vMeas > (targetV + CV_REGULATION_DEADBAND_V)) {
            // Vout above target: decrement CV duty
            if (convCtrl.cvDuty > PWM_MIN_DUTY) {
              convCtrl.cvDuty--;
              ledcWriteChannel(PWM_CV_CHANNEL, convCtrl.cvDuty);
            }
          } else if (vMeas < (targetV - CV_REGULATION_DEADBAND_V)) {
            // Vout below target: increment CV duty only if solar panel is healthy (>= 13.0V or unmonitored)
            if (!solarFresh || vIn >= SOLAR_RECOVERY_VOLTAGE) {
              if (convCtrl.cvDuty < PWM_MAX_DUTY) {
                convCtrl.cvDuty++;
                ledcWriteChannel(PWM_CV_CHANNEL, convCtrl.cvDuty);
              }
            }
          }

          // Debounced Stability Window Evaluation:
          // Check if Vout is within ±CV_STABLE_BAND_V (±0.05V) of targetV
          if (fabsf(vMeas - targetV) <= CV_STABLE_BAND_V) {
            if (convCtrl.cvStableStartMs == 0) {
              convCtrl.cvStableStartMs = now;
            }
          } else {
            convCtrl.cvStableStartMs = 0; // Reset debounce whenever outside band
          }
        }
      }

      // ---------------------------------------------------------------------
      // LOOP 2: GRADUAL CC REFERENCE RAMPING LOOP (GPIO 17)
      // Executes every CC_RAMP_INTERVAL_MS (100ms).
      // When Vout is stable within ±50mV for >= 300ms, steps up CC reference by 1 count.
      // Pauses on voltage deviation or low solar voltage; steps down on floor violation.
      // ---------------------------------------------------------------------
      if (now - convCtrl.lastCcRampMs >= CC_RAMP_INTERVAL_MS) {
        convCtrl.lastCcRampMs = now;

        if (liveOutput.sensorAvailable && (now - liveOutput.lastSuccessfulReadMs <= 2500)) {
          // Priority A: Solar input floor protection (Highest Priority)
          if (solarFresh && vIn > 0.0f && vIn < SOLAR_FLOOR_VOLTAGE) {
            int ccStep = (SOLAR_FLOOR_VOLTAGE - vIn > 1.5f) ? 2 : 1;
            if (convCtrl.ccDuty > (PWM_MIN_DUTY + ccStep)) {
              convCtrl.ccDuty -= ccStep;
            } else {
              convCtrl.ccDuty = PWM_MIN_DUTY;
            }
            ledcWriteChannel(PWM_CC_CHANNEL, convCtrl.ccDuty);
            convCtrl.cvStableStartMs = 0; // Reset stability timer on floor event
          }
          // Priority B: Overcurrent load shedding
          else if (iMeas >= iLimit) {
            if (iMeas > (iLimit + 0.02f) && convCtrl.ccDuty > PWM_MIN_DUTY) {
              convCtrl.ccDuty--;
              ledcWriteChannel(PWM_CC_CHANNEL, convCtrl.ccDuty);
            }
          }
          // Priority C: Ramp CC reference if stability conditions are met
          else {
            bool solarHealthy = (!solarFresh || vIn >= SOLAR_RECOVERY_VOLTAGE);
            bool solarNotStale = (!liveSolar.sensorAvailable || (now - liveSolar.lastSuccessfulReadMs <= 2500));
            bool voutStable = (convCtrl.cvStableStartMs != 0 && (now - convCtrl.cvStableStartMs >= CV_STABLE_DEBOUNCE_MS));

            if (solarHealthy && solarNotStale && voutStable && iMeas < iLimit) {
              // Safe to ramp CC reference by 1 count, bounded by anti-windup maxCc
              if (convCtrl.ccDuty < maxCc) {
                convCtrl.ccDuty++;
                ledcWriteChannel(PWM_CC_CHANNEL, convCtrl.ccDuty);
              } else if (convCtrl.ccDuty > maxCc) {
                convCtrl.ccDuty = maxCc;
                ledcWriteChannel(PWM_CC_CHANNEL, convCtrl.ccDuty);
              }
            } else if (convCtrl.ccDuty > maxCc) {
              // Anti-windup ceiling clamp
              convCtrl.ccDuty = maxCc;
              ledcWriteChannel(PWM_CC_CHANNEL, convCtrl.ccDuty);
            }
          }
        }
      }
      break;
    }

    case MPPT_STATE_CV_HOLD: {
      float targetV   = getEffectiveVoltageTarget();
      float iLimit    = getEffectiveCurrentLimit();
      float iMeas     = liveOutput.outputCurrentA;
      float vMeas     = liveOutput.outputVoltageV;
      bool solarFresh = (liveSolar.sensorAvailable && (now - liveSolar.lastSuccessfulReadMs <= 2500));
      float vIn       = solarFresh ? liveSolar.solarVoltageV : 0.0f;
      uint16_t maxCc  = getEffectiveMaxCcDuty(iLimit);

      // 1. Current limiting priority check: If current exceeds iLimit, switch to CC regulation
      if (iMeas >= iLimit) {
        convCtrl.state = MPPT_STATE_CURRENT_LIMIT;
        convCtrl.lastStateChangeMs = now;
        Serial.printf("[MPPT CV->CC] Iout (%.2fA) reached limit (%.2fA). Transitioning to CURRENT_LIMIT.\n",
                      iMeas, iLimit);
        break;
      }

      // 2. Stable, Latching Exit Condition from CV_HOLD:
      // Exits CV_HOLD only if battery drops significantly below target (Vout < target - 0.25V)
      if (vMeas < (targetV - 0.25f)) {
        convCtrl.state = MPPT_STATE_TRACKING;
        convCtrl.lastStateChangeMs = now;
        convCtrl.cvStableStartMs = 0;
        convCtrl.lastCcRampMs = now;
        convCtrl.lastCvAdjustMs = now;
        convCtrl.prevPin = solarFresh ? liveSolar.solarPowerW : 0.0f;
        convCtrl.prevVin = solarFresh ? liveSolar.solarVoltageV : 0.0f;
        Serial.printf("[MPPT CV_HOLD -> TRACKING] Vout dropped below target threshold (%.2fV < %.2fV). Resuming tracking.\n",
                      vMeas, targetV - 0.25f);
        break;
      }

      // 3. Active CV Regulation in CV_HOLD (runs every CV_ADJUST_INTERVAL_MS = 60ms):
      // Adjusts cvDuty dynamically to maintain measured output voltage precisely at targetV.
      if (now - convCtrl.lastCvAdjustMs >= CV_ADJUST_INTERVAL_MS) {
        convCtrl.lastCvAdjustMs = now;

        if (liveOutput.sensorAvailable && (now - liveOutput.lastSuccessfulReadMs <= 2500)) {
          if (solarFresh && vIn > 0.0f && vIn < SOLAR_FLOOR_VOLTAGE) {
            // Solar panel dipping below floor: relieve load
            if (convCtrl.cvDuty > PWM_MIN_DUTY) {
              convCtrl.cvDuty--;
              ledcWriteChannel(PWM_CV_CHANNEL, convCtrl.cvDuty);
            }
          } else if (vMeas > (targetV + CV_REGULATION_DEADBAND_V)) {
            // Vout above target: decrement cvDuty
            if (convCtrl.cvDuty > PWM_MIN_DUTY) {
              convCtrl.cvDuty--;
              ledcWriteChannel(PWM_CV_CHANNEL, convCtrl.cvDuty);
            }
          } else if (vMeas < (targetV - CV_REGULATION_DEADBAND_V) && (!solarFresh || vIn >= SOLAR_RECOVERY_VOLTAGE)) {
            // Vout below target and solar healthy: increment cvDuty
            if (convCtrl.cvDuty < PWM_MAX_DUTY) {
              convCtrl.cvDuty++;
              ledcWriteChannel(PWM_CV_CHANNEL, convCtrl.cvDuty);
            }
          }
        }
      }

      // 4. CC regulation remains active in CV_HOLD as a ceiling to prevent surges and anti-windup:
      static uint32_t lastCvHoldCcMs = 0;
      if (now - lastCvHoldCcMs >= 40) {
        lastCvHoldCcMs = now;
        if (liveOutput.sensorAvailable && (now - liveOutput.lastSuccessfulReadMs <= 2500)) {
          if (iMeas >= iLimit && convCtrl.ccDuty > PWM_MIN_DUTY) {
            convCtrl.ccDuty--;
            ledcWriteChannel(PWM_CC_CHANNEL, convCtrl.ccDuty);
          } else if (convCtrl.ccDuty > maxCc) {
            convCtrl.ccDuty = maxCc;
            ledcWriteChannel(PWM_CC_CHANNEL, convCtrl.ccDuty);
          }
        }
      }
      break;
    }

    case MPPT_STATE_CURRENT_LIMIT: {
      // =====================================================================
      // ACTIVE DYNAMIC CONSTANT CURRENT (CC) REGULATION LOOP
      // Dynamically modulates ccDuty (GPIO 17) to tightly clamp and regulate output
      // current at unified iLimit, with solar input floor collapse guard.
      // =====================================================================
      float targetV   = getEffectiveVoltageTarget();
      float iLimit    = getEffectiveCurrentLimit();
      float iMeas     = liveOutput.outputCurrentA;
      float vMeas     = liveOutput.outputVoltageV;
      bool solarFresh = (liveSolar.sensorAvailable && (now - liveSolar.lastSuccessfulReadMs <= 2500));
      float vIn       = solarFresh ? liveSolar.solarVoltageV : 0.0f;
      uint16_t maxCc  = getEffectiveMaxCcDuty(iLimit);

      // 1. Priority CC-to-CV transition:
      // When output voltage reaches target, seamlessly hand off to CV_HOLD
      if (vMeas >= targetV) {
        convCtrl.state = MPPT_STATE_CV_HOLD;
        convCtrl.lastStateChangeMs = now;
        convCtrl.holdPin = solarFresh ? liveSolar.solarPowerW : 0.0f;
        convCtrl.holdVin = solarFresh ? liveSolar.solarVoltageV : 0.0f;
        if (convCtrl.ccDuty > maxCc) {
          convCtrl.ccDuty = maxCc;
          ledcWriteChannel(PWM_CC_CHANNEL, convCtrl.ccDuty);
        }
        Serial.printf("[MPPT CC->CV] Target voltage reached (%.2fV >= %.2fV). Transitioning to CV_HOLD (ccDuty=%d).\n",
                      vMeas, targetV, convCtrl.ccDuty);
        break;
      }

      // 2. Load release exit:
      // Transition back to TRACKING if current drops below limit by hysteresis (100mA)
      if (iMeas <= (iLimit - 0.10f)) {
        convCtrl.state = MPPT_STATE_TRACKING;
        convCtrl.lastStateChangeMs = now;
        convCtrl.cvStableStartMs = 0;
        convCtrl.lastCcRampMs = now;
        convCtrl.lastCvAdjustMs = now;
        convCtrl.prevPin = solarFresh ? liveSolar.solarPowerW : 0.0f;
        convCtrl.prevVin = solarFresh ? liveSolar.solarVoltageV : 0.0f;
        Serial.printf("[MPPT CC->TRACKING] Current released (%.2fA <= %.2fA). Resuming TRACKING with active ccDuty=%d.\n",
                      iMeas, iLimit - 0.10f, convCtrl.ccDuty);
        break;
      }

      // 3. Responsive Closed-Loop CC Regulation (runs every 30ms):
      static uint32_t lastCcAdjustMs = 0;
      if (now - lastCcAdjustMs >= 30) {
        lastCcAdjustMs = now;

        if (liveOutput.sensorAvailable && (now - liveOutput.lastSuccessfulReadMs <= 2500)) {
          float error = iMeas - iLimit; // Positive = overcurrent, Negative = undercurrent
          bool solarCollapsing = (solarFresh && vIn > 0.0f && vIn < SOLAR_FLOOR_VOLTAGE);

          if (error > 0.015f || solarCollapsing) {
            int ccStep = 1;
            if (error > 0.20f || (solarCollapsing && (SOLAR_FLOOR_VOLTAGE - vIn > 1.5f))) {
              ccStep = 5;
            } else if (error > 0.10f || solarCollapsing) {
              ccStep = 3;
            } else if (error > 0.04f) {
              ccStep = 2;
            }

            if (convCtrl.ccDuty > (PWM_MIN_DUTY + ccStep)) {
              convCtrl.ccDuty -= ccStep;
            } else {
              convCtrl.ccDuty = PWM_MIN_DUTY;
            }
            ledcWriteChannel(PWM_CC_CHANNEL, convCtrl.ccDuty);
          } else if (error < -0.015f && (!solarFresh || vIn >= SOLAR_RECOVERY_VOLTAGE)) {
            // Anti-windup bounded regulation:
            // Adjust ccDuty up only to maxCc ceiling, NEVER wind up to PWM_MAX_DUTY (1023)
            if (convCtrl.ccDuty < maxCc) {
              convCtrl.ccDuty++;
              ledcWriteChannel(PWM_CC_CHANNEL, convCtrl.ccDuty);
            } else if (convCtrl.ccDuty > maxCc) {
              convCtrl.ccDuty = maxCc;
              ledcWriteChannel(PWM_CC_CHANNEL, convCtrl.ccDuty);
            }
          }
        }
      }
      break;
    }

    case MPPT_STATE_LOW_POWER: {
      // Seamless auto-recovery: Resume tracking without dropping PWM or resetting soft-start
      convCtrl.state = MPPT_STATE_TRACKING;
      convCtrl.lastStateChangeMs = now;
      convCtrl.cvStableStartMs = 0;
      convCtrl.lastCcRampMs = now;
      convCtrl.lastCvAdjustMs = now;
      Serial.println("[MPPT] Auto-resuming TRACKING from LOW_POWER (no reset).");
      break;
    }

    case MPPT_STATE_FAULT:
      // PWM is held at 0; awaiting reset command ('R' or touch badge tap)
      break;
  }

  // =========================================================================
  // PRIORITY 3: PERIODIC TELEMETRY (Every 2500 ms)
  // =========================================================================
  if (now - convCtrl.lastDiagLogMs >= 2500) {
    convCtrl.lastDiagLogMs = now;
    if (convCtrl.state != MPPT_STATE_STOPPED || convCtrl.faultReason != FAULT_NONE) {
      printConverterDiagnostics();
    }
  }
}

void printConverterDiagnostics() {
  uint32_t s = millis() / 1000;
  uint8_t hh = (s / 3600) % 24;
  uint8_t mm = (s / 60) % 60;
  uint8_t ss = s % 60;

  float eff = 0.0f;
  if (liveSolar.solarPowerW >= activeSettings.pin_min && liveSolar.solarPowerW >= 0.2f && liveOutput.outputPowerW >= 0.0f) {
    eff = (liveOutput.outputPowerW / liveSolar.solarPowerW) * 100.0f;
    if (eff > 100.0f) eff = 100.0f;
  }

  char stateBuf[16];
  if (convCtrl.state == MPPT_STATE_TRACKING && convCtrl.mppLocked) {
    snprintf(stateBuf, sizeof(stateBuf), "TRK[LOCK]");
  } else {
    snprintf(stateBuf, sizeof(stateBuf), "%s", getConverterStateStr(convCtrl.state));
  }

  Serial.printf("[MPPT %02d:%02d:%02d] State:%-12s | Vin:%5.2fV Iin:%5.2fA Pin:%5.2fW | Vout:%5.2fV Iout:%5.2fA Pout:%5.2fW | Eff:%4.1f%% | CV:%4d(%4.1f%%) CC:%4d | Dir:%+d Pol:%+d | Flt:%s\n",
                hh, mm, ss,
                stateBuf,
                liveSolar.sensorAvailable ? liveSolar.solarVoltageV : 0.0f,
                liveSolar.sensorAvailable ? liveSolar.solarCurrentA : 0.0f,
                liveSolar.sensorAvailable ? liveSolar.solarPowerW : 0.0f,
                liveOutput.sensorAvailable ? liveOutput.outputVoltageV : 0.0f,
                liveOutput.sensorAvailable ? liveOutput.outputCurrentA : 0.0f,
                liveOutput.sensorAvailable ? liveOutput.outputPowerW : 0.0f,
                eff,
                convCtrl.cvDuty, (convCtrl.cvDuty / 1023.0f) * 100.0f,
                convCtrl.ccDuty,
                convCtrl.pnoDirection, convCtrl.cvPolarity,
                getFaultReasonStr(convCtrl.faultReason));
}

// Helper function to read a 16-bit INA219 register in a single clean I2C transaction
uint8_t readINA219Reg16(uint8_t addr, uint8_t regAddr, uint16_t &outVal) {
  Wire.beginTransmission(addr);
  Wire.write(regAddr);
  uint8_t txErr = Wire.endTransmission(false); // Repeated start
  if (txErr != 0) {
    Wire.beginTransmission(addr);
    Wire.write(regAddr);
    txErr = Wire.endTransmission(true);
    if (txErr != 0) {
      outVal = 0xFFFF;
      return txErr;
    }
  }
  uint8_t readCount = Wire.requestFrom(addr, (uint8_t)2);
  if (readCount != 2) {
    while (Wire.available()) Wire.read();
    outVal = 0xFFFF;
    return 5;
  }
  uint8_t msb = Wire.read();
  uint8_t lsb = Wire.read();
  outVal = ((uint16_t)msb << 8) | lsb;
  return 0; // Success
}

// Backward-compatible overload for single-address callers
uint8_t readINA219Reg16(uint8_t regAddr, uint16_t &outVal) {
  return readINA219Reg16(INA219_ADDR_INPUT, regAddr, outVal);
}

// Helper function to write a 16-bit INA219 register (MSB first)
uint8_t writeINA219Reg16(uint8_t addr, uint8_t regAddr, uint16_t val) {
  Wire.beginTransmission(addr);
  Wire.write(regAddr);
  Wire.write((uint8_t)(val >> 8));
  Wire.write((uint8_t)(val & 0xFF));
  return Wire.endTransmission();
}

// Backward-compatible overload for single-address callers
uint8_t writeINA219Reg16(uint8_t regAddr, uint16_t val) {
  return writeINA219Reg16(INA219_ADDR_INPUT, regAddr, val);
}

// Configures calibration (0x05) and configuration (0x00) registers directly via I2C
// Safe to call at boot and during runtime hot-reconnection without reinitializing Wire driver.
bool configureINA219Sensor(uint8_t addr) {
  // Calibration: 0x1000 = 4096 (standard for 32V, 2A on 0.1 ohm shunt)
  uint8_t errCal = writeINA219Reg16(addr, 0x05, 0x1000);
  // Configuration: 0x399F (32V bus, PG/8 320mV, 12-bit bus, 12-bit shunt, continuous)
  uint8_t errCfg = writeINA219Reg16(addr, 0x00, 0x399F);
  if (errCal != 0 || errCfg != 0) {
    return false;
  }
  // Verify configuration AND calibration register readback exactly matches written values
  uint16_t checkCfg = 0;
  uint16_t checkCal = 0;
  uint8_t errRdCfg = readINA219Reg16(addr, 0x00, checkCfg);
  uint8_t errRdCal = readINA219Reg16(addr, 0x05, checkCal);
  if (errRdCfg != 0 || errRdCal != 0 || checkCfg != 0x399F || checkCal != 0x1000) {
    return false;
  }
  return true;
}

bool updateSolarMeasurements() {
  static uint32_t lastReadTime = 0;
  static uint32_t lastProbeTime = 0;
  static uint32_t lastDiagTime = 0;

  static uint8_t consecutiveErrorsInput = 0;
  static uint8_t consecutiveErrorsOutput = 0;

  static bool filterInitInput = false;
  static float filtV_in = 0.0f;
  static float filtI_in = 0.0f;

  static bool filterInitOutput = false;
  static float filtV_out = 0.0f;
  static float filtI_out = 0.0f;

  uint32_t now = millis();

  // Non-blocking sampling at 200ms intervals (5 Hz)
  if (now - lastReadTime < 200) {
    return (liveSolar.sensorAvailable || liveOutput.sensorAvailable);
  }
  lastReadTime = now;

  // 1. Periodic non-blocking reconnection probe for missing sensors (every 1000ms)
  if (now - lastProbeTime >= 1000) {
    lastProbeTime = now;

    // Check Input Sensor (0x40) if currently offline
    if (!inputSensorDetected) {
      Wire.beginTransmission(INA219_ADDR_INPUT);
      if (Wire.endTransmission() == 0) {
        ina219Input.begin(&Wire);
        if (configureINA219Sensor(INA219_ADDR_INPUT)) {
          inputSensorDetected = true;
          ina219Connected = true;
          consecutiveErrorsInput = 0;
          filterInitInput = false;
          Serial.println("[INA219] Input sensor (0x40) detected and configured at runtime! State -> DETECTED");
        }
      }
    }

    // Check Output Sensor (0x41) if currently offline
    if (!outputSensorDetected) {
      Wire.beginTransmission(INA219_ADDR_OUTPUT);
      if (Wire.endTransmission() == 0) {
        ina219Output.begin(&Wire);
        if (configureINA219Sensor(INA219_ADDR_OUTPUT)) {
          outputSensorDetected = true;
          consecutiveErrorsOutput = 0;
          filterInitOutput = false;
          Serial.println("[INA219] Output sensor (0x41) detected and configured at runtime! State -> DETECTED");
        }
      }
    }
  }

  // 2. Read Input Sensor (0x40) if detected
  uint16_t rawBus = 0xFFFF;
  uint16_t rawShunt = 0xFFFF;
  if (inputSensorDetected) {
    uint8_t errBus = readINA219Reg16(INA219_ADDR_INPUT, 0x02, rawBus);
    uint8_t errShunt = readINA219Reg16(INA219_ADDR_INPUT, 0x01, rawShunt);

    if (errBus != 0 || errShunt != 0 || (rawBus == 0xFFFF && rawShunt == 0xFFFF)) {
      consecutiveErrorsInput++;
      liveSolar.sensorAvailable = false;
      liveSolar.rawVoltageV = 0.0f;
      liveSolar.rawCurrentA = 0.0f;
      liveSolar.rawPowerW   = 0.0f;
      liveSolar.solarVoltageV = 0.0f;
      liveSolar.solarCurrentA = 0.0f;
      liveSolar.solarPowerW   = 0.0f;
      filterInitInput = false;

      if (consecutiveErrorsInput >= 3) {
        inputSensorDetected = false;
        ina219Connected = false;
        Serial.printf("[INA219] Input sensor (0x40) communication lost (errBus=%d, errShunt=%d). State -> NOT DETECTED\n",
                      errBus, errShunt);
      }
    } else {
      consecutiveErrorsInput = 0;
      float busV = ((rawBus >> 3) * 4) * 0.001f;
      int16_t sVal = (int16_t)rawShunt;
      float shuntMv = sVal * 0.01f;
      float currentMa = shuntMv * 10.0f; // 0.1 ohm shunt
      float i_in = currentMa / 1000.0f;

      bool saturated = (busV >= 26.0f) || (fabs(shuntMv) >= 320.0f);
      if (saturated) {
        liveSolar.sensorAvailable = false;
      } else {
        float v_in = busV + (shuntMv / 1000.0f);
        if (v_in < 0.0f) v_in = 0.0f;
        if (i_in < 0.0f) i_in = 0.0f; // clamp noise

        if (!filterInitInput) {
          filtV_in = v_in;
          filtI_in = i_in;
          filterInitInput = true;
        } else {
          filtV_in += 0.35f * (v_in - filtV_in);
          filtI_in += 0.35f * (i_in - filtI_in);
        }

        liveSolar.rawVoltageV = filtV_in;
        liveSolar.rawCurrentA = filtI_in;
        liveSolar.rawPowerW   = filtV_in * filtI_in;

        liveSolar.solarVoltageV = (liveSolar.rawVoltageV * activeSettings.vin_scale) + activeSettings.vin_offset;
        if (liveSolar.solarVoltageV < 0.0f) liveSolar.solarVoltageV = 0.0f;
        liveSolar.solarCurrentA = (liveSolar.rawCurrentA * activeSettings.iin_scale) + activeSettings.iin_offset;
        if (liveSolar.solarCurrentA < 0.0f) liveSolar.solarCurrentA = 0.0f;
        liveSolar.solarPowerW = liveSolar.solarVoltageV * liveSolar.solarCurrentA;

        liveSolar.sensorAvailable = true;
        liveSolar.lastSuccessfulReadMs = now;
      }
    }
  } else {
    liveSolar.sensorAvailable = false;
    liveSolar.rawVoltageV = 0.0f;
    liveSolar.rawCurrentA = 0.0f;
    liveSolar.rawPowerW   = 0.0f;
    liveSolar.solarVoltageV = 0.0f;
    liveSolar.solarCurrentA = 0.0f;
    liveSolar.solarPowerW   = 0.0f;
  }

  // 3. Read Output Sensor (0x41) if detected
  uint16_t rawBusOut = 0xFFFF;
  uint16_t rawShuntOut = 0xFFFF;
  if (outputSensorDetected) {
    uint8_t errBusOut = readINA219Reg16(INA219_ADDR_OUTPUT, 0x02, rawBusOut);
    uint8_t errShuntOut = readINA219Reg16(INA219_ADDR_OUTPUT, 0x01, rawShuntOut);

    if (errBusOut != 0 || errShuntOut != 0 || (rawBusOut == 0xFFFF && rawShuntOut == 0xFFFF)) {
      consecutiveErrorsOutput++;
      liveOutput.sensorAvailable = false;
      liveOutput.rawVoltageV = 0.0f;
      liveOutput.rawCurrentA = 0.0f;
      liveOutput.rawPowerW   = 0.0f;
      liveOutput.outputVoltageV = 0.0f;
      liveOutput.outputCurrentA = 0.0f;
      liveOutput.outputPowerW   = 0.0f;
      filterInitOutput = false;

      if (consecutiveErrorsOutput >= 3) {
        outputSensorDetected = false;
        Serial.printf("[INA219] Output sensor (0x41) communication lost (errBus=%d, errShunt=%d). State -> NOT DETECTED\n",
                      errBusOut, errShuntOut);
      }
    } else {
      consecutiveErrorsOutput = 0;
      float busVOut = ((rawBusOut >> 3) * 4) * 0.001f;
      int16_t sValOut = (int16_t)rawShuntOut;
      float shuntMvOut = sValOut * 0.01f;
      float currentMaOut = shuntMvOut * 10.0f; // 0.1 ohm shunt
      float i_out = currentMaOut / 1000.0f;

      bool saturatedOut = (busVOut >= 26.0f) || (fabs(shuntMvOut) >= 320.0f);
      if (saturatedOut) {
        liveOutput.sensorAvailable = false;
      } else {
        float v_out = busVOut + (shuntMvOut / 1000.0f);
        if (v_out < 0.0f) v_out = 0.0f;
        if (i_out < 0.0f) i_out = 0.0f; // clamp noise

        if (!filterInitOutput) {
          filtV_out = v_out;
          filtI_out = i_out;
          filterInitOutput = true;
        } else {
          filtV_out += 0.35f * (v_out - filtV_out);
          filtI_out += 0.35f * (i_out - filtI_out);
        }

        liveOutput.rawVoltageV = filtV_out;
        liveOutput.rawCurrentA = filtI_out;
        liveOutput.rawPowerW   = filtV_out * filtI_out;

        liveOutput.outputVoltageV = (liveOutput.rawVoltageV * activeSettings.vout_scale) + activeSettings.vout_offset;
        if (liveOutput.outputVoltageV < 0.0f) liveOutput.outputVoltageV = 0.0f;
        liveOutput.outputCurrentA = (liveOutput.rawCurrentA * activeSettings.iout_scale) + activeSettings.iout_offset;
        if (liveOutput.outputCurrentA < 0.0f) liveOutput.outputCurrentA = 0.0f;
        liveOutput.outputPowerW = liveOutput.outputVoltageV * liveOutput.outputCurrentA;

        liveOutput.sensorAvailable = true;
        liveOutput.lastSuccessfulReadMs = now;
      }
    }
  } else {
    liveOutput.sensorAvailable = false;
    liveOutput.rawVoltageV = 0.0f;
    liveOutput.rawCurrentA = 0.0f;
    liveOutput.rawPowerW   = 0.0f;
    liveOutput.outputVoltageV = 0.0f;
    liveOutput.outputCurrentA = 0.0f;
    liveOutput.outputPowerW   = 0.0f;
  }

  // 4. Stale data expiration (3000ms timeout)
  if (liveSolar.sensorAvailable && (now - liveSolar.lastSuccessfulReadMs > 3000)) {
    liveSolar.sensorAvailable = false;
  }
  if (liveOutput.sensorAvailable && (now - liveOutput.lastSuccessfulReadMs > 3000)) {
    liveOutput.sensorAvailable = false;
  }

  // 5. Periodic concise telemetry log at 2000ms intervals (Requirement 8)
  if (now - lastDiagTime >= 2000) {
    lastDiagTime = now;
    Serial.println("--- [INA219 TELEMETRY] ---");
    Serial.printf("  [0x40 SOLAR IN ]: State=%s | Avail=%s | Raw:[Bus=0x%04X, Shnt=0x%04X] | Live: %5.2fV, %5.2fA, %5.2fW\n",
                  inputSensorDetected ? "DETECTED" : "NOT_DETECTED",
                  liveSolar.sensorAvailable ? "YES" : "NO",
                  rawBus, rawShunt,
                  liveSolar.sensorAvailable ? liveSolar.solarVoltageV : 0.0f,
                  liveSolar.sensorAvailable ? liveSolar.solarCurrentA : 0.0f,
                  liveSolar.sensorAvailable ? liveSolar.solarPowerW : 0.0f);
    Serial.printf("  [0x41 MPPT OUT ]: State=%s | Avail=%s | Raw:[Bus=0x%04X, Shnt=0x%04X] | Live: %5.2fV, %5.2fA, %5.2fW\n",
                  outputSensorDetected ? "DETECTED" : "NOT_DETECTED",
                  liveOutput.sensorAvailable ? "YES" : "NO",
                  rawBusOut, rawShuntOut,
                  liveOutput.sensorAvailable ? liveOutput.outputVoltageV : 0.0f,
                  liveOutput.sensorAvailable ? liveOutput.outputCurrentA : 0.0f,
                  liveOutput.sensorAvailable ? liveOutput.outputPowerW : 0.0f);
    Serial.println("--------------------------");
  }

  // 6. Update active screen
  if (currentScreen == SCREEN_MONITOR) {
    updateMonitoringSolarValues();
  } else if (currentScreen == SCREEN_LOAD) {
    updateLoadManagementValues();
  }

  return (liveSolar.sensorAvailable || liveOutput.sensorAvailable);
}

// =====================================================
// PHASE 1: SOLAR MONITORING PAGE IMPLEMENTATION
// (High-Legibility Industrial Dashboard)
// =====================================================

void drawSolarMonitoringScreen() {
  tft.fillScreen(COLOR_BG_NAVY);

  // 1. Header Area (Y: 0 to 42)
  tft.fillRect(0, 0, 320, 42, color565(12, 22, 44));

  // POWERLAY Branding (Left, Height ~16px)
  tft.setTextSize(2);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(6, 4);
  tft.print("POWERLAY");
  tft.setCursor(7, 4);
  tft.print("POWERLAY"); // 1px bold weight

  // Operating Status Indicator Badge (Top Right, Height ~18px)
  const int BADGE_X = 222, BADGE_Y = 3, BADGE_W = 94, BADGE_H = 18;
  uint16_t badgeBorder = COLOR_TEXT_MUTED;
  uint16_t badgeBg = color565(14, 24, 40);
  const char* badgeText = "STOPPED";
  const char* hintText = "[TAP:START] >";

  switch (convCtrl.state) {
    case MPPT_STATE_STOPPED:
      badgeBorder = COLOR_TEXT_MUTED;
      badgeBg = color565(14, 24, 40);
      badgeText = "STOPPED";
      hintText = "[TAP:START] >";
      break;
    case MPPT_STATE_STARTING:
      badgeBorder = COLOR_ORANGE_YEL;
      badgeBg = color565(36, 28, 10);
      badgeText = "STARTING";
      hintText = "[TAP:STOP ] >";
      break;
    case MPPT_STATE_TRACKING:
      badgeBorder = COLOR_GREEN_ACCENT;
      badgeBg = color565(5, 36, 18);
      badgeText = "TRACKING";
      hintText = "[TAP:STOP ] >";
      break;
    case MPPT_STATE_CV_HOLD:
      badgeBorder = COLOR_GREEN_ACCENT;
      badgeBg = color565(5, 36, 18);
      badgeText = "CV_HOLD";
      hintText = "[TAP:STOP ] >";
      break;
    case MPPT_STATE_CURRENT_LIMIT:
      badgeBorder = COLOR_ORANGE_YEL;
      badgeBg = color565(36, 20, 8);
      badgeText = "CURR_LIM";
      hintText = "[TAP:STOP ] >";
      break;
    case MPPT_STATE_LOW_POWER:
      badgeBorder = color565(180, 180, 80);
      badgeBg = color565(28, 28, 14);
      badgeText = "LOW_PWR";
      hintText = "[TAP:STOP ] >";
      break;
    case MPPT_STATE_FAULT:
      badgeBorder = COLOR_ALERT_RED;
      badgeBg = color565(48, 10, 10);
      badgeText = "FAULT!";
      hintText = "[TAP:RESET] >";
      break;
  }
  tft.drawRect(BADGE_X, BADGE_Y, BADGE_W, BADGE_H, badgeBorder);
  tft.fillRect(BADGE_X + 1, BADGE_Y + 1, BADGE_W - 2, BADGE_H - 2, badgeBg);
  tft.setTextColor(badgeBorder);
  int badgeTextX = BADGE_X + (BADGE_W - tft.textWidth(badgeText)) / 2;
  tft.setCursor(badgeTextX, BADGE_Y + 2);
  tft.print(badgeText);

  // SOLAR MONITORING Sub-Header (Height ~16px)
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(6, 23);
  tft.print("SOLAR MONITORING");

  // Subtle action hint below badge
  tft.setTextSize(1);
  tft.setTextColor(COLOR_TEXT_MUTED);
  tft.setCursor(224, 26);
  tft.print(hintText);

  // Thin Bright-Blue Separator Line
  tft.drawFastHLine(0, 42, 320, COLOR_VIVID_BLUE);

  // 2. Solar Output Panel (Left: X: 4 to 157, Y: 46 to 164)
  const int PANEL1_X = 4, PANEL1_Y = 46, PANEL1_W = 153, PANEL1_H = 118;
  tft.drawRect(PANEL1_X, PANEL1_Y, PANEL1_W, PANEL1_H, COLOR_VIVID_BLUE);
  tft.fillRect(PANEL1_X + 1, PANEL1_Y + 1, PANEL1_W - 2, PANEL1_H - 2, COLOR_CARD_BG);

  // Solar Output Header
  tft.fillRect(PANEL1_X + 1, PANEL1_Y + 1, PANEL1_W - 2, 22, color565(36, 24, 10));
  tft.drawFastHLine(PANEL1_X + 1, PANEL1_Y + 22, PANEL1_W - 2, COLOR_ORANGE_YEL);
  tft.setTextSize(2);
  tft.setTextColor(COLOR_ORANGE_YEL);
  tft.setCursor(PANEL1_X + 5, PANEL1_Y + 4);
  tft.print("SOLAR OUTPUT");

  // Row 1: Voltage
  int r1_y = PANEL1_Y + 27;
  tft.setTextColor(COLOR_ORANGE_YEL);
  tft.setCursor(PANEL1_X + 6, r1_y);
  tft.print("VOLT");
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL1_X + 60, r1_y);
  tft.print("--.--");
  tft.setTextColor(COLOR_ORANGE_YEL);
  tft.setCursor(PANEL1_X + 124, r1_y);
  tft.print("V");

  // Row Divider 1
  tft.drawFastHLine(PANEL1_X + 4, PANEL1_Y + 57, PANEL1_W - 8, color565(20, 40, 75));

  // Row 2: Current
  int r2_y = PANEL1_Y + 62;
  tft.setTextColor(COLOR_ORANGE_YEL);
  tft.setCursor(PANEL1_X + 6, r2_y);
  tft.print("CURR");
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL1_X + 60, r2_y);
  tft.print("--.--");
  tft.setTextColor(COLOR_ORANGE_YEL);
  tft.setCursor(PANEL1_X + 124, r2_y);
  tft.print("A");

  // Row Divider 2
  tft.drawFastHLine(PANEL1_X + 4, PANEL1_Y + 92, PANEL1_W - 8, color565(20, 40, 75));

  // Row 3: Power
  int r3_y = PANEL1_Y + 97;
  tft.setTextColor(COLOR_ORANGE_YEL);
  tft.setCursor(PANEL1_X + 6, r3_y);
  tft.print("POWR");
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL1_X + 60, r3_y);
  tft.print("--.--");
  tft.setTextColor(COLOR_ORANGE_YEL);
  tft.setCursor(PANEL1_X + 124, r3_y);
  tft.print("W");

  // 3. MPPT Output Panel (Right: X: 163 to 316, Y: 46 to 164)
  const int PANEL2_X = 163, PANEL2_Y = 46, PANEL2_W = 153, PANEL2_H = 118;
  tft.drawRect(PANEL2_X, PANEL2_Y, PANEL2_W, PANEL2_H, COLOR_VIVID_BLUE);
  tft.fillRect(PANEL2_X + 1, PANEL2_Y + 1, PANEL2_W - 2, PANEL2_H - 2, COLOR_CARD_BG);

  // MPPT Output Header
  tft.fillRect(PANEL2_X + 1, PANEL2_Y + 1, PANEL2_W - 2, 22, color565(10, 28, 48));
  tft.drawFastHLine(PANEL2_X + 1, PANEL2_Y + 22, PANEL2_W - 2, COLOR_CYAN_ACCENT);
  tft.setTextSize(2);
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(PANEL2_X + 11, PANEL2_Y + 4);
  tft.print("MPPT OUTPUT");

  // Row 1: Voltage
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(PANEL2_X + 6, r1_y);
  tft.print("VOLT");
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL2_X + 60, r1_y);
  tft.print("--.--");
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(PANEL2_X + 124, r1_y);
  tft.print("V");

  // Row Divider 1
  tft.drawFastHLine(PANEL2_X + 4, PANEL2_Y + 57, PANEL2_W - 8, color565(20, 40, 75));

  // Row 2: Current
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(PANEL2_X + 6, r2_y);
  tft.print("CURR");
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL2_X + 60, r2_y);
  tft.print("--.--");
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(PANEL2_X + 124, r2_y);
  tft.print("A");

  // Row Divider 2
  tft.drawFastHLine(PANEL2_X + 4, PANEL2_Y + 92, PANEL2_W - 8, color565(20, 40, 75));

  // Row 3: Power
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(PANEL2_X + 6, r3_y);
  tft.print("POWR");
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL2_X + 60, r3_y);
  tft.print("--.--");
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(PANEL2_X + 124, r3_y);
  tft.print("W");

  // 4. Bottom Region (Y: 168 to 216)
  // Sensor Status & MPPT Efficiency Panel (Left: X: 4 to 178, Y: 168 to 216)
  const int EFF_X = 4, EFF_Y = 168, EFF_W = 175, EFF_H = 48;
  tft.drawRect(EFF_X, EFF_Y, EFF_W, EFF_H, COLOR_VIVID_BLUE);
  tft.fillRect(EFF_X + 1, EFF_Y + 1, EFF_W - 2, EFF_H - 2, COLOR_CARD_BG);
  tft.drawFastHLine(EFF_X + 1, EFF_Y + 1, EFF_W - 2, COLOR_GREEN_ACCENT);

  // Line 1: MPPT Efficiency & Controller Mode
  tft.setTextSize(1);
  tft.setCursor(EFF_X + 6, EFF_Y + 5);
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.print("EFF: ");
  tft.setTextColor(COLOR_TEXT_MUTED);
  tft.print("--.-% ");
  tft.setTextColor(COLOR_TEXT_MUTED);
  tft.print("| ");
  switch (convCtrl.state) {
    case MPPT_STATE_TRACKING:
      tft.setTextColor(COLOR_GREEN_ACCENT);
      tft.print("TRACKING");
      break;
    case MPPT_STATE_CV_HOLD:
      tft.setTextColor(COLOR_GREEN_ACCENT);
      tft.print("CV_HOLD");
      break;
    case MPPT_STATE_CURRENT_LIMIT:
      tft.setTextColor(COLOR_ORANGE_YEL);
      tft.print("CURR_LIM");
      break;
    case MPPT_STATE_LOW_POWER:
      tft.setTextColor(color565(180, 180, 80));
      tft.print("LOW_PWR");
      break;
    case MPPT_STATE_STARTING:
      tft.setTextColor(COLOR_CYAN_ACCENT);
      tft.print("STARTING");
      break;
    case MPPT_STATE_FAULT:
      tft.setTextColor(COLOR_ALERT_RED);
      tft.print("FAULT");
      break;
    default:
      tft.setTextColor(COLOR_TEXT_MUTED);
      tft.print("STOPPED");
      break;
  }

  // Line 2: CV and CC Duty Commands
  tft.setCursor(EFF_X + 6, EFF_Y + 19);
  tft.setTextColor(COLOR_WHITE);
  tft.printf("CV:%4d (%4.1f%%) | CC:%4d",
             convCtrl.cvDuty, (convCtrl.cvDuty / 1023.0f) * 100.0f, convCtrl.ccDuty);

  // Line 3: Fault or Sensor Health
  tft.setCursor(EFF_X + 6, EFF_Y + 33);
  if (convCtrl.state == MPPT_STATE_FAULT) {
    tft.setTextColor(COLOR_ALERT_RED);
    tft.printf("FLT: %-18s", getFaultReasonStr(convCtrl.faultReason));
  } else {
    tft.setTextColor(COLOR_WHITE);
    tft.print("IN:");
    tft.setTextColor(inputSensorDetected ? COLOR_GREEN_ACCENT : COLOR_ALERT_RED);
    tft.print(inputSensorDetected ? "[40:OK] " : "[40:--] ");
    tft.setTextColor(COLOR_WHITE);
    tft.print("OUT:");
    tft.setTextColor(outputSensorDetected ? COLOR_GREEN_ACCENT : COLOR_ALERT_RED);
    tft.print(outputSensorDetected ? "[41:OK]" : "[41:--]");
  }

  // SOLAR SETTINGS Button (Right: X: 185 to 316, Y: 168 to 216 - Shared Geometry)
  const int BTN_X = RECT_MONITOR_SETTINGS_BTN.x;
  const int BTN_Y = RECT_MONITOR_SETTINGS_BTN.y;
  const int BTN_W = RECT_MONITOR_SETTINGS_BTN.w;
  const int BTN_H = RECT_MONITOR_SETTINGS_BTN.h;
  tft.drawRect(BTN_X, BTN_Y, BTN_W, BTN_H, COLOR_ORANGE);
  tft.drawRect(BTN_X + 1, BTN_Y + 1, BTN_W - 2, BTN_H - 2, COLOR_ORANGE);
  tft.fillRect(BTN_X + 2, BTN_Y + 2, BTN_W - 4, BTN_H - 4, color565(22, 36, 62));

  // Technical Gear / Solar Symbol (Left side of button)
  const int gx = BTN_X + 18, gy = BTN_Y + 24;
  tft.drawCircle(gx, gy, 7, COLOR_ORANGE);
  tft.drawCircle(gx, gy, 3, COLOR_ORANGE);
  tft.drawFastHLine(gx - 10, gy, 21, COLOR_ORANGE);
  tft.drawFastVLine(gx, gy - 10, 21, COLOR_ORANGE);
  tft.drawLine(gx - 7, gy - 7, gx + 7, gy + 7, COLOR_ORANGE);
  tft.drawLine(gx - 7, gy + 7, gx + 7, gy - 7, COLOR_ORANGE);

  // Button Label: SOLAR (Size 1) + SETTINGS (Size 2, Height 16px!)
  tft.setTextSize(1);
  tft.setTextColor(COLOR_ORANGE_YEL);
  tft.setCursor(BTN_X + 38, BTN_Y + 8);
  tft.print("SOLAR");

  tft.setTextSize(2);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(BTN_X + 34, BTN_Y + 22);
  tft.print("SETTINGS");

  // 5. Footer (Y: 220 to 240)
  tft.drawFastHLine(0, 220, 320, COLOR_VIVID_BLUE);
  tft.fillRect(0, 221, 320, 19, color565(8, 16, 32));

  tft.setTextSize(1);
  tft.setCursor(6, 227);
  tft.setTextColor(COLOR_TEXT_MUTED);
  tft.print("I2C(8,9) INA: ");
  if (inputSensorDetected && liveSolar.sensorAvailable) {
    tft.setTextColor(COLOR_GREEN_ACCENT);
    tft.print("IN[40:OK] ");
  } else {
    tft.setTextColor(COLOR_ALERT_RED);
    tft.print("IN[40:--] ");
  }
  tft.setTextColor(COLOR_TEXT_MUTED);
  tft.print("OUT ");
  if (outputSensorDetected && liveOutput.sensorAvailable) {
    tft.setTextColor(COLOR_GREEN_ACCENT);
    tft.print("[41:OK]");
  } else {
    tft.setTextColor(COLOR_ALERT_RED);
    tft.print("[41:--]");
  }

  tft.setTextColor(color565(90, 125, 165));
  tft.setCursor(288, 227);
  tft.print("v1.0");

  // Populate live or placeholder solar values onto the monitoring panels
  updateMonitoringSolarValues(true);
}

// =====================================================
// BATTERY MONITORING SCREEN IMPLEMENTATION
// (Matching Industrial Dashboard Theme & Gesture Nav)
// =====================================================

void drawBatteryMonitoringScreen() {
  tft.fillScreen(COLOR_BG_NAVY);

  // 1. Header Area (Y: 0 to 42)
  tft.fillRect(0, 0, 320, 42, color565(12, 22, 44));

  // POWERLAY Branding (Left, Height ~16px)
  tft.setTextSize(2);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(6, 4);
  tft.print("POWERLAY");
  tft.setCursor(7, 4);
  tft.print("POWERLAY"); // 1px bold weight

  // Manual Battery Connect/Disconnect Toggle Status Badge (Top Right: X: 222, Y: 3, W: 94, H: 18)
  const int BADGE_X = 222, BADGE_Y = 3, BADGE_W = 94, BADGE_H = 18;
  const char* statusStr = isBatteryConnected ? "BATT: ON" : "BATT: OFF";
  uint16_t statusColor = isBatteryConnected ? COLOR_GREEN_ACCENT : COLOR_ALERT_RED;
  uint16_t statusBg = isBatteryConnected ? color565(5, 36, 18) : color565(45, 12, 15);

  tft.drawRect(BADGE_X, BADGE_Y, BADGE_W, BADGE_H, statusColor);
  tft.fillRect(BADGE_X + 1, BADGE_Y + 1, BADGE_W - 2, BADGE_H - 2, statusBg);
  tft.setTextColor(statusColor);
  tft.setTextSize(1);
  int textW = tft.textWidth(statusStr);
  int xPos = BADGE_X + (BADGE_W - textW) / 2;
  int yPos = BADGE_Y + 5;
  tft.setCursor(xPos, yPos);
  tft.print(statusStr);
  tft.setCursor(xPos + 1, yPos);
  tft.print(statusStr); // 1px bold weight for clear legibility

  // BATTERY MONITORING Sub-Header (Height ~16px)
  tft.setTextSize(2);
  tft.setTextColor(COLOR_GREEN_ACCENT);
  tft.setCursor(6, 23);
  tft.print("BATTERY MONITORING");

  // Manual toggle hint below badge with clear vertical separation
  const char* hintStr = "TAP TO TOGGLE";
  tft.setTextSize(1);
  tft.setTextColor(COLOR_TEXT_MUTED);
  int hintW = tft.textWidth(hintStr);
  int hintX = BADGE_X + (BADGE_W - hintW) / 2;
  tft.setCursor(hintX, 26);
  tft.print(hintStr);

  // Thin Bright-Blue Separator Line
  tft.drawFastHLine(0, 42, 320, COLOR_VIVID_BLUE);

  // 2. Battery Pack Panel (Left: X: 4 to 157, Y: 46 to 164)
  const int PANEL1_X = 4, PANEL1_Y = 46, PANEL1_W = 153, PANEL1_H = 118;
  tft.drawRect(PANEL1_X, PANEL1_Y, PANEL1_W, PANEL1_H, COLOR_VIVID_BLUE);
  tft.fillRect(PANEL1_X + 1, PANEL1_Y + 1, PANEL1_W - 2, PANEL1_H - 2, COLOR_CARD_BG);

  // Battery Pack Header
  tft.fillRect(PANEL1_X + 1, PANEL1_Y + 1, PANEL1_W - 2, 22, color565(8, 32, 22));
  tft.drawFastHLine(PANEL1_X + 1, PANEL1_Y + 22, PANEL1_W - 2, COLOR_GREEN_ACCENT);
  tft.setTextSize(2);
  tft.setTextColor(COLOR_GREEN_ACCENT);
  tft.setCursor(PANEL1_X + 5, PANEL1_Y + 4);
  tft.print("BATTERY PACK");

  // Row 1: Voltage
  int r1_y = PANEL1_Y + 27; // 73
  tft.setTextColor(COLOR_GREEN_ACCENT);
  tft.setCursor(PANEL1_X + 6, r1_y);
  tft.print("VOLT");
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL1_X + 60, r1_y);
  tft.print("--.--");
  tft.setTextColor(COLOR_GREEN_ACCENT);
  tft.setCursor(PANEL1_X + 124, r1_y);
  tft.print("V");

  // Row Divider 1
  tft.drawFastHLine(PANEL1_X + 4, PANEL1_Y + 57, PANEL1_W - 8, color565(20, 40, 75));

  // Row 2: Current
  int r2_y = PANEL1_Y + 62; // 108
  tft.setTextColor(COLOR_GREEN_ACCENT);
  tft.setCursor(PANEL1_X + 6, r2_y);
  tft.print("CURR");
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL1_X + 60, r2_y);
  tft.print("--.--");
  tft.setTextColor(COLOR_GREEN_ACCENT);
  tft.setCursor(PANEL1_X + 124, r2_y);
  tft.print("A");

  // Row Divider 2
  tft.drawFastHLine(PANEL1_X + 4, PANEL1_Y + 92, PANEL1_W - 8, color565(20, 40, 75));

  // Row 3: Power
  int r3_y = PANEL1_Y + 97; // 143
  tft.setTextColor(COLOR_GREEN_ACCENT);
  tft.setCursor(PANEL1_X + 6, r3_y);
  tft.print("POWR");
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL1_X + 60, r3_y);
  tft.print("--.--");
  tft.setTextColor(COLOR_GREEN_ACCENT);
  tft.setCursor(PANEL1_X + 124, r3_y);
  tft.print("W");

  // 3. Dynamic Individual Cell Voltages Panel (Right: X: 163 to 316, Y: 46 to 164)
  const int PANEL2_X = 163, PANEL2_Y = 46, PANEL2_W = 153, PANEL2_H = 118;
  tft.drawRect(PANEL2_X, PANEL2_Y, PANEL2_W, PANEL2_H, COLOR_VIVID_BLUE);
  tft.fillRect(PANEL2_X + 1, PANEL2_Y + 1, PANEL2_W - 2, PANEL2_H - 2, COLOR_CARD_BG);

  // Dynamic Cells Header (e.g. 1S CELLS, 2S CELLS, 3S CELLS, 4S CELLS)
  tft.fillRect(PANEL2_X + 1, PANEL2_Y + 1, PANEL2_W - 2, 22, color565(10, 28, 48));
  tft.drawFastHLine(PANEL2_X + 1, PANEL2_Y + 22, PANEL2_W - 2, COLOR_CYAN_ACCENT);
  tft.setTextSize(2);
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(PANEL2_X + 11, PANEL2_Y + 4);
  tft.printf("%dS CELLS", activeSettings.batt_cells);

  // 4 Cell Rows (Y = 71, 94, 117, 140)
  for (int i = 0; i < 4; i++) {
    int cell_y = 71 + i * 23;
    if (i < 3) {
      tft.drawFastHLine(PANEL2_X + 4, cell_y + 22, PANEL2_W - 8, color565(20, 40, 75));
    }
    tft.setTextSize(1);
    tft.setTextColor(COLOR_CYAN_ACCENT);
    tft.setCursor(PANEL2_X + 6, cell_y + 5);
    tft.printf("CELL %d", i + 1);

    tft.setTextSize(2);
    if (i < activeSettings.batt_cells) {
      tft.setTextColor(COLOR_WHITE);
      tft.setCursor(PANEL2_X + 54, cell_y + 1);
      tft.print("--.--");
      tft.setTextColor(COLOR_CYAN_ACCENT);
      tft.setCursor(PANEL2_X + 122, cell_y + 1);
      tft.print("V");
    } else {
      tft.setTextColor(COLOR_TEXT_MUTED);
      tft.setCursor(PANEL2_X + 54, cell_y + 1);
      tft.print(" N/A ");
    }
  }

  // 4. Bottom Region (Y: 168 to 216)
  // State of Charge (SOC %) Panel (Left: X: 4 to 178, Y: 168 to 216)
  const int SOC_X = 4, SOC_Y = 168, SOC_W = 175, SOC_H = 48;
  tft.drawRect(SOC_X, SOC_Y, SOC_W, SOC_H, COLOR_VIVID_BLUE);
  tft.fillRect(SOC_X + 1, SOC_Y + 1, SOC_W - 2, SOC_H - 2, COLOR_CARD_BG);
  tft.drawFastHLine(SOC_X + 1, SOC_Y + 1, SOC_W - 2, COLOR_GREEN_ACCENT);

  // Label: STATE OF CHARGE (SOC)
  tft.setTextSize(1);
  tft.setTextColor(COLOR_GREEN_ACCENT);
  tft.setCursor(SOC_X + 8, SOC_Y + 6);
  tft.print("STATE OF CHARGE (SOC)");
  tft.setCursor(SOC_X + 9, SOC_Y + 6);
  tft.print("STATE OF CHARGE (SOC)"); // Bold weight

  // Value: -- %
  tft.setTextSize(2);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(SOC_X + 8, SOC_Y + 22);
  tft.print("-- %");

  // Status Note
  tft.setTextSize(1);
  tft.setTextColor(COLOR_TEXT_MUTED);
  tft.setCursor(SOC_X + 78, SOC_Y + 26);
  tft.print("[UNCONFIGURED]");

  // 1. Navigation Button: Return to Solar Output (Right: X: 185 to 247, Y: 168 to 216)
  const int BTN1_X = RECT_BATT_BACK_BTN.x;
  const int BTN1_Y = RECT_BATT_BACK_BTN.y;
  const int BTN1_W = RECT_BATT_BACK_BTN.w;
  const int BTN1_H = RECT_BATT_BACK_BTN.h;
  tft.drawRect(BTN1_X, BTN1_Y, BTN1_W, BTN1_H, COLOR_CYAN_ACCENT);
  tft.drawRect(BTN1_X + 1, BTN1_Y + 1, BTN1_W - 2, BTN1_H - 2, COLOR_CYAN_ACCENT);
  tft.fillRect(BTN1_X + 2, BTN1_Y + 2, BTN1_W - 4, BTN1_H - 4, color565(14, 28, 52));

  tft.setTextSize(1);
  tft.setTextColor(COLOR_TEXT_MUTED);
  tft.setCursor(BTN1_X + (BTN1_W - 42) / 2, BTN1_Y + 12);
  tft.print("SWIPE >");

  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(BTN1_X + (BTN1_W - 42) / 2, BTN1_Y + 26);
  tft.print("< SOLAR");

  // 2. Battery Settings Button (Far Right: X: 252 to 316, Y: 168 to 216)
  const int BTN2_X = RECT_BATT_SETTINGS_BTN.x;
  const int BTN2_Y = RECT_BATT_SETTINGS_BTN.y;
  const int BTN2_W = RECT_BATT_SETTINGS_BTN.w;
  const int BTN2_H = RECT_BATT_SETTINGS_BTN.h;
  tft.drawRect(BTN2_X, BTN2_Y, BTN2_W, BTN2_H, COLOR_ORANGE_YEL);
  tft.drawRect(BTN2_X + 1, BTN2_Y + 1, BTN2_W - 2, BTN2_H - 2, COLOR_ORANGE_YEL);
  tft.fillRect(BTN2_X + 2, BTN2_Y + 2, BTN2_W - 4, BTN2_H - 4, color565(28, 20, 10));

  tft.setTextSize(1);
  tft.setTextColor(COLOR_ORANGE_YEL);
  tft.setCursor(BTN2_X + (BTN2_W - 24) / 2, BTN2_Y + 12);
  tft.print("BATT");
  tft.setCursor(BTN2_X + (BTN2_W - 48) / 2, BTN2_Y + 26);
  tft.print("SETTINGS");

  // 5. Footer (Y: 220 to 240)
  tft.drawFastHLine(0, 220, 320, COLOR_VIVID_BLUE);
  tft.fillRect(0, 221, 320, 19, color565(8, 16, 32));

  tft.setTextSize(1);
  tft.setCursor(6, 227);
  tft.setTextColor(COLOR_TEXT_MUTED);
  tft.printf("Battery: ADC %dS Active | < AC | Solar >", activeSettings.batt_cells);

  tft.setTextColor(color565(90, 125, 165));
  tft.setCursor(288, 227);
  tft.print("v1.0");

  // Compute and populate initial telemetry values onto battery panels
  updateBatteryMeasurements();
  updateMonitoringBatteryValues(true);
}

// =====================================================
// AC MONITORING SCREEN IMPLEMENTATION
// (High-Legibility Industrial Dashboard & Gesture Nav)
// =====================================================

void updateMonitoringACValues(bool forceRedraw) {
  if (currentScreen != SCREEN_AC) return;

  static float lastV = -999.0f;
  static float lastI = -999.0f;
  static float lastP = -999.0f;
  static float lastF = -999.0f;
  static float lastPF = -999.0f;
  static float lastE = -999.0f;
  static bool lastAvail = false;

  if (forceRedraw) {
    lastV = -999.0f;
    lastI = -999.0f;
    lastP = -999.0f;
    lastF = -999.0f;
    lastPF = -999.0f;
    lastE = -999.0f;
    lastAvail = !liveAC.sensorAvailable;
  }

  bool changed = forceRedraw ||
                 (lastAvail != liveAC.sensorAvailable) ||
                 (fabs(liveAC.acVoltageV - lastV) >= 0.1f) ||
                 (fabs(liveAC.acCurrentA - lastI) >= 0.01f) ||
                 (fabs(liveAC.acPowerW - lastP) >= 0.5f) ||
                 (fabs(liveAC.frequencyHz - lastF) >= 0.1f) ||
                 (fabs(liveAC.powerFactor - lastPF) >= 0.01f) ||
                 (fabs(liveAC.energyKWh - lastE) >= 0.01f);

  if (!changed) return;

  lastV = liveAC.acVoltageV;
  lastI = liveAC.acCurrentA;
  lastP = liveAC.acPowerW;
  lastF = liveAC.frequencyHz;
  lastPF = liveAC.powerFactor;
  lastE = liveAC.energyKWh;
  lastAvail = liveAC.sensorAvailable;

  const int PANEL1_X = 4, PANEL1_Y = 46;
  const int PANEL2_X = 163, PANEL2_Y = 46;
  const int r1_y = PANEL1_Y + 27; // 73
  const int r2_y = PANEL1_Y + 62; // 108
  const int r3_y = PANEL1_Y + 97; // 143

  char vStr[8], iStr[8], pStr[8];
  char fStr[8], pfStr[8], eStr[8];

  if (liveAC.sensorAvailable) {
    snprintf(vStr, sizeof(vStr), "%5.1f", liveAC.acVoltageV);
    snprintf(iStr, sizeof(iStr), "%5.2f", liveAC.acCurrentA);
    if (liveAC.acPowerW >= 1000.0f) {
      snprintf(pStr, sizeof(pStr), "%5.0f", liveAC.acPowerW);
    } else {
      snprintf(pStr, sizeof(pStr), "%5.1f", liveAC.acPowerW);
    }
    snprintf(fStr, sizeof(fStr), "%4.1f", liveAC.frequencyHz);
    snprintf(pfStr, sizeof(pfStr), "%4.2f", liveAC.powerFactor);
    snprintf(eStr, sizeof(eStr), "%5.2f", liveAC.energyKWh);
  } else {
    strcpy(vStr, "--.--");
    strcpy(iStr, "--.--");
    strcpy(pStr, "--.--");
    strcpy(fStr, "--.-");
    strcpy(pfStr, "-.--");
    strcpy(eStr, "--.-");
  }

  tft.setTextSize(2);

  // Panel 1: AC OUTPUT values (Clear & Redraw in White)
  tft.fillRect(PANEL1_X + 54, r1_y - 1, 68, 18, COLOR_CARD_BG);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL1_X + 56, r1_y);
  tft.print(vStr);

  tft.fillRect(PANEL1_X + 54, r2_y - 1, 68, 18, COLOR_CARD_BG);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL1_X + 56, r2_y);
  tft.print(iStr);

  tft.fillRect(PANEL1_X + 54, r3_y - 1, 68, 18, COLOR_CARD_BG);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL1_X + 56, r3_y);
  tft.print(pStr);

  // Panel 2: GRID / LOAD values (Clear & Redraw in White)
  tft.fillRect(PANEL2_X + 48, r1_y - 1, 66, 18, COLOR_CARD_BG);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL2_X + 50, r1_y);
  tft.print(fStr);

  tft.fillRect(PANEL2_X + 48, r2_y - 1, 66, 18, COLOR_CARD_BG);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL2_X + 50, r2_y);
  tft.print(pfStr);

  tft.fillRect(PANEL2_X + 48, r3_y - 1, 64, 18, COLOR_CARD_BG);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL2_X + 50, r3_y);
  tft.print(eStr);

  // Header Status Badge Redraw
  const int BADGE_X = 222, BADGE_Y = 3, BADGE_W = 94, BADGE_H = 18;
  const char* statusStr = liveAC.sensorAvailable ? "ACTIVE" : "OFFLINE";
  uint16_t statusColor = liveAC.sensorAvailable ? COLOR_GREEN_ACCENT : COLOR_ALERT_RED;
  uint16_t statusBg = liveAC.sensorAvailable ? color565(5, 36, 18) : color565(36, 10, 10);

  tft.drawRect(BADGE_X, BADGE_Y, BADGE_W, BADGE_H, statusColor);
  tft.fillRect(BADGE_X + 1, BADGE_Y + 1, BADGE_W - 2, BADGE_H - 2, statusBg);
  tft.setTextColor(statusColor);
  tft.setTextSize(2);
  int badgeOffset = (BADGE_W - (strlen(statusStr) * 12)) / 2;
  if (badgeOffset < 4) badgeOffset = 4;
  tft.setCursor(BADGE_X + badgeOffset, BADGE_Y + 2);
  tft.print(statusStr);

  // Inverter Status Sub-Panel
  const int STATUS_X = 4, STATUS_Y = 168;
  tft.fillRect(STATUS_X + 8, STATUS_Y + 21, 160, 20, COLOR_CARD_BG);
  tft.setTextSize(2);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(STATUS_X + 8, STATUS_Y + 22);
  if (liveAC.sensorAvailable) {
    tft.print("ONLINE");
    tft.setTextSize(1);
    tft.setTextColor(COLOR_GREEN_ACCENT);
    tft.setCursor(STATUS_X + 88, STATUS_Y + 26);
    tft.print("[PZEM V3.0]");
  } else {
    tft.print("STANDBY");
    tft.setTextSize(1);
    tft.setTextColor(COLOR_ALERT_RED);
    tft.setCursor(STATUS_X + 96, STATUS_Y + 26);
    tft.print("[NO SENSOR]");
  }

  // Footer Redraw
  tft.fillRect(6, 222, 280, 16, color565(8, 16, 32));
  tft.setTextSize(1);
  tft.setCursor(6, 227);
  if (liveAC.sensorAvailable) {
    tft.setTextColor(COLOR_GREEN_ACCENT);
    tft.print("AC: PZEM-004T Active | < Load | Batt >");
  } else {
    tft.setTextColor(COLOR_ALERT_RED);
    tft.print("AC: Sensor Disconnected | < Load | Batt >");
  }
}

void drawACMonitoringScreen() {
  tft.fillScreen(COLOR_BG_NAVY);

  // 1. Header Area (Y: 0 to 42)
  tft.fillRect(0, 0, 320, 42, color565(12, 22, 44));

  // POWERLAY Branding (Left, Height ~16px)
  tft.setTextSize(2);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(6, 4);
  tft.print("POWERLAY");
  tft.setCursor(7, 4);
  tft.print("POWERLAY"); // 1px bold weight

  // Status Indicator Badge (Top Right, Height ~18px)
  const int BADGE_X = 222, BADGE_Y = 3, BADGE_W = 94, BADGE_H = 18;
  const char* statusStr = "STANDBY";
  uint16_t statusColor = COLOR_CYAN_ACCENT;
  uint16_t statusBg = color565(5, 28, 48);

  tft.drawRect(BADGE_X, BADGE_Y, BADGE_W, BADGE_H, statusColor);
  tft.fillRect(BADGE_X + 1, BADGE_Y + 1, BADGE_W - 2, BADGE_H - 2, statusBg);
  tft.setTextColor(statusColor);
  tft.setTextSize(2);
  int badgeTextOffset = (BADGE_W - (strlen(statusStr) * 12)) / 2;
  if (badgeTextOffset < 4) badgeTextOffset = 4;
  tft.setCursor(BADGE_X + badgeTextOffset, BADGE_Y + 2);
  tft.print(statusStr);

  // AC MONITORING Sub-Header (Height ~16px)
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(6, 23);
  tft.print("AC MONITORING");

  // Swipe navigation hint below badge
  tft.setTextSize(1);
  tft.setTextColor(COLOR_TEXT_MUTED);
  tft.setCursor(212, 26);
  tft.print("[< LOAD | BATT >]");

  // Thin Bright-Blue Separator Line
  tft.drawFastHLine(0, 42, 320, COLOR_VIVID_BLUE);

  // 2. AC Output Panel (Left: X: 4 to 157, Y: 46 to 164)
  const int PANEL1_X = 4, PANEL1_Y = 46, PANEL1_W = 153, PANEL1_H = 118;
  tft.drawRect(PANEL1_X, PANEL1_Y, PANEL1_W, PANEL1_H, COLOR_VIVID_BLUE);
  tft.fillRect(PANEL1_X + 1, PANEL1_Y + 1, PANEL1_W - 2, PANEL1_H - 2, COLOR_CARD_BG);

  // AC Output Header
  tft.fillRect(PANEL1_X + 1, PANEL1_Y + 1, PANEL1_W - 2, 22, color565(10, 28, 48));
  tft.drawFastHLine(PANEL1_X + 1, PANEL1_Y + 22, PANEL1_W - 2, COLOR_CYAN_ACCENT);
  tft.setTextSize(2);
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(PANEL1_X + 14, PANEL1_Y + 4);
  tft.print("AC OUTPUT");

  // Row 1: Voltage
  int r1_y = PANEL1_Y + 27; // 73
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(PANEL1_X + 6, r1_y);
  tft.print("VOLT");
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL1_X + 60, r1_y);
  tft.print("--.--");
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(PANEL1_X + 124, r1_y);
  tft.print("V");

  // Row Divider 1
  tft.drawFastHLine(PANEL1_X + 4, PANEL1_Y + 57, PANEL1_W - 8, color565(20, 40, 75));

  // Row 2: Current
  int r2_y = PANEL1_Y + 62; // 108
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(PANEL1_X + 6, r2_y);
  tft.print("CURR");
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL1_X + 60, r2_y);
  tft.print("--.--");
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(PANEL1_X + 124, r2_y);
  tft.print("A");

  // Row Divider 2
  tft.drawFastHLine(PANEL1_X + 4, PANEL1_Y + 92, PANEL1_W - 8, color565(20, 40, 75));

  // Row 3: Power
  int r3_y = PANEL1_Y + 97; // 143
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(PANEL1_X + 6, r3_y);
  tft.print("POWR");
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL1_X + 60, r3_y);
  tft.print("--.--");
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(PANEL1_X + 124, r3_y);
  tft.print("W");

  // 3. Grid / Load Panel (Right: X: 163 to 316, Y: 46 to 164)
  const int PANEL2_X = 163, PANEL2_Y = 46, PANEL2_W = 153, PANEL2_H = 118;
  tft.drawRect(PANEL2_X, PANEL2_Y, PANEL2_W, PANEL2_H, COLOR_VIVID_BLUE);
  tft.fillRect(PANEL2_X + 1, PANEL2_Y + 1, PANEL2_W - 2, PANEL2_H - 2, COLOR_CARD_BG);

  // Grid / Load Header
  tft.fillRect(PANEL2_X + 1, PANEL2_Y + 1, PANEL2_W - 2, 22, color565(36, 24, 10));
  tft.drawFastHLine(PANEL2_X + 1, PANEL2_Y + 22, PANEL2_W - 2, COLOR_ORANGE_YEL);
  tft.setTextSize(2);
  tft.setTextColor(COLOR_ORANGE_YEL);
  tft.setCursor(PANEL2_X + 11, PANEL2_Y + 4);
  tft.print("GRID / LOAD");

  // Row 1: Frequency
  tft.setTextSize(1);
  tft.setTextColor(COLOR_ORANGE_YEL);
  tft.setCursor(PANEL2_X + 6, r1_y + 4);
  tft.print("FREQ");
  tft.setTextSize(2);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL2_X + 54, r1_y);
  tft.print("--.-");
  tft.setTextColor(COLOR_ORANGE_YEL);
  tft.setCursor(PANEL2_X + 116, r1_y);
  tft.print("Hz");

  // Row Divider 1
  tft.drawFastHLine(PANEL2_X + 4, PANEL2_Y + 57, PANEL2_W - 8, color565(20, 40, 75));

  // Row 2: Power Factor
  tft.setTextSize(1);
  tft.setTextColor(COLOR_ORANGE_YEL);
  tft.setCursor(PANEL2_X + 6, r2_y + 4);
  tft.print("PF");
  tft.setTextSize(2);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL2_X + 54, r2_y);
  tft.print("-.--");

  // Row Divider 2
  tft.drawFastHLine(PANEL2_X + 4, PANEL2_Y + 92, PANEL2_W - 8, color565(20, 40, 75));

  // Row 3: Energy
  tft.setTextSize(1);
  tft.setTextColor(COLOR_ORANGE_YEL);
  tft.setCursor(PANEL2_X + 6, r3_y + 4);
  tft.print("ENRG");
  tft.setTextSize(2);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL2_X + 54, r3_y);
  tft.print("--.-");
  tft.setTextSize(1);
  tft.setTextColor(COLOR_ORANGE_YEL);
  tft.setCursor(PANEL2_X + 114, r3_y + 4);
  tft.print("kWh");

  // 4. Bottom Region (Y: 168 to 216)
  // Inverter Status Panel (Left: X: 4 to 178, Y: 168 to 216)
  const int STATUS_X = 4, STATUS_Y = 168, STATUS_W = 175, STATUS_H = 48;
  tft.drawRect(STATUS_X, STATUS_Y, STATUS_W, STATUS_H, COLOR_VIVID_BLUE);
  tft.fillRect(STATUS_X + 1, STATUS_Y + 1, STATUS_W - 2, STATUS_H - 2, COLOR_CARD_BG);
  tft.drawFastHLine(STATUS_X + 1, STATUS_Y + 1, STATUS_W - 2, COLOR_CYAN_ACCENT);

  // Label: INVERTER STATUS
  tft.setTextSize(1);
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(STATUS_X + 8, STATUS_Y + 6);
  tft.print("INVERTER STATUS");
  tft.setCursor(STATUS_X + 9, STATUS_Y + 6);
  tft.print("INVERTER STATUS"); // Bold weight

  // Value: STANDBY
  tft.setTextSize(2);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(STATUS_X + 8, STATUS_Y + 22);
  tft.print("STANDBY");

  // Status Note
  tft.setTextSize(1);
  tft.setTextColor(COLOR_TEXT_MUTED);
  tft.setCursor(STATUS_X + 96, STATUS_Y + 26);
  tft.print("[UNCONFIG]");

  // Navigation Button: Return to Battery Monitoring (Right: X: 185 to 316, Y: 168 to 216)
  const int BTN_X = RECT_AC_BACK_BTN.x;
  const int BTN_Y = RECT_AC_BACK_BTN.y;
  const int BTN_W = RECT_AC_BACK_BTN.w;
  const int BTN_H = RECT_AC_BACK_BTN.h;
  tft.drawRect(BTN_X, BTN_Y, BTN_W, BTN_H, COLOR_CYAN_ACCENT);
  tft.drawRect(BTN_X + 1, BTN_Y + 1, BTN_W - 2, BTN_H - 2, COLOR_CYAN_ACCENT);
  tft.fillRect(BTN_X + 2, BTN_Y + 2, BTN_W - 4, BTN_H - 4, color565(14, 28, 52));

  // Navigation Arrow Icon '<'
  const int ax = BTN_X + 18, ay = BTN_Y + 24;
  tft.fillTriangle(ax - 6, ay, ax + 6, ay - 8, ax + 6, ay + 8, COLOR_CYAN_ACCENT);

  // Button Label: SWIPE > OR TAP (Size 1) + < BATT (Size 2)
  tft.setTextSize(1);
  tft.setTextColor(COLOR_TEXT_MUTED);
  tft.setCursor(BTN_X + 34, BTN_Y + 8);
  tft.print("SWIPE > OR TAP");

  tft.setTextSize(2);
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(BTN_X + 34, BTN_Y + 22);
  tft.print("< BATT");

  // 5. Footer (Y: 220 to 240)
  tft.drawFastHLine(0, 220, 320, COLOR_VIVID_BLUE);
  tft.fillRect(0, 221, 320, 19, color565(8, 16, 32));

  tft.setTextSize(1);
  tft.setCursor(6, 227);
  tft.setTextColor(COLOR_TEXT_MUTED);
  tft.print("AC: PZEM-004T Active | < Load | Batt >");

  tft.setTextColor(color565(90, 125, 165));
  tft.setCursor(288, 227);
  tft.print("v1.0");

  // Populate initial values onto AC panels
  updateMonitoringACValues(true);
}

// =====================================================
// LOAD MANAGEMENT SCREEN IMPLEMENTATION
// (Priority Relays, Telemetry Gating & Gesture Nav)
// =====================================================

void updateLoadManagementValues(bool forceRedraw) {
  if (currentScreen != SCREEN_LOAD) return;

  static float lastSolarP = -999.0f;
  static bool lastSolarAvail = false;
  static float lastACP = -999.0f;
  static bool lastACAvail = false;

  if (forceRedraw) {
    lastSolarP = -999.0f;
    lastSolarAvail = !liveSolar.sensorAvailable;
    lastACP = -999.0f;
    lastACAvail = !liveAC.sensorAvailable;
  }

  bool changed = forceRedraw ||
                 (lastSolarAvail != liveSolar.sensorAvailable) ||
                 (fabs(liveSolar.solarPowerW - lastSolarP) >= 0.5f) ||
                 (lastACAvail != liveAC.sensorAvailable) ||
                 (fabs(liveAC.acPowerW - lastACP) >= 0.5f);

  if (!changed) return;

  lastSolarP = liveSolar.solarPowerW;
  lastSolarAvail = liveSolar.sensorAvailable;
  lastACP = liveAC.acPowerW;
  lastACAvail = liveAC.sensorAvailable;

  const int TELEM_X = RECT_LOAD_PANEL_TELEMETRY.x;
  const int TELEM_Y = RECT_LOAD_PANEL_TELEMETRY.y;

  // Clear numeric text regions in the Telemetry card
  tft.fillRect(TELEM_X + 52, TELEM_Y + 6, 118, 12, COLOR_CARD_BG);
  tft.fillRect(TELEM_X + 52, TELEM_Y + 19, 118, 12, COLOR_CARD_BG);

  tft.setTextSize(1);

  // Line 1: Solar Power (Display N/A if sensor offline/invalid)
  tft.setCursor(TELEM_X + 54, TELEM_Y + 7);
  if (liveSolar.sensorAvailable) {
    tft.setTextColor(COLOR_WHITE);
    tft.printf("%.1f W", liveSolar.solarPowerW);
  } else {
    tft.setTextColor(COLOR_ALERT_RED);
    tft.print("N/A");
  }

  // Line 2: AC Load Power (Display N/A if PZEM offline/invalid)
  tft.setCursor(TELEM_X + 54, TELEM_Y + 20);
  if (liveAC.sensorAvailable) {
    tft.setTextColor(COLOR_WHITE);
    tft.printf("%.1f W", liveAC.acPowerW);
  } else {
    tft.setTextColor(COLOR_ALERT_RED);
    tft.print("N/A");
  }
}

void drawLoadManagementScreen() {
  tft.fillScreen(COLOR_BG_NAVY);

  // 1. Header Area (Y: 0 to 42)
  tft.fillRect(0, 0, 320, 42, color565(12, 22, 44));

  // POWERLAY Branding (Left, Height ~16px)
  tft.setTextSize(2);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(6, 4);
  tft.print("POWERLAY");
  tft.setCursor(7, 4);
  tft.print("POWERLAY"); // 1px bold weight

  // Status Indicator Badge (Top Right, Height ~18px)
  const int BADGE_X = 222, BADGE_Y = 3, BADGE_W = 94, BADGE_H = 18;
  const char* statusStr = "STANDBY";
  uint16_t statusColor = COLOR_CYAN_ACCENT;
  uint16_t statusBg = color565(5, 28, 48);

  tft.drawRect(BADGE_X, BADGE_Y, BADGE_W, BADGE_H, statusColor);
  tft.fillRect(BADGE_X + 1, BADGE_Y + 1, BADGE_W - 2, BADGE_H - 2, statusBg);
  tft.setTextColor(statusColor);
  tft.setTextSize(2);
  int badgeTextOffset = (BADGE_W - (strlen(statusStr) * 12)) / 2;
  if (badgeTextOffset < 4) badgeTextOffset = 4;
  tft.setCursor(BADGE_X + badgeTextOffset, BADGE_Y + 2);
  tft.print(statusStr);

  // LOAD MANAGEMENT Sub-Header (Height ~16px)
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(6, 23);
  tft.print("LOAD MANAGEMENT");

  // Swipe navigation hint below badge
  tft.setTextSize(1);
  tft.setTextColor(COLOR_TEXT_MUTED);
  tft.setCursor(224, 26);
  tft.print("[SWIPE > AC]");

  // Thin Bright-Blue Separator Line
  tft.drawFastHLine(0, 42, 320, COLOR_VIVID_BLUE);

  // 2. Main Panel: 3 Priority Relay Channels (X: 4 to 316, Y: 46 to 164, H=118)
  const int PANEL_X = RECT_LOAD_PANEL_RELAYS.x;
  const int PANEL_Y = RECT_LOAD_PANEL_RELAYS.y;
  const int PANEL_W = RECT_LOAD_PANEL_RELAYS.w;
  const int PANEL_H = RECT_LOAD_PANEL_RELAYS.h;

  tft.drawRect(PANEL_X, PANEL_Y, PANEL_W, PANEL_H, COLOR_VIVID_BLUE);
  tft.fillRect(PANEL_X + 1, PANEL_Y + 1, PANEL_W - 2, PANEL_H - 2, COLOR_CARD_BG);

  // Panel Header Bar
  tft.fillRect(PANEL_X + 1, PANEL_Y + 1, PANEL_W - 2, 22, color565(12, 26, 48));
  tft.drawFastHLine(PANEL_X + 1, PANEL_Y + 22, PANEL_W - 2, COLOR_CYAN_ACCENT);
  tft.setTextSize(2);
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(PANEL_X + 10, PANEL_Y + 4);
  tft.print("PRIORITY LOAD CHANNELS");

  const int PILL_W = 56, PILL_H = 20;
  const int PILL_X = PANEL_X + PANEL_W - PILL_W - 10;

  // Row 1: RELAY 1 - LOW PRIORITY
  const int r1_y = PANEL_Y + 25; // 71
  tft.setTextSize(1);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL_X + 10, r1_y + 7);
  tft.print("RELAY 1 -- LOW PRIORITY");
  tft.setCursor(PANEL_X + 11, r1_y + 7);
  tft.print("RELAY 1 -- LOW PRIORITY"); // Bold weight

  // Status Badge 1: OFF placeholder
  tft.drawRect(PILL_X, r1_y + 3, PILL_W, PILL_H, color565(50, 60, 80));
  tft.fillRect(PILL_X + 1, r1_y + 4, PILL_W - 2, PILL_H - 2, color565(20, 24, 34));
  tft.fillCircle(PILL_X + 12, r1_y + 13, 3, COLOR_ALERT_RED);
  tft.setTextColor(COLOR_TEXT_MUTED);
  tft.setCursor(PILL_X + 22, r1_y + 9);
  tft.print("OFF");

  // Divider Line 1
  tft.drawFastHLine(PANEL_X + 8, PANEL_Y + 56, PANEL_W - 16, color565(20, 40, 75));

  // Row 2: RELAY 2 - MEDIUM PRIORITY
  const int r2_y = PANEL_Y + 57; // 103
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL_X + 10, r2_y + 7);
  tft.print("RELAY 2 -- MEDIUM PRIORITY");
  tft.setCursor(PANEL_X + 11, r2_y + 7);
  tft.print("RELAY 2 -- MEDIUM PRIORITY"); // Bold weight

  // Status Badge 2: OFF placeholder
  tft.drawRect(PILL_X, r2_y + 3, PILL_W, PILL_H, color565(50, 60, 80));
  tft.fillRect(PILL_X + 1, r2_y + 4, PILL_W - 2, PILL_H - 2, color565(20, 24, 34));
  tft.fillCircle(PILL_X + 12, r2_y + 13, 3, COLOR_ALERT_RED);
  tft.setTextColor(COLOR_TEXT_MUTED);
  tft.setCursor(PILL_X + 22, r2_y + 9);
  tft.print("OFF");

  // Divider Line 2
  tft.drawFastHLine(PANEL_X + 8, PANEL_Y + 88, PANEL_W - 16, color565(20, 40, 75));

  // Row 3: RELAY 3 - HIGH PRIORITY
  const int r3_y = PANEL_Y + 89; // 135
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(PANEL_X + 10, r3_y + 7);
  tft.print("RELAY 3 -- HIGH PRIORITY");
  tft.setCursor(PANEL_X + 11, r3_y + 7);
  tft.print("RELAY 3 -- HIGH PRIORITY"); // Bold weight

  // Status Badge 3: OFF placeholder
  tft.drawRect(PILL_X, r3_y + 3, PILL_W, PILL_H, color565(50, 60, 80));
  tft.fillRect(PILL_X + 1, r3_y + 4, PILL_W - 2, PILL_H - 2, color565(20, 24, 34));
  tft.fillCircle(PILL_X + 12, r3_y + 13, 3, COLOR_ALERT_RED);
  tft.setTextColor(COLOR_TEXT_MUTED);
  tft.setCursor(PILL_X + 22, r3_y + 9);
  tft.print("OFF");

  // 3. Bottom Region (Y: 168 to 216)
  // Left: System Telemetry Card (Solar Power, Battery SOC, Load Status)
  const int TELEM_X = RECT_LOAD_PANEL_TELEMETRY.x;
  const int TELEM_Y = RECT_LOAD_PANEL_TELEMETRY.y;
  const int TELEM_W = RECT_LOAD_PANEL_TELEMETRY.w;
  const int TELEM_H = RECT_LOAD_PANEL_TELEMETRY.h;

  tft.drawRect(TELEM_X, TELEM_Y, TELEM_W, TELEM_H, COLOR_VIVID_BLUE);
  tft.fillRect(TELEM_X + 1, TELEM_Y + 1, TELEM_W - 2, TELEM_H - 2, COLOR_CARD_BG);
  tft.drawFastHLine(TELEM_X + 1, TELEM_Y + 1, TELEM_W - 2, COLOR_ORANGE_YEL);

  // Line 1: Solar Power label
  tft.setTextSize(1);
  tft.setTextColor(COLOR_ORANGE_YEL);
  tft.setCursor(TELEM_X + 8, TELEM_Y + 7);
  tft.print("SOLAR:");

  // Line 2: Load Power label
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(TELEM_X + 8, TELEM_Y + 20);
  tft.print("LOAD:");

  // Line 3: Battery SOC label
  tft.setTextColor(COLOR_GREEN_ACCENT);
  tft.setCursor(TELEM_X + 8, TELEM_Y + 33);
  tft.print("SOC:");
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(TELEM_X + 54, TELEM_Y + 33);
  tft.print("--%");
  tft.setTextColor(COLOR_TEXT_MUTED);
  tft.setCursor(TELEM_X + 80, TELEM_Y + 33);
  tft.print("[EST]");

  // Right: Navigation Return Button < AC
  const int BTN_X = RECT_LOAD_BACK_BTN.x;
  const int BTN_Y = RECT_LOAD_BACK_BTN.y;
  const int BTN_W = RECT_LOAD_BACK_BTN.w;
  const int BTN_H = RECT_LOAD_BACK_BTN.h;
  tft.drawRect(BTN_X, BTN_Y, BTN_W, BTN_H, COLOR_CYAN_ACCENT);
  tft.drawRect(BTN_X + 1, BTN_Y + 1, BTN_W - 2, BTN_H - 2, COLOR_CYAN_ACCENT);
  tft.fillRect(BTN_X + 2, BTN_Y + 2, BTN_W - 4, BTN_H - 4, color565(14, 28, 52));

  // Navigation Arrow Icon '<'
  const int ax = BTN_X + 18, ay = BTN_Y + 24;
  tft.fillTriangle(ax - 6, ay, ax + 6, ay - 8, ax + 6, ay + 8, COLOR_CYAN_ACCENT);

  // Button Label: SWIPE > OR TAP + < AC
  tft.setTextSize(1);
  tft.setTextColor(COLOR_TEXT_MUTED);
  tft.setCursor(BTN_X + 34, BTN_Y + 8);
  tft.print("SWIPE > OR TAP");

  tft.setTextSize(2);
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(BTN_X + 34, BTN_Y + 22);
  tft.print("< AC");

  // 4. Footer (Y: 220 to 240)
  tft.drawFastHLine(0, 220, 320, COLOR_VIVID_BLUE);
  tft.fillRect(0, 221, 320, 19, color565(8, 16, 32));

  tft.setTextSize(1);
  tft.setCursor(6, 227);
  tft.setTextColor(COLOR_TEXT_MUTED);
  tft.print("Load: 3-Stage Priority | Swipe > for AC");

  tft.setTextColor(color565(90, 125, 165));
  tft.setCursor(288, 227);
  tft.print("v1.0");

  // Populate initial telemetry values onto Load Management panels
  updateLoadManagementValues(true);
}

// =====================================================
// PHASE 2: SOLAR SETTINGS SCREEN IMPLEMENTATION
// (Matching Industrial Dashboard Theme & Navigation)
// =====================================================


void drawAdjustButtons(int y, bool isToggle = false, const char* toggleLabel = "") {
  if (isToggle) {
    // Single rectangular toggle button
    tft.drawRect(240, y + 2, 68, 24, COLOR_CYAN_ACCENT);
    tft.fillRect(241, y + 3, 66, 22, color565(15, 45, 80));
    tft.setTextColor(COLOR_WHITE);
    tft.setTextSize(1);
    int w = tft.textWidth(toggleLabel);
    tft.setCursor(240 + (68 - w) / 2, y + 10);
    tft.print(toggleLabel);
  } else {
    // Rectangular [-] touch target
    tft.drawRect(240, y + 2, 32, 24, COLOR_VIVID_BLUE);
    tft.fillRect(241, y + 3, 30, 22, color565(18, 34, 60));
    tft.setTextColor(COLOR_WHITE);
    tft.setTextSize(2);
    tft.setCursor(251, y + 6);
    tft.print("-");

    // Rectangular [+] touch target
    tft.drawRect(276, y + 2, 32, 24, COLOR_VIVID_BLUE);
    tft.fillRect(277, y + 3, 30, 22, color565(18, 34, 60));
    tft.setTextColor(COLOR_WHITE);
    tft.setTextSize(2);
    tft.setCursor(287, y + 6);
    tft.print("+");
  }
}

void drawSettingsTabContent() {
  const int CONTENT_X = 4;
  const int CONTENT_Y = 32;
  const int CONTENT_W = 312;
  const int CONTENT_H = 164;

  tft.drawRect(CONTENT_X, CONTENT_Y, CONTENT_W, CONTENT_H, COLOR_VIVID_BLUE);
  tft.fillRect(CONTENT_X + 1, CONTENT_Y + 1, CONTENT_W - 2, CONTENT_H - 2, COLOR_CARD_BG);

  // Row 1: Target Output Voltage (V)
  int y0 = 38;
  tft.setTextSize(1);
  tft.setTextColor(COLOR_TEXT_MUTED);
  tft.setCursor(CONTENT_X + 8, y0 + 4);
  tft.print("Target Output Voltage (V)");

  tft.setTextSize(2);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(CONTENT_X + 8, y0 + 18);
  tft.printf("%5.1f V", editSettings.vout_target);

  tft.setTextSize(1);
  tft.setTextColor(color565(130, 160, 190));
  tft.setCursor(CONTENT_X + 116, y0 + 22);
  tft.print("[5.0 - 30.0 V]");

  drawAdjustButtons(y0 + 8);
  tft.drawFastHLine(CONTENT_X + 4, y0 + 44, CONTENT_W - 8, color565(18, 35, 65));

  // Row 2: Max Output Current (A)
  int y1 = 88;
  tft.setTextSize(1);
  tft.setTextColor(COLOR_TEXT_MUTED);
  tft.setCursor(CONTENT_X + 8, y1 + 4);
  tft.print("Max Output Current (A)");

  tft.setTextSize(2);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(CONTENT_X + 8, y1 + 18);
  tft.printf("%5.1f A", editSettings.iout_max);

  tft.setTextSize(1);
  tft.setTextColor(color565(130, 160, 190));
  tft.setCursor(CONTENT_X + 116, y1 + 22);
  tft.print("[0.5 - 15.0 A]");

  drawAdjustButtons(y1 + 8);
  tft.drawFastHLine(CONTENT_X + 4, y1 + 44, CONTENT_W - 8, color565(18, 35, 65));

  // Row 3: Prominent Warning Text Box
  int y2 = 140;
  tft.fillRect(CONTENT_X + 4, y2, CONTENT_W - 8, 48, color565(40, 10, 14));
  tft.drawRect(CONTENT_X + 4, y2, CONTENT_W - 8, 48, COLOR_ALERT_RED);

  tft.setTextSize(1);
  tft.setTextColor(COLOR_ALERT_RED);
  tft.setCursor(CONTENT_X + 10, y2 + 8);
  tft.print("[!] LOAD RELAY DISCONNECTED DURING SETUP");

  tft.setTextColor(color565(255, 180, 180));
  tft.setCursor(CONTENT_X + 10, y2 + 22);
  tft.print("Battery & load isolated on GPIO 21.");

  tft.setTextColor(color565(160, 185, 210));
  tft.setCursor(CONTENT_X + 10, y2 + 34);
  tft.print("Stabilizes 500ms before reconnecting on EXIT.");
}


void drawSolarSettingsScreen() {
  tft.fillScreen(COLOR_BG_NAVY);

  // 1. Top Header Bar (Y: 0 to 28) - Back Button removed per UX Specification
  tft.fillRect(0, 0, 320, 28, color565(12, 22, 44));
  tft.drawFastHLine(0, 28, 320, COLOR_VIVID_BLUE);

  // Title: SOLAR SETTINGS (Prominent, consistent across all tabs)
  tft.setTextSize(2);
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(8, 6);
  tft.print("SOLAR SETTINGS");

  // Status Indicator: Compact SAVED / UNSAVED on the right
  if (validationError.length() > 0) {
    tft.setTextSize(1);
    tft.setTextColor(COLOR_ALERT_RED);
    tft.setCursor(185, 10);
    tft.print(validationError);
  } else if (settingsChanged) {
    tft.setTextSize(2);
    tft.setTextColor(COLOR_ORANGE_YEL);
    tft.setCursor(204, 6);
    tft.print("[UNSAVED]");
  } else {
    tft.setTextSize(2);
    tft.setTextColor(COLOR_GREEN_ACCENT);
    tft.setCursor(228, 6);
    tft.print("[SAVED]");
  }

  // 2. Tab Content Area (Single functional page without tabs)
  drawSettingsTabContent();

  // 3. Bottom Control Bar (Restore Defaults, Cancel, Save)
  const int CTRL_Y = 201;
  tft.drawFastHLine(0, CTRL_Y, 320, COLOR_VIVID_BLUE);
  tft.fillRect(0, CTRL_Y + 1, 320, 38, color565(10, 20, 38));

  // [RESTORE DEFAULTS] Button
  const int DEF_X = RECT_SETTINGS_BTN_DEFAULTS.x;
  const int DEF_Y = RECT_SETTINGS_BTN_DEFAULTS.y;
  const int DEF_W = RECT_SETTINGS_BTN_DEFAULTS.w;
  const int DEF_H = RECT_SETTINGS_BTN_DEFAULTS.h;
  tft.drawRect(DEF_X, DEF_Y, DEF_W, DEF_H, COLOR_ALERT_RED);
  tft.fillRect(DEF_X + 1, DEF_Y + 1, DEF_W - 2, DEF_H - 2, confirmDefaultsPrompt ? color565(60, 20, 20) : color565(26, 18, 25));
  tft.setTextSize(1);
  tft.setTextColor(confirmDefaultsPrompt ? color565(255, 100, 100) : color565(230, 120, 120));
  const char* defText = confirmDefaultsPrompt ? "CONFIRM RESET?" : "RESTORE DEFAULTS";
  int defW = tft.textWidth(defText);
  tft.setCursor(DEF_X + (DEF_W - defW) / 2, DEF_Y + 12);
  tft.print(defText);

  // [CANCEL] Button
  const int CAN_X = RECT_SETTINGS_BTN_CANCEL.x;
  const int CAN_Y = RECT_SETTINGS_BTN_CANCEL.y;
  const int CAN_W = RECT_SETTINGS_BTN_CANCEL.w;
  const int CAN_H = RECT_SETTINGS_BTN_CANCEL.h;
  tft.drawRect(CAN_X, CAN_Y, CAN_W, CAN_H, COLOR_VIVID_BLUE);
  tft.fillRect(CAN_X + 1, CAN_Y + 1, CAN_W - 2, CAN_H - 2, color565(18, 32, 55));
  tft.setTextSize(2);
  tft.setTextColor(COLOR_WHITE);
  int canW = tft.textWidth("CANCEL");
  tft.setCursor(CAN_X + (CAN_W - canW) / 2, CAN_Y + 8);
  tft.print("CANCEL");

  // [SAVE] Button
  const int SAV_X = RECT_SETTINGS_BTN_SAVE.x;
  const int SAV_Y = RECT_SETTINGS_BTN_SAVE.y;
  const int SAV_W = RECT_SETTINGS_BTN_SAVE.w;
  const int SAV_H = RECT_SETTINGS_BTN_SAVE.h;
  tft.drawRect(SAV_X, SAV_Y, SAV_W, SAV_H, COLOR_GREEN_ACCENT);
  tft.drawRect(SAV_X + 1, SAV_Y + 1, SAV_W - 2, SAV_H - 2, COLOR_GREEN_ACCENT);
  tft.fillRect(SAV_X + 2, SAV_Y + 2, SAV_W - 4, SAV_H - 4, color565(10, 45, 24));
  tft.setTextSize(2);
  tft.setTextColor(COLOR_GREEN_ACCENT);
  int savW = tft.textWidth("SAVE");
  tft.setCursor(SAV_X + (SAV_W - savW) / 2, SAV_Y + 8);
  tft.print("SAVE");
}

void drawBattSettingsScreen() {
  tft.fillScreen(COLOR_BG_NAVY);

  // 1. Top Header Bar (Y: 0 to 28)
  tft.fillRect(0, 0, 320, 28, color565(12, 22, 44));
  tft.drawFastHLine(0, 28, 320, COLOR_VIVID_BLUE);

  // Title: BATT SETTINGS
  tft.setTextSize(2);
  tft.setTextColor(COLOR_ORANGE_YEL);
  tft.setCursor(8, 6);
  tft.print("BATT SETTINGS");

  // Status Indicator
  if (validationError.length() > 0) {
    tft.setTextSize(1);
    tft.setTextColor(COLOR_ALERT_RED);
    tft.setCursor(185, 10);
    tft.print(validationError);
  } else if (settingsChanged) {
    tft.setTextSize(2);
    tft.setTextColor(COLOR_ORANGE_YEL);
    tft.setCursor(204, 6);
    tft.print("[UNSAVED]");
  } else {
    tft.setTextSize(2);
    tft.setTextColor(COLOR_GREEN_ACCENT);
    tft.setCursor(228, 6);
    tft.print("[SAVED]");
  }

  // 2. Main Container Panel (X: 4, Y: 32, W: 312, H: 164)
  const int CONTENT_X = 4;
  const int CONTENT_Y = 32;
  const int CONTENT_W = 312;
  const int CONTENT_H = 164;

  tft.drawRect(CONTENT_X, CONTENT_Y, CONTENT_W, CONTENT_H, COLOR_VIVID_BLUE);
  tft.fillRect(CONTENT_X + 1, CONTENT_Y + 1, CONTENT_W - 2, CONTENT_H - 2, COLOR_CARD_BG);

  // Row 1: Battery Cell Configuration (Y = 36 to 82)
  int y0 = 36;
  tft.setTextSize(1);
  tft.setTextColor(COLOR_TEXT_MUTED);
  tft.setCursor(CONTENT_X + 8, y0 + 4);
  tft.print("Battery Cell Configuration");

  float dynTargetV = editSettings.batt_cells * 4.2f;
  tft.setTextSize(2);
  tft.setTextColor(COLOR_WHITE);
  tft.setCursor(CONTENT_X + 8, y0 + 18);
  tft.printf("%dS Pack", editSettings.batt_cells);

  tft.setTextSize(1);
  tft.setTextColor(COLOR_CYAN_ACCENT);
  tft.setCursor(CONTENT_X + 96, y0 + 22);
  tft.printf("-> %4.1fV Target", dynTargetV);

  tft.setTextColor(color565(130, 160, 190));
  tft.setCursor(CONTENT_X + 8, y0 + 37);
  tft.print("1S: 4.2V | 2S: 8.4V | 3S: 12.6V | 4S: 16.8V");

  drawAdjustButtons(y0 + 10);
  tft.drawFastHLine(CONTENT_X + 4, y0 + 50, CONTENT_W - 8, color565(18, 35, 65));

  // Row 2: Charging Cutoff & ADC Channel Allocation (Y = 90 to 134)
  int y1 = 90;
  tft.setTextSize(1);
  tft.setTextColor(COLOR_TEXT_MUTED);
  tft.setCursor(CONTENT_X + 8, y1 + 4);
  tft.print("Charging Cutoff & ADC Channel Allocation");

  tft.setTextColor(COLOR_GREEN_ACCENT);
  tft.setCursor(CONTENT_X + 8, y1 + 18);
  tft.printf("Cutoff: 4.20V / cell -> MPPT Clamped to %.1fV", dynTargetV);

  tft.setTextColor(color565(160, 190, 220));
  tft.setCursor(CONTENT_X + 8, y1 + 31);
  if (editSettings.batt_cells == 4) {
    tft.print("Active Channels: C1, C2, C3, C4 (All Active)");
  } else {
    tft.printf("Active Channels: C1..C%d (C%d..C4 displayed as N/A)",
               editSettings.batt_cells, editSettings.batt_cells + 1);
  }

  // Row 3: Prominent Safety Isolation Warning Box (Y = 138 to 190, H = 52)
  int y2 = 138;
  int wBoxW = CONTENT_W - 8;
  int wBoxH = 52;
  tft.fillRect(CONTENT_X + 4, y2, wBoxW, wBoxH, color565(40, 10, 14));
  tft.drawRect(CONTENT_X + 4, y2, wBoxW, wBoxH, COLOR_ALERT_RED);

  tft.setTextSize(1);
  tft.setTextColor(COLOR_ALERT_RED);
  tft.setCursor(CONTENT_X + 10, y2 + 6);
  tft.print("[!] SAFETY: RELAY DISCONNECTED DURING SETUP");

  tft.setTextColor(color565(255, 180, 180));
  tft.setCursor(CONTENT_X + 10, y2 + 20);
  tft.printf("Vout target will update to %.1fV on SAVE.", dynTargetV);

  tft.setTextColor(color565(160, 185, 210));
  tft.setCursor(CONTENT_X + 10, y2 + 34);
  tft.print("To reconnect pack, tap [BATT: OFF] badge.");

  // 3. Bottom Control Bar (Cancel, Save)
  const int CTRL_Y = 201;
  tft.drawFastHLine(0, CTRL_Y, 320, COLOR_VIVID_BLUE);
  tft.fillRect(0, CTRL_Y + 1, 320, 38, color565(10, 20, 38));

  // [CANCEL] Button (X: 20 to 145, W: 125, H: 32)
  const int CAN_X = 20, CAN_Y = 204, CAN_W = 125, CAN_H = 32;
  tft.drawRect(CAN_X, CAN_Y, CAN_W, CAN_H, COLOR_VIVID_BLUE);
  tft.fillRect(CAN_X + 1, CAN_Y + 1, CAN_W - 2, CAN_H - 2, color565(18, 32, 55));
  tft.setTextSize(2);
  tft.setTextColor(COLOR_WHITE);
  int canW = tft.textWidth("CANCEL");
  tft.setCursor(CAN_X + (CAN_W - canW) / 2, CAN_Y + 8);
  tft.print("CANCEL");

  // [SAVE] Button (X: 175 to 300, W: 125, H: 32)
  const int SAV_X = 175, SAV_Y = 204, SAV_W = 125, SAV_H = 32;
  tft.drawRect(SAV_X, SAV_Y, SAV_W, SAV_H, COLOR_GREEN_ACCENT);
  tft.drawRect(SAV_X + 1, SAV_Y + 1, SAV_W - 2, SAV_H - 2, COLOR_GREEN_ACCENT);
  tft.fillRect(SAV_X + 2, SAV_Y + 2, SAV_W - 4, SAV_H - 4, color565(10, 45, 24));
  tft.setTextSize(2);
  tft.setTextColor(COLOR_GREEN_ACCENT);
  int savW = tft.textWidth("SAVE");
  tft.setCursor(SAV_X + (SAV_W - savW) / 2, SAV_Y + 8);
  tft.print("SAVE");
}

// =====================================================
// VALUE MODIFICATION LOGIC (BOUNDED & SAFE)
// =====================================================

void adjustParameter(int item, int direction) {
  if (item == 0) {
    // Target Output Voltage (V): 5.0V - 30.0V in steps of 0.1V
    if (direction < 0) {
      editSettings.vout_target -= 0.1f;
    } else {
      editSettings.vout_target += 0.1f;
    }
    // Round to 1 decimal place to eliminate float precision drift
    editSettings.vout_target = roundf(editSettings.vout_target * 10.0f) / 10.0f;
    if (editSettings.vout_target < 5.0f)  editSettings.vout_target = 5.0f;
    if (editSettings.vout_target > 30.0f) editSettings.vout_target = 30.0f;

    settingsChanged = true;
    confirmDefaultsPrompt = false;
    validationError = "";
  } else if (item == 1) {
    // Max Output Current (A): 0.5A - 15.0A in steps of 0.1A
    if (direction < 0) {
      editSettings.iout_max -= 0.1f;
    } else {
      editSettings.iout_max += 0.1f;
    }
    // Round to 1 decimal place to eliminate float precision drift
    editSettings.iout_max = roundf(editSettings.iout_max * 10.0f) / 10.0f;
    if (editSettings.iout_max < 0.5f)  editSettings.iout_max = 0.5f;
    if (editSettings.iout_max > 15.0f) editSettings.iout_max = 15.0f;

    settingsChanged = true;
    confirmDefaultsPrompt = false;
    validationError = "";
  }
}

// =====================================================
// 4-CORNER BILINEAR TOUCH CALIBRATION MAPPING
// Accounts for slight sensor skew/trapezoid across corners
// =====================================================

void mapTouchToScreen(int rawX, int rawY, int &scrX, int &scrY) {
  // Step 1: Initial estimate of vertical normalized factor v0 in [0.0, 1.0]
  float avgTopY = (TOUCH_CALIB.raw_tl_y + TOUCH_CALIB.raw_tr_y) * 0.5f;
  float avgBotY = (TOUCH_CALIB.raw_bl_y + TOUCH_CALIB.raw_br_y) * 0.5f;
  float v = (float)(rawY - avgTopY) / (avgBotY - avgTopY);
  if (v < 0.0f) v = 0.0f;
  if (v > 1.0f) v = 1.0f;

  // Step 2: Interpolate horizontal bounds at vertical factor v
  float xMin = TOUCH_CALIB.raw_tl_x + v * (TOUCH_CALIB.raw_bl_x - TOUCH_CALIB.raw_tl_x);
  float xMax = TOUCH_CALIB.raw_tr_x + v * (TOUCH_CALIB.raw_br_x - TOUCH_CALIB.raw_tr_x);

  // Step 3: Compute normalized horizontal factor u in [0.0, 1.0]
  float u = (float)(rawX - xMin) / (xMax - xMin);
  if (u < 0.0f) u = 0.0f;
  if (u > 1.0f) u = 1.0f;

  // Step 4: Refine vertical bounds at horizontal factor u
  float yMin = TOUCH_CALIB.raw_tl_y + u * (TOUCH_CALIB.raw_tr_y - TOUCH_CALIB.raw_tl_y);
  float yMax = TOUCH_CALIB.raw_bl_y + u * (TOUCH_CALIB.raw_br_y - TOUCH_CALIB.raw_bl_y);

  // Step 5: Compute refined vertical factor v
  v = (float)(rawY - yMin) / (yMax - yMin);
  if (v < 0.0f) v = 0.0f;
  if (v > 1.0f) v = 1.0f;

  // Step 6: Final 2nd-pass refinement of horizontal factor u
  xMin = TOUCH_CALIB.raw_tl_x + v * (TOUCH_CALIB.raw_bl_x - TOUCH_CALIB.raw_tl_x);
  xMax = TOUCH_CALIB.raw_tr_x + v * (TOUCH_CALIB.raw_br_x - TOUCH_CALIB.raw_tr_x);
  u = (float)(rawX - xMin) / (xMax - xMin);
  if (u < 0.0f) u = 0.0f;
  if (u > 1.0f) u = 1.0f;

  // Step 7: Map normalized coordinates to 320x240 screen pixels and clamp strictly
  scrX = (int)(u * 319.0f + 0.5f);
  scrY = (int)(v * 239.0f + 0.5f);

  if (scrX < 0) scrX = 0;
  if (scrX > 319) scrX = 319;
  if (scrY < 0) scrY = 0;
  if (scrY > 239) scrY = 239;
}

// =====================================================
// TOUCH & NAVIGATION DISPATCHER
// =====================================================

void handleTouch(int tx, int ty) {
  uint32_t now = millis();

  if (currentScreen == SCREEN_MONITOR) {
    // Check Top-Right Start/Stop/Reset Status Badge hit
    if (isStartStopBadgeHit(tx, ty)) {
      if (now - lastNavTime < 350) return; // Navigation debounce guard
      lastNavTime = now;
      if (convCtrl.state == MPPT_STATE_STOPPED) {
        Serial.println("[UI TOUCH] Operating badge tapped -> STARTING MPPT");
        startMPPT();
      } else if (convCtrl.state == MPPT_STATE_FAULT) {
        Serial.println("[UI TOUCH] Operating badge tapped -> RESETTING FAULT");
        resetConverterFault();
      } else {
        Serial.println("[UI TOUCH] Operating badge tapped -> STOPPING MPPT");
        stopMPPT();
      }
      updateMonitoringSolarValues(true);
      return;
    }

    // Check Solar Settings button hit: shared geometry with resistive margin
    if (isSolarSettingsHit(tx, ty)) {
      if (now - lastNavTime < 350) return; // Navigation debounce guard
      lastNavTime = now;
      #if DEBUG_TOUCH
      Serial.printf("[NAV] Action: Tapped 'SOLAR SETTINGS' (X=%d, Y=%d) -> Opening Settings Screen\n", tx, ty);
      #endif
      previousScreen = currentScreen;
      editSettings = activeSettings;
      settingsChanged = false;
      settingsSaveNotice = false;
      confirmDefaultsPrompt = false;
      validationError = "";
      currentScreen = SCREEN_SETTINGS;

      // Disconnect battery relay immediately during setup configuration
      isBatteryConnected = false;
      digitalWrite(BATT_RELAY_PIN, HIGH);
      stopMPPT();
      Serial.println("[RELAY] Disconnected (HIGH) & MPPT stopped - Battery isolated during setup");

      drawSolarSettingsScreen();
    }
  } else if (currentScreen == SCREEN_BATTERY) {
    // 1. Top-Right Manual Battery Connect/Disconnect Toggle Badge hit
    if (tx >= 210 && tx <= 319 && ty >= 0 && ty <= 36) {
      if (now - lastNavTime < 350) return; // Debounce guard
      lastNavTime = now;

      // Toggle state
      isBatteryConnected = !isBatteryConnected;

      if (isBatteryConnected) {
        Serial.println("[BATT TOUCH] Toggle -> CONNECTING Battery (LOW)");
        digitalWrite(BATT_RELAY_PIN, LOW);
        convCtrl.targetVoltageV = activeSettings.vout_target;
        delay(200); // 200ms relay contact settling
        Serial.println("[BATT TOUCH] Relay settled -> Starting MPPT");
        startMPPT();
      } else {
        Serial.println("[BATT TOUCH] Toggle -> DISCONNECTING Battery (HIGH) & Stopping MPPT");
        stopMPPT();
        digitalWrite(BATT_RELAY_PIN, HIGH);
      }

      // Re-render Battery Monitoring screen immediately so badge color updates
      drawBatteryMonitoringScreen();
      return;
    }

    // 2. Battery Settings Button
    if (isBatterySettingsHit(tx, ty)) {
      if (now - lastNavTime < 350) return; // Navigation debounce guard
      lastNavTime = now;
      #if DEBUG_TOUCH
      Serial.printf("[NAV] Action: Tapped 'BATT SETTINGS' (X=%d, Y=%d) -> Opening Battery Settings Screen\n", tx, ty);
      #endif
      previousScreen = currentScreen;
      editSettings = activeSettings;
      settingsChanged = false;
      confirmDefaultsPrompt = false;
      validationError = "";
      currentScreen = SCREEN_BATT_SETTINGS;

      // Disconnect battery relay immediately during setup configuration
      isBatteryConnected = false;
      digitalWrite(BATT_RELAY_PIN, HIGH);
      stopMPPT();
      Serial.println("[RELAY] Disconnected (HIGH) & MPPT stopped - Battery isolated during batt setup");

      drawBattSettingsScreen();
      return;
    }

    // 3. Navigation button '< SOLAR'
    if (isBatteryBackHit(tx, ty)) {
      if (now - lastNavTime < 350) return; // Navigation debounce guard
      lastNavTime = now;
      #if DEBUG_TOUCH
      Serial.printf("[NAV] Action: Tapped '< SOLAR' (X=%d, Y=%d) -> Returning to Solar Output Screen\n", tx, ty);
      #endif
      currentScreen = SCREEN_MONITOR;
      drawSolarMonitoringScreen();
      return;
    }
  } else if (currentScreen == SCREEN_AC) {
    if (isACBackHit(tx, ty)) {
      if (now - lastNavTime < 350) return; // Navigation debounce guard
      lastNavTime = now;
      #if DEBUG_TOUCH
      Serial.printf("[NAV] Action: Tapped '< BATT' (X=%d, Y=%d) -> Returning to Battery Monitoring Screen\n", tx, ty);
      #endif
      currentScreen = SCREEN_BATTERY;
      drawBatteryMonitoringScreen();
    }
  } else if (currentScreen == SCREEN_LOAD) {
    if (isLoadBackHit(tx, ty)) {
      if (now - lastNavTime < 350) return; // Navigation debounce guard
      lastNavTime = now;
      #if DEBUG_TOUCH
      Serial.printf("[NAV] Action: Tapped '< AC' (X=%d, Y=%d) -> Returning to AC Monitoring Screen\n", tx, ty);
      #endif
      currentScreen = SCREEN_AC;
      drawACMonitoringScreen();
    }
  } else if (currentScreen == SCREEN_SETTINGS) {
    // 1. Row 1: Target Output Voltage [-] and [+] buttons (Y: 38..82)
    if (ty >= 38 && ty <= 82) {
      if (now - lastNavTime < 150) return;
      lastNavTime = now;
      if (tx >= 235 && tx <= 274) {
        adjustParameter(0, -1);
        drawSolarSettingsScreen();
        Serial.printf("[SETTINGS] Target Voltage: %.1fV\n", editSettings.vout_target);
        return;
      } else if (tx >= 275 && tx <= 315) {
        adjustParameter(0, +1);
        drawSolarSettingsScreen();
        Serial.printf("[SETTINGS] Target Voltage: %.1fV\n", editSettings.vout_target);
        return;
      }
    }

    // 2. Row 2: Max Output Current [-] and [+] buttons (Y: 88..132)
    if (ty >= 88 && ty <= 132) {
      if (now - lastNavTime < 150) return;
      lastNavTime = now;
      if (tx >= 235 && tx <= 274) {
        adjustParameter(1, -1);
        drawSolarSettingsScreen();
        Serial.printf("[SETTINGS] Max Current: %.1fA\n", editSettings.iout_max);
        return;
      } else if (tx >= 275 && tx <= 315) {
        adjustParameter(1, +1);
        drawSolarSettingsScreen();
        Serial.printf("[SETTINGS] Max Current: %.1fA\n", editSettings.iout_max);
        return;
      }
    }

    // 3. Bottom Control Bar: Y in [200, 239]
    if (ty >= 200 && ty <= 239) {
      // Restore Defaults: X in [0, 118]
      if (tx >= 0 && tx <= 118) {
        if (now - lastNavTime < 350) return;
        lastNavTime = now;
        if (!confirmDefaultsPrompt) {
          confirmDefaultsPrompt = true;
          drawSolarSettingsScreen();
          return;
        } else {
          setFactoryDefaults(editSettings);
          settingsChanged = true;
          confirmDefaultsPrompt = false;
          validationError = "";
          drawSolarSettingsScreen();
          Serial.println("[SETTINGS] Defaults restored in edit buffer");
          return;
        }
      }

      // Cancel: X in [120, 210] - Keep battery disconnected, return to previous screen
      if (tx >= 120 && tx <= 210) {
        if (now - lastNavTime < 350) return;
        lastNavTime = now;
        #if DEBUG_TOUCH
        Serial.printf("[NAV] Tapped 'CANCEL' (X=%d, Y=%d) -> Exiting Settings\n", tx, ty);
        #endif

        // Maintain safe disconnected state
        isBatteryConnected = false;
        digitalWrite(BATT_RELAY_PIN, HIGH);
        stopMPPT();
        Serial.println("[RELAY] Battery disconnected (HIGH) & MPPT stopped on CANCEL exit");

        currentScreen = previousScreen;
        if (currentScreen == SCREEN_BATTERY) {
          drawBatteryMonitoringScreen();
        } else if (currentScreen == SCREEN_AC) {
          drawACMonitoringScreen();
        } else if (currentScreen == SCREEN_LOAD) {
          drawLoadManagementScreen();
        } else {
          currentScreen = SCREEN_MONITOR;
          drawSolarMonitoringScreen();
        }
        return;
      }

      // Save: X in [212, 319] - Apply settings, STRICTLY disconnect battery and stop MPPT, return to previous screen
      if (tx >= 212 && tx <= 319) {
        if (now - lastNavTime < 350) return;
        lastNavTime = now;
        if (saveSettings(editSettings)) {
          settingsChanged = false;
          settingsSaveNotice = true;
          convCtrl.targetVoltageV = activeSettings.vout_target;
          convCtrl.targetCurrentA = fminf(activeSettings.iout_max, PANEL_10W_MAX_CURRENT);
          Serial.printf("[SETTINGS] Saved! Target Vout: %.1fV | Max Iout: %.1fA\n",
                        activeSettings.vout_target, activeSettings.iout_max);

          // STRICT SAFETY FLOW: Disconnect battery and stop MPPT so battery remains physically disconnected
          isBatteryConnected = false;
          digitalWrite(BATT_RELAY_PIN, HIGH);
          stopMPPT();
          Serial.println("[RELAY] Battery STRICTLY disconnected (HIGH) & MPPT stopped after SAVE");

          currentScreen = previousScreen;
          if (currentScreen == SCREEN_BATTERY) {
            drawBatteryMonitoringScreen();
          } else if (currentScreen == SCREEN_AC) {
            drawACMonitoringScreen();
          } else if (currentScreen == SCREEN_LOAD) {
            drawLoadManagementScreen();
          } else {
            currentScreen = SCREEN_MONITOR;
            drawSolarMonitoringScreen();
          }
        } else {
          drawSolarSettingsScreen();
          Serial.printf("[SETTINGS ERROR] Save failed: %s\n", validationError.c_str());
        }
        return;
      }
    }
  } else if (currentScreen == SCREEN_BATT_SETTINGS) {
    // 1. Row 1: Battery Cell Configuration [-] and [+] buttons (Y: 35..85)
    if (ty >= 35 && ty <= 85) {
      if (now - lastNavTime < 150) return;
      lastNavTime = now;
      if (tx >= 235 && tx <= 274) {
        if (editSettings.batt_cells > 1) {
          editSettings.batt_cells--;
          settingsChanged = true;
          validationError = "";
          drawBattSettingsScreen();
          Serial.printf("[BATT SETTINGS] Decreased cells: %dS (%.1fV)\n",
                        editSettings.batt_cells, editSettings.batt_cells * 4.2f);
        }
        return;
      } else if (tx >= 275 && tx <= 315) {
        if (editSettings.batt_cells < 4) {
          editSettings.batt_cells++;
          settingsChanged = true;
          validationError = "";
          drawBattSettingsScreen();
          Serial.printf("[BATT SETTINGS] Increased cells: %dS (%.1fV)\n",
                        editSettings.batt_cells, editSettings.batt_cells * 4.2f);
        }
        return;
      }
    }

    // 2. Bottom Control Bar: Y in [200, 239]
    if (ty >= 200 && ty <= 239) {
      // Cancel Button: X in [10, 155]
      if (tx >= 10 && tx <= 155) {
        if (now - lastNavTime < 350) return;
        lastNavTime = now;
        #if DEBUG_TOUCH
        Serial.printf("[NAV] Tapped 'CANCEL' on Batt Settings (X=%d, Y=%d) -> Returning to Battery Monitoring\n", tx, ty);
        #endif

        // Maintain safe disconnected state
        isBatteryConnected = false;
        digitalWrite(BATT_RELAY_PIN, HIGH);
        stopMPPT();
        Serial.println("[RELAY] Battery disconnected (HIGH) & MPPT stopped on CANCEL exit");

        currentScreen = SCREEN_BATTERY;
        drawBatteryMonitoringScreen();
        return;
      }

      // Save Button: X in [165, 315]
      if (tx >= 165 && tx <= 315) {
        if (now - lastNavTime < 350) return;
        lastNavTime = now;

        // Auto-calculate target voltage based on selected cell count (N * 4.2V)
        editSettings.vout_target = editSettings.batt_cells * 4.2f;
        editSettings.vout_target = roundf(editSettings.vout_target * 10.0f) / 10.0f;

        if (saveSettings(editSettings)) {
          settingsChanged = false;
          convCtrl.targetVoltageV = activeSettings.vout_target;
          convCtrl.targetCurrentA = fminf(activeSettings.iout_max, PANEL_10W_MAX_CURRENT);
          Serial.printf("[BATT SETTINGS] Saved! Cells: %dS | Target Vout: %.1fV\n",
                        activeSettings.batt_cells, activeSettings.vout_target);

          // STRICT SAFETY FLOW: Disconnect battery and stop MPPT so battery remains physically disconnected
          isBatteryConnected = false;
          digitalWrite(BATT_RELAY_PIN, HIGH);
          stopMPPT();
          Serial.println("[RELAY] Battery STRICTLY disconnected (HIGH) & MPPT stopped after SAVE");

          currentScreen = SCREEN_BATTERY;
          drawBatteryMonitoringScreen();
        } else {
          drawBattSettingsScreen();
          Serial.printf("[BATT SETTINGS ERROR] Save failed: %s\n", validationError.c_str());
        }
        return;
      }
    }
  }
}

// =====================================================
// HR2046 TOUCH CONTROLLER DRIVER & INPUT POLLING
// =====================================================

static bool touchPressed = false;
static bool touchScreenLocked = false;
static uint32_t lastTouchTime = 0;
static uint32_t touchHoldStartTime = 0;

// Swipe & Gesture Tracking
static int touchStartX = 0;
static int touchStartY = 0;
static int touchLastX = 0;
static int touchLastY = 0;
static uint32_t touchStartTime = 0;
static bool swipeTriggered = false;

// Horizontal Swipe Detection Parameters
static const int MIN_SWIPE_DX = 50;         // Minimum horizontal distance for swipe (px)
static const int MAX_SWIPE_DY = 40;         // Maximum allowable vertical deviation (px)
static const uint32_t MAX_SWIPE_TIME = 900; // Maximum duration for valid swipe gesture (ms)

void initTouch() {
  pinMode(TOUCH_CS_PIN, OUTPUT);
  digitalWrite(TOUCH_CS_PIN, HIGH);

  #if (TOUCH_IRQ_PIN >= 0)
  pinMode(TOUCH_IRQ_PIN, INPUT_PULLUP);
  #endif

  // Initialize shared SPI bus for Arduino SPI
  SPI.begin(TOUCH_SCLK_PIN, TOUCH_MISO_PIN, TOUCH_MOSI_PIN, TOUCH_CS_PIN);

  ts.begin(SPI);
  ts.setRotation(1); // Rotation 1 aligns touch coordinates directly with landscape mode (xraw=x, yraw=y)

  #if DEBUG_TOUCH
  Serial.println("[TOUCH] HR2046 Touch Controller Initialized (CS: 10, IRQ: 14, SPI: 12/11/13, Rot: 1)");
  Serial.println("[TOUCH] 4-Corner Bilinear Calibration Reference:");
  Serial.printf("        Top-Left:     Raw (%4d, %4d) -> Screen (  0,   0)\n", TOUCH_CALIB.raw_tl_x, TOUCH_CALIB.raw_tl_y);
  Serial.printf("        Top-Right:    Raw (%4d, %4d) -> Screen (319,   0)\n", TOUCH_CALIB.raw_tr_x, TOUCH_CALIB.raw_tr_y);
  Serial.printf("        Bottom-Right: Raw (%4d, %4d) -> Screen (319, 239)\n", TOUCH_CALIB.raw_br_x, TOUCH_CALIB.raw_br_y);
  Serial.printf("        Bottom-Left:  Raw (%4d, %4d) -> Screen (  0, 239)\n", TOUCH_CALIB.raw_bl_x, TOUCH_CALIB.raw_bl_y);

  TS_Point probe = ts.getPoint();
  Serial.printf("[TOUCH] SPI Bus Probe -> Raw X: %d, Y: %d, Pressure Z: %d\n", probe.x, probe.y, probe.z);
  #endif
}

void processTouchInput() {
  // 1. Query contact state across IRQ pin, library, and direct ADC pressure
  bool irqLow = (TOUCH_IRQ_PIN >= 0) && (digitalRead(TOUCH_IRQ_PIN) == LOW);
  bool libTouched = ts.touched();
  TS_Point p = ts.getPoint();

  bool hasContact = irqLow || libTouched || (p.z >= TOUCH_CALIB.min_z);
  bool validContact = hasContact && (p.z >= TOUCH_CALIB.min_z) && (p.z <= TOUCH_CALIB.max_z);

  uint32_t now = millis();

  // 2. Handle TOUCH RELEASE (finger lifted off screen)
  if (!validContact) {
    if (touchPressed) {
      // If a screen transition or gesture lock occurred during this touch,
      // the finger is now lifting off the destination screen.
      // Strict navigation guard: NEVER process release actions across transitions!
      if (touchScreenLocked) {
        touchPressed = false;
        touchScreenLocked = false;
        swipeTriggered = false;
        touchStartX = -1;
        touchStartY = -1;
        touchLastX = -1;
        touchLastY = -1;
        lastTouchTime = now;
        return;
      }

      int dx = touchLastX - touchStartX;
      int dy = touchLastY - touchStartY;
      uint32_t duration = now - touchStartTime;

      if (!swipeTriggered && duration <= MAX_SWIPE_TIME && abs(dy) <= MAX_SWIPE_DY && touchStartX >= 0) {
        // Flick swipe on release
        if (currentScreen == SCREEN_MONITOR && dx <= -MIN_SWIPE_DX) {
          if (now - lastNavTime >= 350) {
            #if DEBUG_TOUCH
            Serial.printf("[SWIPE] R->L Flick on Release (dx=%d, dy=%d, %dms) -> Battery Monitoring\n", dx, dy, duration);
            #endif
            lastNavTime = now;
            touchScreenLocked = true;
            touchStartX = -1;
            touchStartY = -1;
            currentScreen = SCREEN_BATTERY;
            drawBatteryMonitoringScreen();
          }
        } else if (currentScreen == SCREEN_BATTERY && dx >= MIN_SWIPE_DX) {
          if (now - lastNavTime >= 350) {
            #if DEBUG_TOUCH
            Serial.printf("[SWIPE] L->R Flick on Release (dx=%d, dy=%d, %dms) -> Solar Output\n", dx, dy, duration);
            #endif
            lastNavTime = now;
            touchScreenLocked = true;
            touchStartX = -1;
            touchStartY = -1;
            currentScreen = SCREEN_MONITOR;
            drawSolarMonitoringScreen();
          }
        } else if (currentScreen == SCREEN_BATTERY && dx <= -MIN_SWIPE_DX) {
          if (now - lastNavTime >= 350) {
            #if DEBUG_TOUCH
            Serial.printf("[SWIPE] R->L Flick on Release (dx=%d, dy=%d, %dms) -> AC Monitoring\n", dx, dy, duration);
            #endif
            lastNavTime = now;
            touchScreenLocked = true;
            touchStartX = -1;
            touchStartY = -1;
            currentScreen = SCREEN_AC;
            drawACMonitoringScreen();
          }
        } else if (currentScreen == SCREEN_AC && dx >= MIN_SWIPE_DX) {
          if (now - lastNavTime >= 350) {
            #if DEBUG_TOUCH
            Serial.printf("[SWIPE] L->R Flick on Release (dx=%d, dy=%d, %dms) -> Battery Monitoring\n", dx, dy, duration);
            #endif
            lastNavTime = now;
            touchScreenLocked = true;
            touchStartX = -1;
            touchStartY = -1;
            currentScreen = SCREEN_BATTERY;
            drawBatteryMonitoringScreen();
          }
        } else if (currentScreen == SCREEN_AC && dx <= -MIN_SWIPE_DX) {
          if (now - lastNavTime >= 350) {
            #if DEBUG_TOUCH
            Serial.printf("[SWIPE] R->L Flick on Release (dx=%d, dy=%d, %dms) -> Load Management\n", dx, dy, duration);
            #endif
            lastNavTime = now;
            touchScreenLocked = true;
            touchStartX = -1;
            touchStartY = -1;
            currentScreen = SCREEN_LOAD;
            drawLoadManagementScreen();
          }
        } else if (currentScreen == SCREEN_LOAD && dx >= MIN_SWIPE_DX) {
          if (now - lastNavTime >= 350) {
            #if DEBUG_TOUCH
            Serial.printf("[SWIPE] L->R Flick on Release (dx=%d, dy=%d, %dms) -> AC Monitoring\n", dx, dy, duration);
            #endif
            lastNavTime = now;
            touchScreenLocked = true;
            touchStartX = -1;
            touchStartY = -1;
            currentScreen = SCREEN_AC;
            drawACMonitoringScreen();
          }
        } else if (abs(dx) <= 22 && abs(dy) <= 22 && touchStartX >= 0) {
          // Genuine Tap on monitoring / battery / AC / Load screen
          if (currentScreen == SCREEN_MONITOR || currentScreen == SCREEN_BATTERY || currentScreen == SCREEN_AC || currentScreen == SCREEN_LOAD) {
            handleTouch(touchStartX, touchStartY);
          }
        }
      } else if (!swipeTriggered && abs(dx) <= 22 && abs(dy) <= 22 && touchStartX >= 0) {
        if (currentScreen == SCREEN_MONITOR || currentScreen == SCREEN_BATTERY || currentScreen == SCREEN_AC || currentScreen == SCREEN_LOAD) {
          handleTouch(touchStartX, touchStartY);
        }
      }
    }
    touchPressed = false;
    touchScreenLocked = false;
    swipeTriggered = false;
    touchStartX = -1;
    touchStartY = -1;
    touchLastX = -1;
    touchLastY = -1;
    return;
  }

  // 3. Screen locked across transitions until finger is lifted
  if (touchScreenLocked) {
    return;
  }

  // Map calibrated coordinates
  int scrX = 0, scrY = 0;
  mapTouchToScreen(p.x, p.y, scrX, scrY);

  // 4. Case: SCREEN_SETTINGS & SCREEN_BATT_SETTINGS (immediate response for adjust buttons & save/cancel)
  if (currentScreen == SCREEN_SETTINGS || currentScreen == SCREEN_BATT_SETTINGS) {
    if (touchPressed) {
      // Touch held down in Settings: editing is disabled, do nothing
      return;
    }

    if (now - lastTouchTime < 160) {
      return;
    }

    #if DEBUG_TOUCH
    Serial.printf("[TOUCH SETTINGS] RAW=(%d,%d) MAPPED=(%d,%d)\n", p.x, p.y, scrX, scrY);
    #endif

    AppScreen prevScreen = currentScreen;
    touchStartX = scrX;
    touchStartY = scrY;
    touchLastX = scrX;
    touchLastY = scrY;
    touchStartTime = now;
    lastTouchTime = now;
    touchPressed = true;

    handleTouch(scrX, scrY);

    if (currentScreen != prevScreen) {
      touchScreenLocked = true;
      touchStartX = -1;
      touchStartY = -1;
      touchLastX = -1;
      touchLastY = -1;
    }
    return;
  }

  // 5. Case: SCREEN_MONITOR, SCREEN_BATTERY, SCREEN_AC, and SCREEN_LOAD (Swipe and Tap tracking)
  if (!touchPressed) {
    // Fresh Touch Down
    if (now - lastTouchTime < 120) {
      return;
    }
    touchStartX = scrX;
    touchStartY = scrY;
    touchLastX = scrX;
    touchLastY = scrY;
    touchStartTime = now;
    lastTouchTime = now;
    touchPressed = true;
    swipeTriggered = false;

    #if DEBUG_TOUCH
    Serial.printf("[TOUCH DOWN] (%d, %d) Screen: %s\n", scrX, scrY,
                  (currentScreen == SCREEN_MONITOR) ? "SOLAR" : ((currentScreen == SCREEN_BATTERY) ? "BATTERY" : ((currentScreen == SCREEN_AC) ? "AC" : "LOAD")));
    #endif
    return;
  }

  // Finger is touching and moving (drag tracking)
  touchLastX = scrX;
  touchLastY = scrY;
  int dx = touchLastX - touchStartX;
  int dy = touchLastY - touchStartY;
  uint32_t duration = now - touchStartTime;

  if (!swipeTriggered && duration <= MAX_SWIPE_TIME && abs(dy) <= MAX_SWIPE_DY && touchStartX >= 0) {
    if (currentScreen == SCREEN_MONITOR && dx <= -MIN_SWIPE_DX) {
      if (now - lastNavTime < 350) return;
      lastNavTime = now;
      #if DEBUG_TOUCH
      Serial.printf("[SWIPE] R->L Swipe Active (dx=%d, dy=%d, time=%dms) -> Battery Monitoring\n", dx, dy, duration);
      #endif
      swipeTriggered = true;
      touchScreenLocked = true;
      touchStartX = -1;
      touchStartY = -1;
      currentScreen = SCREEN_BATTERY;
      drawBatteryMonitoringScreen();
      return;
    } else if (currentScreen == SCREEN_BATTERY && dx >= MIN_SWIPE_DX) {
      if (now - lastNavTime < 350) return;
      lastNavTime = now;
      #if DEBUG_TOUCH
      Serial.printf("[SWIPE] L->R Swipe Active (dx=%d, dy=%d, time=%dms) -> Solar Output\n", dx, dy, duration);
      #endif
      swipeTriggered = true;
      touchScreenLocked = true;
      touchStartX = -1;
      touchStartY = -1;
      currentScreen = SCREEN_MONITOR;
      drawSolarMonitoringScreen();
      return;
    } else if (currentScreen == SCREEN_BATTERY && dx <= -MIN_SWIPE_DX) {
      if (now - lastNavTime < 350) return;
      lastNavTime = now;
      #if DEBUG_TOUCH
      Serial.printf("[SWIPE] R->L Swipe Active (dx=%d, dy=%d, time=%dms) -> AC Monitoring\n", dx, dy, duration);
      #endif
      swipeTriggered = true;
      touchScreenLocked = true;
      touchStartX = -1;
      touchStartY = -1;
      currentScreen = SCREEN_AC;
      drawACMonitoringScreen();
      return;
    } else if (currentScreen == SCREEN_AC && dx >= MIN_SWIPE_DX) {
      if (now - lastNavTime < 350) return;
      lastNavTime = now;
      #if DEBUG_TOUCH
      Serial.printf("[SWIPE] L->R Swipe Active (dx=%d, dy=%d, time=%dms) -> Battery Monitoring\n", dx, dy, duration);
      #endif
      swipeTriggered = true;
      touchScreenLocked = true;
      touchStartX = -1;
      touchStartY = -1;
      currentScreen = SCREEN_BATTERY;
      drawBatteryMonitoringScreen();
      return;
    } else if (currentScreen == SCREEN_AC && dx <= -MIN_SWIPE_DX) {
      if (now - lastNavTime < 350) return;
      lastNavTime = now;
      #if DEBUG_TOUCH
      Serial.printf("[SWIPE] R->L Swipe Active (dx=%d, dy=%d, time=%dms) -> Load Management\n", dx, dy, duration);
      #endif
      swipeTriggered = true;
      touchScreenLocked = true;
      touchStartX = -1;
      touchStartY = -1;
      currentScreen = SCREEN_LOAD;
      drawLoadManagementScreen();
      return;
    } else if (currentScreen == SCREEN_LOAD && dx >= MIN_SWIPE_DX) {
      if (now - lastNavTime < 350) return;
      lastNavTime = now;
      #if DEBUG_TOUCH
      Serial.printf("[SWIPE] L->R Swipe Active (dx=%d, dy=%d, time=%dms) -> AC Monitoring\n", dx, dy, duration);
      #endif
      swipeTriggered = true;
      touchScreenLocked = true;
      touchStartX = -1;
      touchStartY = -1;
      currentScreen = SCREEN_AC;
      drawACMonitoringScreen();
      return;
    }
  }
}

// =====================================================
// SERIAL COMMAND INTERACTION (Immediate Validation & Bench Testing)
// =====================================================
void handleSerialCommands() {
  // In manual mode, output live telemetry every 500ms matching bench test sketch
  static uint32_t lastManualReadMs = 0;
  if (convCtrl.state == MPPT_STATE_MANUAL && (millis() - lastManualReadMs >= 500)) {
    lastManualReadMs = millis();
    Serial.printf("Vout=%.3f V | Iout=%.1f mA | Pout=%.3f W | CV=%d | CC=%d\n",
                  liveOutput.outputVoltageV,
                  liveOutput.outputCurrentA * 1000.0f,
                  liveOutput.outputPowerW,
                  convCtrl.cvDuty,
                  convCtrl.ccDuty);
  }

  if (Serial.available() > 0) {
    char cmd = Serial.read();

    // Check for V<number> or A<number> syntax (compatible with Python Slider GUI & manual bench tuning)
    if (cmd == 'v' || cmd == 'V') {
      while (Serial.peek() == ' ') { Serial.read(); }
      if (Serial.peek() >= '0' && Serial.peek() <= '9') {
        int val = Serial.parseInt();
        while (Serial.available() > 0) { Serial.read(); }
        setConverterCVDuty(val);
        return;
      }
    } else if (cmd == 'a' || cmd == 'A') {
      while (Serial.peek() == ' ') { Serial.read(); }
      if (Serial.peek() >= '0' && Serial.peek() <= '9') {
        int val = Serial.parseInt();
        while (Serial.available() > 0) { Serial.read(); }
        setConverterCCDuty(val);
        return;
      }
    }

    // Flush any remaining trailing characters for single-character keyboard commands
    while (Serial.available() > 0) { Serial.read(); }

    if (cmd == 's' || cmd == 'S') {
      // Print output readings like in bench test sketch
      Serial.printf("Vout=%.3f V | Iout=%.1f mA | Pout=%.3f W | CV=%d | CC=%d\n",
                    liveOutput.outputVoltageV,
                    liveOutput.outputCurrentA * 1000.0f,
                    liveOutput.outputPowerW,
                    convCtrl.cvDuty,
                    convCtrl.ccDuty);

      if (convCtrl.state != MPPT_STATE_MANUAL) {
        previousScreen = currentScreen;
        editSettings = activeSettings;
        settingsChanged = false;
        settingsSaveNotice = false;
        confirmDefaultsPrompt = false;
        currentScreen = SCREEN_SETTINGS;

        // Disconnect battery relay immediately during setup configuration
        isBatteryConnected = false;
        digitalWrite(BATT_RELAY_PIN, HIGH);
        stopMPPT();
        Serial.println("[RELAY] Disconnected (HIGH) & MPPT stopped - Battery isolated during setup");

        drawSolarSettingsScreen();
        Serial.println("[NAV] Switched to Solar Settings");
      }
    } else if (cmd == '?' || cmd == 'h' || cmd == 'H') {
      Serial.println("\n--- Converter Commands ---");
      Serial.println("V0..V1023 = Set CV PWM duty (e.g. V190 -> 5.4V)");
      Serial.println("A0..A1023 = Set CC PWM duty");
      Serial.println("S         = Print output readings");
      Serial.println("X         = Disable both PWM outputs");
      Serial.println("E         = Start MPPT automatic tracking");
      Serial.println("R         = Reset fault latch");
    } else if (cmd == 'm' || cmd == 'M') {
      currentScreen = SCREEN_MONITOR;
      drawSolarMonitoringScreen();
      Serial.println("[NAV] Switched to Solar Monitoring");
      Serial.printf("[INA219 DIAG] [0x40 IN ]: State=%s | Avail=%s | Live: %.2fV, %.2fA, %.2fW\n",
                    inputSensorDetected ? "DETECTED" : "NOT_DETECTED",
                    liveSolar.sensorAvailable ? "YES" : "NO",
                    liveSolar.solarVoltageV, liveSolar.solarCurrentA, liveSolar.solarPowerW);
      Serial.printf("[INA219 DIAG] [0x41 OUT]: State=%s | Avail=%s | Live: %.2fV, %.2fA, %.2fW\n",
                    outputSensorDetected ? "DETECTED" : "NOT_DETECTED",
                    liveOutput.sensorAvailable ? "YES" : "NO",
                    liveOutput.outputVoltageV, liveOutput.outputCurrentA, liveOutput.outputPowerW);
    } else if (cmd == 'b' || cmd == 'B') {
      currentScreen = SCREEN_BATTERY;
      drawBatteryMonitoringScreen();
      Serial.println("[NAV] Switched to Battery Monitoring");
      Serial.printf("[BATT DIAG] Total PackV: %.2f V | C1: %.2f V | C2: %.2f V | C3: %.2f V\n",
                    liveBattery.packVoltageV, liveBattery.cellVoltageV[0],
                    liveBattery.cellVoltageV[1], liveBattery.cellVoltageV[2]);
    } else if (cmd == 'a' || cmd == 'A') {
      currentScreen = SCREEN_AC;
      drawACMonitoringScreen();
      Serial.println("[NAV] Switched to AC Monitoring");
      Serial.printf("[AC DIAG] PZEM Status: %s | Volt: %.1f V | Curr: %.2f A | Pwr: %.1f W | Freq: %.1f Hz | PF: %.2f | Energy: %.2f kWh\n",
                    liveAC.sensorAvailable ? "ACTIVE" : "DISCONNECTED",
                    liveAC.acVoltageV, liveAC.acCurrentA, liveAC.acPowerW,
                    liveAC.frequencyHz, liveAC.powerFactor, liveAC.energyKWh);
    } else if (cmd == 'l' || cmd == 'L') {
      currentScreen = SCREEN_LOAD;
      drawLoadManagementScreen();
      Serial.println("[NAV] Switched to Load Management");
      Serial.printf("[LOAD DIAG] Priority Relays: [R1: OFF, R2: OFF, R3: OFF] | Solar: %.1f W (%s) | AC Load: %.1f W (%s) | SOC: --%%\n",
                    liveSolar.solarPowerW, liveSolar.sensorAvailable ? "ACTIVE" : "N/A",
                    liveAC.acPowerW, liveAC.sensorAvailable ? "ACTIVE" : "N/A");
    } else if (cmd == 'p' || cmd == 'P') {
      printConverterDiagnostics();
    } else if (cmd == 'e' || cmd == 'E') {
      Serial.println("[SERIAL] 'E' received -> Starting MPPT Controller");
      startMPPT();
      if (currentScreen == SCREEN_MONITOR) updateMonitoringSolarValues(true);
    } else if (cmd == 'x' || cmd == 'X') {
      Serial.println("[SERIAL] 'X' received -> Stopping MPPT Controller (Safe Standby)");
      stopMPPT();
      if (currentScreen == SCREEN_MONITOR) updateMonitoringSolarValues(true);
    } else if (cmd == 'r' || cmd == 'R') {
      Serial.println("[SERIAL] 'R' received -> Resetting Fault Latch");
      resetConverterFault();
      if (currentScreen == SCREEN_MONITOR) updateMonitoringSolarValues(true);
    } else if (cmd == 'o' || cmd == 'O') {
      convCtrl.cvPolarity = (convCtrl.cvPolarity == 1) ? -1 : 1;
      Serial.printf("[SERIAL] CV PWM Polarity toggled to: %+d (%s)\n",
                    convCtrl.cvPolarity,
                    (convCtrl.cvPolarity == 1) ? "NORMAL (+duty increases load)" : "INVERTED (-duty increases load)");
      if (currentScreen == SCREEN_MONITOR) updateMonitoringSolarValues(true);
    } else if (cmd == '+' || cmd == '=') {
      if (currentScreen == SCREEN_SETTINGS) {
        adjustParameter(0, +1);
        drawSolarSettingsScreen();
        Serial.printf("[SETTINGS] Voltage target: %.1fV\n", editSettings.vout_target);
      } else if (currentScreen == SCREEN_BATT_SETTINGS) {
        if (editSettings.batt_cells < 4) {
          editSettings.batt_cells++;
          settingsChanged = true;
          drawBattSettingsScreen();
          Serial.printf("[BATT SETTINGS] Cells: %dS (%.1fV)\n", editSettings.batt_cells, editSettings.batt_cells * 4.2f);
        }
      }
    } else if (cmd == '-' || cmd == '_') {
      if (currentScreen == SCREEN_SETTINGS) {
        adjustParameter(0, -1);
        drawSolarSettingsScreen();
        Serial.printf("[SETTINGS] Voltage target: %.1fV\n", editSettings.vout_target);
      } else if (currentScreen == SCREEN_BATT_SETTINGS) {
        if (editSettings.batt_cells > 1) {
          editSettings.batt_cells--;
          settingsChanged = true;
          drawBattSettingsScreen();
          Serial.printf("[BATT SETTINGS] Cells: %dS (%.1fV)\n", editSettings.batt_cells, editSettings.batt_cells * 4.2f);
        }
      }
    } else if (cmd == 'v' || cmd == 'V') {
      if (currentScreen == SCREEN_SETTINGS) {
        if (saveSettings(editSettings)) {
          settingsChanged = false;
          settingsSaveNotice = true;
          convCtrl.targetVoltageV = activeSettings.vout_target;
          convCtrl.targetCurrentA = fminf(activeSettings.iout_max, PANEL_10W_MAX_CURRENT);
          isBatteryConnected = false;
          digitalWrite(BATT_RELAY_PIN, HIGH);
          stopMPPT();
          Serial.println("[RELAY] Battery STRICTLY disconnected (HIGH) & MPPT stopped after SAVE");
          currentScreen = previousScreen;
          if (currentScreen == SCREEN_BATTERY) drawBatteryMonitoringScreen();
          else if (currentScreen == SCREEN_AC) drawACMonitoringScreen();
          else if (currentScreen == SCREEN_LOAD) drawLoadManagementScreen();
          else { currentScreen = SCREEN_MONITOR; drawSolarMonitoringScreen(); }
        } else {
          drawSolarSettingsScreen();
          Serial.printf("[SETTINGS ERROR] Save failed: %s\n", validationError.c_str());
        }
      } else if (currentScreen == SCREEN_BATT_SETTINGS) {
        editSettings.vout_target = editSettings.batt_cells * 4.2f;
        editSettings.vout_target = roundf(editSettings.vout_target * 10.0f) / 10.0f;
        if (saveSettings(editSettings)) {
          settingsChanged = false;
          convCtrl.targetVoltageV = activeSettings.vout_target;
          convCtrl.targetCurrentA = fminf(activeSettings.iout_max, PANEL_10W_MAX_CURRENT);
          isBatteryConnected = false;
          digitalWrite(BATT_RELAY_PIN, HIGH);
          stopMPPT();
          Serial.printf("[BATT SETTINGS] Saved! Cells: %dS | Target Vout: %.1fV\n",
                        activeSettings.batt_cells, activeSettings.vout_target);
          currentScreen = SCREEN_BATTERY;
          drawBatteryMonitoringScreen();
        } else {
          drawBattSettingsScreen();
          Serial.printf("[BATT SETTINGS ERROR] Save failed: %s\n", validationError.c_str());
        }
      }
    } else if (cmd == 'c' || cmd == 'C') {
      if (currentScreen == SCREEN_SETTINGS || currentScreen == SCREEN_BATT_SETTINGS) {
        isBatteryConnected = false;
        digitalWrite(BATT_RELAY_PIN, HIGH);
        stopMPPT();
        Serial.println("[RELAY] Battery disconnected (HIGH) & MPPT stopped on CANCEL exit");
        currentScreen = previousScreen;
        if (currentScreen == SCREEN_BATTERY) {
          drawBatteryMonitoringScreen();
        } else if (currentScreen == SCREEN_AC) {
          drawACMonitoringScreen();
        } else if (currentScreen == SCREEN_LOAD) {
          drawLoadManagementScreen();
        } else {
          currentScreen = SCREEN_MONITOR;
          drawSolarMonitoringScreen();
        }
        Serial.println("[CANCEL] Returned to previous screen");
      }
    } else if (cmd == 'd' || cmd == 'D') {
      if (currentScreen == SCREEN_SETTINGS) {
        setFactoryDefaults(editSettings);
        settingsChanged = true;
        confirmDefaultsPrompt = false;
        validationError = "";
        drawSolarSettingsScreen();
        Serial.println("[SETTINGS] Defaults restored in edit buffer");
      } else {
        disableConverterPWM(FAULT_NONE);
      }
    }
  }
}

// =====================================================
// SYSTEM RESET REASON DIAGNOSTICS
// =====================================================
void printResetReason() {
  esp_reset_reason_t reason = esp_reset_reason();
  Serial.printf("\n[SYSTEM] ESP32-S3 Boot / Reset Reason: ");
  switch (reason) {
    case ESP_RST_POWERON:   Serial.println("POWERON (Normal cold power-on)"); break;
    case ESP_RST_EXT:       Serial.println("EXT (Reset by external RST pin)"); break;
    case ESP_RST_SW:        Serial.println("SW (Software reset via esp_restart)"); break;
    case ESP_RST_PANIC:     Serial.println("PANIC (Software exception / abort / driver panic)"); break;
    case ESP_RST_INT_WDT:   Serial.println("INT_WDT (Interrupt watchdog reset)"); break;
    case ESP_RST_TASK_WDT:  Serial.println("TASK_WDT (Task watchdog reset)"); break;
    case ESP_RST_WDT:       Serial.println("WDT (Other watchdog reset)"); break;
    case ESP_RST_DEEPSLEEP: Serial.println("DEEPSLEEP (Wake up from deep-sleep)"); break;
    case ESP_RST_BROWNOUT:  Serial.println("BROWNOUT (Hardware Brownout - 3.3V power dip / inrush detected!)"); break;
    case ESP_RST_SDIO:      Serial.println("SDIO (Reset over SDIO)"); break;
    default:                Serial.printf("UNKNOWN (%d)\n", (int)reason); break;
  }
}

// =====================================================
// SCADA WEBSOCKET & TELEMETRY FUNCTIONS
// =====================================================

void setupWiFiAndSockets() {
  Serial.println("\n==================================================");
  Serial.printf("[Network] Initiating Wi-Fi Connection to '%s'\n", ssid);
  Serial.println("==================================================");

  // Set country to India (channels 1-13) so channels 12 & 13 are supported
  WiFi.mode(WIFI_STA);
  wifi_country_t country = { "IN", 1, 13, 20, WIFI_COUNTRY_POLICY_AUTO };
  esp_wifi_set_country(&country);

  // Register ESP-IDF low-level disconnect listener for exact diagnostic reason
  WiFi.onEvent([](WiFiEvent_t event, WiFiEventInfo_t info) {
    if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
      uint8_t reason = info.wifi_sta_disconnected.reason;
      Serial.printf("\n[Network Event] Disconnected (Reason: %d) -> ", reason);
      switch (reason) {
        case 2:   Serial.println("AUTH_EXPIRE (Hotspot kicked client)"); break;
        case 15:  Serial.println("4WAY_HANDSHAKE_TIMEOUT (Wrong password OR phone set to WPA3 instead of WPA2)"); break;
        case 201: Serial.println("NO_AP_FOUND (SSID out of range, phone hotspot slept/turned off, or set to 5GHz)"); break;
        case 202: Serial.println("AUTH_FAIL (Incorrect password! Check password string)"); break;
        case 203: Serial.println("ASSOC_EXPIRE (Association expired)"); break;
        case 204: Serial.println("ASSOC_FAIL (Hotspot denied association. Turn OFF 'Wi-Fi 6' on phone)"); break;
        case 205: Serial.println("HANDSHAKE_TIMEOUT (Turn OFF Protected Management Frames / PMF)"); break;
        default:  Serial.printf("Error code %d\n", reason); break;
      }
    }
  });

  // Perform quick active scan to find target hotspot and capture channel & BSSID
  Serial.println("[Network] Scanning 2.4GHz spectrum for target hotspot...");
  int n = WiFi.scanNetworks(false, false);
  int targetChannel = 0;
  uint8_t targetBssid[6];
  bool targetFound = false;

  if (n <= 0) {
    Serial.println("[Network] No Wi-Fi networks found. Check 2.4GHz bands.");
  } else {
    Serial.printf("[Network] %d Wi-Fi network(s) detected:\n", n);
    for (int i = 0; i < n; ++i) {
      String foundSsid = WiFi.SSID(i);
      Serial.printf("  [%02d] SSID: %-28s | Ch: %2d | RSSI: %4d dBm\n",
                    i + 1, foundSsid.c_str(), WiFi.channel(i), WiFi.RSSI(i));
      if (foundSsid == ssid) {
        targetChannel = WiFi.channel(i);
        memcpy(targetBssid, WiFi.BSSID(i), 6);
        targetFound = true;
      }
    }
  }
  WiFi.scanDelete();

  if (targetFound) {
    Serial.printf("\n[Network] LOCKED TARGET: '%s' on Channel %d (%02X:%02X:%02X:%02X:%02X:%02X)\n",
                  ssid, targetChannel,
                  targetBssid[0], targetBssid[1], targetBssid[2],
                  targetBssid[3], targetBssid[4], targetBssid[5]);
    Serial.println("[Network] Direct connecting with channel/BSSID lock...");
    WiFi.begin(ssid, password, targetChannel, targetBssid);
  } else {
    Serial.printf("\n[Network] WARNING: TARGET '%s' NOT SEEN IN 2.4GHz SCAN!\n", ssid);
    Serial.println("[Network] -> Check if phone Hotspot automatically turned OFF due to idle timeout.");
    Serial.println("[Network] -> Check if phone Hotspot is set to 5GHz Band instead of 2.4GHz Band.");
    Serial.println("[Network] Attempting standard discovery fallback...");
    WiFi.begin(ssid, password);
  }

  unsigned long startAttemptTime = millis();
  const unsigned long wifiTimeoutMs = 15000; // 15-second timeout for mobile hotspot DHCP

  while (WiFi.status() != WL_CONNECTED && (millis() - startAttemptTime < wifiTimeoutMs)) {
    delay(500);
    Serial.print(".");
  }

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("\n[Network] Wi-Fi Connection Failed. Starting Offline Mode.");
    Serial.print("[Network] Diagnostic Status: ");
    switch (WiFi.status()) {
      case WL_NO_SSID_AVAIL:
        Serial.println("WL_NO_SSID_AVAIL (Network not found - likely a 5GHz issue)");
        break;
      case WL_CONNECT_FAILED:
        Serial.println("WL_CONNECT_FAILED (Connection failed)");
        break;
      case WL_IDLE_STATUS:
        Serial.println("WL_IDLE_STATUS");
        break;
      case WL_DISCONNECTED:
        Serial.println("WL_DISCONNECTED (Check password or phone hotspot WPA3/Wi-Fi 6 settings)");
        break;
      default:
        Serial.printf("Status Code %d\n", WiFi.status());
        break;
    }
    return;
  }

  Serial.println("\n[Network] Wi-Fi Connected!");

  // Connect to the Node.js server on port 3000 using strict Socket.io v4 path
  webSocket.begin(server_ip, 3000, "/socket.io/?EIO=4&transport=websocket");
  webSocket.onEvent([](WStype_t type, uint8_t * payload, size_t length) {
    if (type == WStype_CONNECTED) {
      Serial.println("[WebSocket] Connected to SCADA Dashboard!");
    }
  });
}

void sendTelemetryToDashboard() {
  if (millis() - lastSocketUpdate < 1000) return; // Broadcast every 1 second
  lastSocketUpdate = millis();

  StaticJsonDocument<2048> doc;

  // Map physical ESP32 variables to the Dashboard JSON schema
  doc["mppt_state"] = getConverterStateStr(convCtrl.state);
  doc["fault_reason"] = getFaultReasonStr(convCtrl.faultReason);
  doc["batt_relay_connected"] = isBatteryConnected;
  doc["batt_cells_config"] = activeSettings.batt_cells;
  doc["vout_target"] = activeSettings.vout_target;
  doc["iout_max"] = activeSettings.iout_max;
  
  doc["ina_in_ok"] = (inputSensorDetected && liveSolar.sensorAvailable);
  doc["solar_v"] = liveSolar.sensorAvailable ? liveSolar.solarVoltageV : 0.0;
  doc["solar_a"] = liveSolar.sensorAvailable ? liveSolar.solarCurrentA : 0.0;
  doc["solar_w"] = liveSolar.sensorAvailable ? liveSolar.solarPowerW : 0.0;

  doc["ina_out_ok"] = (outputSensorDetected && liveOutput.sensorAvailable);
  doc["mppt_v"] = liveOutput.sensorAvailable ? liveOutput.outputVoltageV : 0.0;
  doc["mppt_a"] = liveOutput.sensorAvailable ? liveOutput.outputCurrentA : 0.0;
  doc["mppt_w"] = liveOutput.sensorAvailable ? liveOutput.outputPowerW : 0.0;
  
  float eff = 0.0;
  if (liveSolar.solarPowerW >= activeSettings.pin_min && liveOutput.outputPowerW >= 0.0) {
    eff = (liveOutput.outputPowerW / liveSolar.solarPowerW) * 100.0;
    if (eff > 100.0) eff = 100.0;
  }
  doc["efficiency"] = eff;
  doc["cv_duty"] = convCtrl.cvDuty;
  doc["cc_duty"] = convCtrl.ccDuty;
  doc["cv_stable"] = (convCtrl.cvStableStartMs != 0);

  doc["batt_v"] = liveBattery.packVoltageV;
  doc["batt_soc"] = liveBattery.socPercent;
  doc["cells_available"] = liveBattery.cellSensorsAvailable;
  
  doc["cell_1_v"] = liveBattery.cellVoltageV[0];
  doc["cell_2_v"] = liveBattery.cellVoltageV[1];
  doc["cell_3_v"] = liveBattery.cellVoltageV[2];
  doc["cell_4_v"] = liveBattery.cellVoltageV[3];

  doc["pzem_online"] = liveAC.sensorAvailable;
  doc["ac_v"] = liveAC.acVoltageV;
  doc["ac_a"] = liveAC.acCurrentA;
  doc["ac_w"] = liveAC.acPowerW;
  doc["ac_freq"] = liveAC.frequencyHz;
  doc["ac_pf"] = liveAC.powerFactor;
  doc["ac_kwh"] = liveAC.energyKWh;

  // Relays
  doc["relay_1_low"] = false;
  doc["relay_2_med"] = true;
  doc["relay_3_high"] = true;

  // Simulation & Economic Arbitrage Telemetry
  doc["ac_load_w"] = dummy_ac_load_w;
  doc["est_temp_c"] = est_heatsink_temp_c;
  doc["total_savings"] = total_savings_inr;

  char jsonBuffer[2048];
  serializeJson(doc, jsonBuffer);
  String socketIoMsg = "42[\"esp32_data\"," + String(jsonBuffer) + "]";
  webSocket.sendTXT(socketIoMsg);
}

// =====================================================
// ARDUINO SETUP & LOOP
// =====================================================

void setup() {
  Serial.begin(115200);
  delay(100);
  printResetReason();

  // Deselect both SPI device CS pins immediately to ensure a clean bus state
  pinMode(5, OUTPUT);
  digitalWrite(5, HIGH);              // TFT CS inactive
  pinMode(TOUCH_CS_PIN, OUTPUT);
  digitalWrite(TOUCH_CS_PIN, HIGH);   // Touch CS inactive

  // Initialize Load/Battery Protection Relay (default HIGH: Disconnected/Safe state)
  pinMode(BATT_RELAY_PIN, OUTPUT);
  digitalWrite(BATT_RELAY_PIN, HIGH);
  isBatteryConnected = false;
  Serial.printf("[RELAY] Battery Relay Initialized on GPIO %d -> DISCONNECTED (HIGH / Safe State)\n", BATT_RELAY_PIN);

  // Step 1: Initialize only the TFT display
  initDisplay();

  // Step 2: Draw background, logo emblem, wordmark, version, status, and progress track
  drawBootScreen();

  // Step 3: Animate progress bar from 0% to 100% and show SYSTEM READY at completion
  animateProgressBar();

  // Pause briefly so the completed boot screen with SYSTEM READY is visible
  delay(1200);

  // Load persistent settings from NVS Preferences
  loadSettings();

  // Initialize HR2046 touch controller on shared SPI bus
  initTouch();

  // Step 4: Initialize INA219 I2C sensor on dedicated SDA/SCL pins
  initSolarSensor();

  // Step 5: Initialize 3S battery ADC pins and perform initial measurement
  initBatterySensors();
  updateBatteryMeasurements();

  // Step 6: Initialize PZEM-004T V3.0 AC sensor on dedicated hardware UART1
  initACSensor();

  // Step 7: Initialize Buck Converter CV/CC PWM pins in safe disabled state
  initConverterPWM();

  // START WI-FI
  setupWiFiAndSockets();

  // Transition to Solar Monitoring page
  currentScreen = SCREEN_MONITOR;
  drawSolarMonitoringScreen();
}

void loop() {
  // 1. Check Serial interface for testing navigation & parameters
  handleSerialCommands();

  // 2. Poll HR2046 touch controller with debouncing, pressure gating & bilinear calibration
  processTouchInput();

  // 3. Poll INA219 sensor non-blocking and update live measurements & monitoring UI
  updateSolarMeasurements();

  // 4. Update Buck Converter CV/CC safety interlocks and feedback monitoring
  updateConverterControl();

  // 5. Poll 3S battery cell ADC channels and update battery measurements & UI
  updateBatteryMeasurements();

  // 6. Poll PZEM-004T V3.0 AC energy meter non-blocking and update AC monitoring UI
  updateACMeasurements();

  // -------------------------------------------------------------
  // SIMULATION PHYSICS & ECONOMIC ARBITRAGE INFERENCE
  // -------------------------------------------------------------
  float solar_w = liveSolar.sensorAvailable ? liveSolar.solarPowerW : (liveSolar.solarVoltageV * liveSolar.solarCurrentA);
  float mppt_w = liveOutput.sensorAvailable ? liveOutput.outputPowerW : (liveOutput.outputVoltageV * liveOutput.outputCurrentA);

  // 1. PZEM-004T Dummy AC Load (12-0-12 2A Transformer = 48W max)
  // Fluctuates realistically between 44W and 48W
  float dummy_ac_load_w = 46.0 + (random(-20, 21) / 10.0); 
  ::dummy_ac_load_w = dummy_ac_load_w;

  // 2. Simulated Thermal Inference
  float power_loss_w = solar_w - mppt_w;
  if (power_loss_w < 0) power_loss_w = 0;
  float est_heatsink_temp_c = 25.0 + (power_loss_w * 1.2); // 1.2°C rise per Watt lost
  ::est_heatsink_temp_c = est_heatsink_temp_c;

  // 3. Microgrid Economic Arbitrage (Savings Tracker)
  unsigned long current_time = millis();
  if (current_time - last_calc_time >= 1000) { // Calculate every 1 second
      float saved_kwh_this_second = (dummy_ac_load_w / 1000.0) / 3600.0;
      total_savings_inr += (saved_kwh_this_second * RATE_PER_KWH);
      last_calc_time = current_time;
  }

  // SEND LIVE DATA TO DASHBOARD
  webSocket.loop();
  sendTelemetryToDashboard();

  delay(15);
}
