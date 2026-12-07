#pragma once
#include <Arduino.h>

// ============================================================
// VibraGuard-Edge Hardware Pinout (ESP32 DevKit v1)
// ============================================================
constexpr uint8_t PIN_I2C_SDA     = 21;
constexpr uint8_t PIN_I2C_SCL     = 22;
constexpr uint8_t PIN_MOTOR_RELAY = 26;  // Active HIGH relay / MOSFET gate
constexpr uint8_t PIN_BUZZER      = 27;  // Active HIGH buzzer / alarm LED
constexpr uint8_t PIN_STATUS_LED  = 2;   // Built-in blue LED

// ============================================================
// SparkFun LSM6DSO & Edge FFT / RMS Configuration
// ============================================================
constexpr uint16_t FFT_SAMPLES      = 256;
constexpr double   SAMPLING_FREQ_HZ = 500.0;   // 2000 us/sample -> Nyquist 250 Hz
constexpr uint32_t SAMPLE_PERIOD_US = static_cast<uint32_t>(1000000.0 / SAMPLING_FREQ_HZ);
constexpr uint8_t  ACCEL_RANGE_G    = 4;       // +/- 4g
constexpr uint16_t ACCEL_ODR_HZ     = 833;     // Sensor internal ODR >= sampling rate

// ============================================================
// Edge Protection Thresholds (Tune after baseline test)
// ============================================================
constexpr double  WARN_RMS_G          = 0.15;  // Warning vibration level (g)
constexpr double  DANGER_RMS_G        = 0.35;  // Danger / Auto-cutoff level (g)
constexpr uint8_t DANGER_STREAK_LIMIT = 2;     // Consecutive windows before trip

// ============================================================
// Network & MQTT over WSS (iotku.org)
// ============================================================
constexpr char     MQTT_BROKER[]      = "iotku.org";
constexpr uint16_t MQTT_WSS_PORT      = 443;
constexpr char     MQTT_WS_PATH[]     = "/mqtt";
constexpr char     MQTT_DEVICE_ID[]   = "VibraGuard-node01";
constexpr char     MQTT_USERNAME[]    = "vibraguard";
constexpr char     DEFAULT_PASSKEY[]  = "vibraguard-passkey";

constexpr char TOPIC_TELEMETRY[] = "vibraguard/node01/telemetry";
constexpr char TOPIC_COMMAND[]   = "vibraguard/node01/command";

constexpr uint32_t TELEMETRY_INTERVAL_MS = 1000;
constexpr uint32_t WIFI_PORTAL_TIMEOUT_S = 60;
