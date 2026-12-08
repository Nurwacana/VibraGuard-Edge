#pragma once
#include <Arduino.h>

// ============================================================
// VibraGuard-Edge Hardware Pinout (ESP32 DevKit v1)
// ============================================================
// I2C Bus 0 (Wire): INA219 Current & Bus Voltage (12V / 24V)
constexpr uint8_t PIN_INA_SDA = 21;
constexpr uint8_t PIN_INA_SCL = 22;

// I2C Bus 1 (Wire1): SparkFun LSM6DSO Vibration Sensor
constexpr uint8_t PIN_IMU_SDA = 26;
constexpr uint8_t PIN_IMU_SCL = 27;

// Motor Driver BTN7970B (PWM + 2 DIR)
constexpr uint8_t PIN_MOTOR_PWM  = 25;
constexpr uint8_t PIN_MOTOR_DIR1 = 33;
constexpr uint8_t PIN_MOTOR_DIR2 = 32;

// Built-in Status & Alarm Indicator (ESP32 DevKit v1)
constexpr uint8_t PIN_STATUS_LED  = 2;   // Built-in blue LED (fast blink = alarm, solid = WSS OK)

// ============================================================
// Motor BTN7970B LEDC PWM Configuration (Target ~500 RPM)
// ============================================================
constexpr uint8_t  PWM_CHANNEL       = 0;
constexpr uint32_t PWM_FREQ_HZ       = 20000;  // 20 kHz silent PWM
constexpr uint8_t  PWM_RESOLUTION    = 8;      // 0..255
constexpr uint16_t TARGET_RPM        = 500;    // 500 RPM -> 8.33 Hz fundamental
constexpr uint8_t  MOTOR_DEFAULT_PWM = 128;    // Tune via Serial/MQTT "PWM:<0-255>"

// ============================================================
// SparkFun LSM6DSO & Edge FFT / RMS Configuration
// ============================================================
constexpr uint16_t FFT_SAMPLES           = 512;     // 512-pt @ 1660 Hz = 3.24 Hz/bin (~308 ms window)
constexpr uint16_t RMS_WINDOW_SAMPLES    = 128;     // Fast 128-sample (~77 ms) RMS response
constexpr uint16_t NEW_SAMPLES_PER_FRAME = 28;      // 28 * 602us = 16.8 ms -> ~59 FPS!
constexpr uint8_t  WAVE_PREVIEW_POINTS   = 28;      // 1:1 fresh samples per frame for USB
constexpr uint8_t  FFT_LOG_POINTS        = 56;      // 56 log-spaced FFT bins (5..830 Hz)
constexpr double   SAMPLING_FREQ_HZ      = 1660.0;  // 1660 Hz ODR -> Nyquist 830 Hz (ideal 500-2000 RPM)
constexpr uint32_t SAMPLE_PERIOD_US = static_cast<uint32_t>(1000000.0 / SAMPLING_FREQ_HZ);
constexpr uint8_t  ACCEL_RANGE_G    = 4;       // +/- 4g
constexpr uint16_t ACCEL_ODR_HZ     = 1660;    // LSM6DSO 1660 Hz ODR with internal anti-aliasing
constexpr uint8_t  TOP_FFT_PEAKS    = 3;       // Log top 3 dominant vibration frequencies
constexpr double   ACCEL_SENS_G_LSB = 0.000122; // +/-4g sensitivity: 0.122 mg/LSB
constexpr double   GRAVITY_MM_S2    = 9806.65;  // 1g in mm/s^2 for ISO 20816 velocity RMS

// ============================================================
// Edge Protection Thresholds & Multi-Method Anomaly Detection
// ============================================================
constexpr double  WARN_RMS_G          = 1.0;   // Static Warning RMS (g)
constexpr double  DANGER_RMS_G        = 2.0;   // Static Danger / Auto-cutoff RMS (2.0 g)
constexpr uint8_t DANGER_STREAK_LIMIT = 10;    // ~170 ms sustained @ 59 FPS before trip
constexpr double  CREST_WARN_LIMIT    = 4.0;   // Crest Factor (Peak/RMS) Warning
constexpr double  CREST_DANGER_LIMIT  = 6.0;   // Crest Factor Danger (sharp impact)
constexpr double  BASE_WARN_MULT      = 2.0;   // Baseline RMS Warning multiplier
constexpr double  BASE_DANGER_MULT    = 3.2;   // Baseline RMS Danger multiplier
constexpr double  FUSION_MULT         = 1.6;   // Sensor Fusion (RMS & Current) multiplier
constexpr double  CURR_ANOM_MULT      = 1.8;   // Current Anomaly vs calibrated baseline multiplier
constexpr double  OVERCURRENT_MA      = 1500.0;// Overcurrent cutoff threshold (mA)
constexpr uint8_t STALL_MIN_PWM       = 80;    // Min PWM where stall detection applies
constexpr uint8_t CALIB_STEPS         = 11;    // 0%, 10%, 20%, ..., 100% PWM sweep

// ============================================================
// Network & iotku.org WebSocket Secure (WSS)
// ============================================================
constexpr char     IOTKU_HOST[]         = "iotku.org";
constexpr uint16_t IOTKU_WSS_PORT       = 443;
constexpr char     IOTKU_TELEMETRY_ID[] = "00868";   // VibraGuard_Telemetry
constexpr char     IOTKU_COMMAND_ID[]   = "00870";   // VibraGuard_Command
constexpr char     DEFAULT_PASSKEY[]    = "123123";  // Account passkey

constexpr uint32_t USB_BAUD_RATE          = 921600;  // Max stable USB-UART baud (~50 FPS)
constexpr uint32_t USB_STREAM_INTERVAL_MS = 0;       // Free-running ~59 FPS sliding window
constexpr uint32_t TELEMETRY_INTERVAL_MS  = 1000;    // 1 second iotku.org WSS publish
constexpr uint32_t WIFI_PORTAL_TIMEOUT_S  = 20;
