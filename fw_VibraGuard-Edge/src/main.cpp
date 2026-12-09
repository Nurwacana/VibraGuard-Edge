#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <Preferences.h>
#include <WiFiManager.h>
#include <WebSocketsClient.h>
#include <ArduinoJson.h>
#include <mbedtls/base64.h>
#include <SparkFunLSM6DSO.h>
#include <Adafruit_INA219.h>
#include <arduinoFFT.h>

#include "config.h"

// ============================================================
// Global Objects
// ============================================================
LSM6DSO myIMU;
Adafruit_INA219 ina219;
bool imuReady = false;
bool inaReady = false;

double ringBuf[FFT_SAMPLES] = {0.0};
double vReal[FFT_SAMPLES];
double vImag[FFT_SAMPLES];
float  wavePreview[WAVE_PREVIEW_POINTS]; // 32 fresh points/frame for 60 FPS USB Studio
ArduinoFFT<double> FFT(vReal, vImag, FFT_SAMPLES, SAMPLING_FREQ_HZ);

WebSocketsClient wsTelemetry;
WebSocketsClient wsCommand;
Preferences prefs;

// Runtime-Configurable Parameters (Persisted in NVS)
struct RuntimeConfig {
    char     iotkuHost[64];
    char     telemetryId[16];
    char     commandId[16];
    char     passkey[48];
    uint32_t telemetryMs;
    double   warnRmsG;
    double   dangerRmsG;
    uint8_t  dangerStreakLimit;
    uint8_t  defaultPwm;
    bool     enThresh;
    bool     enBaseline;
    bool     enCrest;
    bool     enFusion;
    bool     enOvercurrent;
    bool     enStall;
    bool     enCurrAnom;
    double   baseWarnMult;
    double   baseDangerMult;
    double   crestWarn;
    double   crestDanger;
    double   fusionMult;
    double   overcurrentMa;
    double   currAnomMult;
    bool     calibValid;
    float    baseRms[CALIB_STEPS];
    float    baseCurr[CALIB_STEPS];
};

RuntimeConfig cfg;
WiFiManager wm;
WiFiManagerParameter* customPasskeyParam = nullptr;
bool shouldSaveConfig = false;
bool wssStarted = false;
bool wifiConnecting = false;
bool apPortalStarted = false;
uint32_t wifiConnectStartMs = 0;
uint32_t lastWifiRetryMs = 0;
bool wsTelemetryConnected = false;
bool wsCommandConnected = false;

// Forward declarations
void saveConfigToNvs();
void sendConfigToUsb();
void publishConfigToCloud();
void runBaselineCalibration();

// Motor & Alarm State
bool motorState = false;
bool motorReverse = false;
uint8_t motorPwm = MOTOR_DEFAULT_PWM;
uint8_t currentAppliedPwm = 0;
uint32_t lastRampMs = 0;
bool alarmState = false;
uint8_t dangerStreak = 0;

// Vibration Metrics
double lastRmsG = 0.0;
double lastVelRmsMmS = 0.0; // ISO 10816 / 20816 Velocity RMS (mm/s)
double lastCrestFactor = 1.0;
double topFreqHz[TOP_FFT_PEAKS] = {0.0};
double topMag[TOP_FFT_PEAKS] = {0.0};
uint8_t lastStatusCode = 0; // 0=NORMAL, 1=WARNING, 2=DANGER, 3=OVERCURRENT, 4=MOTOR_STALL
const char* lastStatus = "NORMAL";

// Power Metrics (INA219)
float busVoltageV = 0.0f;
float currentMa = 0.0f;
float powerMw = 0.0f;

uint32_t lastUsbStreamMs = 0;
uint32_t lastTelemetryMs = 0;

// ============================================================
// BTN7970B Motor Driver & Alarm Helpers (with Soft-Start Ramp)
// ============================================================
void applyActuators(bool immediateStop = false) {
    uint8_t targetPwm = (motorState && !alarmState) ? motorPwm : 0;
    if (immediateStop || alarmState) {
        currentAppliedPwm = 0;
    }
    if (currentAppliedPwm > 0 || (motorState && !alarmState)) {
        digitalWrite(PIN_MOTOR_DIR1, motorReverse ? LOW : HIGH);
        digitalWrite(PIN_MOTOR_DIR2, motorReverse ? HIGH : LOW);
    } else {
        digitalWrite(PIN_MOTOR_DIR1, LOW);
        digitalWrite(PIN_MOTOR_DIR2, LOW);
    }
    ledcWrite(PWM_CHANNEL, currentAppliedPwm);
    (void)targetPwm;
}

void updateStatusLed() {
    if (alarmState) {
        // Fast blink (150ms) on built-in GPIO 2 LED when alarm/cutoff is active
        digitalWrite(PIN_STATUS_LED, ((millis() / 150) % 2) ? HIGH : LOW);
    } else if (wsTelemetryConnected && wsCommandConnected) {
        digitalWrite(PIN_STATUS_LED, HIGH);
    } else {
        // Slow heartbeat (1000ms) when offline
        digitalWrite(PIN_STATUS_LED, ((millis() / 1000) % 2) ? HIGH : LOW);
    }
}

void updateMotorRamp() {
    if (alarmState) {
        if (currentAppliedPwm != 0) applyActuators(true);
        return;
    }
    uint32_t now = millis();
    if (now - lastRampMs < 15) return; // Smooth ~15ms per step (~0.75s full 0->255 ramp)
    lastRampMs = now;

    uint8_t targetPwm = motorState ? motorPwm : 0;
    if (currentAppliedPwm == targetPwm) return;

    const uint8_t step = 5;
    if (currentAppliedPwm < targetPwm) {
        currentAppliedPwm = (targetPwm - currentAppliedPwm > step) ? (currentAppliedPwm + step) : targetPwm;
    } else {
        currentAppliedPwm = (currentAppliedPwm - targetPwm > step) ? (currentAppliedPwm - step) : targetPwm;
    }
    applyActuators();
}

void setMotor(bool on, const char* source) {
    if (on && alarmState) {
        Serial.printf("{\"type\":\"log\",\"msg\":\"[%s] Motor ON blocked: alarm active! Send RESET first.\"}\n", source);
        return;
    }
    motorState = on;
    applyActuators();
    Serial.printf("{\"type\":\"log\",\"msg\":\"[%s] Motor -> %s (PWM=%u, target ~%u RPM, dir=%s)\"}\n",
                  source,
                  motorState ? "ON" : "OFF",
                  motorPwm,
                  TARGET_RPM,
                  motorReverse ? "REV" : "FWD");
}

void setMotorPwm(uint8_t pwmVal, const char* source) {
    motorPwm = pwmVal;
    applyActuators();
    Serial.printf("{\"type\":\"log\",\"msg\":\"[%s] Motor PWM -> %u/255\"}\n", source, motorPwm);
}

void resetAlarm(const char* source) {
    alarmState = false;
    dangerStreak = 0;
    applyActuators();
    Serial.printf("{\"type\":\"log\",\"msg\":\"[%s] Alarm RESET\"}\n", source);
}

// ============================================================
// INA219 Power Acquisition (12V / 24V Bus)
// ============================================================
void readPowerMetrics() {
    if (!inaReady) {
        busVoltageV = 0.0f;
        currentMa = 0.0f;
        powerMw = 0.0f;
        return;
    }
    busVoltageV = ina219.getBusVoltage_V();
    currentMa = ina219.getCurrent_mA();
    powerMw = ina219.getPower_mW();
}

// ============================================================
// Edge Vibration Acquisition (6.66 kHz) + RMS + Top-3 FFT
// ============================================================
void extractTopFftPeaks() {
    for (uint8_t k = 0; k < TOP_FFT_PEAKS; k++) {
        topFreqHz[k] = 0.0;
        topMag[k] = 0.0;
    }

    const uint16_t halfBins = FFT_SAMPLES / 2;
    const double binWidthHz = SAMPLING_FREQ_HZ / static_cast<double>(FFT_SAMPLES);

    for (uint16_t i = 1; i < halfBins; i++) {
        double mag = vReal[i];
        double freq = i * binWidthHz;

        for (uint8_t k = 0; k < TOP_FFT_PEAKS; k++) {
            if (mag > topMag[k]) {
                for (int8_t shift = TOP_FFT_PEAKS - 1; shift > k; shift--) {
                    topMag[shift] = topMag[shift - 1];
                    topFreqHz[shift] = topFreqHz[shift - 1];
                }
                topMag[k] = mag;
                topFreqHz[k] = freq;
                break;
            }
        }
    }
}

void acquireAndAnalyzeVibration() {
    if (!imuReady) {
        lastRmsG = 0.0;
        for (uint8_t k = 0; k < TOP_FFT_PEAKS; k++) {
            topFreqHz[k] = 0.0;
            topMag[k] = 0.0;
        }
        memset(wavePreview, 0, sizeof(wavePreview));
        lastStatus = "NO_SENSOR";
        return;
    }

    // Shift sliding ring buffer left by NEW_SAMPLES_PER_FRAME
    const uint16_t keepCount = FFT_SAMPLES - NEW_SAMPLES_PER_FRAME;
    memmove(ringBuf, ringBuf + NEW_SAMPLES_PER_FRAME, keepCount * sizeof(double));

    uint8_t raw[6];
    for (uint16_t i = 0; i < NEW_SAMPLES_PER_FRAME; i++) {
        uint32_t tStart = micros();

        // Single 6-byte I2C burst read from OUTX_L_A (0x28) for 6.66 kHz speed
        myIMU.readMultipleRegisters(raw, 0x28, 6);
        int16_t rx = static_cast<int16_t>((raw[1] << 8) | raw[0]);
        int16_t ry = static_cast<int16_t>((raw[3] << 8) | raw[2]);
        int16_t rz = static_cast<int16_t>((raw[5] << 8) | raw[4]);

        double ax = rx * ACCEL_SENS_G_LSB;
        double ay = ry * ACCEL_SENS_G_LSB;
        double az = rz * ACCEL_SENS_G_LSB;

        ringBuf[keepCount + i] = sqrt(ax * ax + ay * ay + az * az);

        while (micros() - tStart < SAMPLE_PERIOD_US) {
            // Uniform 150 us sampling interval (6.66 kHz)
        }
    }

    // Compute mean over full 512-sample FFT window
    double sumMag = 0.0;
    for (uint16_t i = 0; i < FFT_SAMPLES; i++) {
        sumMag += ringBuf[i];
    }
    double meanMag = sumMag / FFT_SAMPLES;

    for (uint16_t i = 0; i < FFT_SAMPLES; i++) {
        vReal[i] = ringBuf[i] - meanMag;
        vImag[i] = 0.0;
    }

    // Fast RMS & Peak (for Crest Factor) over newest RMS_WINDOW_SAMPLES (~77 ms)
    const uint16_t rmsStart = FFT_SAMPLES - RMS_WINDOW_SAMPLES;
    double sumSq = 0.0;
    double peakAc = 0.0;
    for (uint16_t i = rmsStart; i < FFT_SAMPLES; i++) {
        sumSq += vReal[i] * vReal[i];
        double av = fabs(vReal[i]);
        if (av > peakAc) peakAc = av;
    }
    lastRmsG = sqrt(sumSq / RMS_WINDOW_SAMPLES);
    lastCrestFactor = (lastRmsG > 0.002) ? (peakAc / lastRmsG) : 1.0;

    // 1:1 newest 28 AC samples for crisp waveform
    for (uint8_t p = 0; p < WAVE_PREVIEW_POINTS; p++) {
        wavePreview[p] = static_cast<float>(vReal[keepCount + p]);
    }

    // Compute FFT & normalize magnitudes to true acceleration (g)
    FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);
    FFT.compute(FFTDirection::Forward);
    FFT.complexToMagnitude();
    const double normFactor = static_cast<double>(FFT_SAMPLES) * 0.5;
    const double binHz = SAMPLING_FREQ_HZ / static_cast<double>(FFT_SAMPLES);
    double velSumSq = 0.0;
    for (uint16_t i = 0; i < FFT_SAMPLES / 2; i++) {
        vReal[i] /= normFactor;
        double f = i * binHz;
        // Integrate acceleration (g) -> velocity (mm/s) over 5..830 Hz ISO band
        if (f >= 5.0) {
            double vPeak = (vReal[i] * GRAVITY_MM_S2) / (2.0 * PI * f);
            velSumSq += 0.5 * vPeak * vPeak;
        }
    }
    lastVelRmsMmS = sqrt(velSumSq);
    extractTopFftPeaks();

    // Multi-Method Edge Anomaly & Fault Evaluation
    // Codes: 0=NORMAL, 1=WARNING, 2=DANGER, 3=OVERCURRENT, 4=MOTOR_STALL
    uint8_t faultCode = 0;

    // 1. Static Threshold Method
    if (cfg.enThresh) {
        if (lastRmsG >= cfg.dangerRmsG) faultCode = 2;
        else if (lastRmsG >= cfg.warnRmsG && faultCode < 1) faultCode = 1;
    }

    // 2. Calibrated 0-100% PWM Baseline Method
    if (cfg.enBaseline && cfg.calibValid && motorState) {
        float pct = (currentAppliedPwm / 255.0f) * (CALIB_STEPS - 1);
        uint8_t idx0 = static_cast<uint8_t>(floorf(pct));
        uint8_t idx1 = min<uint8_t>(idx0 + 1, CALIB_STEPS - 1);
        float frac = pct - idx0;
        double expRms = cfg.baseRms[idx0] * (1.0f - frac) + cfg.baseRms[idx1] * frac;
        double warnLim = max(expRms * cfg.baseWarnMult, expRms + 0.08);
        double dngLim  = max(expRms * cfg.baseDangerMult, expRms + 0.20);
        if (lastRmsG >= dngLim && faultCode < 2) faultCode = 2;
        else if (lastRmsG >= warnLim && faultCode < 1) faultCode = 1;
    }

    // 3. Crest Factor Method (impacts / bearing / gear knocks)
    if (cfg.enCrest && motorState && lastRmsG > 0.02) {
        if (lastCrestFactor >= cfg.crestDanger && faultCode < 2) faultCode = 2;
        else if (lastCrestFactor >= cfg.crestWarn && faultCode < 1) faultCode = 1;
    }

    // 4. Sensor Fusion (Vibration + INA219 Current)
    if (cfg.enFusion && cfg.calibValid && inaReady && motorState) {
        float pct = (currentAppliedPwm / 255.0f) * (CALIB_STEPS - 1);
        uint8_t idx0 = static_cast<uint8_t>(floorf(pct));
        uint8_t idx1 = min<uint8_t>(idx0 + 1, CALIB_STEPS - 1);
        float frac = pct - idx0;
        double expRms  = cfg.baseRms[idx0] * (1.0f - frac) + cfg.baseRms[idx1] * frac;
        double expCurr = cfg.baseCurr[idx0] * (1.0f - frac) + cfg.baseCurr[idx1] * frac;
        if (lastRmsG > max(expRms * cfg.fusionMult, expRms + 0.05) &&
            fabsf(currentMa) > max(expCurr * cfg.fusionMult, expCurr + 120.0)) {
            if (faultCode < 2) faultCode = 2;
        }
    }

    // 5. Overcurrent Detection (INA219)
    if (cfg.enOvercurrent && inaReady && motorState) {
        double absCurr = fabsf(currentMa);
        double ocLimit = cfg.overcurrentMa;
        if (cfg.calibValid) {
            float pct = (currentAppliedPwm / 255.0f) * (CALIB_STEPS - 1);
            uint8_t idx0 = static_cast<uint8_t>(floorf(pct));
            uint8_t idx1 = min<uint8_t>(idx0 + 1, CALIB_STEPS - 1);
            float frac = pct - idx0;
            double expCurr = cfg.baseCurr[idx0] * (1.0f - frac) + cfg.baseCurr[idx1] * frac;
            ocLimit = min(ocLimit, max(expCurr * 2.2, expCurr + 350.0));
        }
        if (absCurr >= ocLimit) {
            faultCode = 3; // OVERCURRENT
        }
    }

    // 6. Motor Stall Detection (High PWM + High Current + Near-Zero Vibration)
    if (cfg.enStall && inaReady && motorState && currentAppliedPwm >= STALL_MIN_PWM) {
        double absCurr = fabsf(currentMa);
        double minSpinVib = 0.015;
        double stallCurr  = 350.0;
        if (cfg.calibValid) {
            float pct = (currentAppliedPwm / 255.0f) * (CALIB_STEPS - 1);
            uint8_t idx0 = static_cast<uint8_t>(floorf(pct));
            uint8_t idx1 = min<uint8_t>(idx0 + 1, CALIB_STEPS - 1);
            float frac = pct - idx0;
            double expRms  = cfg.baseRms[idx0] * (1.0f - frac) + cfg.baseRms[idx1] * frac;
            double expCurr = cfg.baseCurr[idx0] * (1.0f - frac) + cfg.baseCurr[idx1] * frac;
            minSpinVib = max(0.010, expRms * 0.35);
            stallCurr  = max(250.0, expCurr * 1.5);
        }
        if (absCurr >= stallCurr && lastRmsG < minSpinVib) {
            faultCode = 4; // MOTOR_STALL
        }
    }

    // 7. Current Anomaly Detection (vs Calibrated 0-100% Baseline Current)
    if (cfg.enCurrAnom && cfg.calibValid && inaReady && motorState && currentAppliedPwm >= 40) {
        float pct = (currentAppliedPwm / 255.0f) * (CALIB_STEPS - 1);
        uint8_t idx0 = static_cast<uint8_t>(floorf(pct));
        uint8_t idx1 = min<uint8_t>(idx0 + 1, CALIB_STEPS - 1);
        float frac = pct - idx0;
        double expCurr = cfg.baseCurr[idx0] * (1.0f - frac) + cfg.baseCurr[idx1] * frac;
        double absCurr = fabsf(currentMa);
        bool tooHigh = absCurr >= max(expCurr * cfg.currAnomMult, expCurr + 120.0);
        bool tooLow  = (expCurr > 120.0) && (absCurr < expCurr * 0.35);
        if ((tooHigh || tooLow) && faultCode < 3) {
            faultCode = 5; // CURRENT_ANOMALY
        }
    }

    lastStatusCode = faultCode;
    static const char* const STATUS_NAMES[] = {"NORMAL", "WARNING", "DANGER", "OVERCURRENT", "MOTOR_STALL", "CURRENT_ANOMALY"};
    lastStatus = STATUS_NAMES[faultCode];

    if (faultCode >= 2) {
        if (dangerStreak < 255) {
            dangerStreak++;
        }
        if (dangerStreak >= cfg.dangerStreakLimit && !alarmState) {
            alarmState = true;
            motorState = false;
            applyActuators(true); // Immediate emergency cutoff!
            Serial.printf("{\"type\":\"log\",\"msg\":\"[EDGE PROTECTION] %s! BTN7970B AUTO-CUTOFF & Alarm ON.\"}\n", lastStatus);
        }
    } else {
        dangerStreak = 0;
    }
}

// ============================================================
// USB Real-Time Stream (Time Waveform + FFT Spectrum)
// ============================================================
void streamUsbFrame() {
    JsonDocument doc;
    doc["type"] = "frame";
    doc["fs"] = SAMPLING_FREQ_HZ;
    doc["n"] = FFT_SAMPLES;
    doc["rms"] = round(lastRmsG * 10000.0) / 10000.0;
    doc["vel"] = round(lastVelRmsMmS * 100.0) / 100.0;
    doc["crest"] = round(lastCrestFactor * 100.0) / 100.0;
    doc["calib"] = cfg.calibValid;
    doc["status"] = lastStatus;
    doc["motor"] = motorState;
    doc["rev"] = motorReverse;
    doc["pwm"] = motorPwm;
    doc["alarm"] = alarmState;
    doc["vbus"] = round(busVoltageV * 100.0) / 100.0;
    doc["curr"] = round(currentMa * 10.0) / 10.0;
    doc["pwr"] = round(powerMw * 10.0) / 10.0;
    doc["mqtt"] = wsTelemetryConnected && wsCommandConnected;

    JsonArray peaks = doc["peaks"].to<JsonArray>();
    for (uint8_t k = 0; k < TOP_FFT_PEAKS; k++) {
        JsonObject p = peaks.add<JsonObject>();
        p["hz"] = round(topFreqHz[k] * 10.0) / 10.0;
        p["mag"] = round(topMag[k] * 1000.0) / 1000.0;
    }

    // 32 fresh time-domain points (~14.4 ms @ 6.66 kHz)
    JsonArray wave = doc["wave"].to<JsonArray>();
    for (uint8_t i = 0; i < WAVE_PREVIEW_POINTS; i++) {
        wave.add(round(wavePreview[i] * 1000.0) / 1000.0);
    }

    // 48 logarithmically-spaced FFT points across 1..(FFT_SAMPLES/2 - 1) -> ~13 Hz to 3330 Hz
    JsonArray spec = doc["fft"].to<JsonArray>();
    const uint16_t maxBin = (FFT_SAMPLES / 2) - 1; // 255
    const double binHz = SAMPLING_FREQ_HZ / static_cast<double>(FFT_SAMPLES);
    uint16_t prevStart = 1;
    for (uint8_t g = 0; g < FFT_LOG_POINTS; g++) {
        double fracEnd = pow(static_cast<double>(maxBin), (g + 1) / static_cast<double>(FFT_LOG_POINTS));
        uint16_t endBin = static_cast<uint16_t>(round(fracEnd));
        if (endBin <= prevStart) endBin = prevStart + 1;
        if (endBin > maxBin) endBin = maxBin;

        double maxVal = 0.0;
        uint16_t peakIdx = prevStart;
        for (uint16_t b = prevStart; b <= endBin; b++) {
            if (vReal[b] > maxVal) {
                maxVal = vReal[b];
                peakIdx = b;
            }
        }
        JsonArray pt = spec.add<JsonArray>();
        pt.add(round(peakIdx * binHz * 10.0) / 10.0);
        pt.add(round(maxVal * 10000.0) / 10000.0);
        prevStart = endBin;
    }

    serializeJson(doc, Serial);
    Serial.println();
}

// ============================================================
// iotku.org WebSocket Secure (WSS) Handlers (00868 & 00870)
// ============================================================
void handleCommandPayload(const String& payload) {
    String cmd = payload;
    cmd.trim();

    // 1. Fast 3-byte (24-bit) Bit-Packed Base64 Command (4 chars, zero padding) from iotku.org:
    // [23] has_motor | [22] motor_on | [21] has_rev | [20] rev | [19] reset | [18] calibrate
    // [17] has_pwm   | [16..9] pwm(8b) | [8] has_methods | [7] en_th | [6] en_base | [5] en_crst | [4] en_fus
    // [3..0] magic(0b1010 = 0xA)
    if (cmd.length() == 4) {
        uint8_t raw[4] = {0};
        size_t outLen = 0;
        if (mbedtls_base64_decode(raw, sizeof(raw), &outLen,
                                  reinterpret_cast<const unsigned char*>(cmd.c_str()), 4) == 0 &&
            outLen == 3) {
            uint32_t c = (static_cast<uint32_t>(raw[0]) << 16) |
                         (static_cast<uint32_t>(raw[1]) << 8)  |
                         static_cast<uint32_t>(raw[2]);
            if ((c & 0x0F) == 0x0A) {
                if (c & (1UL << 8)) {
                    cfg.enThresh   = (c & (1UL << 7)) != 0;
                    cfg.enBaseline = (c & (1UL << 6)) != 0;
                    cfg.enCrest    = (c & (1UL << 5)) != 0;
                    cfg.enFusion   = (c & (1UL << 4)) != 0;
                    saveConfigToNvs();
                    Serial.println(F("{\"type\":\"log\",\"msg\":\"[IOTKU-BIN] Anomaly methods updated & saved!\"}"));
                }
                if (c & (1UL << 18)) {
                    runBaselineCalibration();
                    return;
                }
                if (c & (1UL << 19)) resetAlarm("IOTKU-BIN");
                if (c & (1UL << 17)) setMotorPwm(static_cast<uint8_t>((c >> 9) & 0xFF), "IOTKU-BIN");
                if (c & (1UL << 21)) {
                    motorReverse = (c & (1UL << 20)) != 0;
                    applyActuators();
                }
                if (c & (1UL << 23)) setMotor((c & (1UL << 22)) != 0, "IOTKU-BIN");
                return;
            }
        }
    }

    // 2. Fallback plain-text & manual commands (ON/OFF/1/0/REV/RESET/CALIBRATE/GET_CONFIG/PWM/WARN/DANGER)
    if (cmd.equalsIgnoreCase("GET_CONFIG")) {
        publishConfigToCloud();
        return;
    }
    if (cmd.startsWith("CFG#")) {
        // Compact '#'-delimited config from Cloud (no JSON/{}/" for iotku.org compatibility):
        // CFG#warn#dng#streak#bwm#bdm#cw#cd#fm#oc#cam#tel_ms#flags
        float v[10] = {0};
        uint32_t tMs = 1000;
        uint8_t fl = 0;
        int parsed = sscanf(cmd.c_str(), "CFG#%f#%f#%f#%f#%f#%f#%f#%f#%f#%f#%lu#%hhu",
                            &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &v[7], &v[8], &v[9], &tMs, &fl);
        if (parsed >= 12) {
            cfg.warnRmsG          = constrain(static_cast<double>(v[0]), 0.05, 15.0);
            cfg.dangerRmsG        = constrain(static_cast<double>(v[1]), cfg.warnRmsG, 16.0);
            cfg.dangerStreakLimit = static_cast<uint8_t>(constrain(static_cast<int>(v[2]), 1, 100));
            cfg.baseWarnMult      = constrain(static_cast<double>(v[3]), 1.1, 10.0);
            cfg.baseDangerMult    = constrain(static_cast<double>(v[4]), cfg.baseWarnMult, 20.0);
            cfg.crestWarn         = constrain(static_cast<double>(v[5]), 1.5, 20.0);
            cfg.crestDanger       = constrain(static_cast<double>(v[6]), cfg.crestWarn, 30.0);
            cfg.fusionMult        = constrain(static_cast<double>(v[7]), 1.1, 10.0);
            cfg.overcurrentMa     = constrain(static_cast<double>(v[8]), 100.0, 5000.0);
            cfg.currAnomMult      = constrain(static_cast<double>(v[9]), 1.1, 10.0);
            cfg.telemetryMs       = max<uint32_t>(500, tMs);
            cfg.enThresh          = (fl & 1) != 0;
            cfg.enBaseline        = (fl & 2) != 0;
            cfg.enCrest           = (fl & 4) != 0;
            cfg.enFusion          = (fl & 8) != 0;
            cfg.enOvercurrent     = (fl & 16) != 0;
            cfg.enStall           = (fl & 32) != 0;
            cfg.enCurrAnom        = (fl & 128) != 0;
            saveConfigToNvs();
            publishConfigToCloud();
            Serial.println(F("{\"type\":\"log\",\"msg\":\"[IOTKU-CFG] Parameters updated & saved to NVS!\"}"));
        }
        return;
    }
    if (cmd.equalsIgnoreCase("CALIBRATE")) {
        runBaselineCalibration();
        return;
    }
    if (cmd.equalsIgnoreCase("ON") || cmd == "1") {
        setMotor(true, "IOTKU");
        return;
    }
    if (cmd.equalsIgnoreCase("OFF") || cmd == "0") {
        setMotor(false, "IOTKU");
        return;
    }
    if (cmd.equalsIgnoreCase("REV")) {
        motorReverse = !motorReverse;
        applyActuators();
        return;
    }
    if (cmd.equalsIgnoreCase("RESET")) {
        resetAlarm("IOTKU");
        return;
    }
    if (cmd.startsWith("PWM:") || cmd.startsWith("pwm:")) {
        int val = constrain(cmd.substring(4).toInt(), 0, 255);
        setMotorPwm(static_cast<uint8_t>(val), "IOTKU");
        return;
    }
    if (cmd.startsWith("WARN:") || cmd.startsWith("warn:")) {
        cfg.warnRmsG = constrain(cmd.substring(5).toDouble(), 0.05, 15.0);
        if (cfg.dangerRmsG < cfg.warnRmsG) cfg.dangerRmsG = cfg.warnRmsG;
        saveConfigToNvs();
        return;
    }
    if (cmd.startsWith("DANGER:") || cmd.startsWith("danger:")) {
        cfg.dangerRmsG = constrain(cmd.substring(7).toDouble(), cfg.warnRmsG, 16.0);
        saveConfigToNvs();
        return;
    }

    // 3. Fallback JSON commands (supports all parameters & actions remotely)
    JsonDocument doc;
    if (deserializeJson(doc, cmd) == DeserializationError::Ok) {
        if (doc["get_cfg"].is<bool>() && doc["get_cfg"].as<bool>()) {
            publishConfigToCloud();
            return;
        }
        if (doc["calibrate"].is<bool>() && doc["calibrate"].as<bool>()) {
            runBaselineCalibration();
            return;
        }
        bool cfgUpdated = false;
        if (doc["tel_ms"].is<uint32_t>()) { cfg.telemetryMs = max<uint32_t>(500, doc["tel_ms"].as<uint32_t>()); cfgUpdated = true; }
        if (doc["warn_g"].is<double>()) { cfg.warnRmsG = constrain(doc["warn_g"].as<double>(), 0.05, 15.0); cfgUpdated = true; }
        if (doc["dng_g"].is<double>()) { cfg.dangerRmsG = constrain(doc["dng_g"].as<double>(), cfg.warnRmsG, 16.0); cfgUpdated = true; }
        if (doc["streak"].is<int>()) { cfg.dangerStreakLimit = static_cast<uint8_t>(constrain(doc["streak"].as<int>(), 1, 100)); cfgUpdated = true; }
        if (doc["base_wm"].is<double>()) { cfg.baseWarnMult = constrain(doc["base_wm"].as<double>(), 1.1, 10.0); cfgUpdated = true; }
        if (doc["base_dm"].is<double>()) { cfg.baseDangerMult = constrain(doc["base_dm"].as<double>(), cfg.baseWarnMult, 20.0); cfgUpdated = true; }
        if (doc["crst_w"].is<double>()) { cfg.crestWarn = constrain(doc["crst_w"].as<double>(), 1.5, 20.0); cfgUpdated = true; }
        if (doc["crst_d"].is<double>()) { cfg.crestDanger = constrain(doc["crst_d"].as<double>(), cfg.crestWarn, 30.0); cfgUpdated = true; }
        if (doc["fus_m"].is<double>()) { cfg.fusionMult = constrain(doc["fus_m"].as<double>(), 1.1, 10.0); cfgUpdated = true; }
        if (doc["oc_ma"].is<double>()) { cfg.overcurrentMa = constrain(doc["oc_ma"].as<double>(), 100.0, 5000.0); cfgUpdated = true; }
        if (doc["ca_m"].is<double>()) { cfg.currAnomMult = constrain(doc["ca_m"].as<double>(), 1.1, 10.0); cfgUpdated = true; }
        if (doc["en_th"].is<bool>()) { cfg.enThresh = doc["en_th"].as<bool>(); cfgUpdated = true; }
        if (doc["en_base"].is<bool>()) { cfg.enBaseline = doc["en_base"].as<bool>(); cfgUpdated = true; }
        if (doc["en_crst"].is<bool>()) { cfg.enCrest = doc["en_crst"].as<bool>(); cfgUpdated = true; }
        if (doc["en_fus"].is<bool>()) { cfg.enFusion = doc["en_fus"].as<bool>(); cfgUpdated = true; }
        if (doc["en_oc"].is<bool>()) { cfg.enOvercurrent = doc["en_oc"].as<bool>(); cfgUpdated = true; }
        if (doc["en_stl"].is<bool>()) { cfg.enStall = doc["en_stl"].as<bool>(); cfgUpdated = true; }
        if (doc["en_ca"].is<bool>()) { cfg.enCurrAnom = doc["en_ca"].as<bool>(); cfgUpdated = true; }
        if (cfgUpdated) {
            saveConfigToNvs();
            publishConfigToCloud();
            Serial.println(F("{\"type\":\"log\",\"msg\":\"[IOTKU-JSON] Parameters updated & saved to NVS!\"}"));
        }
        if (doc["reset"].is<bool>() && doc["reset"].as<bool>()) {
            resetAlarm("IOTKU-JSON");
        }
        if (doc["pwm"].is<int>()) {
            int val = constrain(doc["pwm"].as<int>(), 0, 255);
            setMotorPwm(static_cast<uint8_t>(val), "IOTKU-JSON");
        }
        if (doc["reverse"].is<bool>()) {
            motorReverse = doc["reverse"].as<bool>();
            applyActuators();
        }
        if (doc["motor"].is<bool>()) {
            setMotor(doc["motor"].as<bool>(), "IOTKU-JSON");
        }
    }
}

void onTelemetryWsEvent(WStype_t type, uint8_t* payload, size_t length) {
    (void)payload;
    (void)length;
    if (type == WStype_CONNECTED) {
        wsTelemetryConnected = true;
        Serial.println(F("{\"type\":\"log\",\"msg\":\"[WSS] Telemetry (00868) CONNECTED\"}"));
    } else if (type == WStype_DISCONNECTED) {
        wsTelemetryConnected = false;
    }
}

void onCommandWsEvent(WStype_t type, uint8_t* payload, size_t length) {
    if (type == WStype_CONNECTED) {
        wsCommandConnected = true;
        Serial.println(F("{\"type\":\"log\",\"msg\":\"[WSS] Command (00870) CONNECTED\"}"));
    } else if (type == WStype_DISCONNECTED) {
        wsCommandConnected = false;
    } else if (type == WStype_TEXT) {
        String raw = String(reinterpret_cast<const char*>(payload)).substring(0, length);
        JsonDocument doc;
        if (deserializeJson(doc, raw) == DeserializationError::Ok) {
            if (doc["nilai"].is<const char*>()) {
                handleCommandPayload(String(doc["nilai"].as<const char*>()));
            }
        }
    }
}

void publishTelemetry() {
    if (!wsTelemetryConnected) {
        return;
    }

    // 56-bit (7-byte) Binary Bit-Packing -> 12-char Base64 string:
    // [55..45] rms(11b, 0.01g) | [44..35] vel(10b, 0.1mm/s) | [34..25] hz(10b, 1Hz)
    // [24..16] vbus(9b, 0.1V)  | [15..5]  curr(11b, 2mA)    | [4..2] st(3b: 0..4) | [1] motor | [0] alarm
    uint64_t rmsQ  = static_cast<uint64_t>(constrain(lround(lastRmsG * 100.0), 0L, 2047L));
    uint64_t velQ  = static_cast<uint64_t>(constrain(lround(lastVelRmsMmS * 10.0), 0L, 1023L));
    uint64_t hzQ   = static_cast<uint64_t>(constrain(lround(topFreqHz[0]), 0L, 1023L));
    uint64_t vbusQ = static_cast<uint64_t>(constrain(lround(busVoltageV * 10.0f), 0L, 511L));
    uint64_t currQ = static_cast<uint64_t>(constrain(lround(fabsf(currentMa) / 2.0f), 0L, 2047L));
    uint64_t stQ   = static_cast<uint64_t>(lastStatusCode & 0x07);
    uint64_t mBit  = motorState ? 1ULL : 0ULL;
    uint64_t aBit  = alarmState ? 1ULL : 0ULL;

    uint64_t packed = (rmsQ << 45) | (velQ << 35) | (hzQ << 25) |
                      (vbusQ << 16) | (currQ << 5) | (stQ << 2) | (mBit << 1) | aBit;

    uint8_t raw[7];
    for (int8_t i = 0; i < 7; i++) {
        raw[i] = static_cast<uint8_t>((packed >> ((6 - i) * 8)) & 0xFF);
    }

    unsigned char b64[16] = {0};
    size_t outLen = 0;
    mbedtls_base64_encode(b64, sizeof(b64), &outLen, raw, sizeof(raw));
    wsTelemetry.sendTXT(reinterpret_cast<const char*>(b64));
}

void startWssClients() {
    String telemetryUrl = "/?idsensor=" + String(cfg.telemetryId) + "&passkey=" + String(cfg.passkey);
    String commandUrl   = "/?idsensor=" + String(cfg.commandId)   + "&passkey=" + String(cfg.passkey);

    wsTelemetry.disconnect();
    wsCommand.disconnect();
    wsTelemetryConnected = false;
    wsCommandConnected = false;

    wsTelemetry.beginSSL(cfg.iotkuHost, IOTKU_WSS_PORT, telemetryUrl.c_str());
    wsTelemetry.onEvent(onTelemetryWsEvent);
    wsTelemetry.setReconnectInterval(5000);

    wsCommand.beginSSL(cfg.iotkuHost, IOTKU_WSS_PORT, commandUrl.c_str());
    wsCommand.onEvent(onCommandWsEvent);
    wsCommand.setReconnectInterval(5000);
}

void loadConfigFromNvs() {
    prefs.begin("vibraguard", true);
    strlcpy(cfg.iotkuHost, prefs.getString("host", IOTKU_HOST).c_str(), sizeof(cfg.iotkuHost));
    strlcpy(cfg.telemetryId, prefs.getString("tid", IOTKU_TELEMETRY_ID).c_str(), sizeof(cfg.telemetryId));
    strlcpy(cfg.commandId, prefs.getString("cid", IOTKU_COMMAND_ID).c_str(), sizeof(cfg.commandId));
    strlcpy(cfg.passkey, prefs.getString("passkey", DEFAULT_PASSKEY).c_str(), sizeof(cfg.passkey));
    cfg.telemetryMs       = prefs.getUInt("tel_ms", TELEMETRY_INTERVAL_MS);
    cfg.warnRmsG          = prefs.getDouble("warn_g", WARN_RMS_G);
    cfg.dangerRmsG        = prefs.getDouble("dng_g", DANGER_RMS_G);
    cfg.dangerStreakLimit = prefs.getUChar("streak", DANGER_STREAK_LIMIT);
    cfg.defaultPwm        = prefs.getUChar("def_pwm", MOTOR_DEFAULT_PWM);
    cfg.enThresh          = prefs.getBool("en_th", true);
    cfg.enBaseline        = prefs.getBool("en_base", true);
    cfg.enCrest           = prefs.getBool("en_crst", true);
    cfg.enFusion          = prefs.getBool("en_fus", false);
    cfg.enOvercurrent     = prefs.getBool("en_oc", true);
    cfg.enStall           = prefs.getBool("en_stl", true);
    cfg.enCurrAnom        = prefs.getBool("en_ca", true);
    cfg.baseWarnMult      = prefs.getDouble("b_wm", BASE_WARN_MULT);
    cfg.baseDangerMult    = prefs.getDouble("b_dm", BASE_DANGER_MULT);
    cfg.crestWarn         = prefs.getDouble("c_w", CREST_WARN_LIMIT);
    cfg.crestDanger       = prefs.getDouble("c_d", CREST_DANGER_LIMIT);
    cfg.fusionMult        = prefs.getDouble("f_m", FUSION_MULT);
    cfg.overcurrentMa     = prefs.getDouble("oc_ma", OVERCURRENT_MA);
    cfg.currAnomMult      = prefs.getDouble("ca_m", CURR_ANOM_MULT);
    cfg.calibValid        = prefs.getBool("cal_ok", false);
    if (cfg.calibValid) {
        prefs.getBytes("b_rms", cfg.baseRms, sizeof(cfg.baseRms));
        prefs.getBytes("b_cur", cfg.baseCurr, sizeof(cfg.baseCurr));
    } else {
        memset(cfg.baseRms, 0, sizeof(cfg.baseRms));
        memset(cfg.baseCurr, 0, sizeof(cfg.baseCurr));
    }
    prefs.end();

    if (cfg.telemetryMs < 500) cfg.telemetryMs = 2000;
    if (cfg.warnRmsG < 0.05 || cfg.warnRmsG > 15.0) cfg.warnRmsG = WARN_RMS_G;
    if (cfg.dangerRmsG < cfg.warnRmsG || cfg.dangerRmsG > 16.0) cfg.dangerRmsG = DANGER_RMS_G;
    if (cfg.dangerStreakLimit < 1) cfg.dangerStreakLimit = 1;
    motorPwm = cfg.defaultPwm;
}

void saveConfigToNvs() {
    prefs.begin("vibraguard", false);
    prefs.putString("host", cfg.iotkuHost);
    prefs.putString("tid", cfg.telemetryId);
    prefs.putString("cid", cfg.commandId);
    prefs.putString("passkey", cfg.passkey);
    prefs.putUInt("tel_ms", cfg.telemetryMs);
    prefs.putDouble("warn_g", cfg.warnRmsG);
    prefs.putDouble("dng_g", cfg.dangerRmsG);
    prefs.putUChar("streak", cfg.dangerStreakLimit);
    prefs.putUChar("def_pwm", cfg.defaultPwm);
    prefs.putBool("en_th", cfg.enThresh);
    prefs.putBool("en_base", cfg.enBaseline);
    prefs.putBool("en_crst", cfg.enCrest);
    prefs.putBool("en_fus", cfg.enFusion);
    prefs.putBool("en_oc", cfg.enOvercurrent);
    prefs.putBool("en_stl", cfg.enStall);
    prefs.putBool("en_ca", cfg.enCurrAnom);
    prefs.putDouble("b_wm", cfg.baseWarnMult);
    prefs.putDouble("b_dm", cfg.baseDangerMult);
    prefs.putDouble("c_w", cfg.crestWarn);
    prefs.putDouble("c_d", cfg.crestDanger);
    prefs.putDouble("f_m", cfg.fusionMult);
    prefs.putDouble("oc_ma", cfg.overcurrentMa);
    prefs.putDouble("ca_m", cfg.currAnomMult);
    prefs.putBool("cal_ok", cfg.calibValid);
    prefs.putBytes("b_rms", cfg.baseRms, sizeof(cfg.baseRms));
    prefs.putBytes("b_cur", cfg.baseCurr, sizeof(cfg.baseCurr));
    prefs.end();
}

void runBaselineCalibration() {
    Serial.println(F("{\"type\":\"log\",\"msg\":\"[CALIB] Starting 0-100% PWM baseline sweep (with ramp & settle)...\"}"));
    alarmState = false;
    dangerStreak = 0;
    uint8_t savedPwm = motorPwm;
    bool savedState = motorState;

    for (uint8_t s = 0; s < CALIB_STEPS; s++) {
        uint8_t pwmVal = static_cast<uint8_t>(round((s * 255.0) / (CALIB_STEPS - 1)));
        motorState = (pwmVal > 0);
        motorPwm = pwmVal;

        // 1. Ramp smoothly to target PWM
        while (currentAppliedPwm != (motorState ? motorPwm : 0)) {
            updateMotorRamp();
            delay(5);
        }

        // 2. Wait 1.5s for RPM & INA219 inrush current to settle while keeping USB & WSS alive
        uint32_t settleStart = millis();
        while (millis() - settleStart < 1500) {
            if (WiFi.status() == WL_CONNECTED) {
                wsTelemetry.loop();
                wsCommand.loop();
            }
            delay(10);
        }

        // 3. Average 3 consecutive windows for clean baseline
        double sumRms = 0.0;
        double sumCurr = 0.0;
        for (uint8_t avg = 0; avg < 3; avg++) {
            readPowerMetrics();
            acquireAndAnalyzeVibration();
            sumRms += lastRmsG;
            sumCurr += fabsf(currentMa);
            delay(20);
        }
        cfg.baseRms[s] = static_cast<float>(sumRms / 3.0);
        cfg.baseCurr[s] = static_cast<float>(sumCurr / 3.0);

        Serial.printf("{\"type\":\"log\",\"msg\":\"[CALIB] %u%% (PWM=%u): BaseRMS=%.4fg, BaseCurr=%.1fmA\"}\n",
                      s * 10, pwmVal, cfg.baseRms[s], cfg.baseCurr[s]);
    }

    // Ramp back down smoothly to 0
    motorState = false;
    while (currentAppliedPwm != 0) {
        updateMotorRamp();
        delay(5);
    }
    motorPwm = savedPwm;
    motorState = savedState;
    applyActuators();

    cfg.calibValid = true;
    saveConfigToNvs();
    Serial.println(F("{\"type\":\"log\",\"msg\":\"[CALIB] Baseline calibration saved to NVS Flash!\"}"));
    sendConfigToUsb();
}

void publishConfigToCloud() {
    if (!wsTelemetryConnected) return;
    uint8_t flags = (cfg.enThresh ? 1 : 0) |
                    (cfg.enBaseline ? 2 : 0) |
                    (cfg.enCrest ? 4 : 0) |
                    (cfg.enFusion ? 8 : 0) |
                    (cfg.enOvercurrent ? 16 : 0) |
                    (cfg.enStall ? 32 : 0) |
                    (cfg.calibValid ? 64 : 0) |
                    (cfg.enCurrAnom ? 128 : 0);
    char buf[112];
    snprintf(buf, sizeof(buf), "CFG#%.2f#%.2f#%u#%.1f#%.1f#%.1f#%.1f#%.1f#%.0f#%lu#%u#%.1f",
             cfg.warnRmsG, cfg.dangerRmsG, cfg.dangerStreakLimit,
             cfg.baseWarnMult, cfg.baseDangerMult, cfg.crestWarn, cfg.crestDanger,
             cfg.fusionMult, cfg.overcurrentMa,
             static_cast<unsigned long>(cfg.telemetryMs), flags, cfg.currAnomMult);
    wsTelemetry.sendTXT(buf);
}

void sendConfigToUsb() {
    JsonDocument doc;
    doc["type"] = "config";
    doc["host"] = cfg.iotkuHost;
    doc["tid"] = cfg.telemetryId;
    doc["cid"] = cfg.commandId;
    doc["passkey"] = cfg.passkey;
    doc["tel_ms"] = cfg.telemetryMs;
    doc["warn_g"] = cfg.warnRmsG;
    doc["dng_g"] = cfg.dangerRmsG;
    doc["streak"] = cfg.dangerStreakLimit;
    doc["def_pwm"] = cfg.defaultPwm;
    doc["en_th"] = cfg.enThresh;
    doc["en_base"] = cfg.enBaseline;
    doc["en_crst"] = cfg.enCrest;
    doc["en_fus"] = cfg.enFusion;
    doc["en_oc"] = cfg.enOvercurrent;
    doc["en_stl"] = cfg.enStall;
    doc["en_ca"] = cfg.enCurrAnom;
    doc["base_wm"] = cfg.baseWarnMult;
    doc["base_dm"] = cfg.baseDangerMult;
    doc["crst_w"] = cfg.crestWarn;
    doc["crst_d"] = cfg.crestDanger;
    doc["fus_m"] = cfg.fusionMult;
    doc["oc_ma"] = cfg.overcurrentMa;
    doc["ca_m"] = cfg.currAnomMult;
    doc["calib"] = cfg.calibValid;
    doc["wifi_ssid"] = WiFi.SSID();
    doc["wifi_ip"] = WiFi.localIP().toString();
    serializeJson(doc, Serial);
    Serial.println();
}

void applyUsbConfigJson(const String& jsonStr) {
    JsonDocument doc;
    if (deserializeJson(doc, jsonStr) != DeserializationError::Ok) {
        Serial.println(F("{\"type\":\"log\",\"msg\":\"[CFG] Error: Invalid JSON\"}"));
        return;
    }

    bool wssChanged = false;
    if (doc["host"].is<const char*>() && strlen(doc["host"]) > 0) {
        strlcpy(cfg.iotkuHost, doc["host"], sizeof(cfg.iotkuHost));
        wssChanged = true;
    }
    if (doc["tid"].is<const char*>() && strlen(doc["tid"]) > 0) {
        strlcpy(cfg.telemetryId, doc["tid"], sizeof(cfg.telemetryId));
        wssChanged = true;
    }
    if (doc["cid"].is<const char*>() && strlen(doc["cid"]) > 0) {
        strlcpy(cfg.commandId, doc["cid"], sizeof(cfg.commandId));
        wssChanged = true;
    }
    if (doc["passkey"].is<const char*>()) {
        strlcpy(cfg.passkey, doc["passkey"], sizeof(cfg.passkey));
        wssChanged = true;
    }
    if (doc["tel_ms"].is<uint32_t>()) {
        uint32_t v = doc["tel_ms"].as<uint32_t>();
        cfg.telemetryMs = (v < 500) ? 500 : v;
    }
    if (doc["warn_g"].is<double>()) {
        cfg.warnRmsG = constrain(doc["warn_g"].as<double>(), 0.05, 15.0);
    }
    if (doc["dng_g"].is<double>()) {
        cfg.dangerRmsG = constrain(doc["dng_g"].as<double>(), cfg.warnRmsG, 16.0);
    }
    if (doc["streak"].is<int>()) {
        cfg.dangerStreakLimit = static_cast<uint8_t>(constrain(doc["streak"].as<int>(), 1, 100));
    }
    if (doc["def_pwm"].is<int>()) {
        cfg.defaultPwm = static_cast<uint8_t>(constrain(doc["def_pwm"].as<int>(), 0, 255));
        // Keep current running motorPwm untouched; def_pwm applies on next boot
    }
    if (doc["en_th"].is<bool>()) cfg.enThresh = doc["en_th"].as<bool>();
    if (doc["en_base"].is<bool>()) cfg.enBaseline = doc["en_base"].as<bool>();
    if (doc["en_crst"].is<bool>()) cfg.enCrest = doc["en_crst"].as<bool>();
    if (doc["en_fus"].is<bool>()) cfg.enFusion = doc["en_fus"].as<bool>();
    if (doc["en_oc"].is<bool>()) cfg.enOvercurrent = doc["en_oc"].as<bool>();
    if (doc["en_stl"].is<bool>()) cfg.enStall = doc["en_stl"].as<bool>();
    if (doc["en_ca"].is<bool>()) cfg.enCurrAnom = doc["en_ca"].as<bool>();
    if (doc["base_wm"].is<double>()) cfg.baseWarnMult = constrain(doc["base_wm"].as<double>(), 1.1, 10.0);
    if (doc["base_dm"].is<double>()) cfg.baseDangerMult = constrain(doc["base_dm"].as<double>(), cfg.baseWarnMult, 20.0);
    if (doc["crst_w"].is<double>()) cfg.crestWarn = constrain(doc["crst_w"].as<double>(), 1.5, 20.0);
    if (doc["crst_d"].is<double>()) cfg.crestDanger = constrain(doc["crst_d"].as<double>(), cfg.crestWarn, 30.0);
    if (doc["fus_m"].is<double>()) cfg.fusionMult = constrain(doc["fus_m"].as<double>(), 1.1, 10.0);
    if (doc["oc_ma"].is<double>()) cfg.overcurrentMa = constrain(doc["oc_ma"].as<double>(), 100.0, 5000.0);
    if (doc["ca_m"].is<double>()) cfg.currAnomMult = constrain(doc["ca_m"].as<double>(), 1.1, 10.0);

    saveConfigToNvs();
    Serial.println(F("{\"type\":\"log\",\"msg\":\"[CFG] Safe configuration saved to NVS!\"}"));

    if (doc["wifi_ssid"].is<const char*>() && strlen(doc["wifi_ssid"]) > 0) {
        const char* ssid = doc["wifi_ssid"];
        const char* pass = doc["wifi_pass"] | "";
        WiFi.disconnect(false);
        WiFi.begin(ssid, pass);
        Serial.printf("{\"type\":\"log\",\"msg\":\"[WiFi] Connecting to %s...\"}\n", ssid);
    }

    if (wssChanged && WiFi.status() == WL_CONNECTED) {
        startWssClients();
    }
    sendConfigToUsb();
}

// ============================================================
// WiFiManager Setup (Soal 3a)
// ============================================================
void saveConfigCallback() {
    shouldSaveConfig = true;
}

void setupWiFi() {
    loadConfigFromNvs();

    wm.setDebugOutput(false);
    wm.setSaveConfigCallback(saveConfigCallback);
    wm.setConfigPortalBlocking(false);
    wm.setConfigPortalTimeout(0); // Keep VibraGuard-Setup hotspot open once started

    if (!customPasskeyParam) {
        customPasskeyParam = new WiFiManagerParameter("passkey", "iotku.org Passkey", cfg.passkey, sizeof(cfg.passkey));
        wm.addParameter(customPasskeyParam);
    }

    if (wm.getWiFiIsSaved()) {
        WiFi.mode(WIFI_STA);
        WiFi.setAutoReconnect(true);
        WiFi.begin();
        wifiConnecting = true;
        apPortalStarted = false;
        wifiConnectStartMs = millis();
        lastWifiRetryMs = wifiConnectStartMs;
        Serial.println(F("{\"type\":\"log\",\"msg\":\"[WiFi] USB aktif! Mencoba konek WiFi selama 20 detik...\"}"));
    } else {
        wm.startConfigPortal("VibraGuard-Setup", "12345678");
        wifiConnecting = false;
        apPortalStarted = true;
        Serial.println(F("{\"type\":\"log\",\"msg\":\"[WiFi] Belum ada WiFi tersimpan -> AP VibraGuard-Setup aktif (USB jalan)\"}"));
    }
}

// ============================================================
// USB Serial Real-Time Commands (Laptop Studio & Offline Test)
// ============================================================
void processSerialCommands() {
    if (!Serial.available()) {
        return;
    }
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.equalsIgnoreCase("ON")) {
        setMotor(true, "USB");
    } else if (line.equalsIgnoreCase("OFF")) {
        setMotor(false, "USB");
    } else if (line.equalsIgnoreCase("REV")) {
        motorReverse = !motorReverse;
        applyActuators();
        Serial.printf("{\"type\":\"log\",\"msg\":\"[USB] Direction -> %s\"}\n", motorReverse ? "REV" : "FWD");
    } else if (line.startsWith("PWM:") || line.startsWith("pwm:")) {
        int val = constrain(line.substring(4).toInt(), 0, 255);
        setMotorPwm(static_cast<uint8_t>(val), "USB");
    } else if (line.equalsIgnoreCase("RESET")) {
        resetAlarm("USB");
    } else if (line.equalsIgnoreCase("CALIBRATE")) {
        runBaselineCalibration();
    } else if (line.equalsIgnoreCase("GET_CONFIG")) {
        sendConfigToUsb();
    } else if (line.startsWith("SET_CONFIG:")) {
        applyUsbConfigJson(line.substring(11));
    } else if (line.equalsIgnoreCase("FACTORY_RESET")) {
        prefs.begin("vibraguard", false);
        prefs.clear();
        prefs.end();
        wm.resetSettings();
        Serial.println(F("{\"type\":\"log\",\"msg\":\"[CFG] Factory reset complete. Rebooting...\"}"));
        delay(500);
        ESP.restart();
    } else if (line.equalsIgnoreCase("WIFI_RESET")) {
        wm.resetSettings();
        ESP.restart();
    }
}

// ============================================================
// Arduino Entry Points
// ============================================================
void setup() {
    Serial.begin(USB_BAUD_RATE);
    delay(300);

    pinMode(PIN_MOTOR_DIR1, OUTPUT);
    pinMode(PIN_MOTOR_DIR2, OUTPUT);
    pinMode(PIN_STATUS_LED, OUTPUT);

    ledcSetup(PWM_CHANNEL, PWM_FREQ_HZ, PWM_RESOLUTION);
    ledcAttachPin(PIN_MOTOR_PWM, PWM_CHANNEL);
    applyActuators();

    // Brief built-in LED self-test
    digitalWrite(PIN_STATUS_LED, HIGH);
    delay(120);
    digitalWrite(PIN_STATUS_LED, LOW);

    // I2C Bus 0 (INA219 on D21/D22)
    Wire.begin(PIN_INA_SDA, PIN_INA_SCL);
    Wire.setClock(400000);
    if (ina219.begin(&Wire)) {
        ina219.setCalibration_32V_2A();
        inaReady = true;
    }

    // I2C Bus 1 (SparkFun LSM6DSO on D26/D27 at 1 MHz Fast-Mode Plus for 6.66 kHz ODR)
    Wire1.begin(PIN_IMU_SDA, PIN_IMU_SCL);
    Wire1.setClock(1000000);
    if (myIMU.begin(DEFAULT_ADDRESS, Wire1)) {
        myIMU.initialize(BASIC_SETTINGS);
        myIMU.setAccelRange(ACCEL_RANGE_G);
        myIMU.setAccelDataRate(ACCEL_ODR_HZ);
        imuReady = true;
    }

    Serial.printf("{\"type\":\"boot\",\"imu\":%s,\"ina\":%s,\"fs\":%.0f}\n",
                  imuReady ? "true" : "false",
                  inaReady ? "true" : "false",
                  SAMPLING_FREQ_HZ);
    setupWiFi();
}

void loop() {
    uint32_t nowLoop = millis();

    if (wifiConnecting) {
        if (WiFi.status() == WL_CONNECTED) {
            wifiConnecting = false;
            Serial.println(F("{\"type\":\"log\",\"msg\":\"[WiFi] Terhubung ke WiFi tersimpan\"}"));
            if (!wssStarted) {
                startWssClients();
                wssStarted = true;
            }
        } else if (nowLoop - wifiConnectStartMs >= 20000UL) {
            wifiConnecting = false;
            if (!apPortalStarted) {
                wm.startConfigPortal("VibraGuard-Setup", "12345678");
                apPortalStarted = true;
                Serial.println(F("{\"type\":\"log\",\"msg\":\"[WiFi] Timeout 20 detik -> Pindah ke AP VibraGuard-Setup (USB tetap jalan)\"}"));
            }
        } else if (nowLoop - lastWifiRetryMs >= 3000UL) {
            lastWifiRetryMs = nowLoop;
            wl_status_t st = WiFi.status();
            if (st == WL_DISCONNECTED || st == WL_CONNECT_FAILED || st == WL_NO_SSID_AVAIL) {
                WiFi.reconnect();
            }
        }
    }

    if (apPortalStarted) {
        wm.process();
    }

    if (shouldSaveConfig && customPasskeyParam) {
        shouldSaveConfig = false;
        strlcpy(cfg.passkey, customPasskeyParam->getValue(), sizeof(cfg.passkey));
        saveConfigToNvs();
    }

    processSerialCommands();
    updateMotorRamp();

    if (WiFi.status() == WL_CONNECTED) {
        if (!wssStarted) {
            startWssClients();
            wssStarted = true;
        }
        wsTelemetry.loop();
        wsCommand.loop();
    }

    updateStatusLed();

    uint32_t now = millis();
    if (now - lastUsbStreamMs >= USB_STREAM_INTERVAL_MS) {
        lastUsbStreamMs = now;
        bool prevAlarm = alarmState;

        readPowerMetrics();
        acquireAndAnalyzeVibration();
        streamUsbFrame();

        bool justTripped = (!prevAlarm && alarmState);
        if (justTripped || (now - lastTelemetryMs >= cfg.telemetryMs)) {
            lastTelemetryMs = now;
            publishTelemetry();
        }
    }
}
