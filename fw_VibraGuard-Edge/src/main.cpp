#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <Preferences.h>
#include <WiFiManager.h>
#include <WebSocketsClient.h>
#include <MQTTPubSubClient.h>
#include <ArduinoJson.h>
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

double vReal[FFT_SAMPLES];
double vImag[FFT_SAMPLES];
ArduinoFFT<double> FFT(vReal, vImag, FFT_SAMPLES, SAMPLING_FREQ_HZ);

WebSocketsClient wsClient;
MQTTPubSubClient mqttClient;
Preferences prefs;

char mqttPasskey[48] = {0};
bool shouldSaveConfig = false;

// Motor & Alarm State
bool motorState = false;
bool motorReverse = false;
uint8_t motorPwm = MOTOR_DEFAULT_PWM;
bool alarmState = false;
uint8_t dangerStreak = 0;

// Vibration Metrics
double lastRmsG = 0.0;
double topFreqHz[TOP_FFT_PEAKS] = {0.0};
double topMag[TOP_FFT_PEAKS] = {0.0};
const char* lastStatus = "NORMAL";

// Power Metrics (INA219)
float busVoltageV = 0.0f;
float currentMa = 0.0f;
float powerMw = 0.0f;

uint32_t lastTelemetryMs = 0;
uint32_t lastMqttRetryMs = 0;

// ============================================================
// BTN7970B Motor Driver & Alarm Helpers
// ============================================================
void applyActuators() {
    if (motorState && !alarmState) {
        digitalWrite(PIN_MOTOR_DIR1, motorReverse ? LOW : HIGH);
        digitalWrite(PIN_MOTOR_DIR2, motorReverse ? HIGH : LOW);
        ledcWrite(PWM_CHANNEL, motorPwm);
    } else {
        digitalWrite(PIN_MOTOR_DIR1, LOW);
        digitalWrite(PIN_MOTOR_DIR2, LOW);
        ledcWrite(PWM_CHANNEL, 0);
    }
    digitalWrite(PIN_BUZZER, alarmState ? HIGH : LOW);
}

void setMotor(bool on, const char* source) {
    if (on && alarmState) {
        Serial.printf("[%s] Motor ON blocked: alarm active! Send RESET first.\n", source);
        return;
    }
    motorState = on;
    applyActuators();
    Serial.printf("[%s] Motor -> %s (PWM=%u, target ~%u RPM, dir=%s)\n",
                  source,
                  motorState ? "ON" : "OFF",
                  motorPwm,
                  TARGET_RPM,
                  motorReverse ? "REV" : "FWD");
}

void setMotorPwm(uint8_t pwmVal, const char* source) {
    motorPwm = pwmVal;
    applyActuators();
    Serial.printf("[%s] Motor PWM -> %u/255\n", source, motorPwm);
}

void resetAlarm(const char* source) {
    alarmState = false;
    dangerStreak = 0;
    applyActuators();
    Serial.printf("[%s] Alarm RESET\n", source);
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
// Edge Vibration Acquisition + RMS + Top-3 Dominant FFT Peaks
// ============================================================
void extractTopFftPeaks() {
    for (uint8_t k = 0; k < TOP_FFT_PEAKS; k++) {
        topFreqHz[k] = 0.0;
        topMag[k] = 0.0;
    }

    const uint16_t halfBins = FFT_SAMPLES / 2;
    const double binWidthHz = SAMPLING_FREQ_HZ / static_cast<double>(FFT_SAMPLES);

    // Scan bins 1..(N/2 - 1), skipping DC bin 0
    for (uint16_t i = 1; i < halfBins; i++) {
        double mag = vReal[i];
        double freq = i * binWidthHz;

        // Insert into sorted top-K list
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
        lastStatus = "NO_SENSOR";
        return;
    }

    double sumMag = 0.0;
    for (uint16_t i = 0; i < FFT_SAMPLES; i++) {
        uint32_t tStart = micros();
        float ax = myIMU.readFloatAccelX();
        float ay = myIMU.readFloatAccelY();
        float az = myIMU.readFloatAccelZ();

        double mag = sqrt(static_cast<double>(ax) * ax +
                          static_cast<double>(ay) * ay +
                          static_cast<double>(az) * az);
        vReal[i] = mag;
        vImag[i] = 0.0;
        sumMag += mag;

        while (micros() - tStart < SAMPLE_PERIOD_US) {
            // Busy-wait for uniform sampling interval
        }
    }

    // Remove DC component (gravity + static bias) and compute RMS
    double meanMag = sumMag / FFT_SAMPLES;
    double sumSq = 0.0;
    for (uint16_t i = 0; i < FFT_SAMPLES; i++) {
        vReal[i] -= meanMag;
        sumSq += vReal[i] * vReal[i];
    }
    lastRmsG = sqrt(sumSq / FFT_SAMPLES);

    // Compute FFT & extract top 3 dominant frequencies
    FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);
    FFT.compute(FFTDirection::Forward);
    FFT.complexToMagnitude();
    extractTopFftPeaks();

    // Local Edge Classification & Auto-Protection (Soal 3b)
    if (lastRmsG >= DANGER_RMS_G) {
        lastStatus = "DANGER";
        if (dangerStreak < 255) {
            dangerStreak++;
        }
        if (dangerStreak >= DANGER_STREAK_LIMIT && !alarmState) {
            alarmState = true;
            motorState = false;
            applyActuators();
            Serial.println(F("[EDGE PROTECTION] DANGER vibration! BTN7970B AUTO-CUTOFF & Alarm ON."));
        }
    } else if (lastRmsG >= WARN_RMS_G) {
        lastStatus = "WARNING";
        dangerStreak = 0;
    } else {
        lastStatus = "NORMAL";
        dangerStreak = 0;
    }
}

// ============================================================
// MQTT Command Handler & Telemetry Publish
// ============================================================
void handleCommandPayload(const String& payload) {
    String cmd = payload;
    cmd.trim();
    Serial.printf("[MQTT CMD] Received: %s\n", cmd.c_str());

    if (cmd.equalsIgnoreCase("ON")) {
        setMotor(true, "MQTT");
        return;
    }
    if (cmd.equalsIgnoreCase("OFF")) {
        setMotor(false, "MQTT");
        return;
    }
    if (cmd.equalsIgnoreCase("RESET")) {
        resetAlarm("MQTT");
        return;
    }
    if (cmd.startsWith("PWM:") || cmd.startsWith("pwm:")) {
        int val = constrain(cmd.substring(4).toInt(), 0, 255);
        setMotorPwm(static_cast<uint8_t>(val), "MQTT");
        return;
    }

    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, cmd);
    if (!err) {
        if (doc["reset"].is<bool>() && doc["reset"].as<bool>()) {
            resetAlarm("MQTT-JSON");
        }
        if (doc["pwm"].is<int>()) {
            int val = constrain(doc["pwm"].as<int>(), 0, 255);
            setMotorPwm(static_cast<uint8_t>(val), "MQTT-JSON");
        }
        if (doc["reverse"].is<bool>()) {
            motorReverse = doc["reverse"].as<bool>();
            applyActuators();
        }
        if (doc["motor"].is<bool>()) {
            setMotor(doc["motor"].as<bool>(), "MQTT-JSON");
        }
    }
}

void publishTelemetry(bool criticalAlert = false) {
    if (!mqttClient.isConnected()) {
        return;
    }

    JsonDocument doc;
    doc["device"] = MQTT_DEVICE_ID;
    doc["rms"] = round(lastRmsG * 10000.0) / 10000.0;
    doc["peak_hz"] = round(topFreqHz[0] * 100.0) / 100.0;
    doc["peak_mag"] = round(topMag[0] * 1000.0) / 1000.0;

    JsonArray peaks = doc["top_peaks"].to<JsonArray>();
    for (uint8_t k = 0; k < TOP_FFT_PEAKS; k++) {
        JsonObject p = peaks.add<JsonObject>();
        p["hz"] = round(topFreqHz[k] * 100.0) / 100.0;
        p["mag"] = round(topMag[k] * 1000.0) / 1000.0;
    }

    doc["vbus_v"] = round(busVoltageV * 100.0) / 100.0;
    doc["current_ma"] = round(currentMa * 10.0) / 10.0;
    doc["power_mw"] = round(powerMw * 10.0) / 10.0;
    doc["pwm"] = motorPwm;
    doc["status"] = lastStatus;
    doc["motor"] = motorState;
    doc["alarm"] = alarmState;
    doc["rssi"] = WiFi.RSSI();

    String out;
    serializeJson(doc, out);

    // QoS 0 for periodic telemetry (Soal 5b); QoS 1 for critical alert (Soal 5c)
    uint8_t qos = criticalAlert ? 1 : 0;
    mqttClient.publish(TOPIC_TELEMETRY, out, false, qos);
}

void connectMqttIfReady() {
    if (WiFi.status() != WL_CONNECTED) {
        return;
    }
    if (!wsClient.isConnected()) {
        return;
    }
    if (mqttClient.isConnected()) {
        return;
    }
    if (millis() - lastMqttRetryMs < 3000) {
        return;
    }
    lastMqttRetryMs = millis();

    Serial.print(F("[MQTT] Connecting over WSS to iotku.org... "));
    if (mqttClient.connect(MQTT_DEVICE_ID, MQTT_USERNAME, mqttPasskey)) {
        Serial.println(F("CONNECTED!"));
        mqttClient.subscribe(TOPIC_COMMAND, [](const String& payload, const size_t size) {
            (void)size;
            handleCommandPayload(payload);
        });
    } else {
        Serial.println(F("FAILED (will retry)."));
    }
}

// ============================================================
// WiFiManager Setup (Soal 3a)
// ============================================================
void saveConfigCallback() {
    shouldSaveConfig = true;
}

void setupWiFi() {
    prefs.begin("vibraguard", false);
    String savedKey = prefs.getString("passkey", DEFAULT_PASSKEY);
    strncpy(mqttPasskey, savedKey.c_str(), sizeof(mqttPasskey) - 1);

    WiFiManager wm;
    wm.setSaveConfigCallback(saveConfigCallback);
    wm.setConfigPortalTimeout(WIFI_PORTAL_TIMEOUT_S);

    WiFiManagerParameter customPasskey("passkey", "MQTT Passkey", mqttPasskey, sizeof(mqttPasskey));
    wm.addParameter(&customPasskey);

    Serial.println(F("[WiFi] Starting WiFiManager (AP: VibraGuard-Setup)..."));
    bool res = wm.autoConnect("VibraGuard-Setup", "12345678");
    if (!res) {
        Serial.println(F("[WiFi] Portal timeout -> continuing in OFFLINE EDGE MODE."));
    } else {
        Serial.print(F("[WiFi] Connected! IP: "));
        Serial.println(WiFi.localIP());
    }

    if (shouldSaveConfig) {
        strncpy(mqttPasskey, customPasskey.getValue(), sizeof(mqttPasskey) - 1);
        prefs.putString("passkey", mqttPasskey);
        Serial.println(F("[WiFi] Saved updated MQTT Passkey to NVS."));
    }
    prefs.end();

    // Configure WebSocket Secure (WSS) client to iotku.org:443
    wsClient.beginSSL(MQTT_BROKER, MQTT_WSS_PORT, MQTT_WS_PATH, "", "mqtt");
    wsClient.setReconnectInterval(3000);
    mqttClient.begin(wsClient);
}

// ============================================================
// Serial Offline Test Commands (Soal 1c)
// ============================================================
void processSerialCommands() {
    if (!Serial.available()) {
        return;
    }
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.equalsIgnoreCase("ON")) {
        setMotor(true, "SERIAL");
    } else if (line.equalsIgnoreCase("OFF")) {
        setMotor(false, "SERIAL");
    } else if (line.equalsIgnoreCase("REV")) {
        motorReverse = !motorReverse;
        applyActuators();
        Serial.printf("[SERIAL] Direction -> %s\n", motorReverse ? "REVERSE" : "FORWARD");
    } else if (line.startsWith("PWM:") || line.startsWith("pwm:")) {
        int val = constrain(line.substring(4).toInt(), 0, 255);
        setMotorPwm(static_cast<uint8_t>(val), "SERIAL");
    } else if (line.equalsIgnoreCase("RESET")) {
        resetAlarm("SERIAL");
    } else if (line.equalsIgnoreCase("WIFI_RESET")) {
        WiFiManager wm;
        wm.resetSettings();
        Serial.println(F("[WiFi] Credentials cleared. Rebooting..."));
        delay(500);
        ESP.restart();
    }
}

// ============================================================
// Arduino Entry Points
// ============================================================
void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println(F("\n================================================="));
    Serial.println(F("  VibraGuard-Edge | ESP32 DevKit v1"));
    Serial.println(F("  IMU: SparkFun LSM6DSO (Wire1: SDA=26, SCL=27)"));
    Serial.println(F("  PWR: INA219           (Wire : SDA=21, SCL=22)"));
    Serial.println(F("  DRV: BTN7970B         (PWM=25, DIR=33/32)"));
    Serial.println(F("================================================="));

    pinMode(PIN_MOTOR_DIR1, OUTPUT);
    pinMode(PIN_MOTOR_DIR2, OUTPUT);
    pinMode(PIN_BUZZER, OUTPUT);
    pinMode(PIN_STATUS_LED, OUTPUT);

    ledcSetup(PWM_CHANNEL, PWM_FREQ_HZ, PWM_RESOLUTION);
    ledcAttachPin(PIN_MOTOR_PWM, PWM_CHANNEL);
    applyActuators();

    // Brief local buzzer self-test
    digitalWrite(PIN_BUZZER, HIGH);
    delay(100);
    digitalWrite(PIN_BUZZER, LOW);

    // Initialize I2C Bus 0 (INA219 on D21/D22)
    Wire.begin(PIN_INA_SDA, PIN_INA_SCL);
    Wire.setClock(400000);
    if (ina219.begin(&Wire)) {
        ina219.setCalibration_32V_2A();
        inaReady = true;
        Serial.println(F("[PWR] INA219 initialized (32V/2A range on SDA=21, SCL=22)."));
    } else {
        inaReady = false;
        Serial.println(F("[PWR] ERROR: INA219 not detected! Check SDA=21, SCL=22."));
    }

    // Initialize I2C Bus 1 (SparkFun LSM6DSO on D26/D27)
    Wire1.begin(PIN_IMU_SDA, PIN_IMU_SCL);
    Wire1.setClock(400000);
    if (myIMU.begin(DEFAULT_ADDRESS, Wire1)) {
        myIMU.initialize(BASIC_SETTINGS);
        myIMU.setAccelRange(ACCEL_RANGE_G);
        myIMU.setAccelDataRate(ACCEL_ODR_HZ);
        imuReady = true;
        Serial.println(F("[IMU] SparkFun LSM6DSO initialized (Wire1 SDA=26, SCL=27, 833Hz, +/-4g)."));
    } else {
        imuReady = false;
        Serial.println(F("[IMU] ERROR: SparkFun LSM6DSO not detected! Check SDA=26, SCL=27."));
    }

    Serial.println(F("[TEST] Serial commands: ON | OFF | REV | PWM:<0-255> | RESET | WIFI_RESET"));
    setupWiFi();
}

void loop() {
    processSerialCommands();

    if (WiFi.status() == WL_CONNECTED) {
        wsClient.loop();
        connectMqttIfReady();
        mqttClient.update();
    }

    digitalWrite(PIN_STATUS_LED, mqttClient.isConnected() ? HIGH : LOW);

    if (millis() - lastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
        lastTelemetryMs = millis();
        bool prevAlarm = alarmState;

        readPowerMetrics();
        acquireAndAnalyzeVibration();

        Serial.printf(
            "[EDGE] RMS=%.4fg | Top3=[%.1fHz(%.2f), %.1fHz(%.2f), %.1fHz(%.2f)] | "
            "Bus=%.2fV I=%.1fmA | Motor=%s(PWM=%u) | %s | MQTT=%s\n",
            lastRmsG,
            topFreqHz[0], topMag[0],
            topFreqHz[1], topMag[1],
            topFreqHz[2], topMag[2],
            busVoltageV, currentMa,
            motorState ? "ON" : "OFF", motorPwm,
            lastStatus,
            mqttClient.isConnected() ? "UP" : "DOWN");

        bool justTripped = (!prevAlarm && alarmState);
        publishTelemetry(justTripped);
    }
}
