#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <Preferences.h>
#include <WiFiManager.h>
#include <WebSocketsClient.h>
#include <MQTTPubSubClient.h>
#include <ArduinoJson.h>
#include <SparkFunLSM6DSO.h>
#include <arduinoFFT.h>

#include "config.h"

// ============================================================
// Global Objects
// ============================================================
LSM6DSO myIMU;
bool imuReady = false;

double vReal[FFT_SAMPLES];
double vImag[FFT_SAMPLES];
ArduinoFFT<double> FFT(vReal, vImag, FFT_SAMPLES, SAMPLING_FREQ_HZ);

WebSocketsClient wsClient;
MQTTPubSubClient mqttClient;
Preferences prefs;

char mqttPasskey[48] = {0};
bool shouldSaveConfig = false;

// System State
bool motorState = false;
bool alarmState = false;
uint8_t dangerStreak = 0;

double lastRmsG = 0.0;
double lastPeakHz = 0.0;
double lastPeakMag = 0.0;
const char* lastStatus = "NORMAL";

uint32_t lastTelemetryMs = 0;
uint32_t lastMqttRetryMs = 0;

// ============================================================
// Actuator Helpers
// ============================================================
void applyActuators() {
    digitalWrite(PIN_MOTOR_RELAY, motorState ? HIGH : LOW);
    digitalWrite(PIN_BUZZER, alarmState ? HIGH : LOW);
}

void setMotor(bool on, const char* source) {
    if (on && alarmState) {
        Serial.printf("[%s] Motor ON blocked: alarm active! Send RESET first.\n", source);
        return;
    }
    motorState = on;
    applyActuators();
    Serial.printf("[%s] Motor -> %s\n", source, motorState ? "ON" : "OFF");
}

void resetAlarm(const char* source) {
    alarmState = false;
    dangerStreak = 0;
    applyActuators();
    Serial.printf("[%s] Alarm RESET\n", source);
}

// ============================================================
// Edge Vibration Acquisition + RMS + FFT
// ============================================================
void acquireAndAnalyzeVibration() {
    if (!imuReady) {
        lastRmsG = 0.0;
        lastPeakHz = 0.0;
        lastPeakMag = 0.0;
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

    // Compute FFT
    FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);
    FFT.compute(FFTDirection::Forward);
    FFT.complexToMagnitude();
    FFT.majorPeak(&lastPeakHz, &lastPeakMag);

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
            Serial.println(F("[EDGE PROTECTION] DANGER vibration! Motor AUTO-CUTOFF & Alarm ON."));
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

    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, cmd);
    if (!err) {
        if (doc["reset"].is<bool>() && doc["reset"].as<bool>()) {
            resetAlarm("MQTT-JSON");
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
    doc["peak_hz"] = round(lastPeakHz * 100.0) / 100.0;
    doc["peak_mag"] = round(lastPeakMag * 1000.0) / 1000.0;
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
    Serial.println(F("\n========================================"));
    Serial.println(F("  VibraGuard-Edge | ESP32 DevKit v1"));
    Serial.println(F("  Sensor: SparkFun LSM6DSO (Edge FFT/RMS)"));
    Serial.println(F("========================================"));

    pinMode(PIN_MOTOR_RELAY, OUTPUT);
    pinMode(PIN_BUZZER, OUTPUT);
    pinMode(PIN_STATUS_LED, OUTPUT);
    applyActuators();

    // Brief local buzzer self-test
    digitalWrite(PIN_BUZZER, HIGH);
    delay(100);
    digitalWrite(PIN_BUZZER, LOW);

    // Initialize I2C & SparkFun LSM6DSO
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(400000);

    if (myIMU.begin()) {
        myIMU.initialize(BASIC_SETTINGS);
        myIMU.setAccelRange(ACCEL_RANGE_G);
        myIMU.setAccelDataRate(ACCEL_ODR_HZ);
        imuReady = true;
        Serial.println(F("[IMU] SparkFun LSM6DSO initialized (400kHz I2C, 833Hz ODR, +/-4g)."));
    } else {
        imuReady = false;
        Serial.println(F("[IMU] ERROR: SparkFun LSM6DSO not detected! Check SDA=21, SCL=22, 3V3."));
    }

    Serial.println(F("[TEST] Serial commands: ON | OFF | RESET | WIFI_RESET"));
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

        acquireAndAnalyzeVibration();

        Serial.printf("[EDGE] RMS=%.4f g | Peak=%.2f Hz (mag=%.3f) | Status=%s | Motor=%s | MQTT=%s\n",
                      lastRmsG,
                      lastPeakHz,
                      lastPeakMag,
                      lastStatus,
                      motorState ? "ON" : "OFF",
                      mqttClient.isConnected() ? "UP" : "DOWN");

        bool justTripped = (!prevAlarm && alarmState);
        publishTelemetry(justTripped);
    }
}
