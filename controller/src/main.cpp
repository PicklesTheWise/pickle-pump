#include <Arduino.h>
#include <lvgl.h>
#include <TFT_eSPI.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebSocketsClient.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <time.h>
#include <sys/time.h>
#include "app_config.h"
#include "protocol_types.h"

#ifndef PICKLE_WIFI_SSID
#define PICKLE_WIFI_SSID ""
#endif

#ifndef PICKLE_WIFI_PASS
#define PICKLE_WIFI_PASS ""
#endif

#ifndef PICKLE_WS_HOST
#define PICKLE_WS_HOST "192.168.4.1"
#endif

#ifndef PICKLE_WS_PORT
#define PICKLE_WS_PORT 80
#endif

#ifndef PICKLE_WS_PATH
#define PICKLE_WS_PATH "/ws"
#endif

#ifndef RGB_LED_ACTIVE_LOW
#define RGB_LED_ACTIVE_LOW 1
#endif

static RuntimeConfig g_config = defaultConfig();
static PumpTelemetry g_telemetry{};
static PumpCommand g_lastCmd{};

static uint32_t g_lastCommandRxMs = 0;
static uint32_t g_lastTelemetryTxMs = 0;
static uint32_t g_lastModuleStatusTxMs = 0;
static uint32_t g_lastUiUpdateMs = 0;
static bool g_outputEnabled = false;

static constexpr int PUMP_PWM_PIN = 22;
static constexpr uint8_t PUMP_PWM_RES_BITS = 12;
static constexpr uint32_t PUMP_PWM_FREQ_HZ = 5000;
static constexpr uint32_t PUMP_PWM_MAX_COUNT = (1UL << PUMP_PWM_RES_BITS) - 1UL;
static constexpr float PUMP_SOFTSTART_RISE_PERCENT_PER_SEC = 60.0f;
static constexpr float PUMP_SOFTSTART_FALL_PERCENT_PER_SEC = 220.0f;
static constexpr float PUMP_STARTUP_RAMP_TARGET_PERCENT = 30.0f;
static constexpr uint32_t PUMP_STARTUP_RAMP_MS = 1000;
static bool g_pumpWasEnabled = false;
static uint32_t g_pumpLastUpdateMs = 0;
static bool g_pumpStartupRampActive = false;
static uint32_t g_pumpStartupRampStartMs = 0;
static float g_pumpAppliedDutyPercent = 0.0f;

static constexpr uint32_t COLOR_BG_HEX = 0x07121C;
static constexpr uint32_t COLOR_BG_GRAD_HEX = 0x0E2436;
static constexpr uint32_t COLOR_SURFACE_HEX = 0x102A3C;
static constexpr uint32_t COLOR_SURFACE_ALT_HEX = 0x1A3A52;
static constexpr uint32_t COLOR_ACCENT_HEX = 0xFD6A02;
static constexpr uint32_t COLOR_GOOD_HEX = 0x2ECC71;
static constexpr uint32_t COLOR_ALERT_HEX = 0xF94444;
static constexpr uint32_t COLOR_TEXT_PRIMARY_HEX = 0xFFFFFF;
static constexpr uint32_t COLOR_TEXT_MUTED_HEX = 0x9FB8CA;

static constexpr uint32_t WIFI_RETRY_DELAY_MS = 5000;
static constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 8000;
static constexpr uint32_t WIFI_MAX_RETRY_DELAY_MS = 60000;
static constexpr uint32_t WS_HEARTBEAT_INTERVAL_MS = 20000;
static constexpr uint32_t WS_HEARTBEAT_TIMEOUT_MS = 7000;
static constexpr uint8_t WS_HEARTBEAT_MAX_MISSED = 3;
static constexpr uint32_t STATUS_HEARTBEAT_MS = 1000;
static constexpr char PROTOCOL_VERSION[] = "1.0";
static constexpr char MODULE_ID[] = "PicklePump.Controller";
static constexpr char SUBMODULE_ID[] = "PicklePump.MainPump";
static constexpr char REEFNET_PROTOCOL[] = "reefnet.v1";
static constexpr char FIRMWARE_VERSION[] = "0.2.0";
static constexpr char FIRMWARE_BUILD[] = __DATE__ " " __TIME__;

static TFT_eSPI g_tft = TFT_eSPI();
static lv_display_t *g_display = nullptr;
static lv_color16_t g_lvBuffer[320 * 9];
static lv_indev_t *g_touchIndev = nullptr;
static WebSocketsClient g_wsClient;
static Preferences g_preferences;

static constexpr uint8_t TOUCH_I2C_ADDR = 0x15;
static constexpr int TOUCH_SDA_PIN = 33;
static constexpr int TOUCH_SCL_PIN = 32;
static constexpr int TOUCH_RST_PIN = 25;
static bool g_touchReady = false;

static bool g_powerOn = true;
static uint8_t g_speedPercent = 60;

static uint8_t g_feedDurationMin = 10;
static bool g_feedActive = false;
static uint32_t g_feedEndMs = 0;

static bool g_scheduleEnabled = false;
static uint8_t g_scheduleHour = 12;
static uint8_t g_scheduleMinute = 0;
static int g_lastScheduleYday = -1;

static PumpCommand g_remoteCmd{};
static bool g_remoteCommandActive = false;
static bool g_wsConnected = false;
static uint32_t g_wsConnectedSinceMs = 0;
static uint32_t g_wsConnectCount = 0;
static uint32_t g_wsDisconnectCount = 0;

static bool g_wifiConnectInProgress = false;
static uint32_t g_wifiConnectStartMs = 0;
static uint32_t g_lastWifiConnectAttemptMs = 0;
static uint32_t g_wifiRetryDelayMs = WIFI_RETRY_DELAY_MS;
static uint16_t g_lastAlarmMask = 0;
static bool g_clockSynced = false;
static uint64_t g_lastClockSyncMs = 0;
static bool g_persistenceReady = false;
static bool g_settingsDirty = false;
static uint32_t g_settingsDirtySinceMs = 0;
static constexpr uint32_t SETTINGS_SAVE_DEBOUNCE_MS = 1200;

enum class StatusLedMode : uint8_t {
    Off,
    Green,
    PurpleBlink,
    Yellow,
    Red
};

static lv_obj_t *g_statusLabel = nullptr;
static lv_obj_t *g_wifiLabel = nullptr;
static lv_obj_t *g_rpmLabel = nullptr;
static lv_obj_t *g_powerLabel = nullptr;
static lv_obj_t *g_tempLabel = nullptr;

static lv_obj_t *g_powerButton = nullptr;
static lv_obj_t *g_powerButtonLabel = nullptr;
static lv_obj_t *g_feedQuickButton = nullptr;
static lv_obj_t *g_feedQuickButtonLabel = nullptr;
static lv_obj_t *g_scheduleQuickButton = nullptr;
static lv_obj_t *g_scheduleQuickButtonLabel = nullptr;
static lv_obj_t *g_speedSlider = nullptr;
static lv_obj_t *g_speedLabel = nullptr;
static lv_obj_t *g_mainFeedCountdownLabel = nullptr;

static lv_obj_t *g_feedSlider = nullptr;
static lv_obj_t *g_feedLabel = nullptr;
static lv_obj_t *g_feedCountdownLabel = nullptr;
static lv_obj_t *g_feedToggleButton = nullptr;
static lv_obj_t *g_feedToggleButtonLabel = nullptr;

static lv_obj_t *g_scheduleSwitch = nullptr;
static lv_obj_t *g_scheduleHourRoller = nullptr;
static lv_obj_t *g_scheduleMinuteRoller = nullptr;
static lv_obj_t *g_scheduleClockLabel = nullptr;

static lv_obj_t *g_offConfirmOverlay = nullptr;

static uint8_t clampPercent(uint8_t value, uint8_t minV, uint8_t maxV);
static void startFeedMode(uint8_t minutes);
static void validateAndApplyCommand(const PumpCommand &cmd);
static bool syncClockFromEpochMs(uint64_t epochMs, const char *source);
static void initStatusLed();
static void updateStatusLed(uint32_t nowMs);
static void initPersistentSettings();
static void markSettingsDirty();
static void saveSettingsIfDue(uint32_t nowMs);
static void initPumpPwm();
static void applyPumpPwm();

static bool trySyncClockFromNumericEpoch(uint64_t rawTimeValue, const char *source) {
    if (rawTimeValue >= 1000000000000ULL) {
        return syncClockFromEpochMs(rawTimeValue, source);
    }
    if (rawTimeValue >= 1000000000ULL) {
        return syncClockFromEpochMs(rawTimeValue * 1000ULL, source);
    }
    return false;
}

static void markSettingsDirty() {
    if (!g_persistenceReady) {
        return;
    }
    g_settingsDirty = true;
    g_settingsDirtySinceMs = millis();
}

static void initPersistentSettings() {
    g_persistenceReady = g_preferences.begin("picklepump", false);
    if (!g_persistenceReady) {
        Serial.println("[NVS] Preferences init failed");
        return;
    }

    g_powerOn = g_preferences.getUChar("power_on", g_powerOn ? 1 : 0) != 0;
    g_speedPercent = clampPercent(g_preferences.getUChar("speed_pct", g_speedPercent), 30, 100);
    g_feedDurationMin = clampPercent(g_preferences.getUChar("feed_min", g_feedDurationMin), 1, 30);

    g_scheduleEnabled = g_preferences.getUChar("sched_en", g_scheduleEnabled ? 1 : 0) != 0;
    g_scheduleHour = static_cast<uint8_t>(constrain(static_cast<int>(g_preferences.getUChar("sched_hr", g_scheduleHour)), 0, 23));
    g_scheduleMinute = static_cast<uint8_t>(constrain(static_cast<int>(g_preferences.getUChar("sched_min", g_scheduleMinute)), 0, 59));

    g_lastScheduleYday = -1;
    Serial.println("[NVS] Settings loaded");
}

static void saveSettingsIfDue(uint32_t nowMs) {
    if (!g_persistenceReady || !g_settingsDirty) {
        return;
    }
    if ((nowMs - g_settingsDirtySinceMs) < SETTINGS_SAVE_DEBOUNCE_MS) {
        return;
    }

    g_preferences.putUChar("power_on", g_powerOn ? 1 : 0);
    g_preferences.putUChar("speed_pct", g_speedPercent);
    g_preferences.putUChar("feed_min", g_feedDurationMin);
    g_preferences.putUChar("sched_en", g_scheduleEnabled ? 1 : 0);
    g_preferences.putUChar("sched_hr", g_scheduleHour);
    g_preferences.putUChar("sched_min", g_scheduleMinute);

    g_settingsDirty = false;
    Serial.println("[NVS] Settings saved");
}

static void fillIsoTimestampNow(char *outBuffer, size_t outSize) {
    if (outBuffer == nullptr || outSize == 0) {
        return;
    }

    const time_t now = time(nullptr);
    struct tm tmInfo {};
    if (now > 0 && gmtime_r(&now, &tmInfo) != nullptr) {
        strftime(outBuffer, outSize, "%Y-%m-%dT%H:%M:%SZ", &tmInfo);
        return;
    }

    const time_t fallback = static_cast<time_t>(millis() / 1000);
    if (gmtime_r(&fallback, &tmInfo) != nullptr) {
        strftime(outBuffer, outSize, "%Y-%m-%dT%H:%M:%SZ", &tmInfo);
        return;
    }

    snprintf(outBuffer, outSize, "1970-01-01T00:00:%02luZ", static_cast<unsigned long>((millis() / 1000) % 60));
}

static bool parseIso8601ToEpochMs(const char *isoUtc, uint64_t &outMs) {
    if (isoUtc == nullptr) {
        return false;
    }

    int year = 0;
    int month = 0;
    int day = 0;
    int hour = 0;
    int minute = 0;
    int second = 0;
    const int matched = sscanf(isoUtc, "%4d-%2d-%2dT%2d:%2d:%2dZ", &year, &month, &day, &hour, &minute, &second);
    if (matched != 6) {
        return false;
    }

    struct tm tmInfo {};
    tmInfo.tm_year = year - 1900;
    tmInfo.tm_mon = month - 1;
    tmInfo.tm_mday = day;
    tmInfo.tm_hour = hour;
    tmInfo.tm_min = minute;
    tmInfo.tm_sec = second;

    const time_t epochSec = mktime(&tmInfo);
    if (epochSec <= 0) {
        return false;
    }

    outMs = static_cast<uint64_t>(epochSec) * 1000ULL;
    return true;
}

static bool parseLocalDateTimeToEpochMs(const char *localIso, int tzOffsetMin, uint64_t &outMs) {
    if (localIso == nullptr || localIso[0] == '\0') {
        return false;
    }

    int year = 0;
    int month = 0;
    int day = 0;
    int hour = 0;
    int minute = 0;
    int second = 0;

    int matched = sscanf(localIso, "%4d-%2d-%2dT%2d:%2d:%2d", &year, &month, &day, &hour, &minute, &second);
    if (matched != 6) {
        matched = sscanf(localIso, "%4d-%2d-%2d %2d:%2d:%2d", &year, &month, &day, &hour, &minute, &second);
    }
    if (matched != 6) {
        return false;
    }

    struct tm tmInfo {};
    tmInfo.tm_year = year - 1900;
    tmInfo.tm_mon = month - 1;
    tmInfo.tm_mday = day;
    tmInfo.tm_hour = hour;
    tmInfo.tm_min = minute;
    tmInfo.tm_sec = second;

    time_t epochSec = mktime(&tmInfo);
    if (epochSec <= 0) {
        return false;
    }

    epochSec -= static_cast<time_t>(tzOffsetMin) * 60;
    outMs = static_cast<uint64_t>(epochSec) * 1000ULL;
    return true;
}

static bool extractIso8601OffsetMinutes(const char *iso, int &outOffsetMin) {
    if (iso == nullptr) {
        return false;
    }

    const size_t len = strlen(iso);
    if (len == 0) {
        return false;
    }

    if (iso[len - 1] == 'Z') {
        outOffsetMin = 0;
        return true;
    }

    if (len < 6) {
        return false;
    }

    const char sign = iso[len - 6];
    if ((sign != '+' && sign != '-') || iso[len - 3] != ':') {
        return false;
    }

    const int hh = (iso[len - 5] - '0') * 10 + (iso[len - 4] - '0');
    const int mm = (iso[len - 2] - '0') * 10 + (iso[len - 1] - '0');
    if (hh < 0 || hh > 23 || mm < 0 || mm > 59) {
        return false;
    }

    const int total = hh * 60 + mm;
    outOffsetMin = (sign == '-') ? -total : total;
    return true;
}

static void trySyncClockFromPayloadLocalTime(JsonObjectConst payload) {
    if (payload.isNull()) {
        return;
    }

    const char *epochMsKeys[] = {"local_time_ms", "local_timestamp_ms", "local_epoch_ms", "epoch_ms"};
    for (const char *key : epochMsKeys) {
        JsonVariantConst v = payload[key];
        if (v.isNull()) {
            continue;
        }

        const uint64_t raw = static_cast<uint64_t>(v.as<unsigned long long>());
        if (trySyncClockFromNumericEpoch(raw, key)) {
            return;
        }
    }

    const char *isoKeys[] = {"local_time", "local_time_iso", "local_timestamp", "local_time_utc"};
    for (const char *key : isoKeys) {
        const char *timeStr = payload[key] | "";
        if (timeStr[0] == '\0') {
            continue;
        }

        uint64_t parsedMs = 0;
        if (parseIso8601ToEpochMs(timeStr, parsedMs)) {
            syncClockFromEpochMs(parsedMs, key);
            return;
        }

        int tzOffsetMin = payload["tz_offset_min"] | payload["timezone_offset_min"] | payload["timezone_offset_minutes"] | 0;
        if (tzOffsetMin == 0) {
            int parsedOffset = 0;
            if (extractIso8601OffsetMinutes(timeStr, parsedOffset)) {
                tzOffsetMin = parsedOffset;
            }
        }

        if (parseLocalDateTimeToEpochMs(timeStr, tzOffsetMin, parsedMs)) {
            syncClockFromEpochMs(parsedMs, key);
            return;
        }
    }
}

static bool syncClockFromEpochMs(uint64_t epochMs, const char *source) {
    if (epochMs < 1000000000000ULL) {
        return false;
    }

    struct timeval tv {};
    tv.tv_sec = static_cast<time_t>(epochMs / 1000ULL);
    tv.tv_usec = static_cast<suseconds_t>((epochMs % 1000ULL) * 1000ULL);
    settimeofday(&tv, nullptr);

    g_clockSynced = true;
    g_lastClockSyncMs = epochMs;
    Serial.printf("[Time] Synced from %s epoch_ms=%llu\n", source, static_cast<unsigned long long>(epochMs));
    return true;
}

static void maybeSyncClockFromEnvelope(const JsonDocument &doc) {
    JsonVariantConst tsVariant = doc["timestamp_ms"];
    if (!tsVariant.isNull()) {
        const uint64_t raw = static_cast<uint64_t>(tsVariant.as<unsigned long long>());
        if (trySyncClockFromNumericEpoch(raw, "timestamp_ms")) {
            return;
        }
    }

    const char *sentAt = doc["sent_at"] | "";
    if (sentAt[0] != '\0') {
        uint64_t parsedMs = 0;
        if (parseIso8601ToEpochMs(sentAt, parsedMs)) {
            syncClockFromEpochMs(parsedMs, "sent_at");
            return;
        }
    }

    // Accept time fields nested in payload for compatibility with varied ReefNet frames.
    JsonObjectConst payload = doc["payload"].as<JsonObjectConst>();
    if (payload.isNull()) {
        return;
    }

    JsonVariantConst payloadTsVariant = payload["timestamp_ms"];
    if (!payloadTsVariant.isNull()) {
        const uint64_t raw = static_cast<uint64_t>(payloadTsVariant.as<unsigned long long>());
        if (trySyncClockFromNumericEpoch(raw, "payload.timestamp_ms")) {
            return;
        }
    }

    const char *payloadSentAt = payload["sent_at"] | "";
    if (payloadSentAt[0] != '\0') {
        uint64_t parsedMs = 0;
        if (parseIso8601ToEpochMs(payloadSentAt, parsedMs)) {
            syncClockFromEpochMs(parsedMs, "payload.sent_at");
            return;
        }
    }

    trySyncClockFromPayloadLocalTime(payload);
}

static uint64_t protocolTimestampMs() {
    const time_t now = time(nullptr);
    if (now > 100000) {
        return static_cast<uint64_t>(now) * 1000ULL;
    }
    return static_cast<uint64_t>(millis());
}

static void connectToWifi() {
    if (PICKLE_WIFI_SSID[0] == '\0') {
        return;
    }
    g_wifiConnectInProgress = true;
    g_wifiConnectStartMs = millis();
    g_lastWifiConnectAttemptMs = g_wifiConnectStartMs;
    Serial.printf("[WiFi] Connecting to %s\n", PICKLE_WIFI_SSID);
    WiFi.begin(PICKLE_WIFI_SSID, PICKLE_WIFI_PASS);
}

static void serviceWifiConnection(uint32_t now) {
    if (PICKLE_WIFI_SSID[0] == '\0') {
        return;
    }

    if (WiFi.status() == WL_CONNECTED) {
        if (g_wifiConnectInProgress) {
            g_wifiConnectInProgress = false;
            g_wifiRetryDelayMs = WIFI_RETRY_DELAY_MS;
            Serial.printf("[WiFi] Connected IP=%s RSSI=%d\n", WiFi.localIP().toString().c_str(), static_cast<int>(WiFi.RSSI()));
        }
        return;
    }

    if (g_wifiConnectInProgress) {
        if ((now - g_wifiConnectStartMs) >= WIFI_CONNECT_TIMEOUT_MS) {
            g_wifiConnectInProgress = false;
            if (g_wifiRetryDelayMs < WIFI_MAX_RETRY_DELAY_MS) {
                const uint32_t nextDelay = g_wifiRetryDelayMs * 2U;
                g_wifiRetryDelayMs = (nextDelay > WIFI_MAX_RETRY_DELAY_MS) ? WIFI_MAX_RETRY_DELAY_MS : nextDelay;
            }
            WiFi.disconnect(false, false);
            Serial.printf("[WiFi] Connect timeout, retry in %lu ms\n", static_cast<unsigned long>(g_wifiRetryDelayMs));
        }
        return;
    }

    if (g_lastWifiConnectAttemptMs == 0 || (now - g_lastWifiConnectAttemptMs) >= g_wifiRetryDelayMs) {
        connectToWifi();
    }
}

static bool wsSendJson(const JsonDocument &doc) {
    if (!g_wsClient.isConnected()) {
        return false;
    }

    const size_t expectedLen = measureJson(doc);
    String out;
    out.reserve(expectedLen + 1);
    const size_t len = serializeJson(doc, out);
    if (len == 0 || len != expectedLen) {
        Serial.printf("[WS] Drop frame serialize mismatch len=%u expected=%u\n", static_cast<unsigned>(len), static_cast<unsigned>(expectedLen));
        return false;
    }

    g_wsClient.sendTXT(out);
    return true;
}

static void sendHelloFrame() {
    StaticJsonDocument<256> doc;
    doc["version"] = PROTOCOL_VERSION;
    doc["msg_type"] = "hello";
    doc["timestamp_ms"] = protocolTimestampMs();
    JsonObject payload = doc.createNestedObject("payload");
    payload["client_id"] = MODULE_ID;
    payload["role"] = "pump_controller";
    payload["module_id"] = MODULE_ID;
    payload["submodule_id"] = SUBMODULE_ID;
    wsSendJson(doc);
}

static JsonObject beginModuleEnvelope(JsonDocument &doc, const char *type) {
    doc.clear();
    doc["protocol"] = REEFNET_PROTOCOL;
    doc["module_id"] = MODULE_ID;
    doc["submodule_id"] = SUBMODULE_ID;
    doc["type"] = type;
    char sentAt[25];
    fillIsoTimestampNow(sentAt, sizeof(sentAt));
    doc["sent_at"] = sentAt;
    return doc.createNestedObject("payload");
}

static void sendModuleStatus(const char *reason = nullptr) {
    StaticJsonDocument<1792> doc;
    JsonObject payload = beginModuleEnvelope(doc, "status");
    payload["uptime_s"] = millis() / 1000;

    JsonObject firmware = payload.createNestedObject("firmware");
    firmware["version"] = FIRMWARE_VERSION;
    firmware["build"] = FIRMWARE_BUILD;

    if (WiFi.status() == WL_CONNECTED) {
        JsonObject network = payload.createNestedObject("network");
        network["ip"] = WiFi.localIP().toString();
        network["mac"] = WiFi.macAddress();
        network["ssid"] = WiFi.SSID();
        network["rssi_dbm"] = WiFi.RSSI();
    }

    JsonObject environment = payload.createNestedObject("environment");
    environment["temperature_c"] = g_telemetry.tempC;

    JsonArray subsystems = payload.createNestedArray("subsystems");
    JsonObject pump = subsystems.createNestedObject();
    pump["key"] = "pump";
    pump["label"] = "Pickle Pump";
    pump["kind"] = "actuator";
    pump["submodule_id"] = SUBMODULE_ID;
    pump["state"] = g_outputEnabled ? "running" : "idle";
    pump["badge"] = (g_telemetry.faultMask == 0) ? (g_outputEnabled ? "active" : "ok") : "fault";

    JsonObject setpoints = pump.createNestedObject("setpoints");
    setpoints["power_on"] = g_powerOn;
    setpoints["speed_percent"] = g_speedPercent;
    setpoints["feed_duration_min"] = g_feedDurationMin;
    setpoints["feed_active"] = g_feedActive;
    setpoints["schedule_enabled"] = g_scheduleEnabled;
    setpoints["schedule_hour"] = g_scheduleHour;
    setpoints["schedule_minute"] = g_scheduleMinute;
    setpoints["clock_synced"] = g_clockSynced;
    setpoints["clock_sync_epoch_ms"] = g_lastClockSyncMs;

    JsonObject runtime = pump.createNestedObject("runtime");
    runtime["output_enabled"] = g_outputEnabled;
    runtime["target_rpm"] = g_lastCmd.targetRpm;
    runtime["wifi_connected"] = (WiFi.status() == WL_CONNECTED);
    runtime["ws_connected"] = g_wsConnected;

    JsonObject feed = runtime.createNestedObject("feed");
    const uint32_t nowMs = millis();
    const uint32_t feedRemainingMs = (g_feedActive && g_feedEndMs > nowMs) ? (g_feedEndMs - nowMs) : 0;
    feed["active"] = g_feedActive;
    feed["duration_min"] = g_feedDurationMin;
    feed["remaining_s"] = feedRemainingMs / 1000U;
    feed["end_ms"] = g_feedEndMs;

    JsonObject schedule = runtime.createNestedObject("schedule");
    schedule["enabled"] = g_scheduleEnabled;
    schedule["hour"] = g_scheduleHour;
    schedule["minute"] = g_scheduleMinute;
    schedule["clock_synced"] = g_clockSynced;

    const time_t nowT = time(nullptr);
    if (nowT > 100000) {
        struct tm utcNow {};
        if (gmtime_r(&nowT, &utcNow) != nullptr) {
            struct tm nextTm = utcNow;
            nextTm.tm_hour = g_scheduleHour;
            nextTm.tm_min = g_scheduleMinute;
            nextTm.tm_sec = 0;
            time_t nextEpoch = mktime(&nextTm);
            if (nextEpoch <= nowT) {
                nextEpoch += 24 * 60 * 60;
            }
            schedule["next_epoch_ms"] = static_cast<uint64_t>(nextEpoch) * 1000ULL;
        }
    }

    JsonArray sensors = pump.createNestedArray("sensors");
    JsonObject rpm = sensors.createNestedObject();
    rpm["label"] = "RPM";
    rpm["value"] = g_telemetry.rpmEstimate;
    rpm["unit"] = "rpm";

    JsonObject current = sensors.createNestedObject();
    current["label"] = "Current";
    current["value"] = g_telemetry.currentA;
    current["unit"] = "A";

    JsonObject voltage = sensors.createNestedObject();
    voltage["label"] = "Voltage";
    voltage["value"] = g_telemetry.voltageV;
    voltage["unit"] = "V";

    JsonObject temp = sensors.createNestedObject();
    temp["label"] = "Temperature";
    temp["value"] = g_telemetry.tempC;
    temp["unit"] = "C";

    JsonObject faults = sensors.createNestedObject();
    faults["label"] = "Fault Mask";
    faults["value"] = g_telemetry.faultMask;

    if (wsSendJson(doc)) {
        g_lastModuleStatusTxMs = millis();
        if (reason != nullptr && reason[0] != '\0') {
            Serial.printf("[WS] tx status reason=%s\n", reason);
        }
    }
}

static void sendModuleConfig() {
    StaticJsonDocument<768> doc;
    JsonObject payload = beginModuleEnvelope(doc, "config");

    JsonObject pump = payload.createNestedObject("pump");
    pump["power_on"] = g_powerOn;
    pump["speed_percent"] = g_speedPercent;
    pump["feed_duration_min"] = g_feedDurationMin;
    pump["feed_active"] = g_feedActive;
    pump["schedule_enabled"] = g_scheduleEnabled;
    pump["schedule_hour"] = g_scheduleHour;
    pump["schedule_minute"] = g_scheduleMinute;

    wsSendJson(doc);
}

static void sendModuleManifest() {
    StaticJsonDocument<900> doc;
    JsonObject payload = beginModuleEnvelope(doc, "module_manifest");
    payload["command_set"] = "reefnet.control.v1";

    JsonArray submodules = payload.createNestedArray("submodules");
    JsonObject pumpSub = submodules.createNestedObject();
    pumpSub["key"] = "pump";
    pumpSub["label"] = "Pickle Pump";
    pumpSub["kind"] = "pump";
    pumpSub["submodule_id"] = SUBMODULE_ID;
    JsonArray capabilities = pumpSub.createNestedArray("capabilities");
    capabilities.add("speed_control");
    capabilities.add("feed_mode");
    capabilities.add("schedule");
    capabilities.add("time_sync");

    JsonArray commands = payload.createNestedArray("commands");
    commands.add("set_param");
    commands.add("set_parameter");
    commands.add("status_request");
    commands.add("module_manifest_request");
    commands.add("config_request");
    commands.add("ping");
    commands.add("time_sync");

    JsonArray writable = payload.createNestedArray("writable_parameters");
    writable.add("power_on");
    writable.add("speed_percent");
    writable.add("feed_duration_min");
    writable.add("feed_active");
    writable.add("start_feed");
    writable.add("schedule_enabled");
    writable.add("schedule_hour");
    writable.add("schedule_minute");

    wsSendJson(doc);
}

static bool applyModuleParam(const char *name, JsonVariantConst value) {
    if (name == nullptr || name[0] == '\0' || value.isNull()) {
        return false;
    }

    if (strcmp(name, "power_on") == 0) {
        g_powerOn = value.as<bool>();
        markSettingsDirty();
        return true;
    }
    if (strcmp(name, "speed_percent") == 0) {
        g_speedPercent = clampPercent(static_cast<uint8_t>(value.as<int>()), 30, 100);
        markSettingsDirty();
        return true;
    }
    if (strcmp(name, "feed_duration_min") == 0) {
        g_feedDurationMin = clampPercent(static_cast<uint8_t>(value.as<int>()), 1, 30);
        if (g_feedSlider != nullptr) {
            lv_slider_set_value(g_feedSlider, g_feedDurationMin, LV_ANIM_OFF);
        }
        markSettingsDirty();
        return true;
    }
    if (strcmp(name, "feed_active") == 0) {
        if (value.as<bool>() || value.as<int>() == 1) {
            startFeedMode(g_feedDurationMin);
        } else {
            g_feedActive = false;
            g_feedEndMs = 0;
        }
        return true;
    }
    if (strcmp(name, "start_feed") == 0) {
        if (value.as<bool>() || value.as<int>() == 1) {
            startFeedMode(g_feedDurationMin);
            return true;
        }
        return false;
    }
    if (strcmp(name, "schedule_enabled") == 0) {
        const bool prevEnabled = g_scheduleEnabled;
        g_scheduleEnabled = value.as<bool>();
        if (g_scheduleEnabled != prevEnabled) {
            g_lastScheduleYday = -1;
            markSettingsDirty();
        }
        return true;
    }
    if (strcmp(name, "schedule_hour") == 0) {
        g_scheduleHour = static_cast<uint8_t>(constrain(value.as<int>(), 0, 23));
        g_lastScheduleYday = -1;
        if (g_scheduleHourRoller != nullptr) {
            lv_roller_set_selected(g_scheduleHourRoller, g_scheduleHour, LV_ANIM_OFF);
        }
        markSettingsDirty();
        return true;
    }
    if (strcmp(name, "schedule_minute") == 0) {
        g_scheduleMinute = static_cast<uint8_t>(constrain(value.as<int>(), 0, 59));
        g_lastScheduleYday = -1;
        if (g_scheduleMinuteRoller != nullptr) {
            lv_roller_set_selected(g_scheduleMinuteRoller, g_scheduleMinute, LV_ANIM_OFF);
        }
        markSettingsDirty();
        return true;
    }
    return false;
}

static bool handleSetParamMap(JsonObjectConst params) {
    bool updated = false;
    for (JsonPairConst kv : params) {
        updated |= applyModuleParam(kv.key().c_str(), kv.value());
    }
    return updated;
}

static bool handleTimeSyncCommand(const JsonObjectConst &controlPayload) {
    JsonObjectConst params = controlPayload["parameters"].as<JsonObjectConst>();
    if (params.isNull()) {
        return false;
    }

    const char *localIso = params["local_iso"] | "";
    if (localIso[0] != '\0') {
        uint64_t parsedMs = 0;
        if (parseIso8601ToEpochMs(localIso, parsedMs) && syncClockFromEpochMs(parsedMs, "control.time_sync.local_iso")) {
            return true;
        }

        int tzOffsetMin = params["timezone_offset_minutes"] | params["timezone_offset_min"] | 0;
        if (tzOffsetMin == 0) {
            int parsedOffset = 0;
            if (extractIso8601OffsetMinutes(localIso, parsedOffset)) {
                tzOffsetMin = parsedOffset;
            }
        }

        if (parseLocalDateTimeToEpochMs(localIso, tzOffsetMin, parsedMs) && syncClockFromEpochMs(parsedMs, "control.time_sync.local_iso+offset")) {
            return true;
        }
    }

    const char *utcIso = params["utc_iso"] | "";
    if (utcIso[0] != '\0') {
        uint64_t parsedMs = 0;
        if (parseIso8601ToEpochMs(utcIso, parsedMs) && syncClockFromEpochMs(parsedMs, "control.time_sync.utc_iso")) {
            return true;
        }
    }

    JsonVariantConst unixMsVar = params["unix_ms"];
    if (!unixMsVar.isNull()) {
        const uint64_t raw = static_cast<uint64_t>(unixMsVar.as<unsigned long long>());
        if (trySyncClockFromNumericEpoch(raw, "control.time_sync.unix_ms")) {
            return true;
        }
    }

    return false;
}

static void handleControlMessage(const JsonObjectConst &payload) {
    const char *command = payload["command"] | "";
    if (!command[0]) {
        return;
    }

    Serial.printf("[WS] rx control command=%s\n", command);

    if (strcmp(command, "status_request") == 0 || strcmp(command, "request_status") == 0 || strcmp(command, "ping") == 0) {
        sendModuleStatus("status_request");
        return;
    }

    if (strcmp(command, "module_manifest_request") == 0 || strcmp(command, "config_request") == 0) {
        sendModuleManifest();
        sendModuleConfig();
        sendModuleStatus("manifest_or_config_request");
        return;
    }

    if (strcmp(command, "time_sync") == 0) {
        if (handleTimeSyncCommand(payload)) {
            sendModuleStatus("time_sync");
        }
        return;
    }

    if (strcmp(command, "set_param") == 0 || strcmp(command, "set_parameter") == 0) {
        JsonObjectConst params = payload["parameters"].as<JsonObjectConst>();
        if (params.isNull()) {
            return;
        }

        bool updated = false;
        const char *singleName = params["name"] | params["param"] | "";
        JsonVariantConst singleValue = params["value"];
        if (singleName[0] && !singleValue.isNull()) {
            updated = applyModuleParam(singleName, singleValue);
        } else {
            updated = handleSetParamMap(params);
        }

        if (updated) {
            sendModuleConfig();
            sendModuleStatus("set_param");
        }
        return;
    }
}

static const char *faultCodeForBit(uint16_t bit) {
    if (bit == static_cast<uint16_t>(FaultBits::OverCurrent)) return "overcurrent";
    if (bit == static_cast<uint16_t>(FaultBits::Stall)) return "stall";
    if (bit == static_cast<uint16_t>(FaultBits::OverTemp)) return "overtemp";
    if (bit == static_cast<uint16_t>(FaultBits::UnderVoltage)) return "undervoltage";
    if (bit == static_cast<uint16_t>(FaultBits::SensorFault)) return "sensor_fault";
    if (bit == static_cast<uint16_t>(FaultBits::CommsTimeout)) return "comms_timeout";
    if (bit == static_cast<uint16_t>(FaultBits::InvalidConfig)) return "invalid_config";
    return nullptr;
}

static void publishAlarmBit(const char *code, bool active) {
    if (code == nullptr) {
        return;
    }

    StaticJsonDocument<320> doc;
    doc["version"] = PROTOCOL_VERSION;
    doc["msg_type"] = "alarm";
    doc["timestamp_ms"] = protocolTimestampMs();
    JsonObject payload = doc.createNestedObject("payload");
    payload["code"] = code;
    payload["severity"] = active ? "critical" : "info";
    payload["active"] = active;
    payload["ack_required"] = active;
    wsSendJson(doc);
}

static void publishAlarmsIfChanged() {
    const uint16_t currentMask = g_telemetry.faultMask;
    const uint16_t changed = static_cast<uint16_t>(currentMask ^ g_lastAlarmMask);
    if (changed == 0) {
        return;
    }

    for (uint8_t i = 0; i < 16; ++i) {
        const uint16_t bit = static_cast<uint16_t>(1U << i);
        if ((changed & bit) == 0) {
            continue;
        }

        const char *code = faultCodeForBit(bit);
        if (code != nullptr) {
            const bool active = (currentMask & bit) != 0;
            publishAlarmBit(code, active);
        }
    }

    g_lastAlarmMask = currentMask;
}

static void publishTelemetryWs() {
    StaticJsonDocument<320> doc;
    doc["version"] = PROTOCOL_VERSION;
    doc["msg_type"] = "telemetry";
    doc["timestamp_ms"] = protocolTimestampMs();
    JsonObject payload = doc.createNestedObject("payload");
    payload["rpm"] = g_telemetry.rpmEstimate;
    payload["current_a"] = g_telemetry.currentA;
    payload["voltage_v"] = g_telemetry.voltageV;
    payload["temperature_c"] = g_telemetry.tempC;
    payload["fault_mask"] = g_telemetry.faultMask;
    wsSendJson(doc);
}

static void applyInboundCommandJson(JsonObjectConst payload) {
    if (payload.isNull()) {
        return;
    }

    PumpCommand cmd{};
    cmd.tsMs = millis();
    cmd.targetRpm = static_cast<uint16_t>(constrain(payload["target_rpm"].as<int>(), 0, static_cast<int>(g_config.limits.maxRpm)));
    cmd.enable = payload["enable"].as<bool>() ? 1 : 0;
    cmd.feedMode = payload["feed_mode"].as<bool>() ? 1 : 0;

    const int ramp = payload["ramp_rpm_per_sec"] | static_cast<int>(g_config.rampRateRpmPerSec);
    g_config.rampRateRpmPerSec = static_cast<uint16_t>(constrain(ramp, 10, 2500));

    g_remoteCmd = cmd;
    g_remoteCommandActive = true;

    g_powerOn = (cmd.enable != 0);
    g_feedActive = (cmd.feedMode != 0);
    if (g_feedActive) {
        g_feedEndMs = millis() + static_cast<uint32_t>(g_feedDurationMin) * 60000UL;
    }

    const uint32_t pct = (static_cast<uint32_t>(cmd.targetRpm) * 100UL) / g_config.limits.maxRpm;
    g_speedPercent = clampPercent(static_cast<uint8_t>(pct), 30, 100);

    validateAndApplyCommand(cmd);
}

static void handleWebSocketText(const uint8_t *payload, size_t length) {
    StaticJsonDocument<1536> doc;
    const DeserializationError err = deserializeJson(doc, payload, length);
    if (err) {
        Serial.printf("[WS] JSON parse error len=%u err=%s\n", static_cast<unsigned>(length), err.c_str());
        return;
    }

    const char *targetModuleId = doc["module_id"] | "";
    if (targetModuleId[0] != '\0' && strcmp(targetModuleId, MODULE_ID) != 0) {
        return;
    }

    const char *targetSubmoduleId = doc["submodule_id"] | "";
    if (targetSubmoduleId[0] != '\0' && strcmp(targetSubmoduleId, SUBMODULE_ID) != 0) {
        return;
    }

    maybeSyncClockFromEnvelope(doc);

    const char *type = doc["type"] | "";
    if (strcmp(type, "control") == 0) {
        const JsonObjectConst controlPayload = doc["payload"].as<JsonObjectConst>();
        if (!controlPayload.isNull()) {
            handleControlMessage(controlPayload);
        }
        return;
    }

    const char *controlMsgType = doc["msg_type"] | "";
    if (strcmp(controlMsgType, "control") == 0) {
        const JsonObjectConst controlPayload = doc["payload"].as<JsonObjectConst>();
        if (!controlPayload.isNull()) {
            handleControlMessage(controlPayload);
        }
        return;
    }

    const char *msgType = doc["msg_type"] | "";
    if (strcmp(msgType, "command") != 0) {
        return;
    }

    const JsonObjectConst commandPayload = doc["payload"].as<JsonObjectConst>();
    applyInboundCommandJson(commandPayload);
}

static void configureWebSocket() {
    Serial.printf("[WS] Begin ws://%s:%u%s\n", PICKLE_WS_HOST, static_cast<unsigned>(PICKLE_WS_PORT), PICKLE_WS_PATH);
    g_wsClient.begin(PICKLE_WS_HOST, PICKLE_WS_PORT, PICKLE_WS_PATH);
    g_wsClient.onEvent([](WStype_t type, uint8_t *payload, size_t length) {
        switch (type) {
            case WStype_CONNECTED:
                g_wsConnected = true;
                g_wsConnectedSinceMs = millis();
                g_wsConnectCount++;
                Serial.printf("[WS] Connected count=%lu path=%s\n", static_cast<unsigned long>(g_wsConnectCount), PICKLE_WS_PATH);
                sendModuleManifest();
                sendModuleConfig();
                sendModuleStatus("ws_connected");
                break;
            case WStype_DISCONNECTED:
                g_wsConnected = false;
                g_wsDisconnectCount++;
                Serial.printf(
                    "[WS] Disconnected count=%lu wifi=%d alive_ms=%lu\n",
                    static_cast<unsigned long>(g_wsDisconnectCount),
                    static_cast<int>(WiFi.status()),
                    static_cast<unsigned long>(millis() - g_wsConnectedSinceMs)
                );
                break;
            case WStype_ERROR:
                if (payload != nullptr && length > 0) {
                    Serial.printf("[WS] Error len=%u msg=%.*s\n", static_cast<unsigned>(length), static_cast<int>(length), reinterpret_cast<const char *>(payload));
                } else {
                    Serial.println("[WS] Error unknown");
                }
                break;
            case WStype_TEXT:
                handleWebSocketText(payload, length);
                break;
            default:
                break;
        }
    });
    g_wsClient.setReconnectInterval(WIFI_RETRY_DELAY_MS);
    g_wsClient.enableHeartbeat(WS_HEARTBEAT_INTERVAL_MS, WS_HEARTBEAT_TIMEOUT_MS, WS_HEARTBEAT_MAX_MISSED);
}

static uint8_t clampPercent(uint8_t value, uint8_t minV, uint8_t maxV) {
    if (value < minV) return minV;
    if (value > maxV) return maxV;
    return value;
}

static bool touchReadRegister(uint8_t reg, uint8_t *buffer, size_t len) {
    Wire.beginTransmission(TOUCH_I2C_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }

    const size_t readLen = Wire.requestFrom(TOUCH_I2C_ADDR, static_cast<uint8_t>(len));
    if (readLen != len) {
        return false;
    }

    for (size_t i = 0; i < len; ++i) {
        buffer[i] = static_cast<uint8_t>(Wire.read());
    }

    return true;
}

static bool readTouchPoint(int16_t &xOut, int16_t &yOut) {
    uint8_t points = 0;
    if (!touchReadRegister(0x02, &points, 1)) {
        return false;
    }

    if ((points & 0x0F) == 0) {
        return false;
    }

    uint8_t xy[4] = {};
    if (!touchReadRegister(0x03, xy, sizeof(xy))) {
        return false;
    }

    const int16_t rawX = static_cast<int16_t>(((xy[0] & 0x0F) << 8) | xy[1]);
    const int16_t rawY = static_cast<int16_t>(((xy[2] & 0x0F) << 8) | xy[3]);

    // Transform portrait touch coordinates to landscape display rotation=1.
    int16_t sx = rawY;
    int16_t sy = static_cast<int16_t>(239 - rawX);

    if (sx < 0) sx = 0;
    if (sx > 319) sx = 319;
    if (sy < 0) sy = 0;
    if (sy > 239) sy = 239;

    xOut = sx;
    yOut = sy;
    return true;
}

static void touchReadCb(lv_indev_t *indev, lv_indev_data_t *data) {
    (void)indev;

    int16_t x = 0;
    int16_t y = 0;
    const bool touched = g_touchReady && readTouchPoint(x, y);

    if (touched) {
        data->state = LV_INDEV_STATE_PRESSED;
        data->point.x = x;
        data->point.y = y;
    } else {
        data->state = LV_INDEV_STATE_RELEASED;
    }
}

static void startFeedMode(uint8_t minutes) {
    g_feedActive = true;
    g_feedEndMs = millis() + static_cast<uint32_t>(minutes) * 60000UL;
}

static void onPowerButton(lv_event_t *event) {
    if (lv_event_get_code(event) != LV_EVENT_CLICKED) return;

    if (g_powerOn) {
        if (g_offConfirmOverlay != nullptr) {
            lv_obj_clear_flag(g_offConfirmOverlay, LV_OBJ_FLAG_HIDDEN);
        }
    } else {
        g_powerOn = true;
        markSettingsDirty();
    }
}

static void onConfirmOffYes(lv_event_t *event) {
    if (lv_event_get_code(event) != LV_EVENT_CLICKED) return;
    g_powerOn = false;
    markSettingsDirty();
    if (g_offConfirmOverlay != nullptr) {
        lv_obj_add_flag(g_offConfirmOverlay, LV_OBJ_FLAG_HIDDEN);
    }
}

static void onConfirmOffNo(lv_event_t *event) {
    if (lv_event_get_code(event) != LV_EVENT_CLICKED) return;
    if (g_offConfirmOverlay != nullptr) {
        lv_obj_add_flag(g_offConfirmOverlay, LV_OBJ_FLAG_HIDDEN);
    }
}

static void onSpeedChanged(lv_event_t *event) {
    if (lv_event_get_code(event) != LV_EVENT_VALUE_CHANGED || g_speedSlider == nullptr) return;
    g_speedPercent = static_cast<uint8_t>(lv_slider_get_value(g_speedSlider));
    markSettingsDirty();
}

static void onFeedDurationChanged(lv_event_t *event) {
    if (lv_event_get_code(event) != LV_EVENT_VALUE_CHANGED || g_feedSlider == nullptr) return;
    g_feedDurationMin = static_cast<uint8_t>(lv_slider_get_value(g_feedSlider));
    markSettingsDirty();
}

static void onFeedToggle(lv_event_t *event) {
    if (lv_event_get_code(event) != LV_EVENT_CLICKED) return;
    if (g_feedActive) {
        g_feedActive = false;
    } else {
        startFeedMode(g_feedDurationMin);
    }
}

static void onFeedQuickToggle(lv_event_t *event) {
    if (lv_event_get_code(event) != LV_EVENT_CLICKED) return;
    if (g_feedActive) {
        g_feedActive = false;
    } else {
        startFeedMode(g_feedDurationMin);
    }
}

static void onScheduleEnableChanged(lv_event_t *event) {
    if (lv_event_get_code(event) != LV_EVENT_VALUE_CHANGED || g_scheduleSwitch == nullptr) return;
    const bool prevEnabled = g_scheduleEnabled;
    g_scheduleEnabled = lv_obj_has_state(g_scheduleSwitch, LV_STATE_CHECKED);
    if (g_scheduleEnabled != prevEnabled) {
        g_lastScheduleYday = -1;
        markSettingsDirty();
    }
}

static void onScheduleHourChanged(lv_event_t *event) {
    if (lv_event_get_code(event) != LV_EVENT_VALUE_CHANGED || g_scheduleHourRoller == nullptr) return;
    const uint8_t newHour = static_cast<uint8_t>(lv_roller_get_selected(g_scheduleHourRoller));
    if (newHour != g_scheduleHour) {
        g_scheduleHour = newHour;
        g_lastScheduleYday = -1;
        markSettingsDirty();
    }
}

static void onScheduleMinuteChanged(lv_event_t *event) {
    if (lv_event_get_code(event) != LV_EVENT_VALUE_CHANGED || g_scheduleMinuteRoller == nullptr) return;
    const uint8_t newMinute = static_cast<uint8_t>(lv_roller_get_selected(g_scheduleMinuteRoller));
    if (newMinute != g_scheduleMinute) {
        g_scheduleMinute = newMinute;
        g_lastScheduleYday = -1;
        markSettingsDirty();
    }
}

static void onScheduleQuickToggle(lv_event_t *event) {
    if (lv_event_get_code(event) != LV_EVENT_CLICKED) return;
    const bool prevEnabled = g_scheduleEnabled;
    g_scheduleEnabled = !g_scheduleEnabled;
    if (g_scheduleEnabled != prevEnabled) {
        g_lastScheduleYday = -1;
        markSettingsDirty();
    }
    if (g_scheduleSwitch != nullptr) {
        if (g_scheduleEnabled) {
            lv_obj_add_state(g_scheduleSwitch, LV_STATE_CHECKED);
        } else {
            lv_obj_remove_state(g_scheduleSwitch, LV_STATE_CHECKED);
        }
    }
}

static void lvglFlush(lv_display_t *display, const lv_area_t *area, uint8_t *pxMap) {
    (void)display;

    const uint16_t width = static_cast<uint16_t>(area->x2 - area->x1 + 1);
    const uint16_t height = static_cast<uint16_t>(area->y2 - area->y1 + 1);

    g_tft.startWrite();
    g_tft.setAddrWindow(area->x1, area->y1, width, height);
    g_tft.pushColors(reinterpret_cast<uint16_t *>(pxMap), static_cast<uint32_t>(width) * height, true);
    g_tft.endWrite();

    lv_display_flush_ready(display);
}

static void initDisplay() {
    g_tft.init();
    g_tft.invertDisplay(false);
    g_tft.setRotation(1);
    g_tft.fillScreen(TFT_BLACK);

    pinMode(TFT_BL, OUTPUT);
    digitalWrite(TFT_BL, HIGH);

    lv_init();
    g_display = lv_display_create(320, 240);
    lv_display_set_color_format(g_display, LV_COLOR_FORMAT_RGB565);
    lv_display_set_flush_cb(g_display, lvglFlush);
    lv_display_set_buffers(g_display, g_lvBuffer, nullptr, sizeof(g_lvBuffer), LV_DISPLAY_RENDER_MODE_PARTIAL);

    pinMode(TOUCH_RST_PIN, OUTPUT);
    digitalWrite(TOUCH_RST_PIN, LOW);
    delay(8);
    digitalWrite(TOUCH_RST_PIN, HIGH);
    delay(50);

    Wire.begin(TOUCH_SDA_PIN, TOUCH_SCL_PIN, 400000);
    g_touchReady = true;

    g_touchIndev = lv_indev_create();
    lv_indev_set_type(g_touchIndev, LV_INDEV_TYPE_POINTER);
    lv_indev_set_read_cb(g_touchIndev, touchReadCb);
}

static lv_obj_t *createCard(lv_obj_t *parent) {
    lv_obj_t *card = lv_obj_create(parent);
    lv_obj_set_size(card, 304, 224);
    lv_obj_align(card, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(card, lv_color_hex(COLOR_SURFACE_HEX), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(card, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_radius(card, 18, LV_PART_MAIN);
    lv_obj_set_style_border_width(card, 0, LV_PART_MAIN);
    lv_obj_set_style_shadow_width(card, 18, LV_PART_MAIN);
    lv_obj_set_style_shadow_opa(card, LV_OPA_20, LV_PART_MAIN);
    lv_obj_set_style_shadow_color(card, lv_color_hex(0x000000), LV_PART_MAIN);
    lv_obj_set_style_shadow_ofs_y(card, 4, LV_PART_MAIN);
    lv_obj_set_style_pad_all(card, 14, LV_PART_MAIN);
    return card;
}

static void initUi() {
    lv_obj_t *screen = lv_screen_active();
    lv_obj_set_style_bg_color(screen, lv_color_hex(COLOR_BG_HEX), LV_PART_MAIN);
    lv_obj_set_style_bg_grad_color(screen, lv_color_hex(COLOR_BG_GRAD_HEX), LV_PART_MAIN);
    lv_obj_set_style_bg_grad_dir(screen, LV_GRAD_DIR_VER, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, LV_PART_MAIN);

    lv_obj_t *tabView = lv_tabview_create(screen);
    lv_tabview_set_tab_bar_position(tabView, LV_DIR_TOP);
    lv_tabview_set_tab_bar_size(tabView, 40);
    lv_obj_set_size(tabView, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_bg_opa(tabView, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_border_width(tabView, 0, LV_PART_MAIN);

    lv_obj_t *tabButtons = lv_tabview_get_tab_btns(tabView);
    if (tabButtons != nullptr) {
        lv_obj_set_style_bg_color(tabButtons, lv_color_hex(COLOR_SURFACE_ALT_HEX), LV_PART_MAIN);
        lv_obj_set_style_bg_opa(tabButtons, LV_OPA_COVER, LV_PART_MAIN);
        lv_obj_set_style_radius(tabButtons, 0, LV_PART_MAIN);
        lv_obj_set_style_border_width(tabButtons, 0, LV_PART_MAIN);

        lv_obj_set_style_text_color(tabButtons, lv_color_hex(COLOR_TEXT_MUTED_HEX), LV_PART_ITEMS);
        lv_obj_set_style_bg_opa(tabButtons, LV_OPA_TRANSP, LV_PART_ITEMS);
        lv_obj_set_style_border_width(tabButtons, 0, LV_PART_ITEMS);

    }

    lv_obj_t *tabMain = lv_tabview_add_tab(tabView, "Main");
    lv_obj_t *tabFeed = lv_tabview_add_tab(tabView, "Feed");
    lv_obj_t *tabSchedule = lv_tabview_add_tab(tabView, "Sched");
    lv_obj_t *tabStatus = lv_tabview_add_tab(tabView, "Status");

    lv_obj_t *mainCard = createCard(tabMain);

    g_statusLabel = lv_label_create(mainCard);
    lv_label_set_text(g_statusLabel, "Status: BOOT");
    lv_obj_set_style_text_color(g_statusLabel, lv_color_hex(COLOR_TEXT_MUTED_HEX), LV_PART_MAIN);
    lv_obj_align(g_statusLabel, LV_ALIGN_TOP_LEFT, 0, 2);

    g_wifiLabel = lv_label_create(mainCard);
    lv_label_set_text(g_wifiLabel, "WiFi: --");
    lv_obj_set_style_text_color(g_wifiLabel, lv_color_hex(COLOR_TEXT_MUTED_HEX), LV_PART_MAIN);
    lv_obj_align(g_wifiLabel, LV_ALIGN_TOP_RIGHT, 0, 2);

    g_speedSlider = lv_slider_create(mainCard);
    lv_obj_set_width(g_speedSlider, 170);
    lv_obj_align(g_speedSlider, LV_ALIGN_TOP_MID, 0, 28);
    lv_slider_set_range(g_speedSlider, 30, 100);
    lv_slider_set_value(g_speedSlider, g_speedPercent, LV_ANIM_OFF);
    lv_obj_add_event_cb(g_speedSlider, onSpeedChanged, LV_EVENT_VALUE_CHANGED, nullptr);

    g_speedLabel = lv_label_create(mainCard);
    lv_label_set_text(g_speedLabel, "Speed 60%");
    lv_obj_set_style_text_color(g_speedLabel, lv_color_hex(COLOR_TEXT_MUTED_HEX), LV_PART_MAIN);
    lv_obj_align_to(g_speedLabel, g_speedSlider, LV_ALIGN_OUT_BOTTOM_MID, 0, 2);

    g_powerButton = lv_btn_create(mainCard);
    lv_obj_set_size(g_powerButton, 108, 34);
    lv_obj_align(g_powerButton, LV_ALIGN_CENTER, -62, -8);
    lv_obj_add_event_cb(g_powerButton, onPowerButton, LV_EVENT_CLICKED, nullptr);
    g_powerButtonLabel = lv_label_create(g_powerButton);
    lv_label_set_text(g_powerButtonLabel, "POWER ON");
    lv_obj_center(g_powerButtonLabel);

    g_feedQuickButton = lv_btn_create(mainCard);
    lv_obj_set_size(g_feedQuickButton, 108, 34);
    lv_obj_align(g_feedQuickButton, LV_ALIGN_CENTER, 62, -8);
    lv_obj_add_event_cb(g_feedQuickButton, onFeedQuickToggle, LV_EVENT_CLICKED, nullptr);
    g_feedQuickButtonLabel = lv_label_create(g_feedQuickButton);
    lv_label_set_text(g_feedQuickButtonLabel, "FEED OFF");
    lv_obj_center(g_feedQuickButtonLabel);

    g_scheduleQuickButton = lv_btn_create(mainCard);
    lv_obj_set_size(g_scheduleQuickButton, 108, 34);
    lv_obj_align(g_scheduleQuickButton, LV_ALIGN_CENTER, 0, 36);
    lv_obj_add_event_cb(g_scheduleQuickButton, onScheduleQuickToggle, LV_EVENT_CLICKED, nullptr);
    g_scheduleQuickButtonLabel = lv_label_create(g_scheduleQuickButton);
    lv_label_set_text(g_scheduleQuickButtonLabel, "SCHED OFF");
    lv_obj_center(g_scheduleQuickButtonLabel);

    g_mainFeedCountdownLabel = lv_label_create(mainCard);
    lv_label_set_text(g_mainFeedCountdownLabel, "");
    lv_obj_set_style_text_color(g_mainFeedCountdownLabel, lv_color_hex(COLOR_TEXT_MUTED_HEX), LV_PART_MAIN);
    lv_obj_align(g_mainFeedCountdownLabel, LV_ALIGN_BOTTOM_MID, 0, -10);

    lv_obj_t *statusCard = createCard(tabStatus);
    lv_obj_t *statusTitle = lv_label_create(statusCard);
    lv_label_set_text(statusTitle, "System Status");
    lv_obj_set_style_text_color(statusTitle, lv_color_hex(COLOR_TEXT_PRIMARY_HEX), LV_PART_MAIN);
    lv_obj_align(statusTitle, LV_ALIGN_TOP_LEFT, 0, 8);

    g_rpmLabel = lv_label_create(statusCard);
    lv_label_set_text(g_rpmLabel, "RPM: 0");
    lv_obj_set_style_text_color(g_rpmLabel, lv_color_hex(COLOR_TEXT_PRIMARY_HEX), LV_PART_MAIN);
    lv_obj_align(g_rpmLabel, LV_ALIGN_TOP_LEFT, 0, 44);

    g_powerLabel = lv_label_create(statusCard);
    lv_label_set_text(g_powerLabel, "Power OFF  I: 0.00A V: 0.00V");
    lv_obj_set_style_text_color(g_powerLabel, lv_color_hex(COLOR_ACCENT_HEX), LV_PART_MAIN);
    lv_obj_align(g_powerLabel, LV_ALIGN_TOP_LEFT, 0, 72);

    g_tempLabel = lv_label_create(statusCard);
    lv_label_set_text(g_tempLabel, "Temp: 0.0C  Faults: 0x0000");
    lv_obj_set_style_text_color(g_tempLabel, lv_color_hex(COLOR_TEXT_MUTED_HEX), LV_PART_MAIN);
    lv_obj_align(g_tempLabel, LV_ALIGN_TOP_LEFT, 0, 100);

    lv_obj_t *feedCard = createCard(tabFeed);
    lv_obj_t *feedTitle = lv_label_create(feedCard);
    lv_label_set_text(feedTitle, "Feed Timer");
    lv_obj_set_style_text_color(feedTitle, lv_color_hex(COLOR_TEXT_PRIMARY_HEX), LV_PART_MAIN);
    lv_obj_align(feedTitle, LV_ALIGN_TOP_LEFT, 0, 8);

    g_feedSlider = lv_slider_create(feedCard);
    lv_obj_set_width(g_feedSlider, 260);
    lv_obj_align(g_feedSlider, LV_ALIGN_TOP_MID, 0, 44);
    lv_slider_set_range(g_feedSlider, 1, 30);
    lv_slider_set_value(g_feedSlider, g_feedDurationMin, LV_ANIM_OFF);
    lv_obj_add_event_cb(g_feedSlider, onFeedDurationChanged, LV_EVENT_VALUE_CHANGED, nullptr);

    g_feedLabel = lv_label_create(feedCard);
    lv_label_set_text(g_feedLabel, "Duration: 10 min");
    lv_obj_set_style_text_color(g_feedLabel, lv_color_hex(COLOR_TEXT_MUTED_HEX), LV_PART_MAIN);
    lv_obj_align_to(g_feedLabel, g_feedSlider, LV_ALIGN_OUT_TOP_LEFT, 0, -6);

    g_feedToggleButton = lv_btn_create(feedCard);
    lv_obj_set_size(g_feedToggleButton, 170, 40);
    lv_obj_align(g_feedToggleButton, LV_ALIGN_CENTER, 0, 26);
    lv_obj_add_event_cb(g_feedToggleButton, onFeedToggle, LV_EVENT_CLICKED, nullptr);
    g_feedToggleButtonLabel = lv_label_create(g_feedToggleButton);
    lv_label_set_text(g_feedToggleButtonLabel, "Start Feed");
    lv_obj_center(g_feedToggleButtonLabel);

    g_feedCountdownLabel = lv_label_create(feedCard);
    lv_label_set_text(g_feedCountdownLabel, "Feed inactive");
    lv_obj_set_style_text_color(g_feedCountdownLabel, lv_color_hex(COLOR_TEXT_PRIMARY_HEX), LV_PART_MAIN);
    lv_obj_align(g_feedCountdownLabel, LV_ALIGN_BOTTOM_MID, 0, -14);

    lv_obj_t *scheduleCard = createCard(tabSchedule);
    lv_obj_t *scheduleTitle = lv_label_create(scheduleCard);
    lv_label_set_text(scheduleTitle, "Daily Feed Schedule");
    lv_obj_set_style_text_color(scheduleTitle, lv_color_hex(COLOR_TEXT_PRIMARY_HEX), LV_PART_MAIN);
    lv_obj_align(scheduleTitle, LV_ALIGN_TOP_LEFT, 0, 8);

    g_scheduleSwitch = lv_switch_create(scheduleCard);
    lv_obj_align(g_scheduleSwitch, LV_ALIGN_TOP_RIGHT, 0, 2);
    lv_obj_add_event_cb(g_scheduleSwitch, onScheduleEnableChanged, LV_EVENT_VALUE_CHANGED, nullptr);

    lv_obj_t *scheduleHourLabel = lv_label_create(scheduleCard);
    lv_label_set_text(scheduleHourLabel, "Hour");
    lv_obj_set_style_text_color(scheduleHourLabel, lv_color_hex(COLOR_TEXT_MUTED_HEX), LV_PART_MAIN);
    lv_obj_align(scheduleHourLabel, LV_ALIGN_TOP_LEFT, 44, 42);

    lv_obj_t *scheduleMinuteLabel = lv_label_create(scheduleCard);
    lv_label_set_text(scheduleMinuteLabel, "Minute");
    lv_obj_set_style_text_color(scheduleMinuteLabel, lv_color_hex(COLOR_TEXT_MUTED_HEX), LV_PART_MAIN);
    lv_obj_align(scheduleMinuteLabel, LV_ALIGN_TOP_RIGHT, -28, 42);

    g_scheduleHourRoller = lv_roller_create(scheduleCard);
    lv_roller_set_options(g_scheduleHourRoller,
                          "00\n01\n02\n03\n04\n05\n06\n07\n08\n09\n10\n11\n12\n13\n14\n15\n16\n17\n18\n19\n20\n21\n22\n23",
                          LV_ROLLER_MODE_NORMAL);
    lv_obj_set_size(g_scheduleHourRoller, 100, 96);
    lv_obj_align(g_scheduleHourRoller, LV_ALIGN_TOP_LEFT, 20, 62);
    lv_roller_set_visible_row_count(g_scheduleHourRoller, 3);
    lv_roller_set_selected(g_scheduleHourRoller, g_scheduleHour, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(g_scheduleHourRoller, lv_color_hex(COLOR_SURFACE_ALT_HEX), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(g_scheduleHourRoller, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(g_scheduleHourRoller, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(g_scheduleHourRoller, 12, LV_PART_MAIN);
    lv_obj_set_style_text_color(g_scheduleHourRoller, lv_color_hex(COLOR_TEXT_PRIMARY_HEX), LV_PART_MAIN);
    lv_obj_set_style_text_color(g_scheduleHourRoller, lv_color_hex(COLOR_TEXT_PRIMARY_HEX), LV_PART_SELECTED);
    lv_obj_set_style_bg_color(g_scheduleHourRoller, lv_color_hex(COLOR_ACCENT_HEX), LV_PART_SELECTED);
    lv_obj_set_style_bg_opa(g_scheduleHourRoller, LV_OPA_COVER, LV_PART_SELECTED);
    lv_obj_add_event_cb(g_scheduleHourRoller, onScheduleHourChanged, LV_EVENT_VALUE_CHANGED, nullptr);

    g_scheduleMinuteRoller = lv_roller_create(scheduleCard);
    lv_roller_set_options(g_scheduleMinuteRoller,
                          "00\n01\n02\n03\n04\n05\n06\n07\n08\n09\n10\n11\n12\n13\n14\n15\n16\n17\n18\n19\n20\n21\n22\n23\n24\n25\n26\n27\n28\n29\n30\n31\n32\n33\n34\n35\n36\n37\n38\n39\n40\n41\n42\n43\n44\n45\n46\n47\n48\n49\n50\n51\n52\n53\n54\n55\n56\n57\n58\n59",
                          LV_ROLLER_MODE_NORMAL);
    lv_obj_set_size(g_scheduleMinuteRoller, 100, 96);
    lv_obj_align(g_scheduleMinuteRoller, LV_ALIGN_TOP_RIGHT, -20, 62);
    lv_roller_set_visible_row_count(g_scheduleMinuteRoller, 3);
    lv_roller_set_selected(g_scheduleMinuteRoller, g_scheduleMinute, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(g_scheduleMinuteRoller, lv_color_hex(COLOR_SURFACE_ALT_HEX), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(g_scheduleMinuteRoller, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(g_scheduleMinuteRoller, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(g_scheduleMinuteRoller, 12, LV_PART_MAIN);
    lv_obj_set_style_text_color(g_scheduleMinuteRoller, lv_color_hex(COLOR_TEXT_PRIMARY_HEX), LV_PART_MAIN);
    lv_obj_set_style_text_color(g_scheduleMinuteRoller, lv_color_hex(COLOR_TEXT_PRIMARY_HEX), LV_PART_SELECTED);
    lv_obj_set_style_bg_color(g_scheduleMinuteRoller, lv_color_hex(COLOR_ACCENT_HEX), LV_PART_SELECTED);
    lv_obj_set_style_bg_opa(g_scheduleMinuteRoller, LV_OPA_COVER, LV_PART_SELECTED);
    lv_obj_add_event_cb(g_scheduleMinuteRoller, onScheduleMinuteChanged, LV_EVENT_VALUE_CHANGED, nullptr);

    g_scheduleClockLabel = lv_label_create(scheduleCard);
    lv_label_set_text(g_scheduleClockLabel, "Clock: waiting for ReefNet");
    lv_obj_set_style_text_color(g_scheduleClockLabel, lv_color_hex(COLOR_TEXT_PRIMARY_HEX), LV_PART_MAIN);
    lv_obj_align(g_scheduleClockLabel, LV_ALIGN_BOTTOM_LEFT, 0, -14);

    g_offConfirmOverlay = lv_obj_create(screen);
    lv_obj_remove_style_all(g_offConfirmOverlay);
    lv_obj_set_size(g_offConfirmOverlay, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_bg_color(g_offConfirmOverlay, lv_color_hex(0x000000), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(g_offConfirmOverlay, LV_OPA_40, LV_PART_MAIN);
    lv_obj_add_flag(g_offConfirmOverlay, LV_OBJ_FLAG_HIDDEN);

    lv_obj_t *confirmCard = lv_obj_create(g_offConfirmOverlay);
    lv_obj_set_size(confirmCard, 220, 120);
    lv_obj_center(confirmCard);
    lv_obj_set_style_bg_color(confirmCard, lv_color_hex(COLOR_SURFACE_HEX), LV_PART_MAIN);
    lv_obj_set_style_radius(confirmCard, 12, LV_PART_MAIN);
    lv_obj_set_style_border_width(confirmCard, 0, LV_PART_MAIN);

    lv_obj_t *confirmText = lv_label_create(confirmCard);
    lv_label_set_text(confirmText, "Turn pump off?");
    lv_obj_set_style_text_color(confirmText, lv_color_hex(COLOR_TEXT_PRIMARY_HEX), LV_PART_MAIN);
    lv_obj_align(confirmText, LV_ALIGN_TOP_MID, 0, 14);

    lv_obj_t *yesBtn = lv_btn_create(confirmCard);
    lv_obj_set_size(yesBtn, 80, 34);
    lv_obj_align(yesBtn, LV_ALIGN_BOTTOM_LEFT, 14, -10);
    lv_obj_add_event_cb(yesBtn, onConfirmOffYes, LV_EVENT_CLICKED, nullptr);
    lv_obj_t *yesLbl = lv_label_create(yesBtn);
    lv_label_set_text(yesLbl, "OFF");
    lv_obj_center(yesLbl);

    lv_obj_t *noBtn = lv_btn_create(confirmCard);
    lv_obj_set_size(noBtn, 80, 34);
    lv_obj_align(noBtn, LV_ALIGN_BOTTOM_RIGHT, -14, -10);
    lv_obj_add_event_cb(noBtn, onConfirmOffNo, LV_EVENT_CLICKED, nullptr);
    lv_obj_t *noLbl = lv_label_create(noBtn);
    lv_label_set_text(noLbl, "Cancel");
    lv_obj_center(noLbl);
}

static void evaluateSchedule() {
    if (!g_scheduleEnabled || g_feedActive) {
        return;
    }

    const time_t nowT = time(nullptr);
    if (nowT < 100000) {
        return;
    }

    struct tm localNow {};
    if (localtime_r(&nowT, &localNow) == nullptr) {
        return;
    }

    if (localNow.tm_hour == g_scheduleHour && localNow.tm_min == g_scheduleMinute) {
        if (g_lastScheduleYday != localNow.tm_yday) {
            g_lastScheduleYday = localNow.tm_yday;
            startFeedMode(g_feedDurationMin);
        }
    }
}

static uint8_t computeCommandPercent(uint32_t nowMs) {
    (void)nowMs;
    if (!g_powerOn || g_feedActive) {
        return 0;
    }

    return g_speedPercent;
}

static void updateUi() {
    if (!g_statusLabel || !g_rpmLabel || !g_powerLabel || !g_powerButtonLabel) {
        return;
    }

    char line[72];
    snprintf(line, sizeof(line), "Status: %s", g_outputEnabled ? "RUN" : "SAFE");
    lv_label_set_text(g_statusLabel, line);
    lv_obj_set_style_text_color(
        g_statusLabel,
        lv_color_hex((g_telemetry.faultMask == 0 && g_outputEnabled) ? COLOR_GOOD_HEX : COLOR_ALERT_HEX),
        LV_PART_MAIN
    );

    if (g_wifiLabel != nullptr) {
        if (PICKLE_WIFI_SSID[0] == '\0') {
            lv_label_set_text(g_wifiLabel, "WiFi: UNCONFIGURED");
        } else if (WiFi.status() == WL_CONNECTED) {
            snprintf(line, sizeof(line), "WiFi: %ddBm", static_cast<int>(WiFi.RSSI()));
            lv_label_set_text(g_wifiLabel, line);
        } else if (g_wifiConnectInProgress) {
            lv_label_set_text(g_wifiLabel, "WiFi: CONNECTING");
        } else {
            lv_label_set_text(g_wifiLabel, "WiFi: DISCONNECTED");
        }
    }

    snprintf(line, sizeof(line), "RPM: %u", static_cast<unsigned>(g_telemetry.rpmEstimate));
    lv_label_set_text(g_rpmLabel, line);

    snprintf(
        line,
        sizeof(line),
        "%s  I: %.2fA V: %.2fV",
        g_powerOn ? "Power ON" : "Power OFF",
        static_cast<double>(g_telemetry.currentA),
        static_cast<double>(g_telemetry.voltageV)
    );
    lv_label_set_text(g_powerLabel, line);

    snprintf(line, sizeof(line), "Temp: %.1fC  Faults: 0x%04X", static_cast<double>(g_telemetry.tempC), static_cast<unsigned>(g_telemetry.faultMask));
    lv_label_set_text(g_tempLabel, line);

    lv_label_set_text(g_powerButtonLabel, g_powerOn ? "POWER ON" : "POWER OFF");
    lv_obj_set_style_bg_color(g_powerButton, lv_color_hex(g_powerOn ? COLOR_GOOD_HEX : COLOR_ALERT_HEX), LV_PART_MAIN);

    if (g_speedLabel != nullptr) {
        snprintf(line, sizeof(line), "Speed %u%%", static_cast<unsigned>(g_speedPercent));
        lv_label_set_text(g_speedLabel, line);
    }

    if (g_feedLabel != nullptr) {
        snprintf(line, sizeof(line), "Duration: %u min", static_cast<unsigned>(g_feedDurationMin));
        lv_label_set_text(g_feedLabel, line);
    }
    if (g_feedSlider != nullptr && lv_slider_get_value(g_feedSlider) != g_feedDurationMin) {
        lv_slider_set_value(g_feedSlider, g_feedDurationMin, LV_ANIM_OFF);
    }

    if (g_feedQuickButtonLabel != nullptr) {
        lv_label_set_text(g_feedQuickButtonLabel, g_feedActive ? "FEED ON" : "FEED OFF");
    }
    if (g_feedQuickButton != nullptr) {
        lv_obj_set_style_bg_color(g_feedQuickButton, lv_color_hex(g_feedActive ? COLOR_GOOD_HEX : COLOR_SURFACE_ALT_HEX), LV_PART_MAIN);
    }

    if (g_feedToggleButtonLabel != nullptr) {
        lv_label_set_text(g_feedToggleButtonLabel, g_feedActive ? "Stop Feed" : "Start Feed");
    }
    if (g_feedToggleButton != nullptr) {
        lv_obj_set_style_bg_color(g_feedToggleButton, lv_color_hex(g_feedActive ? COLOR_ALERT_HEX : COLOR_SURFACE_ALT_HEX), LV_PART_MAIN);
    }

    if (g_feedCountdownLabel != nullptr) {
        if (g_feedActive) {
            const uint32_t nowMs = millis();
            const uint32_t remainingMs = (g_feedEndMs > nowMs) ? (g_feedEndMs - nowMs) : 0;
            const uint32_t remSec = remainingMs / 1000;
            snprintf(line, sizeof(line), "Feed mode: %02lu:%02lu", static_cast<unsigned long>(remSec / 60), static_cast<unsigned long>(remSec % 60));
            lv_label_set_text(g_feedCountdownLabel, line);
            lv_obj_set_style_text_color(g_feedCountdownLabel, lv_color_hex(COLOR_ALERT_HEX), LV_PART_MAIN);
            if (g_mainFeedCountdownLabel != nullptr) {
                lv_label_set_text(g_mainFeedCountdownLabel, line);
                lv_obj_set_style_text_color(g_mainFeedCountdownLabel, lv_color_hex(COLOR_ALERT_HEX), LV_PART_MAIN);
            }
        } else {
            lv_label_set_text(g_feedCountdownLabel, "Feed inactive");
            lv_obj_set_style_text_color(g_feedCountdownLabel, lv_color_hex(COLOR_TEXT_PRIMARY_HEX), LV_PART_MAIN);
            if (g_mainFeedCountdownLabel != nullptr) {
                lv_label_set_text(g_mainFeedCountdownLabel, "");
                lv_obj_set_style_text_color(g_mainFeedCountdownLabel, lv_color_hex(COLOR_TEXT_MUTED_HEX), LV_PART_MAIN);
            }
        }
    }

    if (g_scheduleClockLabel != nullptr) {
        if (!g_clockSynced) {
            lv_label_set_text(g_scheduleClockLabel, "Clock: waiting for ReefNet");
            lv_obj_set_style_text_color(g_scheduleClockLabel, lv_color_hex(COLOR_ALERT_HEX), LV_PART_MAIN);
        } else {
            const time_t nowSec = time(nullptr);
            struct tm nowTm {};
            if (nowSec > 0 && gmtime_r(&nowSec, &nowTm) != nullptr) {
                snprintf(
                    line,
                    sizeof(line),
                    "Clock: synced %02d:%02d:%02d UTC",
                    nowTm.tm_hour,
                    nowTm.tm_min,
                    nowTm.tm_sec
                );
                lv_label_set_text(g_scheduleClockLabel, line);
            } else {
                lv_label_set_text(g_scheduleClockLabel, "Clock: synced");
            }
            lv_obj_set_style_text_color(g_scheduleClockLabel, lv_color_hex(COLOR_GOOD_HEX), LV_PART_MAIN);
        }
    }

    if (g_scheduleQuickButtonLabel != nullptr) {
        lv_label_set_text(g_scheduleQuickButtonLabel, g_scheduleEnabled ? "SCHED ON" : "SCHED OFF");
    }
    if (g_scheduleQuickButton != nullptr) {
        lv_obj_set_style_bg_color(g_scheduleQuickButton, lv_color_hex(g_scheduleEnabled ? COLOR_GOOD_HEX : COLOR_SURFACE_ALT_HEX), LV_PART_MAIN);
    }
    if (g_scheduleSwitch != nullptr) {
        if (g_scheduleEnabled) {
            lv_obj_add_state(g_scheduleSwitch, LV_STATE_CHECKED);
        } else {
            lv_obj_remove_state(g_scheduleSwitch, LV_STATE_CHECKED);
        }
    }
    if (g_scheduleHourRoller != nullptr && lv_roller_get_selected(g_scheduleHourRoller) != g_scheduleHour) {
        lv_roller_set_selected(g_scheduleHourRoller, g_scheduleHour, LV_ANIM_OFF);
    }
    if (g_scheduleMinuteRoller != nullptr && lv_roller_get_selected(g_scheduleMinuteRoller) != g_scheduleMinute) {
        lv_roller_set_selected(g_scheduleMinuteRoller, g_scheduleMinute, LV_ANIM_OFF);
    }

}

static void validateAndApplyCommand(const PumpCommand &cmd) {
    if (cmd.targetRpm > g_config.limits.maxRpm) {
        g_telemetry.faultMask |= static_cast<uint16_t>(FaultBits::InvalidConfig);
        return;
    }

    g_lastCmd = cmd;
    g_outputEnabled = (cmd.enable != 0);
    g_lastCommandRxMs = millis();
    g_telemetry.faultMask &= ~static_cast<uint16_t>(FaultBits::CommsTimeout);
}

static void updateTelemetry() {
    g_telemetry.tsMs = millis();
    g_telemetry.rpmEstimate = g_outputEnabled ? g_lastCmd.targetRpm : 0;

    // Placeholder sensor model until ADC and temperature sensors are wired.
    g_telemetry.currentA = g_outputEnabled ? 1.2f : 0.0f;
    g_telemetry.voltageV = 24.1f;
    g_telemetry.tempC = 35.0f;

    if (g_telemetry.currentA > g_config.limits.maxCurrentA) {
        g_telemetry.faultMask |= static_cast<uint16_t>(FaultBits::OverCurrent);
        g_outputEnabled = false;
    }

    if (g_telemetry.tempC > g_config.limits.maxTempC) {
        g_telemetry.faultMask |= static_cast<uint16_t>(FaultBits::OverTemp);
        g_outputEnabled = false;
    }

    if (g_telemetry.voltageV < g_config.limits.minVoltageV) {
        g_telemetry.faultMask |= static_cast<uint16_t>(FaultBits::UnderVoltage);
        g_outputEnabled = false;
    }
}

static void initPumpPwm() {
    ledcAttach(PUMP_PWM_PIN, PUMP_PWM_FREQ_HZ, PUMP_PWM_RES_BITS);
    ledcWrite(PUMP_PWM_PIN, 0);
    Serial.printf("[PWM] gpio=%d freq=%luHz res=%ubit\n", PUMP_PWM_PIN, static_cast<unsigned long>(PUMP_PWM_FREQ_HZ), PUMP_PWM_RES_BITS);
}

static void applyPumpPwm() {
    const uint32_t nowMs = millis();
    if (g_pumpLastUpdateMs == 0U) {
        g_pumpLastUpdateMs = nowMs;
    }
    const float dtSec = static_cast<float>(nowMs - g_pumpLastUpdateMs) / 1000.0f;
    g_pumpLastUpdateMs = nowMs;

    if (g_outputEnabled && !g_pumpWasEnabled) {
        g_pumpAppliedDutyPercent = 0.0f;
        g_pumpStartupRampActive = true;
        g_pumpStartupRampStartMs = nowMs;
    }
    if (!g_outputEnabled) {
        g_pumpStartupRampActive = false;
    }
    g_pumpWasEnabled = g_outputEnabled;

    float commandedDutyPercent = 0.0f;
    if (g_outputEnabled && g_config.limits.maxRpm > 0) {
        commandedDutyPercent = (static_cast<float>(g_lastCmd.targetRpm) * 100.0f) / static_cast<float>(g_config.limits.maxRpm);
        commandedDutyPercent = constrain(commandedDutyPercent, 0.0f, static_cast<float>(g_config.limits.maxDutyPercent));
    }

    float targetDutyPercent = commandedDutyPercent;
    if (g_pumpStartupRampActive && commandedDutyPercent > 0.0f) {
        const uint32_t startupElapsedMs = nowMs - g_pumpStartupRampStartMs;
        if (startupElapsedMs >= PUMP_STARTUP_RAMP_MS) {
            g_pumpStartupRampActive = false;
        } else {
            const float startupProgress = static_cast<float>(startupElapsedMs) / static_cast<float>(PUMP_STARTUP_RAMP_MS);
            const float startupRampDutyPercent = PUMP_STARTUP_RAMP_TARGET_PERCENT * startupProgress;
            // During startup, follow a fixed 0 -> 30% ramp before handing off to commanded speed.
            targetDutyPercent = min(commandedDutyPercent, startupRampDutyPercent);
        }
    }

    const float riseStep = PUMP_SOFTSTART_RISE_PERCENT_PER_SEC * dtSec;
    const float fallStep = PUMP_SOFTSTART_FALL_PERCENT_PER_SEC * dtSec;
    if (g_pumpAppliedDutyPercent < targetDutyPercent) {
        g_pumpAppliedDutyPercent = min(g_pumpAppliedDutyPercent + riseStep, targetDutyPercent);
    } else {
        g_pumpAppliedDutyPercent = max(g_pumpAppliedDutyPercent - fallStep, targetDutyPercent);
    }

    const uint32_t dutyPercent = static_cast<uint32_t>(constrain(g_pumpAppliedDutyPercent, 0.0f, 100.0f));
    const uint32_t dutyCounts = (dutyPercent * PUMP_PWM_MAX_COUNT) / 100UL;
    ledcWrite(PUMP_PWM_PIN, dutyCounts);
}

static void setStatusLedColor(bool redOn, bool greenOn, bool blueOn) {
#if defined(BOARD_HAS_RGB_LED) && defined(RGB_LED_R) && defined(RGB_LED_G) && defined(RGB_LED_B)
    const uint8_t onLevel = (RGB_LED_ACTIVE_LOW != 0) ? LOW : HIGH;
    const uint8_t offLevel = (RGB_LED_ACTIVE_LOW != 0) ? HIGH : LOW;
    digitalWrite(RGB_LED_R, redOn ? onLevel : offLevel);
    digitalWrite(RGB_LED_G, greenOn ? onLevel : offLevel);
    digitalWrite(RGB_LED_B, blueOn ? onLevel : offLevel);
#else
    (void)redOn;
    (void)greenOn;
    (void)blueOn;
#endif
}

static StatusLedMode determineStatusLedMode() {
    const bool hasFault = (g_telemetry.faultMask != 0);
    if (hasFault) {
        return g_outputEnabled ? StatusLedMode::Yellow : StatusLedMode::Red;
    }

    if (g_feedActive) {
        return StatusLedMode::PurpleBlink;
    }

    if (g_wsConnected && g_clockSynced && g_outputEnabled) {
        return StatusLedMode::Green;
    }

    return StatusLedMode::Off;
}

static void initStatusLed() {
#if defined(BOARD_HAS_RGB_LED) && defined(RGB_LED_R) && defined(RGB_LED_G) && defined(RGB_LED_B)
    pinMode(RGB_LED_R, OUTPUT);
    pinMode(RGB_LED_G, OUTPUT);
    pinMode(RGB_LED_B, OUTPUT);
    Serial.printf("[LED] RGB pins R=%d G=%d B=%d active_low=%d\n", RGB_LED_R, RGB_LED_G, RGB_LED_B, RGB_LED_ACTIVE_LOW);
    setStatusLedColor(false, false, false);
#endif
}

static void updateStatusLed(uint32_t nowMs) {
    switch (determineStatusLedMode()) {
        case StatusLedMode::Green:
            setStatusLedColor(false, true, false);
            break;
        case StatusLedMode::PurpleBlink: {
            const bool on = ((nowMs / 500U) % 2U) == 0U;
            setStatusLedColor(on, false, on);
            break;
        }
        case StatusLedMode::Yellow:
            setStatusLedColor(true, true, false);
            break;
        case StatusLedMode::Red:
            setStatusLedColor(true, false, false);
            break;
        case StatusLedMode::Off:
        default:
            setStatusLedColor(false, false, false);
            break;
    }
}

static void publishTelemetry() {
    Serial.print("TEL v1.0 ts=");
    Serial.print(g_telemetry.tsMs);
    Serial.print(" rpm=");
    Serial.print(g_telemetry.rpmEstimate);
    Serial.print(" i=");
    Serial.print(g_telemetry.currentA, 2);
    Serial.print(" v=");
    Serial.print(g_telemetry.voltageV, 2);
    Serial.print(" t=");
    Serial.print(g_telemetry.tempC, 1);
    Serial.print(" faults=0x");
    Serial.println(g_telemetry.faultMask, HEX);

    const uint32_t now = millis();
    if (g_wsConnected && (now - g_lastModuleStatusTxMs) >= STATUS_HEARTBEAT_MS) {
        sendModuleStatus("heartbeat");
    }
}

void setup() {
    Serial.begin(SERIAL_BAUD);
    delay(200);

    // Keep schedule evaluation deterministic using UTC source from ReefNet sent_at/timestamp_ms.
    setenv("TZ", "UTC0", 1);
    tzset();

    initPersistentSettings();

    initDisplay();
    initUi();

    WiFi.mode(WIFI_STA);
    WiFi.persistent(false);
    WiFi.setAutoReconnect(true);
    WiFi.setSleep(false);
    connectToWifi();
    configureWebSocket();

    g_lastCommandRxMs = millis();
    g_telemetry.faultMask = static_cast<uint16_t>(FaultBits::None);
    g_lastAlarmMask = g_telemetry.faultMask;

    initPumpPwm();
    initStatusLed();

    Serial.println("Pickle Pump controller booted");
}

void loop() {
    static uint32_t lvLastTickMs = millis();
    static uint32_t lastControlApplyMs = 0;

    const uint32_t now = millis();
    lv_tick_inc(now - lvLastTickMs);
    lvLastTickMs = now;

    serviceWifiConnection(now);
    g_wsClient.loop();

    // Temporary serial ingress until network command path is wired.
    if (Serial.available() > 0) {
        const String line = Serial.readStringUntil('\n');
        if (line.startsWith("SET_RPM ")) {
            const uint16_t rpm = static_cast<uint16_t>(line.substring(8).toInt());
            const uint32_t percent = (static_cast<uint32_t>(rpm) * 100UL) / g_config.limits.maxRpm;
            g_speedPercent = clampPercent(static_cast<uint8_t>(percent), 30, 100);
            g_powerOn = true;
            markSettingsDirty();
        }
        if (line.startsWith("STOP")) {
            g_powerOn = false;
            markSettingsDirty();
        }
        if (line.startsWith("FEED ")) {
            const uint8_t mins = clampPercent(static_cast<uint8_t>(line.substring(5).toInt()), 1, 30);
            g_feedDurationMin = mins;
            startFeedMode(mins);
            markSettingsDirty();
        }
    }

    if (g_feedActive && static_cast<int32_t>(now - g_feedEndMs) >= 0) {
        g_feedActive = false;
    }

    evaluateSchedule();

    if ((now - lastControlApplyMs) >= 100) {
        if (g_remoteCommandActive && (now - g_lastCommandRxMs) <= g_config.commandTimeoutMs) {
            validateAndApplyCommand(g_remoteCmd);
        } else {
            g_remoteCommandActive = false;
            const uint8_t commandPercent = computeCommandPercent(now);
            const uint16_t targetRpm = static_cast<uint16_t>((static_cast<uint32_t>(g_config.limits.maxRpm) * commandPercent) / 100UL);

            PumpCommand cmd{};
            cmd.tsMs = now;
            cmd.targetRpm = targetRpm;
            cmd.feedMode = g_feedActive ? 1 : 0;
            cmd.enable = (targetRpm > 0) ? 1 : 0;
            validateAndApplyCommand(cmd);
        }

        lastControlApplyMs = now;
    }

    updateTelemetry();
    applyPumpPwm();

    if ((now - g_lastTelemetryTxMs) >= g_config.telemetryPeriodMs) {
        publishTelemetry();
        g_lastTelemetryTxMs = now;
    }

    if ((now - g_lastUiUpdateMs) >= 100) {
        updateUi();
        g_lastUiUpdateMs = now;
    }

    saveSettingsIfDue(now);

    updateStatusLed(now);

    lv_timer_handler();

    delay(5);
}
