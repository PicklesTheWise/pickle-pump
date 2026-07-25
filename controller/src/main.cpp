#include <Arduino.h>
#include <lvgl.h>
#include <LovyanGFX.hpp>
#include <CSE_CST328.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebSocketsClient.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <time.h>
#include <sys/time.h>
#include <math.h>
#include "app_config.h"
#include "protocol_types.h"
#include "waveshare_lgfx.h"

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

#ifndef PICKLE_HEADLESS_BRINGUP
#define PICKLE_HEADLESS_BRINGUP 0
#endif

#ifndef PICKLE_INA226_SHUNT_OHMS
#define PICKLE_INA226_SHUNT_OHMS 0.01f
#endif

#ifndef PICKLE_INA226_MAX_CURRENT_A
#define PICKLE_INA226_MAX_CURRENT_A 10.0f
#endif

#ifndef PICKLE_INA226_CURRENT_LSB_A
#define PICKLE_INA226_CURRENT_LSB_A 0.0003125f
#endif

static constexpr bool UI_BRINGUP_ENABLED = (PICKLE_HEADLESS_BRINGUP == 0);

static RuntimeConfig g_config = defaultConfig();
static PumpTelemetry g_telemetry{};
static PumpCommand g_lastCmd{};

static uint32_t g_lastCommandRxMs = 0;
static uint32_t g_lastTelemetryTxMs = 0;
static uint32_t g_lastModuleStatusTxMs = 0;
static uint32_t g_lastUiUpdateMs = 0;
static uint32_t g_lastUserActivityMs = 0;
static bool g_outputEnabled = false;

static constexpr int PUMP_PWM_PIN = 43;
static constexpr int PUMP_EN_PIN = 18;
static constexpr int TACH_PIN = 15;
static constexpr int FLOW_PULSE_PIN = 44;
static constexpr bool PUMP_EN_ACTIVE_HIGH = false;
static constexpr bool PUMP_EN_DRIVE_ENABLED = (PUMP_EN_PIN != TACH_PIN);
static constexpr uint8_t TACH_PULSES_PER_REV = 6;
static constexpr uint32_t TACH_SAMPLE_WINDOW_MS = 250;
static constexpr uint32_t TACH_SIGNAL_TIMEOUT_MS = 1200;
static constexpr float TACH_RPM_FILTER_ALPHA = 0.22f;
static constexpr float FLOW_PULSES_PER_LITER = 70.01f;
static constexpr uint32_t FLOW_SAMPLE_WINDOW_MS = 250;
static constexpr uint32_t FLOW_PULSE_DEBOUNCE_US = 120;
static constexpr uint8_t PUMP_PWM_RES_BITS_DEFAULT = 12;
static constexpr uint32_t PUMP_PWM_FREQ_HZ_DEFAULT = 2000;

static uint8_t g_pumpPwmResBits = PUMP_PWM_RES_BITS_DEFAULT;
static uint32_t g_pumpPwmFreqHz = PUMP_PWM_FREQ_HZ_DEFAULT;
static uint32_t g_pumpPwmMaxCount = (1UL << PUMP_PWM_RES_BITS_DEFAULT) - 1UL;
static float g_pumpAppliedDutyPercent = 0.0f;
static volatile uint32_t g_tachPulseCount = 0;
static volatile uint32_t g_tachLastPulseUs = 0;
static uint32_t g_tachLastSampleMs = 0;
static float g_tachRpm = 0.0f;
static float g_tachRpmFiltered = 0.0f;
static volatile uint32_t g_flowPulseCount = 0;
static volatile uint32_t g_flowLastPulseUs = 0;
static uint32_t g_flowLastSampleMs = 0;
static float g_flowPulsesPerSecond = 0.0f;
static float g_flowRateLpm = 0.0f;
static uint64_t g_flowTotalPulses = 0;
static float g_flowTotalLiters = 0.0f;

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
static constexpr uint8_t WS_FALLBACK_SWITCH_THRESHOLD = 3;
static constexpr char WS_FALLBACK_PATH[] = "/ws/reefnet";
static constexpr uint32_t STATUS_HEARTBEAT_MS = 1000;
static constexpr uint32_t SCREEN_SAVER_IDLE_MS = 60000;
static constexpr uint32_t SCREEN_SAVER_STEP_MS = 55;
static constexpr float FLOW_GAUGE_MAX_LPH = 3000.0f;
static constexpr float FLOW_LOCK_BAND_RATIO = 0.10f;
static constexpr uint32_t FLOW_LOCK_ALARM_DELAY_MS = 4000;
static constexpr char PROTOCOL_VERSION[] = "1.0";
static constexpr char MODULE_ID[] = "PicklePump.Controller";
static constexpr char SUBMODULE_ID[] = "PicklePump.Main";
static constexpr char REEFNET_PROTOCOL[] = "reefnet.v1";
static constexpr char FIRMWARE_VERSION[] = "0.2.0";
static constexpr char FIRMWARE_BUILD[] = __DATE__ " " __TIME__;

static WaveshareLGFX g_tft;
static lv_display_t *g_display = nullptr;
static lv_color16_t g_lvBuffer[320 * 9];
static lv_indev_t *g_touchIndev = nullptr;
static WebSocketsClient g_wsClient;
static Preferences g_preferences;

static constexpr int TOUCH_SDA_PIN = 1;
static constexpr int TOUCH_SCL_PIN = 3;
static constexpr int TOUCH_RST_PIN = 2;
static constexpr int TOUCH_INT_PIN = 4;
static constexpr int LCD_BL_PIN = 5;
static constexpr int INA_SDA_PIN = 10;
static constexpr int INA_SCL_PIN = 11;
static constexpr uint8_t INA226_DEFAULT_ADDR = 0x40;
static constexpr float INA226_SHUNT_OHMS = PICKLE_INA226_SHUNT_OHMS;
static constexpr float INA226_MAX_CURRENT_A = PICKLE_INA226_MAX_CURRENT_A;
static constexpr float INA226_CURRENT_LSB_A = PICKLE_INA226_CURRENT_LSB_A;
static constexpr bool TOUCH_USES_UART0_PINS =
    (TOUCH_SDA_PIN == 1 || TOUCH_SDA_PIN == 3 || TOUCH_SCL_PIN == 1 || TOUCH_SCL_PIN == 3);
static TwoWire g_touchWire(1);
static TwoWire g_inaWire(0);
static CSE_CST328 g_touch(320, 240, &g_touchWire, TOUCH_RST_PIN, TOUCH_INT_PIN);
static bool g_touchReady = false;
static bool g_inaPresent = false;
static uint8_t g_inaAddr = INA226_DEFAULT_ADDR;
static float g_inaCurrentLsbA = 0.0f;
static bool g_inaHasBusRaw = false;
static bool g_inaHasShuntRaw = false;
static bool g_inaHasCurrentRaw = false;
static int16_t g_inaBusRaw = 0;
static int16_t g_inaShuntRaw = 0;
static int16_t g_inaCurrentRaw = 0;
static float g_inaCurrentFromRegA = 0.0f;
static float g_inaCurrentFromShuntA = 0.0f;

static bool g_powerOn = true;
static uint8_t g_speedPercent = 60;
static bool g_fixedFlowEnabled = false;
static uint16_t g_fixedFlowTargetLph = 1200;
static float g_flowLockDutyCommand = 60.0f;
static uint32_t g_flowLockOutOfBandSinceMs = 0;

static uint8_t g_feedDurationMin = 10;
static bool g_feedActive = false;
static uint32_t g_feedEndMs = 0;

static bool g_scheduleEnabled = false;
static uint8_t g_scheduleHour = 12;
static uint8_t g_scheduleMinute = 0;
static int g_lastScheduleYday = -1;

static PumpCommand g_remoteCmd{};
static bool g_remoteCommandActive = false;
static bool g_manualUiControl = true;
static bool g_wsConnected = false;
static uint32_t g_wsConnectedSinceMs = 0;
static uint32_t g_wsConnectCount = 0;
static uint32_t g_wsDisconnectCount = 0;
static bool g_wsEverConnected = false;
static bool g_wsUsingFallbackPath = false;
static uint8_t g_wsConsecutiveFailures = 0;
static const char *g_wsActivePath = PICKLE_WS_PATH;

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

static constexpr uint8_t DRYRUN_DUTY_STEPS[] = {30, 40, 50, 60, 70, 80, 90, 100};
static constexpr uint32_t DRYRUN_STEP_DURATION_MS = 10000;
static constexpr uint32_t DRYRUN_FIRST_STEP_SPINUP_MS = 10000;
static constexpr uint32_t DRYRUN_SAMPLE_PERIOD_MS = 100;
static constexpr uint32_t DRYRUN_SHUTOFF_DELAY_MS = 5000;
static constexpr uint8_t WET_CURVE_OVERCURRENT_PCT = 10;
static constexpr uint32_t WET_CURVE_OVERCURRENT_DELAY_MS = 5000;
static constexpr uint8_t DRYRUN_RETRY_MIN_MINUTES = 1;
static constexpr uint8_t DRYRUN_RETRY_MAX_MINUTES = 10;
static constexpr uint8_t DRYRUN_RETRY_MIN_COUNT = 1;
static constexpr uint8_t DRYRUN_RETRY_MAX_COUNT = 10;
static constexpr uint8_t DRYRUN_TRIGGER_MIN_PCT = 5;
static constexpr uint8_t DRYRUN_TRIGGER_MAX_PCT = 95;

enum class DryRunCalibrationPhase : uint8_t {
    Idle,
    WetCapture,
    WaitingDryCapture,
    DryCapture,
    Complete
};

static DryRunCalibrationPhase g_dryRunCalPhase = DryRunCalibrationPhase::Idle;
static bool g_dryRunCalibrationActive = false;
static uint8_t g_dryRunStepIndex = 0;
static uint32_t g_dryRunStepStartMs = 0;
static uint32_t g_dryRunSamplePhaseStartMs = 0;
static uint32_t g_dryRunLastSampleMs = 0;
static bool g_dryRunWarmupAnnounced = false;
static bool g_dryRunWarmupComplete = false;
static float g_dryRunCurrentSumA = 0.0f;
static uint32_t g_dryRunSampleCount = 0;
static float g_dryRunWetCurrentA[sizeof(DRYRUN_DUTY_STEPS)] = {};
static float g_dryRunDryCurrentA[sizeof(DRYRUN_DUTY_STEPS)] = {};
static bool g_dryRunWetCaptured = false;
static bool g_dryRunDryCaptured = false;
static uint8_t g_dryRunTriggerPct = 60;
static uint32_t g_dryRunBelowSinceMs = 0;
static bool g_dryRunTripLatched = false;
static uint32_t g_dryRunRetryAtMs = 0;
static uint8_t g_dryRunRetryCount = 0;
static uint8_t g_dryRunRetryDelayMin = 5;
static uint8_t g_dryRunMaxRetries = 3;
static uint32_t g_wetCurveOverCurrentSinceMs = 0;
static float g_wetCurveOverCurrentThresholdA = 0.0f;
static bool g_wetCurveOverCurrentActive = false;

enum class StatusLedMode : uint8_t {
    Off,
    Green,
    PurpleBlink,
    Yellow,
    Red
};

static lv_obj_t *g_statusLabel = nullptr;
static lv_obj_t *g_wifiLabel = nullptr;
static lv_obj_t *g_powerLabel = nullptr;
static lv_obj_t *g_gaugeRpmValueLabel = nullptr;
static lv_obj_t *g_gaugeFlowValueLabel = nullptr;
static lv_obj_t *g_gaugeRpmArc = nullptr;
static lv_obj_t *g_gaugeFlowArc = nullptr;
static lv_obj_t *g_gaugeRpmNeedle = nullptr;
static lv_obj_t *g_gaugeFlowNeedle = nullptr;
static lv_point_precise_t g_gaugeRpmNeedlePts[2] = {{0, 0}, {0, 0}};
static lv_point_precise_t g_gaugeFlowNeedlePts[2] = {{0, 0}, {0, 0}};
static lv_obj_t *g_gaugeFlowSetpointDot = nullptr;
static lv_obj_t *g_gaugeVoltageLabel = nullptr;
static lv_obj_t *g_gaugeCurrentLabel = nullptr;
static lv_obj_t *g_gaugeStatusBar = nullptr;
static lv_obj_t *g_gaugeStatusLabel = nullptr;

static lv_obj_t *g_powerButton = nullptr;
static lv_obj_t *g_powerButtonLabel = nullptr;
static lv_obj_t *g_feedQuickButton = nullptr;
static lv_obj_t *g_feedQuickButtonLabel = nullptr;
static lv_obj_t *g_scheduleQuickButton = nullptr;
static lv_obj_t *g_scheduleQuickButtonLabel = nullptr;
static lv_obj_t *g_speedSlider = nullptr;
static lv_obj_t *g_speedLabel = nullptr;
static lv_obj_t *g_flowLockButton = nullptr;
static lv_obj_t *g_flowLockButtonLabel = nullptr;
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
static lv_obj_t *g_dryRunCalButton = nullptr;
static lv_obj_t *g_dryRunCalButtonLabel = nullptr;
static lv_obj_t *g_dryRunClearButton = nullptr;
static lv_obj_t *g_dryRunClearButtonLabel = nullptr;
static lv_obj_t *g_dryRunCalStatusLabel = nullptr;
static lv_obj_t *g_dryRunThresholdSlider = nullptr;
static lv_obj_t *g_dryRunThresholdLabel = nullptr;
static lv_obj_t *g_dryRunRetryLabel = nullptr;
static lv_obj_t *g_dryRunRetryDelayLabel = nullptr;
static lv_obj_t *g_dryRunRetryCountSlider = nullptr;
static lv_obj_t *g_dryRunRetryDelaySlider = nullptr;

static lv_obj_t *g_offConfirmOverlay = nullptr;
static lv_obj_t *g_dryRunPromptOverlay = nullptr;
static lv_obj_t *g_screenSaverOverlay = nullptr;
static lv_obj_t *g_screenSaverFlowLabel = nullptr;

static bool g_screenSaverActive = false;
static uint32_t g_screenSaverLastStepMs = 0;
static int16_t g_screenSaverX = 28;
static int16_t g_screenSaverY = 84;
static int8_t g_screenSaverVelX = 2;
static int8_t g_screenSaverVelY = 2;
static uint8_t g_screenSaverColorIndex = 0;
static constexpr uint32_t SCREEN_SAVER_COLORS[] = {
    0x2ECC71,
    0x32D5FF,
    0xF1C40F,
    0xFD6A02,
    0xE056FD,
    0xF94444
};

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
static bool reconfigurePumpPwm(uint32_t freqHz, uint8_t resBits);
static void applyPumpPwm();
static void initTachInput();
static void updateTachRpm(uint32_t nowMs);
static void initFlowInput();
static void updateFlowMetrics(uint32_t nowMs);
static void initIna226();
static void updateIna226Telemetry();
static void runI2cScanDiagnostics();
static void setGaugeNeedle(lv_obj_t *needle, lv_point_precise_t pts[2], int cx, int cy, int lengthPx, float normalizedValue);
static void setGaugeDot(lv_obj_t *dot, int cx, int cy, int radiusPx, float normalizedValue);
static void beginWebSocketSession(const char *path, const char *reason);
static void startDryRunCalibrationWet();
static void startDryRunCalibrationDry();
static void abortDryRunCalibration();
static void serviceDryRunCalibration(uint32_t nowMs);
static void serviceDryRunRetry(uint32_t nowMs);
static float interpolateProfileValue(uint8_t dutyPercent, const float *curve, size_t points);
static float computeDryRunSeverityPct(uint8_t dutyPercent, float currentA);
static void onDryRunCalibrateButton(lv_event_t *event);
static void onDryRunClearButton(lv_event_t *event);
static void onDryRunRetryCountChanged(lv_event_t *event);
static void onDryRunRetryDelayChanged(lv_event_t *event);
static void onDryRunThresholdChanged(lv_event_t *event);
static void onDryRunPromptStart(lv_event_t *event);
static void onDryRunPromptLater(lv_event_t *event);
static void setScreensaverActive(bool active);
static void serviceScreensaver(uint32_t nowMs);

void IRAM_ATTR onTachPulse() {
    g_tachPulseCount++;
    g_tachLastPulseUs = static_cast<uint32_t>(micros());
}

void IRAM_ATTR onFlowPulse() {
    const uint32_t nowUs = static_cast<uint32_t>(micros());
    const uint32_t lastUs = g_flowLastPulseUs;
    if (lastUs != 0U && static_cast<uint32_t>(nowUs - lastUs) < FLOW_PULSE_DEBOUNCE_US) {
        return;
    }
    g_flowLastPulseUs = nowUs;
    g_flowPulseCount++;
}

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

static void loadDryRunCalibrationFromNvs() {
    const size_t expectedBytes = sizeof(g_dryRunWetCurrentA);
    const size_t wetBytes = g_preferences.getBytesLength("dry_wet");
    const size_t dryBytes = g_preferences.getBytesLength("dry_dry");

    if (wetBytes == expectedBytes) {
        g_preferences.getBytes("dry_wet", g_dryRunWetCurrentA, expectedBytes);
    } else {
        memset(g_dryRunWetCurrentA, 0, expectedBytes);
    }

    if (dryBytes == expectedBytes) {
        g_preferences.getBytes("dry_dry", g_dryRunDryCurrentA, expectedBytes);
    } else {
        memset(g_dryRunDryCurrentA, 0, expectedBytes);
    }

    const uint8_t flags = g_preferences.getUChar("dry_flags", 0);
    g_dryRunWetCaptured = (flags & 0x01U) != 0;
    g_dryRunDryCaptured = (flags & 0x02U) != 0;

    const uint8_t phaseRaw = g_preferences.getUChar("dry_phase", static_cast<uint8_t>(DryRunCalibrationPhase::Idle));
    switch (phaseRaw) {
        case static_cast<uint8_t>(DryRunCalibrationPhase::WaitingDryCapture):
            g_dryRunCalPhase = DryRunCalibrationPhase::WaitingDryCapture;
            break;
        case static_cast<uint8_t>(DryRunCalibrationPhase::Complete):
            g_dryRunCalPhase = DryRunCalibrationPhase::Complete;
            break;
        default:
            g_dryRunCalPhase = DryRunCalibrationPhase::Idle;
            break;
    }

    g_dryRunCalibrationActive = false;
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
    g_fixedFlowEnabled = g_preferences.getUChar("flow_lock", g_fixedFlowEnabled ? 1 : 0) != 0;
    g_fixedFlowTargetLph = static_cast<uint16_t>(constrain(static_cast<int>(g_preferences.getUShort("flow_lph", g_fixedFlowTargetLph)), 0, static_cast<int>(FLOW_GAUGE_MAX_LPH)));
    g_flowLockDutyCommand = static_cast<float>(g_speedPercent);

    g_scheduleEnabled = g_preferences.getUChar("sched_en", g_scheduleEnabled ? 1 : 0) != 0;
    g_scheduleHour = static_cast<uint8_t>(constrain(static_cast<int>(g_preferences.getUChar("sched_hr", g_scheduleHour)), 0, 23));
    g_scheduleMinute = static_cast<uint8_t>(constrain(static_cast<int>(g_preferences.getUChar("sched_min", g_scheduleMinute)), 0, 59));
    g_dryRunTriggerPct = clampPercent(
        g_preferences.getUChar("dry_pct", g_dryRunTriggerPct),
        DRYRUN_TRIGGER_MIN_PCT,
        DRYRUN_TRIGGER_MAX_PCT
    );
    g_dryRunRetryDelayMin = clampPercent(
        g_preferences.getUChar("dry_rtry_m", g_dryRunRetryDelayMin),
        DRYRUN_RETRY_MIN_MINUTES,
        DRYRUN_RETRY_MAX_MINUTES
    );
    g_dryRunMaxRetries = clampPercent(
        g_preferences.getUChar("dry_rtry_n", g_dryRunMaxRetries),
        DRYRUN_RETRY_MIN_COUNT,
        DRYRUN_RETRY_MAX_COUNT
    );
    loadDryRunCalibrationFromNvs();

    g_lastScheduleYday = -1;
    g_dryRunBelowSinceMs = 0;
    g_dryRunTripLatched = false;
    g_dryRunRetryAtMs = 0;
    g_dryRunRetryCount = 0;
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
    g_preferences.putUChar("flow_lock", g_fixedFlowEnabled ? 1 : 0);
    g_preferences.putUShort("flow_lph", g_fixedFlowTargetLph);
    g_preferences.putUChar("sched_en", g_scheduleEnabled ? 1 : 0);
    g_preferences.putUChar("sched_hr", g_scheduleHour);
    g_preferences.putUChar("sched_min", g_scheduleMinute);
    g_preferences.putUChar("dry_pct", g_dryRunTriggerPct);
    g_preferences.putUChar("dry_rtry_m", g_dryRunRetryDelayMin);
    g_preferences.putUChar("dry_rtry_n", g_dryRunMaxRetries);
    g_preferences.putBytes("dry_wet", g_dryRunWetCurrentA, sizeof(g_dryRunWetCurrentA));
    g_preferences.putBytes("dry_dry", g_dryRunDryCurrentA, sizeof(g_dryRunDryCurrentA));

    uint8_t dryFlags = 0;
    if (g_dryRunWetCaptured) {
        dryFlags |= 0x01U;
    }
    if (g_dryRunDryCaptured) {
        dryFlags |= 0x02U;
    }
    g_preferences.putUChar("dry_flags", dryFlags);

    uint8_t persistedPhase = static_cast<uint8_t>(DryRunCalibrationPhase::Idle);
    if (g_dryRunCalPhase == DryRunCalibrationPhase::WaitingDryCapture) {
        persistedPhase = static_cast<uint8_t>(DryRunCalibrationPhase::WaitingDryCapture);
    } else if (g_dryRunCalPhase == DryRunCalibrationPhase::Complete) {
        persistedPhase = static_cast<uint8_t>(DryRunCalibrationPhase::Complete);
    }
    g_preferences.putUChar("dry_phase", persistedPhase);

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
    static DynamicJsonDocument doc(256);
    doc.clear();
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
    static DynamicJsonDocument doc(1792);
    doc.clear();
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
    pump["label"] = "Main Pump";
    pump["kind"] = "pump";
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
    setpoints["target_rpm"] = g_lastCmd.targetRpm;
    setpoints["fixed_flow_enabled"] = g_fixedFlowEnabled;
    setpoints["fixed_flow_target_lph"] = g_fixedFlowTargetLph;
    setpoints["clock_synced"] = g_clockSynced;
    setpoints["clock_sync_epoch_ms"] = g_lastClockSyncMs;

    JsonObject runtime = pump.createNestedObject("runtime");
    const float flowLph = g_flowRateLpm * 60.0f;
    const float flowDeviationPct = (g_fixedFlowTargetLph > 0U)
        ? ((flowLph - static_cast<float>(g_fixedFlowTargetLph)) * 100.0f / static_cast<float>(g_fixedFlowTargetLph))
        : 0.0f;
    runtime["output_enabled"] = g_outputEnabled;
    runtime["target_rpm"] = g_lastCmd.targetRpm;
    runtime["measured_rpm"] = static_cast<uint32_t>(g_tachRpmFiltered + 0.5f);
    runtime["flow_lpm"] = g_flowRateLpm;
    runtime["flow_lph"] = flowLph;
    runtime["flow_total_liters"] = g_flowTotalLiters;
    runtime["flow_lock_enabled"] = g_fixedFlowEnabled;
    runtime["flow_lock_setpoint_lph"] = g_fixedFlowTargetLph;
    runtime["flow_lock_deviation_pct"] = flowDeviationPct;
    runtime["curve_overcurrent_active"] = g_wetCurveOverCurrentActive;
    runtime["curve_overcurrent_threshold_a"] = g_wetCurveOverCurrentThresholdA;
    runtime["curve_overcurrent_pct"] = WET_CURVE_OVERCURRENT_PCT;
    runtime["curve_overcurrent_delay_ms"] = WET_CURVE_OVERCURRENT_DELAY_MS;
    runtime["curve_overcurrent_elapsed_ms"] =
        (g_wetCurveOverCurrentSinceMs != 0U) ? (g_telemetry.tsMs - g_wetCurveOverCurrentSinceMs) : 0U;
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
    rpm["key"] = "rpm";
    rpm["value"] = static_cast<uint32_t>(g_tachRpmFiltered + 0.5f);
    rpm["unit"] = "rpm";

    JsonObject targetRpm = sensors.createNestedObject();
    targetRpm["label"] = "Target RPM";
    targetRpm["key"] = "target_rpm";
    targetRpm["value"] = g_telemetry.rpmEstimate;
    targetRpm["unit"] = "rpm";

    JsonObject current = sensors.createNestedObject();
    current["label"] = "Current";
    current["key"] = "current_a";
    current["value"] = g_telemetry.currentA;
    current["unit"] = "A";

    JsonObject voltage = sensors.createNestedObject();
    voltage["label"] = "Voltage";
    voltage["key"] = "voltage_v";
    voltage["value"] = g_telemetry.voltageV;
    voltage["unit"] = "V";

    JsonObject temp = sensors.createNestedObject();
    temp["label"] = "Temperature";
    temp["key"] = "temperature_c";
    temp["value"] = g_telemetry.tempC;
    temp["unit"] = "C";

    JsonObject faults = sensors.createNestedObject();
    faults["label"] = "Fault Mask";
    faults["value"] = g_telemetry.faultMask;

    JsonObject flow = subsystems.createNestedObject();
    flow["key"] = "flow";
    flow["kind"] = "flow";
    flow["label"] = "Inline Flow";
    JsonArray flowSensors = flow.createNestedArray("sensors");

    JsonObject flowRate = flowSensors.createNestedObject();
    flowRate["label"] = "Flow Rate";
    flowRate["key"] = "flow_rate";
    flowRate["value"] = flowLph;
    flowRate["unit"] = "L/h";

    JsonObject flowDeviation = flowSensors.createNestedObject();
    flowDeviation["label"] = "Flow Deviation";
    flowDeviation["key"] = "flow_deviation_pct";
    flowDeviation["value"] = flowDeviationPct;
    flowDeviation["unit"] = "%";

    JsonObject flowTotal = flowSensors.createNestedObject();
    flowTotal["label"] = "Total Volume";
    flowTotal["key"] = "total_volume";
    flowTotal["value"] = g_flowTotalLiters;
    flowTotal["unit"] = "L";

    if (wsSendJson(doc)) {
        g_lastModuleStatusTxMs = millis();
        if (reason != nullptr && reason[0] != '\0') {
            Serial.printf("[WS] tx status reason=%s\n", reason);
        }
    }
}

static void sendModuleConfig() {
    static DynamicJsonDocument doc(768);
    doc.clear();
    JsonObject payload = beginModuleEnvelope(doc, "config");

    JsonObject pump = payload.createNestedObject("pump");
    pump["power_on"] = g_powerOn;
    pump["speed_percent"] = g_speedPercent;
    pump["feed_duration_min"] = g_feedDurationMin;
    pump["feed_active"] = g_feedActive;
    pump["schedule_enabled"] = g_scheduleEnabled;
    pump["schedule_hour"] = g_scheduleHour;
    pump["schedule_minute"] = g_scheduleMinute;
    pump["fixed_flow_enabled"] = g_fixedFlowEnabled;
    pump["fixed_flow_target_lph"] = g_fixedFlowTargetLph;
    pump["dry_detect_pct"] = g_dryRunTriggerPct;
    pump["dry_retry_count"] = g_dryRunMaxRetries;
    pump["dry_retry_delay_min"] = g_dryRunRetryDelayMin;

    wsSendJson(doc);
}

static void sendModuleManifest() {
    static DynamicJsonDocument doc(900);
    doc.clear();
    JsonObject payload = beginModuleEnvelope(doc, "module_manifest");
    payload["command_set"] = "reefnet.control.v1";

    JsonArray submodules = payload.createNestedArray("submodules");
    JsonObject pumpSub = submodules.createNestedObject();
    pumpSub["key"] = "pump";
    pumpSub["label"] = "Main Pump";
    pumpSub["kind"] = "pump";
    pumpSub["submodule_id"] = SUBMODULE_ID;
    JsonArray capabilities = pumpSub.createNestedArray("capabilities");
    capabilities.add("speed_control");
    capabilities.add("feed_mode");
    capabilities.add("schedule");
    capabilities.add("time_sync");

    JsonObject flowSub = submodules.createNestedObject();
    flowSub["key"] = "flow";
    flowSub["label"] = "Inline Flow";
    flowSub["kind"] = "flow";
    flowSub["submodule_id"] = SUBMODULE_ID;
    JsonArray flowCapabilities = flowSub.createNestedArray("capabilities");
    flowCapabilities.add("flow_rate");
    flowCapabilities.add("total_volume");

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
    writable.add("fixed_flow_enabled");
    writable.add("fixed_flow_target_lph");
    writable.add("dry_detect_pct");
    writable.add("dry_retry_count");
    writable.add("dry_retry_delay_min");

    wsSendJson(doc);
}

static bool applyModuleParam(const char *name, JsonVariantConst value) {
    if (name == nullptr || name[0] == '\0' || value.isNull()) {
        return false;
    }

    if (strcmp(name, "power_on") == 0) {
        g_powerOn = value.as<bool>();
        if (g_powerOn) {
            g_dryRunTripLatched = false;
            g_dryRunBelowSinceMs = 0;
            g_dryRunRetryAtMs = 0;
            g_dryRunRetryCount = 0;
        } else {
            g_dryRunRetryAtMs = 0;
        }
        markSettingsDirty();
        return true;
    }
    if (strcmp(name, "speed_percent") == 0) {
        g_speedPercent = clampPercent(static_cast<uint8_t>(value.as<int>()), 30, 100);
        g_flowLockDutyCommand = static_cast<float>(g_speedPercent);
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
    if (strcmp(name, "fixed_flow_enabled") == 0) {
        g_fixedFlowEnabled = value.as<bool>();
        g_flowLockOutOfBandSinceMs = 0;
        if (g_fixedFlowEnabled && g_fixedFlowTargetLph == 0U) {
            g_fixedFlowTargetLph = static_cast<uint16_t>(constrain(g_flowRateLpm * 60.0f, 0.0f, FLOW_GAUGE_MAX_LPH));
        }
        g_flowLockDutyCommand = static_cast<float>(g_speedPercent);
        markSettingsDirty();
        return true;
    }
    if (strcmp(name, "fixed_flow_target_lph") == 0) {
        g_fixedFlowTargetLph = static_cast<uint16_t>(constrain(value.as<int>(), 0, static_cast<int>(FLOW_GAUGE_MAX_LPH)));
        markSettingsDirty();
        return true;
    }

    if (strcmp(name, "dry_detect_pct") == 0 || strcmp(name, "dry_run_threshold_pct") == 0 || strcmp(name, "dry_pct") == 0) {
        g_dryRunTriggerPct = clampPercent(
            static_cast<uint8_t>(value.as<int>()),
            DRYRUN_TRIGGER_MIN_PCT,
            DRYRUN_TRIGGER_MAX_PCT
        );
        markSettingsDirty();
        return true;
    }

    if (strcmp(name, "dry_retry_count") == 0 || strcmp(name, "dry_run_retry_count") == 0 || strcmp(name, "dry_rtry_n") == 0) {
        g_dryRunMaxRetries = clampPercent(
            static_cast<uint8_t>(value.as<int>()),
            DRYRUN_RETRY_MIN_COUNT,
            DRYRUN_RETRY_MAX_COUNT
        );
        if (g_dryRunRetryCount > g_dryRunMaxRetries) {
            g_dryRunRetryCount = g_dryRunMaxRetries;
        }
        if (g_dryRunTripLatched && g_dryRunRetryCount >= g_dryRunMaxRetries) {
            g_dryRunRetryAtMs = 0;
        }
        markSettingsDirty();
        return true;
    }

    if (strcmp(name, "dry_retry_delay_min") == 0 || strcmp(name, "dry_run_retry_delay_min") == 0 || strcmp(name, "dry_rtry_m") == 0) {
        g_dryRunRetryDelayMin = clampPercent(
            static_cast<uint8_t>(value.as<int>()),
            DRYRUN_RETRY_MIN_MINUTES,
            DRYRUN_RETRY_MAX_MINUTES
        );
        if (g_dryRunTripLatched && g_dryRunRetryAtMs != 0U && g_dryRunRetryCount < g_dryRunMaxRetries) {
            g_dryRunRetryAtMs = millis() + (static_cast<uint32_t>(g_dryRunRetryDelayMin) * 60000UL);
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
    if (bit == static_cast<uint16_t>(FaultBits::DryRun)) return "flow_deviation";
    return nullptr;
}

static void publishAlarmBit(const char *code, bool active) {
    if (code == nullptr) {
        return;
    }

    static DynamicJsonDocument doc(512);
    doc.clear();
    JsonObject payload = beginModuleEnvelope(doc, "alarm");
    payload["code"] = code;
    payload["severity"] = active ? "critical" : "info";
    payload["active"] = active;
    payload["ack_required"] = active;
    payload["timestamp_ms"] = protocolTimestampMs();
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
    static DynamicJsonDocument doc(640);
    doc.clear();
    JsonObject payload = beginModuleEnvelope(doc, "telemetry");
    const float flowLph = g_flowRateLpm * 60.0f;
    const float flowDeviationPct = (g_fixedFlowTargetLph > 0U)
        ? ((flowLph - static_cast<float>(g_fixedFlowTargetLph)) * 100.0f / static_cast<float>(g_fixedFlowTargetLph))
        : 0.0f;
    payload["timestamp_ms"] = protocolTimestampMs();
    payload["rpm"] = static_cast<uint32_t>(g_tachRpmFiltered + 0.5f);
    payload["target_rpm"] = g_telemetry.rpmEstimate;
    payload["current_a"] = g_telemetry.currentA;
    payload["voltage_v"] = g_telemetry.voltageV;
    payload["temperature_c"] = g_telemetry.tempC;
    payload["fault_mask"] = g_telemetry.faultMask;
    payload["flow_lpm"] = g_flowRateLpm;
    payload["flow_lph"] = flowLph;
    payload["flow_pulse_hz"] = g_flowPulsesPerSecond;
    payload["flow_total_liters"] = g_flowTotalLiters;
    payload["flow_lock_enabled"] = g_fixedFlowEnabled;
    payload["flow_lock_setpoint_lph"] = g_fixedFlowTargetLph;
    payload["flow_lock_deviation_pct"] = flowDeviationPct;
    payload["curve_overcurrent_active"] = g_wetCurveOverCurrentActive;
    payload["curve_overcurrent_threshold_a"] = g_wetCurveOverCurrentThresholdA;
    payload["curve_overcurrent_pct"] = WET_CURVE_OVERCURRENT_PCT;
    payload["curve_overcurrent_delay_ms"] = WET_CURVE_OVERCURRENT_DELAY_MS;
    payload["curve_overcurrent_elapsed_ms"] =
        (g_wetCurveOverCurrentSinceMs != 0U) ? (g_telemetry.tsMs - g_wetCurveOverCurrentSinceMs) : 0U;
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
    g_manualUiControl = false;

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
    static DynamicJsonDocument doc(1536);
    doc.clear();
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
    g_wsActivePath = PICKLE_WS_PATH;
    g_wsUsingFallbackPath = false;
    Serial.printf("[WS] Configure primary=%s fallback=%s\n", PICKLE_WS_PATH, WS_FALLBACK_PATH);
    g_wsClient.begin(PICKLE_WS_HOST, PICKLE_WS_PORT, g_wsActivePath);
    g_wsClient.onEvent([](WStype_t type, uint8_t *payload, size_t length) {
        switch (type) {
            case WStype_CONNECTED:
                g_wsConnected = true;
                g_wsConnectedSinceMs = millis();
                g_wsConnectCount++;
                g_wsEverConnected = true;
                g_wsConsecutiveFailures = 0;
                Serial.printf("[WS] Connected count=%lu path=%s\n", static_cast<unsigned long>(g_wsConnectCount), g_wsActivePath);
                sendModuleManifest();
                sendModuleConfig();
                sendModuleStatus("ws_connected");
                break;
            case WStype_DISCONNECTED:
                g_wsConnected = false;
                g_wsDisconnectCount++;
                if (!g_wsEverConnected) {
                    g_wsConsecutiveFailures++;
                }
                Serial.printf(
                    "[WS] Disconnected count=%lu wifi=%d alive_ms=%lu fail_streak=%u path=%s\n",
                    static_cast<unsigned long>(g_wsDisconnectCount),
                    static_cast<int>(WiFi.status()),
                    static_cast<unsigned long>(millis() - g_wsConnectedSinceMs),
                    static_cast<unsigned>(g_wsConsecutiveFailures),
                    g_wsActivePath
                );
                if (!g_wsEverConnected && !g_wsUsingFallbackPath && strcmp(PICKLE_WS_PATH, WS_FALLBACK_PATH) != 0
                    && g_wsConsecutiveFailures >= WS_FALLBACK_SWITCH_THRESHOLD) {
                    beginWebSocketSession(WS_FALLBACK_PATH, "fallback after repeated disconnect");
                }
                break;
            case WStype_ERROR:
                if (payload != nullptr && length > 0) {
                    Serial.printf("[WS] Error len=%u msg=%.*s\n", static_cast<unsigned>(length), static_cast<int>(length), reinterpret_cast<const char *>(payload));
                    if (!g_wsEverConnected && !g_wsUsingFallbackPath && strcmp(PICKLE_WS_PATH, WS_FALLBACK_PATH) != 0) {
                        bool shouldFallback = false;
                        for (size_t i = 0; i + 2 < length; ++i) {
                            if (payload[i] == '4' && payload[i + 1] == '0' && payload[i + 2] == '4') {
                                shouldFallback = true;
                                break;
                            }
                        }
                        if (shouldFallback) {
                            beginWebSocketSession(WS_FALLBACK_PATH, "fallback after ws 404 error");
                        }
                    }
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

static void beginWebSocketSession(const char *path, const char *reason) {
    if (path == nullptr || path[0] == '\0') {
        return;
    }

    g_wsActivePath = path;
    g_wsUsingFallbackPath = (strcmp(path, WS_FALLBACK_PATH) == 0);
    g_wsConnected = false;
    g_wsConnectedSinceMs = 0;
    g_wsConsecutiveFailures = 0;
    g_wsClient.disconnect();
    Serial.printf(
        "[WS] Begin ws://%s:%u%s reason=%s\n",
        PICKLE_WS_HOST,
        static_cast<unsigned>(PICKLE_WS_PORT),
        g_wsActivePath,
        (reason != nullptr) ? reason : "n/a"
    );
    g_wsClient.begin(PICKLE_WS_HOST, PICKLE_WS_PORT, g_wsActivePath);
}

static uint8_t clampPercent(uint8_t value, uint8_t minV, uint8_t maxV) {
    if (value < minV) return minV;
    if (value > maxV) return maxV;
    return value;
}

static void startDryRunCalibrationWet() {
    g_remoteCommandActive = false;
    g_feedActive = false;
    g_powerOn = true;
    g_dryRunCalibrationActive = true;
    g_dryRunCalPhase = DryRunCalibrationPhase::WetCapture;
    g_dryRunStepIndex = 0;
    g_dryRunCurrentSumA = 0.0f;
    g_dryRunSampleCount = 0;
    g_dryRunStepStartMs = millis();
    g_dryRunSamplePhaseStartMs = g_dryRunStepStartMs;
    g_dryRunLastSampleMs = g_dryRunStepStartMs;
    g_dryRunWarmupAnnounced = false;
    g_dryRunWarmupComplete = false;
    g_dryRunTripLatched = false;
    g_dryRunBelowSinceMs = 0;
    g_dryRunRetryAtMs = 0;
    g_dryRunRetryCount = 0;
    g_dryRunWetCaptured = false;
    g_dryRunDryCaptured = false;
    for (size_t i = 0; i < sizeof(DRYRUN_DUTY_STEPS); ++i) {
        g_dryRunWetCurrentA[i] = 0.0f;
        g_dryRunDryCurrentA[i] = 0.0f;
    }

    g_speedPercent = DRYRUN_DUTY_STEPS[0];
    markSettingsDirty();
    Serial.println("[CAL] Current profile started (WET phase)");
    Serial.println("[CAL] Averaging measured current for 10s per duty step");
    Serial.println("[CAL] 30% duty has extra 10s spin-up before averaging");
    Serial.println("[CAL] Duty,Current_Avg_A");
}

static void startDryRunCalibrationDry() {
    if (g_dryRunCalPhase != DryRunCalibrationPhase::WaitingDryCapture) {
        return;
    }

    g_remoteCommandActive = false;
    g_feedActive = false;
    g_powerOn = true;
    g_dryRunCalibrationActive = true;
    g_dryRunCalPhase = DryRunCalibrationPhase::DryCapture;
    g_dryRunStepIndex = 0;
    g_dryRunCurrentSumA = 0.0f;
    g_dryRunSampleCount = 0;
    g_dryRunStepStartMs = millis();
    g_dryRunSamplePhaseStartMs = g_dryRunStepStartMs;
    g_dryRunLastSampleMs = g_dryRunStepStartMs;
    g_dryRunWarmupAnnounced = false;
    g_dryRunWarmupComplete = false;
    g_dryRunTripLatched = false;
    g_dryRunBelowSinceMs = 0;
    g_dryRunDryCaptured = false;
    for (size_t i = 0; i < sizeof(DRYRUN_DUTY_STEPS); ++i) {
        g_dryRunDryCurrentA[i] = 0.0f;
    }

    g_speedPercent = DRYRUN_DUTY_STEPS[0];
    if (g_dryRunPromptOverlay != nullptr) {
        lv_obj_add_flag(g_dryRunPromptOverlay, LV_OBJ_FLAG_HIDDEN);
    }
    markSettingsDirty();
    Serial.println("[CAL] Current profile resumed (DRY phase)");
    Serial.println("[CAL] Duty,Current_Avg_A");
}

static void abortDryRunCalibration() {
    if (!g_dryRunCalibrationActive && g_dryRunCalPhase != DryRunCalibrationPhase::WaitingDryCapture) {
        return;
    }
    g_dryRunCalibrationActive = false;
    g_dryRunCalPhase = DryRunCalibrationPhase::Idle;
    g_powerOn = false;
    g_dryRunBelowSinceMs = 0;
    if (g_dryRunPromptOverlay != nullptr) {
        lv_obj_add_flag(g_dryRunPromptOverlay, LV_OBJ_FLAG_HIDDEN);
    }
    markSettingsDirty();
    Serial.println("[CAL] Current profile capture aborted");
}

static void serviceDryRunCalibration(uint32_t nowMs) {
    if (!g_dryRunCalibrationActive) {
        return;
    }

    if (g_dryRunStepIndex == 0 && !g_dryRunWarmupComplete) {
        if ((nowMs - g_dryRunStepStartMs) < DRYRUN_FIRST_STEP_SPINUP_MS) {
            if (!g_dryRunWarmupAnnounced) {
                g_dryRunWarmupAnnounced = true;
                Serial.println("[CAL] 30% spin-up warmup in progress (10s)");
            }
            return;
        }

        g_dryRunWarmupComplete = true;
        g_dryRunSamplePhaseStartMs = nowMs;
        g_dryRunLastSampleMs = nowMs;
        g_dryRunCurrentSumA = 0.0f;
        g_dryRunSampleCount = 0;
        Serial.println("[CAL] 30% sampling window started");
    }

    if ((nowMs - g_dryRunLastSampleMs) >= DRYRUN_SAMPLE_PERIOD_MS) {
        g_dryRunLastSampleMs = nowMs;
        g_dryRunCurrentSumA += g_telemetry.currentA;
        g_dryRunSampleCount++;
    }

    if ((nowMs - g_dryRunSamplePhaseStartMs) < DRYRUN_STEP_DURATION_MS) {
        return;
    }

    const float avgCurrentA = (g_dryRunSampleCount > 0) ? (g_dryRunCurrentSumA / static_cast<float>(g_dryRunSampleCount)) : 0.0f;
    const uint8_t duty = DRYRUN_DUTY_STEPS[g_dryRunStepIndex];
    const bool dryPhase = (g_dryRunCalPhase == DryRunCalibrationPhase::DryCapture);
    if (dryPhase) {
        g_dryRunDryCurrentA[g_dryRunStepIndex] = avgCurrentA;
    } else {
        g_dryRunWetCurrentA[g_dryRunStepIndex] = avgCurrentA;
    }
    Serial.printf("[CAL] samples=%lu duty=%u phase=%s\n", static_cast<unsigned long>(g_dryRunSampleCount), static_cast<unsigned>(duty), dryPhase ? "dry" : "wet");
    Serial.printf("[CAL] %u,%.3f\n", static_cast<unsigned>(duty), static_cast<double>(avgCurrentA));

    g_dryRunStepIndex++;
    if (g_dryRunStepIndex >= sizeof(DRYRUN_DUTY_STEPS)) {
        Serial.printf("[CAL] %s current profile complete\n", dryPhase ? "Dry" : "Wet");
        Serial.println("[CAL] Final table (Duty,Wet_A,Dry_A)");
        if (dryPhase) {
            g_dryRunDryCaptured = true;
            g_dryRunCalPhase = DryRunCalibrationPhase::Complete;
            g_dryRunCalibrationActive = false;
        } else {
            g_dryRunWetCaptured = true;
            g_dryRunCalPhase = DryRunCalibrationPhase::WaitingDryCapture;
            g_dryRunCalibrationActive = false;
        }
        markSettingsDirty();

        for (size_t i = 0; i < sizeof(DRYRUN_DUTY_STEPS); ++i) {
            Serial.printf(
                "[CAL] %u,%.3f,%.3f\n",
                static_cast<unsigned>(DRYRUN_DUTY_STEPS[i]),
                static_cast<double>(g_dryRunWetCurrentA[i]),
                static_cast<double>(g_dryRunDryCurrentA[i])
            );
        }

        if (g_dryRunCalPhase == DryRunCalibrationPhase::WaitingDryCapture) {
            Serial.println("[CAL] Waiting for dry phase start. Click status button or send DRYRUN_CONTINUE");
            if (UI_BRINGUP_ENABLED && g_dryRunPromptOverlay != nullptr) {
                lv_obj_clear_flag(g_dryRunPromptOverlay, LV_OBJ_FLAG_HIDDEN);
            }
        }
        g_powerOn = false;
        return;
    }

    g_speedPercent = DRYRUN_DUTY_STEPS[g_dryRunStepIndex];
    g_dryRunStepStartMs = nowMs;
    g_dryRunSamplePhaseStartMs = nowMs;
    g_dryRunLastSampleMs = nowMs;
    g_dryRunWarmupAnnounced = false;
    g_dryRunWarmupComplete = (g_dryRunStepIndex != 0);
    g_dryRunCurrentSumA = 0.0f;
    g_dryRunSampleCount = 0;
}

static void serviceDryRunRetry(uint32_t nowMs) {
    if (!g_dryRunTripLatched || g_dryRunRetryAtMs == 0U) {
        return;
    }
    if (static_cast<int32_t>(nowMs - g_dryRunRetryAtMs) < 0) {
        return;
    }
    if (g_dryRunRetryCount >= g_dryRunMaxRetries) {
        g_dryRunRetryAtMs = 0;
        return;
    }

    g_dryRunRetryCount++;
    g_dryRunTripLatched = false;
    g_dryRunBelowSinceMs = 0;
    g_dryRunRetryAtMs = 0;
    g_powerOn = true;
    g_feedActive = false;
    Serial.printf("[DRY] retry %u/%u\n", static_cast<unsigned>(g_dryRunRetryCount), static_cast<unsigned>(g_dryRunMaxRetries));
}

static float interpolateProfileValue(uint8_t dutyPercent, const float *curve, size_t points) {
    if (curve == nullptr || points == 0 || points != sizeof(DRYRUN_DUTY_STEPS)) {
        return 0.0f;
    }

    if (dutyPercent <= DRYRUN_DUTY_STEPS[0]) {
        return curve[0];
    }
    if (dutyPercent >= DRYRUN_DUTY_STEPS[points - 1]) {
        return curve[points - 1];
    }

    for (size_t i = 1; i < points; ++i) {
        const uint8_t loDuty = DRYRUN_DUTY_STEPS[i - 1];
        const uint8_t hiDuty = DRYRUN_DUTY_STEPS[i];
        if (dutyPercent > hiDuty) {
            continue;
        }

        const float loRpm = curve[i - 1];
        const float hiRpm = curve[i];
        const float span = static_cast<float>(hiDuty - loDuty);
        if (span <= 0.0f) {
            return hiRpm;
        }

        const float t = static_cast<float>(dutyPercent - loDuty) / span;
        return loRpm + ((hiRpm - loRpm) * t);
    }

    return curve[points - 1];
}

static float computeDryRunSeverityPct(uint8_t dutyPercent, float currentA) {
    if (!g_dryRunWetCaptured || !g_dryRunDryCaptured) {
        return 0.0f;
    }

    const float wetA = interpolateProfileValue(dutyPercent, g_dryRunWetCurrentA, sizeof(DRYRUN_DUTY_STEPS));
    const float dryA = interpolateProfileValue(dutyPercent, g_dryRunDryCurrentA, sizeof(DRYRUN_DUTY_STEPS));
    const float span = wetA - dryA;
    if (span <= 0.05f) {
        return 0.0f;
    }

    const float severityPct = ((wetA - currentA) * 100.0f) / span;
    return constrain(severityPct, 0.0f, 100.0f);
}

static bool readTouchPoint(int16_t &xOut, int16_t &yOut) {
    if (!g_touchReady) {
        return false;
    }

    g_touch.readData();
    if (!g_touch.isTouched()) {
        return false;
    }

    const auto point = g_touch.getPoint();
    xOut = static_cast<int16_t>(point.x);
    yOut = static_cast<int16_t>(point.y);
    return true;
}

static void touchReadCb(lv_indev_t *indev, lv_indev_data_t *data) {
    (void)indev;

    int16_t x = 0;
    int16_t y = 0;
    const bool touched = g_touchReady && readTouchPoint(x, y);

    if (touched) {
        g_lastUserActivityMs = millis();
        if (g_screenSaverActive) {
            setScreensaverActive(false);
            data->state = LV_INDEV_STATE_RELEASED;
            return;
        }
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
        g_dryRunTripLatched = false;
        g_dryRunBelowSinceMs = 0;
        g_dryRunRetryAtMs = 0;
        g_dryRunRetryCount = 0;
        markSettingsDirty();
    }
}

static void onConfirmOffYes(lv_event_t *event) {
    if (lv_event_get_code(event) != LV_EVENT_CLICKED) return;
    g_powerOn = false;
    g_dryRunRetryAtMs = 0;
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
    g_flowLockDutyCommand = static_cast<float>(g_speedPercent);
    g_manualUiControl = true;
    g_remoteCommandActive = false;

    PumpCommand cmd{};
    cmd.tsMs = millis();
    cmd.targetRpm = static_cast<uint16_t>((static_cast<uint32_t>(g_config.limits.maxRpm) * g_speedPercent) / 100UL);
    cmd.feedMode = g_feedActive ? 1 : 0;
    cmd.enable = (g_powerOn && !g_feedActive) ? 1 : 0;
    validateAndApplyCommand(cmd);

    markSettingsDirty();
}

static void onFlowLockToggle(lv_event_t *event) {
    if (lv_event_get_code(event) != LV_EVENT_CLICKED) return;

    g_fixedFlowEnabled = !g_fixedFlowEnabled;
    g_flowLockOutOfBandSinceMs = 0;
    if (g_fixedFlowEnabled) {
        g_fixedFlowTargetLph = static_cast<uint16_t>(constrain(g_flowRateLpm * 60.0f, 0.0f, FLOW_GAUGE_MAX_LPH));
        g_flowLockDutyCommand = static_cast<float>(g_speedPercent);
    }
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

static void onDryRunCalibrateButton(lv_event_t *event) {
    if (lv_event_get_code(event) != LV_EVENT_CLICKED) return;

    if (g_dryRunCalibrationActive) {
        abortDryRunCalibration();
        return;
    }

    if (g_dryRunCalPhase == DryRunCalibrationPhase::WaitingDryCapture) {
        startDryRunCalibrationDry();
        return;
    }

    startDryRunCalibrationWet();
}

static void onDryRunPromptStart(lv_event_t *event) {
    if (lv_event_get_code(event) != LV_EVENT_CLICKED) return;
    if (g_dryRunPromptOverlay != nullptr) {
        lv_obj_add_flag(g_dryRunPromptOverlay, LV_OBJ_FLAG_HIDDEN);
    }
    startDryRunCalibrationDry();
}

static void onDryRunPromptLater(lv_event_t *event) {
    if (lv_event_get_code(event) != LV_EVENT_CLICKED) return;
    if (g_dryRunPromptOverlay != nullptr) {
        lv_obj_add_flag(g_dryRunPromptOverlay, LV_OBJ_FLAG_HIDDEN);
    }
}

static void onDryRunClearButton(lv_event_t *event) {
    if (lv_event_get_code(event) != LV_EVENT_CLICKED) return;

    if (g_dryRunCalibrationActive) {
        abortDryRunCalibration();
    }

    g_dryRunCalPhase = DryRunCalibrationPhase::Idle;
    g_dryRunCalibrationActive = false;
    g_dryRunWetCaptured = false;
    g_dryRunDryCaptured = false;
    g_dryRunTripLatched = false;
    g_dryRunBelowSinceMs = 0;
    g_dryRunRetryAtMs = 0;
    g_dryRunRetryCount = 0;
    g_dryRunStepIndex = 0;
    g_dryRunCurrentSumA = 0.0f;
    g_dryRunSampleCount = 0;

    memset(g_dryRunWetCurrentA, 0, sizeof(g_dryRunWetCurrentA));
    memset(g_dryRunDryCurrentA, 0, sizeof(g_dryRunDryCurrentA));

    if (g_dryRunPromptOverlay != nullptr) {
        lv_obj_add_flag(g_dryRunPromptOverlay, LV_OBJ_FLAG_HIDDEN);
    }

    markSettingsDirty();
    Serial.println("[CAL] Current profile cleared");
}

static void onDryRunRetryCountChanged(lv_event_t *event) {
    if (lv_event_get_code(event) != LV_EVENT_VALUE_CHANGED || g_dryRunRetryCountSlider == nullptr) return;

    g_dryRunMaxRetries = clampPercent(
        static_cast<uint8_t>(lv_slider_get_value(g_dryRunRetryCountSlider)),
        DRYRUN_RETRY_MIN_COUNT,
        DRYRUN_RETRY_MAX_COUNT
    );
    if (g_dryRunRetryCount > g_dryRunMaxRetries) {
        g_dryRunRetryCount = g_dryRunMaxRetries;
    }
    if (g_dryRunTripLatched && g_dryRunRetryCount >= g_dryRunMaxRetries) {
        g_dryRunRetryAtMs = 0;
    }
    markSettingsDirty();
}

static void onDryRunRetryDelayChanged(lv_event_t *event) {
    if (lv_event_get_code(event) != LV_EVENT_VALUE_CHANGED || g_dryRunRetryDelaySlider == nullptr) return;

    g_dryRunRetryDelayMin = clampPercent(
        static_cast<uint8_t>(lv_slider_get_value(g_dryRunRetryDelaySlider)),
        DRYRUN_RETRY_MIN_MINUTES,
        DRYRUN_RETRY_MAX_MINUTES
    );
    if (g_dryRunTripLatched && g_dryRunRetryAtMs != 0U && g_dryRunRetryCount < g_dryRunMaxRetries) {
        g_dryRunRetryAtMs = millis() + (static_cast<uint32_t>(g_dryRunRetryDelayMin) * 60000UL);
    }
    markSettingsDirty();
}

static void onDryRunThresholdChanged(lv_event_t *event) {
    if (lv_event_get_code(event) != LV_EVENT_VALUE_CHANGED || g_dryRunThresholdSlider == nullptr) return;
    g_dryRunTriggerPct = clampPercent(
        static_cast<uint8_t>(lv_slider_get_value(g_dryRunThresholdSlider)),
        DRYRUN_TRIGGER_MIN_PCT,
        DRYRUN_TRIGGER_MAX_PCT
    );
    markSettingsDirty();
}

static void lvglFlush(lv_display_t *display, const lv_area_t *area, uint8_t *pxMap) {
    (void)display;

    const uint16_t width = static_cast<uint16_t>(area->x2 - area->x1 + 1);
    const uint16_t height = static_cast<uint16_t>(area->y2 - area->y1 + 1);

    g_tft.startWrite();
    g_tft.setAddrWindow(area->x1, area->y1, width, height);
    g_tft.writePixels(reinterpret_cast<lgfx::rgb565_t *>(pxMap), static_cast<uint32_t>(width) * height);
    g_tft.endWrite();

    lv_display_flush_ready(display);
}

static void initDisplay() {
    pinMode(LCD_BL_PIN, OUTPUT);
    digitalWrite(LCD_BL_PIN, HIGH);
    delay(120);

    g_tft.init();
    g_tft.setBrightness(128);
    g_tft.setRotation(1);
    g_tft.fillScreen(0x0000);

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
    pinMode(TOUCH_INT_PIN, INPUT_PULLUP);

    if (TACH_PIN == TOUCH_SDA_PIN || TACH_PIN == TOUCH_SCL_PIN) {
        g_touchReady = false;
        Serial.printf("[TOUCH] disabled due to tach pin conflict on gpio=%d\n", TACH_PIN);
    } else {
        g_touchWire.begin(TOUCH_SDA_PIN, TOUCH_SCL_PIN, 400000);
        g_touchReady = g_touch.begin();
        if (g_touchReady) {
            g_touch.setRotation(1);
            Serial.println("[TOUCH] CST328 ready");
        } else {
            Serial.println("[TOUCH] CST328 init failed");
        }
    }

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

static void setGaugeNeedle(lv_obj_t *needle, lv_point_precise_t pts[2], int cx, int cy, int lengthPx, float normalizedValue) {
    if (needle == nullptr) {
        return;
    }

    const float clamped = constrain(normalizedValue, 0.0f, 1.0f);
    const float startDeg = 210.0f;
    const float endDeg = 330.0f;
    const float angleDeg = startDeg + ((endDeg - startDeg) * clamped);
    const float angleRad = angleDeg * 0.01745329252f;

    pts[0].x = static_cast<lv_coord_t>(cx);
    pts[0].y = static_cast<lv_coord_t>(cy);
    pts[1].x = static_cast<lv_coord_t>(cx + static_cast<int>(cosf(angleRad) * lengthPx));
    pts[1].y = static_cast<lv_coord_t>(cy + static_cast<int>(sinf(angleRad) * lengthPx));
    lv_line_set_points(needle, pts, 2);
}

static void setGaugeDot(lv_obj_t *dot, int cx, int cy, int radiusPx, float normalizedValue) {
    if (dot == nullptr) {
        return;
    }

    const float clamped = constrain(normalizedValue, 0.0f, 1.0f);
    const float startDeg = 210.0f;
    const float endDeg = 330.0f;
    const float angleDeg = startDeg + ((endDeg - startDeg) * clamped);
    const float angleRad = angleDeg * 0.01745329252f;

    const int x = cx + static_cast<int>(cosf(angleRad) * radiusPx);
    const int y = cy + static_cast<int>(sinf(angleRad) * radiusPx);
    lv_obj_set_pos(dot, static_cast<lv_coord_t>(x - 3), static_cast<lv_coord_t>(y - 3));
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

    lv_obj_t *tabGauges = lv_tabview_add_tab(tabView, "Gauges");
    lv_obj_t *tabMain = lv_tabview_add_tab(tabView, "Pump");
    lv_obj_t *tabFeed = lv_tabview_add_tab(tabView, "Feed");
    lv_obj_t *tabSchedule = lv_tabview_add_tab(tabView, "Sched");
    lv_obj_t *tabStatus = lv_tabview_add_tab(tabView, "Settings");
    lv_obj_set_scrollbar_mode(tabStatus, LV_SCROLLBAR_MODE_OFF);
    lv_obj_clear_flag(tabStatus, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *gaugesCard = createCard(tabGauges);

    lv_obj_t *rpmWrap = lv_obj_create(gaugesCard);
    lv_obj_set_size(rpmWrap, 134, 164);
    lv_obj_align(rpmWrap, LV_ALIGN_TOP_LEFT, 6, 10);
    lv_obj_set_style_bg_opa(rpmWrap, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_border_width(rpmWrap, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(rpmWrap, 0, LV_PART_MAIN);

    lv_obj_t *rpmLabel = lv_label_create(rpmWrap);
    lv_label_set_text(rpmLabel, "Pump RPM");
    lv_obj_set_style_text_color(rpmLabel, lv_color_hex(COLOR_TEXT_MUTED_HEX), LV_PART_MAIN);
    lv_obj_align(rpmLabel, LV_ALIGN_TOP_MID, 0, 0);

    g_gaugeRpmArc = lv_arc_create(rpmWrap);
    lv_obj_set_size(g_gaugeRpmArc, 110, 110);
    lv_obj_align(g_gaugeRpmArc, LV_ALIGN_TOP_MID, 0, 20);
    lv_arc_set_rotation(g_gaugeRpmArc, 0);
    lv_arc_set_bg_angles(g_gaugeRpmArc, 210, 330);
    lv_arc_set_range(g_gaugeRpmArc, 0, static_cast<int32_t>(g_config.limits.maxRpm));
    lv_arc_set_value(g_gaugeRpmArc, 0);
    lv_obj_remove_style(g_gaugeRpmArc, nullptr, LV_PART_KNOB);
    lv_obj_set_style_arc_width(g_gaugeRpmArc, 10, LV_PART_MAIN);
    lv_obj_set_style_arc_width(g_gaugeRpmArc, 12, LV_PART_INDICATOR);
    lv_obj_set_style_arc_color(g_gaugeRpmArc, lv_color_hex(COLOR_SURFACE_ALT_HEX), LV_PART_MAIN);
    lv_obj_set_style_arc_color(g_gaugeRpmArc, lv_color_hex(COLOR_ACCENT_HEX), LV_PART_INDICATOR);

    g_gaugeRpmNeedle = lv_line_create(rpmWrap);
    lv_obj_set_style_line_color(g_gaugeRpmNeedle, lv_color_hex(COLOR_TEXT_PRIMARY_HEX), LV_PART_MAIN);
    lv_obj_set_style_line_width(g_gaugeRpmNeedle, 3, LV_PART_MAIN);
    lv_obj_set_style_line_rounded(g_gaugeRpmNeedle, true, LV_PART_MAIN);
    setGaugeNeedle(g_gaugeRpmNeedle, g_gaugeRpmNeedlePts, 67, 75, 38, 0.0f);

    lv_obj_t *rpmHub = lv_obj_create(rpmWrap);
    lv_obj_set_size(rpmHub, 10, 10);
    lv_obj_set_style_radius(rpmHub, LV_RADIUS_CIRCLE, LV_PART_MAIN);
    lv_obj_set_style_bg_color(rpmHub, lv_color_hex(COLOR_ACCENT_HEX), LV_PART_MAIN);
    lv_obj_set_style_border_width(rpmHub, 0, LV_PART_MAIN);
    lv_obj_align(rpmHub, LV_ALIGN_TOP_LEFT, 62, 70);

    g_gaugeRpmValueLabel = lv_label_create(rpmWrap);
    lv_label_set_text(g_gaugeRpmValueLabel, "0 rpm");
    lv_obj_set_style_text_color(g_gaugeRpmValueLabel, lv_color_hex(COLOR_TEXT_PRIMARY_HEX), LV_PART_MAIN);
    lv_obj_align(g_gaugeRpmValueLabel, LV_ALIGN_TOP_MID, 0, 90);

    lv_obj_t *flowWrap = lv_obj_create(gaugesCard);
    lv_obj_set_size(flowWrap, 134, 164);
    lv_obj_align(flowWrap, LV_ALIGN_TOP_RIGHT, -6, 10);
    lv_obj_set_style_bg_opa(flowWrap, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_border_width(flowWrap, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(flowWrap, 0, LV_PART_MAIN);

    lv_obj_t *flowLabel = lv_label_create(flowWrap);
    lv_label_set_text(flowLabel, "Flow Rate");
    lv_obj_set_style_text_color(flowLabel, lv_color_hex(COLOR_TEXT_MUTED_HEX), LV_PART_MAIN);
    lv_obj_align(flowLabel, LV_ALIGN_TOP_MID, 0, 0);

    g_gaugeFlowArc = lv_arc_create(flowWrap);
    lv_obj_set_size(g_gaugeFlowArc, 110, 110);
    lv_obj_align(g_gaugeFlowArc, LV_ALIGN_TOP_MID, 0, 20);
    lv_arc_set_rotation(g_gaugeFlowArc, 0);
    lv_arc_set_bg_angles(g_gaugeFlowArc, 210, 330);
    lv_arc_set_range(g_gaugeFlowArc, 0, static_cast<int32_t>(FLOW_GAUGE_MAX_LPH));
    lv_arc_set_value(g_gaugeFlowArc, 0);
    lv_obj_remove_style(g_gaugeFlowArc, nullptr, LV_PART_KNOB);
    lv_obj_set_style_arc_width(g_gaugeFlowArc, 10, LV_PART_MAIN);
    lv_obj_set_style_arc_width(g_gaugeFlowArc, 12, LV_PART_INDICATOR);
    lv_obj_set_style_arc_color(g_gaugeFlowArc, lv_color_hex(COLOR_SURFACE_ALT_HEX), LV_PART_MAIN);
    lv_obj_set_style_arc_color(g_gaugeFlowArc, lv_color_hex(COLOR_GOOD_HEX), LV_PART_INDICATOR);

    g_gaugeFlowNeedle = lv_line_create(flowWrap);
    lv_obj_set_style_line_color(g_gaugeFlowNeedle, lv_color_hex(COLOR_TEXT_PRIMARY_HEX), LV_PART_MAIN);
    lv_obj_set_style_line_width(g_gaugeFlowNeedle, 3, LV_PART_MAIN);
    lv_obj_set_style_line_rounded(g_gaugeFlowNeedle, true, LV_PART_MAIN);
    setGaugeNeedle(g_gaugeFlowNeedle, g_gaugeFlowNeedlePts, 67, 75, 38, 0.0f);

    g_gaugeFlowSetpointDot = lv_obj_create(flowWrap);
    lv_obj_set_size(g_gaugeFlowSetpointDot, 6, 6);
    lv_obj_set_style_radius(g_gaugeFlowSetpointDot, LV_RADIUS_CIRCLE, LV_PART_MAIN);
    lv_obj_set_style_bg_color(g_gaugeFlowSetpointDot, lv_color_hex(COLOR_ACCENT_HEX), LV_PART_MAIN);
    lv_obj_set_style_border_width(g_gaugeFlowSetpointDot, 0, LV_PART_MAIN);
    lv_obj_add_flag(g_gaugeFlowSetpointDot, LV_OBJ_FLAG_HIDDEN);

    lv_obj_t *flowHub = lv_obj_create(flowWrap);
    lv_obj_set_size(flowHub, 10, 10);
    lv_obj_set_style_radius(flowHub, LV_RADIUS_CIRCLE, LV_PART_MAIN);
    lv_obj_set_style_bg_color(flowHub, lv_color_hex(COLOR_GOOD_HEX), LV_PART_MAIN);
    lv_obj_set_style_border_width(flowHub, 0, LV_PART_MAIN);
    lv_obj_align(flowHub, LV_ALIGN_TOP_LEFT, 62, 70);

    g_gaugeFlowValueLabel = lv_label_create(flowWrap);
    lv_label_set_text(g_gaugeFlowValueLabel, "0 L/h");
    lv_obj_set_style_text_color(g_gaugeFlowValueLabel, lv_color_hex(COLOR_TEXT_PRIMARY_HEX), LV_PART_MAIN);
    lv_obj_align(g_gaugeFlowValueLabel, LV_ALIGN_TOP_MID, 0, 90);

    g_gaugeVoltageLabel = lv_label_create(gaugesCard);
    lv_label_set_text(g_gaugeVoltageLabel, "Voltage: 0.00V");
    lv_obj_set_style_text_color(g_gaugeVoltageLabel, lv_color_hex(COLOR_TEXT_MUTED_HEX), LV_PART_MAIN);
    lv_obj_align(g_gaugeVoltageLabel, LV_ALIGN_BOTTOM_LEFT, 8, -59);

    g_gaugeCurrentLabel = lv_label_create(gaugesCard);
    lv_label_set_text(g_gaugeCurrentLabel, "Current: 0.00A");
    lv_obj_set_style_text_color(g_gaugeCurrentLabel, lv_color_hex(COLOR_TEXT_MUTED_HEX), LV_PART_MAIN);
    lv_obj_align(g_gaugeCurrentLabel, LV_ALIGN_BOTTOM_RIGHT, -8, -59);

    g_gaugeStatusBar = lv_obj_create(gaugesCard);
    lv_obj_set_size(g_gaugeStatusBar, 272, 30);
    lv_obj_align(g_gaugeStatusBar, LV_ALIGN_BOTTOM_MID, 0, -22);
    lv_obj_set_style_bg_color(g_gaugeStatusBar, lv_color_hex(COLOR_SURFACE_ALT_HEX), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(g_gaugeStatusBar, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(g_gaugeStatusBar, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(g_gaugeStatusBar, 10, LV_PART_MAIN);
    lv_obj_clear_flag(g_gaugeStatusBar, LV_OBJ_FLAG_SCROLLABLE);

    g_gaugeStatusLabel = lv_label_create(g_gaugeStatusBar);
    lv_label_set_text(g_gaugeStatusLabel, "Stopped");
    lv_obj_set_style_text_color(g_gaugeStatusLabel, lv_color_hex(COLOR_TEXT_PRIMARY_HEX), LV_PART_MAIN);
    lv_obj_center(g_gaugeStatusLabel);

    lv_obj_t *mainCard = createCard(tabMain);

    g_statusLabel = lv_label_create(mainCard);
    lv_label_set_text(g_statusLabel, "Status: BOOT");
    lv_obj_set_style_text_color(g_statusLabel, lv_color_hex(COLOR_TEXT_MUTED_HEX), LV_PART_MAIN);
    lv_obj_align(g_statusLabel, LV_ALIGN_TOP_LEFT, 0, 2);

    g_wifiLabel = lv_label_create(mainCard);
    lv_label_set_text(g_wifiLabel, "RPM: --");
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
    lv_label_set_text(g_feedQuickButtonLabel, "FEED ON");
    lv_obj_center(g_feedQuickButtonLabel);

    g_scheduleQuickButton = lv_btn_create(mainCard);
    lv_obj_set_size(g_scheduleQuickButton, 108, 34);
    lv_obj_align(g_scheduleQuickButton, LV_ALIGN_CENTER, -62, 36);
    lv_obj_add_event_cb(g_scheduleQuickButton, onScheduleQuickToggle, LV_EVENT_CLICKED, nullptr);
    g_scheduleQuickButtonLabel = lv_label_create(g_scheduleQuickButton);
    lv_label_set_text(g_scheduleQuickButtonLabel, "SCHED ON");
    lv_obj_center(g_scheduleQuickButtonLabel);

    g_flowLockButton = lv_btn_create(mainCard);
    lv_obj_set_size(g_flowLockButton, 108, 34);
    lv_obj_align(g_flowLockButton, LV_ALIGN_CENTER, 62, 36);
    lv_obj_add_event_cb(g_flowLockButton, onFlowLockToggle, LV_EVENT_CLICKED, nullptr);
    g_flowLockButtonLabel = lv_label_create(g_flowLockButton);
    lv_label_set_text(g_flowLockButtonLabel, "FLOW HOLD");
    lv_obj_set_width(g_flowLockButtonLabel, 92);
    lv_label_set_long_mode(g_flowLockButtonLabel, LV_LABEL_LONG_CLIP);
    lv_obj_set_style_text_align(g_flowLockButtonLabel, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
    lv_obj_set_style_text_font(g_flowLockButtonLabel, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_center(g_flowLockButtonLabel);

    g_mainFeedCountdownLabel = lv_label_create(mainCard);
    lv_label_set_text(g_mainFeedCountdownLabel, "");
    lv_obj_set_style_text_color(g_mainFeedCountdownLabel, lv_color_hex(COLOR_TEXT_MUTED_HEX), LV_PART_MAIN);
    lv_obj_align(g_mainFeedCountdownLabel, LV_ALIGN_BOTTOM_MID, 0, -10);

    lv_obj_t *statusCard = createCard(tabStatus);
    lv_obj_clear_flag(statusCard, LV_OBJ_FLAG_SCROLLABLE);

    g_dryRunRetryLabel = lv_label_create(statusCard);
    lv_label_set_text(g_dryRunRetryLabel, "Dry retries: 0/3");
    lv_obj_set_style_text_color(g_dryRunRetryLabel, lv_color_hex(COLOR_TEXT_PRIMARY_HEX), LV_PART_MAIN);
    lv_obj_align(g_dryRunRetryLabel, LV_ALIGN_TOP_LEFT, 0, 10);

    g_dryRunRetryCountSlider = lv_slider_create(statusCard);
    lv_obj_set_width(g_dryRunRetryCountSlider, 262);
    lv_obj_align(g_dryRunRetryCountSlider, LV_ALIGN_TOP_LEFT, 0, 28);
    lv_slider_set_range(g_dryRunRetryCountSlider, DRYRUN_RETRY_MIN_COUNT, DRYRUN_RETRY_MAX_COUNT);
    lv_slider_set_value(g_dryRunRetryCountSlider, g_dryRunMaxRetries, LV_ANIM_OFF);
    lv_obj_add_event_cb(g_dryRunRetryCountSlider, onDryRunRetryCountChanged, LV_EVENT_VALUE_CHANGED, nullptr);

    g_dryRunRetryDelayLabel = lv_label_create(statusCard);
    lv_label_set_text(g_dryRunRetryDelayLabel, "Retry delay: 05:00");
    lv_obj_set_style_text_color(g_dryRunRetryDelayLabel, lv_color_hex(COLOR_TEXT_MUTED_HEX), LV_PART_MAIN);
    lv_obj_align(g_dryRunRetryDelayLabel, LV_ALIGN_TOP_LEFT, 0, 50);

    g_dryRunRetryDelaySlider = lv_slider_create(statusCard);
    lv_obj_set_width(g_dryRunRetryDelaySlider, 262);
    lv_obj_align(g_dryRunRetryDelaySlider, LV_ALIGN_TOP_LEFT, 0, 68);
    lv_slider_set_range(g_dryRunRetryDelaySlider, DRYRUN_RETRY_MIN_MINUTES, DRYRUN_RETRY_MAX_MINUTES);
    lv_slider_set_value(g_dryRunRetryDelaySlider, g_dryRunRetryDelayMin, LV_ANIM_OFF);
    lv_obj_add_event_cb(g_dryRunRetryDelaySlider, onDryRunRetryDelayChanged, LV_EVENT_VALUE_CHANGED, nullptr);

    g_dryRunCalButton = lv_btn_create(statusCard);
    lv_obj_set_size(g_dryRunCalButton, 120, 30);
    lv_obj_align(g_dryRunCalButton, LV_ALIGN_BOTTOM_LEFT, 0, 0);
    lv_obj_add_event_cb(g_dryRunCalButton, onDryRunCalibrateButton, LV_EVENT_CLICKED, nullptr);
    g_dryRunCalButtonLabel = lv_label_create(g_dryRunCalButton);
    lv_label_set_text(g_dryRunCalButtonLabel, "Calibrate");
    lv_obj_center(g_dryRunCalButtonLabel);

    g_dryRunClearButton = lv_btn_create(statusCard);
    lv_obj_set_size(g_dryRunClearButton, 108, 30);
    lv_obj_align(g_dryRunClearButton, LV_ALIGN_BOTTOM_RIGHT, 0, 0);
    lv_obj_add_event_cb(g_dryRunClearButton, onDryRunClearButton, LV_EVENT_CLICKED, nullptr);
    g_dryRunClearButtonLabel = lv_label_create(g_dryRunClearButton);
    lv_label_set_text(g_dryRunClearButtonLabel, "Clear Cal");
    lv_obj_center(g_dryRunClearButtonLabel);

    g_dryRunCalStatusLabel = lv_label_create(statusCard);
    lv_label_set_text(g_dryRunCalStatusLabel, "Cal: idle");
    lv_obj_set_style_text_color(g_dryRunCalStatusLabel, lv_color_hex(COLOR_TEXT_MUTED_HEX), LV_PART_MAIN);
    lv_obj_align(g_dryRunCalStatusLabel, LV_ALIGN_TOP_LEFT, 0, 128);

    g_dryRunThresholdLabel = lv_label_create(statusCard);
    lv_label_set_text(g_dryRunThresholdLabel, "Dry detect: 60%");
    lv_obj_set_style_text_color(g_dryRunThresholdLabel, lv_color_hex(COLOR_TEXT_PRIMARY_HEX), LV_PART_MAIN);
    lv_obj_align(g_dryRunThresholdLabel, LV_ALIGN_TOP_LEFT, 0, 90);

    g_dryRunThresholdSlider = lv_slider_create(statusCard);
    lv_obj_set_width(g_dryRunThresholdSlider, 262);
    lv_obj_align(g_dryRunThresholdSlider, LV_ALIGN_TOP_LEFT, 0, 108);
    lv_slider_set_range(g_dryRunThresholdSlider, DRYRUN_TRIGGER_MIN_PCT, DRYRUN_TRIGGER_MAX_PCT);
    lv_slider_set_value(g_dryRunThresholdSlider, g_dryRunTriggerPct, LV_ANIM_OFF);
    lv_obj_add_event_cb(g_dryRunThresholdSlider, onDryRunThresholdChanged, LV_EVENT_VALUE_CHANGED, nullptr);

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

    g_dryRunPromptOverlay = lv_obj_create(screen);
    lv_obj_remove_style_all(g_dryRunPromptOverlay);
    lv_obj_set_size(g_dryRunPromptOverlay, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_bg_color(g_dryRunPromptOverlay, lv_color_hex(0x000000), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(g_dryRunPromptOverlay, LV_OPA_40, LV_PART_MAIN);
    lv_obj_add_flag(g_dryRunPromptOverlay, LV_OBJ_FLAG_HIDDEN);

    lv_obj_t *dryPromptCard = lv_obj_create(g_dryRunPromptOverlay);
    lv_obj_set_size(dryPromptCard, 244, 138);
    lv_obj_center(dryPromptCard);
    lv_obj_set_style_bg_color(dryPromptCard, lv_color_hex(COLOR_SURFACE_HEX), LV_PART_MAIN);
    lv_obj_set_style_radius(dryPromptCard, 12, LV_PART_MAIN);
    lv_obj_set_style_border_width(dryPromptCard, 0, LV_PART_MAIN);

    lv_obj_t *dryPromptText = lv_label_create(dryPromptCard);
    lv_label_set_text(dryPromptText, "Wet test complete.\nSwitch to dry and continue?");
    lv_obj_set_style_text_color(dryPromptText, lv_color_hex(COLOR_TEXT_PRIMARY_HEX), LV_PART_MAIN);
    lv_obj_set_style_text_align(dryPromptText, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
    lv_obj_align(dryPromptText, LV_ALIGN_TOP_MID, 0, 14);

    lv_obj_t *startDryBtn = lv_btn_create(dryPromptCard);
    lv_obj_set_size(startDryBtn, 96, 34);
    lv_obj_align(startDryBtn, LV_ALIGN_BOTTOM_LEFT, 14, -10);
    lv_obj_add_event_cb(startDryBtn, onDryRunPromptStart, LV_EVENT_CLICKED, nullptr);
    lv_obj_t *startDryLbl = lv_label_create(startDryBtn);
    lv_label_set_text(startDryLbl, "Start Dry");
    lv_obj_center(startDryLbl);

    lv_obj_t *laterBtn = lv_btn_create(dryPromptCard);
    lv_obj_set_size(laterBtn, 96, 34);
    lv_obj_align(laterBtn, LV_ALIGN_BOTTOM_RIGHT, -14, -10);
    lv_obj_add_event_cb(laterBtn, onDryRunPromptLater, LV_EVENT_CLICKED, nullptr);
    lv_obj_t *laterLbl = lv_label_create(laterBtn);
    lv_label_set_text(laterLbl, "Later");
    lv_obj_center(laterLbl);

    g_screenSaverOverlay = lv_obj_create(screen);
    lv_obj_remove_style_all(g_screenSaverOverlay);
    lv_obj_set_size(g_screenSaverOverlay, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_bg_color(g_screenSaverOverlay, lv_color_hex(0x000000), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(g_screenSaverOverlay, LV_OPA_90, LV_PART_MAIN);
    lv_obj_set_scrollbar_mode(g_screenSaverOverlay, LV_SCROLLBAR_MODE_OFF);
    lv_obj_clear_flag(g_screenSaverOverlay, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(g_screenSaverOverlay, LV_OBJ_FLAG_HIDDEN);

    g_screenSaverFlowLabel = lv_label_create(g_screenSaverOverlay);
    lv_label_set_text(g_screenSaverFlowLabel, "Flow 0 L/h");
    lv_obj_set_style_text_color(g_screenSaverFlowLabel, lv_color_hex(SCREEN_SAVER_COLORS[0]), LV_PART_MAIN);
    lv_obj_set_style_text_font(g_screenSaverFlowLabel, &lv_font_montserrat_32, LV_PART_MAIN);
    lv_obj_set_pos(g_screenSaverFlowLabel, g_screenSaverX, g_screenSaverY);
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

static void setScreensaverActive(bool active) {
    if (!UI_BRINGUP_ENABLED || g_screenSaverOverlay == nullptr || g_screenSaverFlowLabel == nullptr) {
        g_screenSaverActive = false;
        return;
    }

    g_screenSaverActive = active;
    if (active) {
        g_screenSaverLastStepMs = millis();
        g_screenSaverX = 28;
        g_screenSaverY = 84;
        g_screenSaverVelX = 2;
        g_screenSaverVelY = 2;
        g_screenSaverColorIndex = 0;
        lv_obj_set_style_text_color(g_screenSaverFlowLabel, lv_color_hex(SCREEN_SAVER_COLORS[g_screenSaverColorIndex]), LV_PART_MAIN);
        lv_obj_clear_flag(g_screenSaverOverlay, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(g_screenSaverOverlay, LV_OBJ_FLAG_HIDDEN);
    }
}

static void serviceScreensaver(uint32_t nowMs) {
    if (!UI_BRINGUP_ENABLED || g_screenSaverOverlay == nullptr || g_screenSaverFlowLabel == nullptr) {
        return;
    }

    if (!g_screenSaverActive) {
        if (g_lastUserActivityMs == 0U) {
            g_lastUserActivityMs = nowMs;
            return;
        }
        if ((nowMs - g_lastUserActivityMs) >= SCREEN_SAVER_IDLE_MS) {
            setScreensaverActive(true);
        }
        return;
    }

    if ((nowMs - g_screenSaverLastStepMs) < SCREEN_SAVER_STEP_MS) {
        return;
    }
    g_screenSaverLastStepMs = nowMs;

    char text[32];
    const float flowLph = g_flowRateLpm * 60.0f;
    snprintf(text, sizeof(text), "Flow %.0f L/h", static_cast<double>(flowLph));
    lv_label_set_text(g_screenSaverFlowLabel, text);
    lv_obj_update_layout(g_screenSaverFlowLabel);

    int16_t labelW = static_cast<int16_t>(lv_obj_get_width(g_screenSaverFlowLabel));
    int16_t labelH = static_cast<int16_t>(lv_obj_get_height(g_screenSaverFlowLabel));
    if (labelW < 10) {
        labelW = 80;
    }
    if (labelH < 10) {
        labelH = 24;
    }

    const int16_t minX = 6;
    const int16_t minY = 44;
    const int16_t maxX = static_cast<int16_t>(320 - labelW - 6);
    const int16_t maxY = static_cast<int16_t>(240 - labelH - 6);

    g_screenSaverX = static_cast<int16_t>(g_screenSaverX + g_screenSaverVelX);
    g_screenSaverY = static_cast<int16_t>(g_screenSaverY + g_screenSaverVelY);

    bool bounced = false;
    if (g_screenSaverX <= minX) {
        g_screenSaverX = minX;
        g_screenSaverVelX = static_cast<int8_t>(abs(g_screenSaverVelX));
        bounced = true;
    } else if (g_screenSaverX >= maxX) {
        g_screenSaverX = maxX;
        g_screenSaverVelX = static_cast<int8_t>(-abs(g_screenSaverVelX));
        bounced = true;
    }

    if (g_screenSaverY <= minY) {
        g_screenSaverY = minY;
        g_screenSaverVelY = static_cast<int8_t>(abs(g_screenSaverVelY));
        bounced = true;
    } else if (g_screenSaverY >= maxY) {
        g_screenSaverY = maxY;
        g_screenSaverVelY = static_cast<int8_t>(-abs(g_screenSaverVelY));
        bounced = true;
    }

    lv_obj_set_pos(g_screenSaverFlowLabel, g_screenSaverX, g_screenSaverY);

    if (bounced) {
        g_screenSaverColorIndex = static_cast<uint8_t>((g_screenSaverColorIndex + 1U) % (sizeof(SCREEN_SAVER_COLORS) / sizeof(SCREEN_SAVER_COLORS[0])));
        lv_obj_set_style_text_color(g_screenSaverFlowLabel, lv_color_hex(SCREEN_SAVER_COLORS[g_screenSaverColorIndex]), LV_PART_MAIN);
    }
}

static uint8_t computeCommandPercent(uint32_t nowMs) {
    (void)nowMs;
    if (!g_powerOn || g_feedActive) {
        return 0;
    }

    if (g_fixedFlowEnabled) {
        const float flowLph = g_flowRateLpm * 60.0f;
        if (g_fixedFlowTargetLph == 0U) {
            g_fixedFlowTargetLph = static_cast<uint16_t>(constrain(flowLph, 0.0f, FLOW_GAUGE_MAX_LPH));
        }

        const float errorLph = static_cast<float>(g_fixedFlowTargetLph) - flowLph;
        const float deltaDuty = constrain(errorLph * 0.004f, -1.5f, 1.5f);
        g_flowLockDutyCommand = constrain(
            g_flowLockDutyCommand + deltaDuty,
            30.0f,
            static_cast<float>(g_config.limits.maxDutyPercent)
        );
        g_speedPercent = static_cast<uint8_t>(constrain(static_cast<int32_t>(lroundf(g_flowLockDutyCommand)), 30, static_cast<int32_t>(g_config.limits.maxDutyPercent)));
    }

    return g_speedPercent;
}

static void updateUi() {
    if (!g_statusLabel || !g_powerButtonLabel) {
        return;
    }

    char line[72];
    if (g_dryRunTripLatched) {
        if (g_dryRunRetryAtMs != 0U && g_dryRunRetryCount < g_dryRunMaxRetries) {
            const uint32_t nowMs = millis();
            const uint32_t remainingMs = (static_cast<int32_t>(g_dryRunRetryAtMs - nowMs) > 0) ? (g_dryRunRetryAtMs - nowMs) : 0;
            const uint32_t remSec = remainingMs / 1000U;
            snprintf(
                line,
                sizeof(line),
                "Status: DRY %02lu:%02lu",
                static_cast<unsigned long>(remSec / 60U),
                static_cast<unsigned long>(remSec % 60U)
            );
        } else {
            snprintf(line, sizeof(line), "Status: DRY");
        }
        lv_obj_set_style_text_color(g_statusLabel, lv_color_hex(COLOR_ALERT_HEX), LV_PART_MAIN);
    } else if (g_feedActive) {
        const uint32_t nowMs = millis();
        const uint32_t remainingMs = (g_feedEndMs > nowMs) ? (g_feedEndMs - nowMs) : 0;
        const uint32_t remSec = remainingMs / 1000U;
        snprintf(
            line,
            sizeof(line),
            "Status: FEED %02lu:%02lu",
            static_cast<unsigned long>(remSec / 60U),
            static_cast<unsigned long>(remSec % 60U)
        );
        lv_obj_set_style_text_color(g_statusLabel, lv_color_hex(COLOR_ALERT_HEX), LV_PART_MAIN);
    } else if (!g_powerOn) {
        snprintf(line, sizeof(line), "Status: OFF");
        lv_obj_set_style_text_color(g_statusLabel, lv_color_hex(COLOR_TEXT_MUTED_HEX), LV_PART_MAIN);
    } else {
        snprintf(line, sizeof(line), "Status: ON");
        lv_obj_set_style_text_color(g_statusLabel, lv_color_hex(COLOR_GOOD_HEX), LV_PART_MAIN);
    }
    lv_label_set_text(g_statusLabel, line);

    if (g_wifiLabel != nullptr) {
        snprintf(line, sizeof(line), "RPM: %u", static_cast<unsigned>(g_tachRpmFiltered + 0.5f));
        lv_label_set_text(g_wifiLabel, line);
    }

    if (g_gaugeRpmValueLabel != nullptr) {
        snprintf(line, sizeof(line), "%u rpm", static_cast<unsigned>(g_tachRpmFiltered + 0.5f));
        lv_label_set_text(g_gaugeRpmValueLabel, line);
    }
    if (g_gaugeFlowValueLabel != nullptr) {
        const float flowLph = g_flowRateLpm * 60.0f;
        snprintf(line, sizeof(line), "%.0f L/h", static_cast<double>(flowLph));
        lv_label_set_text(g_gaugeFlowValueLabel, line);
    }
    if (g_gaugeRpmArc != nullptr) {
        const int32_t rpmValue = static_cast<int32_t>(constrain(g_tachRpmFiltered, 0.0f, static_cast<float>(g_config.limits.maxRpm)) + 0.5f);
        lv_arc_set_value(g_gaugeRpmArc, rpmValue);
        const float rpmNormalized = static_cast<float>(rpmValue) / static_cast<float>(g_config.limits.maxRpm);
        setGaugeNeedle(g_gaugeRpmNeedle, g_gaugeRpmNeedlePts, 67, 75, 38, rpmNormalized);

        lv_color_t rpmColor = lv_color_hex(COLOR_ACCENT_HEX);
        if (g_fixedFlowEnabled && g_lastCmd.targetRpm > 0U) {
            const float rpmTarget = static_cast<float>(g_lastCmd.targetRpm);
            const float rpmTol = rpmTarget * FLOW_LOCK_BAND_RATIO;
            const float rpmLow = rpmTarget - rpmTol;
            const float rpmHigh = rpmTarget + rpmTol;
            rpmColor = (g_tachRpmFiltered >= rpmLow && g_tachRpmFiltered <= rpmHigh)
                ? lv_color_hex(COLOR_GOOD_HEX)
                : lv_color_hex(COLOR_ALERT_HEX);
        }
        lv_obj_set_style_arc_color(g_gaugeRpmArc, rpmColor, LV_PART_INDICATOR);
    }
    if (g_gaugeFlowArc != nullptr) {
        const float flowLph = g_flowRateLpm * 60.0f;
        const int32_t flowBarValue = static_cast<int32_t>(constrain(flowLph, 0.0f, FLOW_GAUGE_MAX_LPH));
        lv_arc_set_value(g_gaugeFlowArc, flowBarValue);
        const float flowNormalized = static_cast<float>(flowBarValue) / FLOW_GAUGE_MAX_LPH;
        setGaugeNeedle(g_gaugeFlowNeedle, g_gaugeFlowNeedlePts, 67, 75, 38, flowNormalized);

        if (g_gaugeFlowSetpointDot != nullptr) {
            if (g_fixedFlowEnabled && g_fixedFlowTargetLph > 0U) {
                lv_obj_clear_flag(g_gaugeFlowSetpointDot, LV_OBJ_FLAG_HIDDEN);
                const float spNorm = constrain(static_cast<float>(g_fixedFlowTargetLph) / FLOW_GAUGE_MAX_LPH, 0.0f, 1.0f);
                setGaugeDot(g_gaugeFlowSetpointDot, 67, 75, 44, spNorm);
            } else {
                lv_obj_add_flag(g_gaugeFlowSetpointDot, LV_OBJ_FLAG_HIDDEN);
            }
        }
    }
    if (g_gaugeVoltageLabel != nullptr) {
        snprintf(line, sizeof(line), "Voltage: %.2fV", static_cast<double>(g_telemetry.voltageV));
        lv_label_set_text(g_gaugeVoltageLabel, line);
    }
    if (g_gaugeCurrentLabel != nullptr) {
        snprintf(line, sizeof(line), "Current: %.2fA", static_cast<double>(g_telemetry.currentA));
        lv_label_set_text(g_gaugeCurrentLabel, line);
    }
    if (g_gaugeStatusLabel != nullptr && g_gaugeStatusBar != nullptr) {
        if (g_feedActive) {
            const uint32_t nowMs = millis();
            const uint32_t remainingMs = (g_feedEndMs > nowMs) ? (g_feedEndMs - nowMs) : 0;
            const uint32_t remSec = remainingMs / 1000;
            snprintf(line, sizeof(line), "Feed %02lu:%02lu", static_cast<unsigned long>(remSec / 60), static_cast<unsigned long>(remSec % 60));
            lv_label_set_text(g_gaugeStatusLabel, line);
            lv_obj_set_style_bg_color(g_gaugeStatusBar, lv_color_hex(COLOR_ALERT_HEX), LV_PART_MAIN);
        } else if (g_outputEnabled && g_powerOn) {
            lv_label_set_text(g_gaugeStatusLabel, "Running");
            lv_obj_set_style_bg_color(g_gaugeStatusBar, lv_color_hex(COLOR_GOOD_HEX), LV_PART_MAIN);
        } else {
            lv_label_set_text(g_gaugeStatusLabel, "Stopped");
            lv_obj_set_style_bg_color(g_gaugeStatusBar, lv_color_hex(COLOR_SURFACE_ALT_HEX), LV_PART_MAIN);
        }
    }

    if (g_dryRunRetryLabel != nullptr) {
        snprintf(
            line,
            sizeof(line),
            "Dry retries: %u/%u",
            static_cast<unsigned>(g_dryRunRetryCount),
            static_cast<unsigned>(g_dryRunMaxRetries)
        );
        lv_label_set_text(g_dryRunRetryLabel, line);
    }

    if (g_dryRunRetryDelayLabel != nullptr) {
        if (g_dryRunTripLatched && g_dryRunRetryAtMs != 0U && g_dryRunRetryCount < g_dryRunMaxRetries) {
            const uint32_t nowMs = millis();
            const uint32_t remainingMs = (static_cast<int32_t>(g_dryRunRetryAtMs - nowMs) > 0) ? (g_dryRunRetryAtMs - nowMs) : 0;
            const uint32_t remSec = remainingMs / 1000U;
            snprintf(
                line,
                sizeof(line),
                "Retry in: %02lu:%02lu",
                static_cast<unsigned long>(remSec / 60U),
                static_cast<unsigned long>(remSec % 60U)
            );
        } else {
            snprintf(line, sizeof(line), "Retry delay: %02u:00", static_cast<unsigned>(g_dryRunRetryDelayMin));
        }
        lv_label_set_text(g_dryRunRetryDelayLabel, line);
    }

    if (g_dryRunThresholdLabel != nullptr) {
        snprintf(line, sizeof(line), "Dry detect: %u%%", static_cast<unsigned>(g_dryRunTriggerPct));
        lv_label_set_text(g_dryRunThresholdLabel, line);
    }
    if (g_dryRunRetryCountSlider != nullptr && lv_slider_get_value(g_dryRunRetryCountSlider) != g_dryRunMaxRetries) {
        lv_slider_set_value(g_dryRunRetryCountSlider, g_dryRunMaxRetries, LV_ANIM_OFF);
    }
    if (g_dryRunRetryDelaySlider != nullptr && lv_slider_get_value(g_dryRunRetryDelaySlider) != g_dryRunRetryDelayMin) {
        lv_slider_set_value(g_dryRunRetryDelaySlider, g_dryRunRetryDelayMin, LV_ANIM_OFF);
    }
    if (g_dryRunThresholdSlider != nullptr && lv_slider_get_value(g_dryRunThresholdSlider) != g_dryRunTriggerPct) {
        lv_slider_set_value(g_dryRunThresholdSlider, g_dryRunTriggerPct, LV_ANIM_OFF);
    }

    if (g_dryRunCalButtonLabel != nullptr && g_dryRunCalButton != nullptr) {
        const char *buttonText = "Calibrate";
        uint32_t buttonColor = COLOR_ACCENT_HEX;
        if (g_dryRunCalibrationActive) {
            buttonText = "Abort Test";
            buttonColor = COLOR_ALERT_HEX;
        } else if (g_dryRunCalPhase == DryRunCalibrationPhase::WaitingDryCapture) {
            buttonText = "Run Dry Test";
            buttonColor = COLOR_GOOD_HEX;
        } else if (g_dryRunCalPhase == DryRunCalibrationPhase::Complete) {
            buttonText = "Calibrate";
            buttonColor = COLOR_SURFACE_ALT_HEX;
        }
        lv_label_set_text(g_dryRunCalButtonLabel, buttonText);
        lv_obj_set_style_bg_color(g_dryRunCalButton, lv_color_hex(buttonColor), LV_PART_MAIN);
    }

    if (g_dryRunClearButton != nullptr) {
        const bool hasCalibration = g_dryRunWetCaptured || g_dryRunDryCaptured || (g_dryRunCalPhase != DryRunCalibrationPhase::Idle);
        const uint32_t clearColor = hasCalibration ? COLOR_SURFACE_ALT_HEX : COLOR_BG_GRAD_HEX;
        lv_obj_set_style_bg_color(g_dryRunClearButton, lv_color_hex(clearColor), LV_PART_MAIN);
    }

    if (g_dryRunCalStatusLabel != nullptr) {
        const float drySeverityPct = computeDryRunSeverityPct(g_speedPercent, g_telemetry.currentA);
        if (g_dryRunCalibrationActive) {
            const char *phase = (g_dryRunCalPhase == DryRunCalibrationPhase::DryCapture) ? "dry" : "wet";
            snprintf(line, sizeof(line), "Cal: %s step %u/%u", phase, static_cast<unsigned>(g_dryRunStepIndex + 1), static_cast<unsigned>(sizeof(DRYRUN_DUTY_STEPS)));
            lv_obj_set_style_text_color(g_dryRunCalStatusLabel, lv_color_hex(COLOR_GOOD_HEX), LV_PART_MAIN);
        } else if (g_dryRunCalPhase == DryRunCalibrationPhase::WaitingDryCapture) {
            snprintf(line, sizeof(line), "Cal: wet saved, start dry");
            lv_obj_set_style_text_color(g_dryRunCalStatusLabel, lv_color_hex(COLOR_ACCENT_HEX), LV_PART_MAIN);
        } else if (g_dryRunWetCaptured && g_dryRunDryCaptured) {
            snprintf(line, sizeof(line), "Cal: ready dry=%.0f%%", static_cast<double>(drySeverityPct));
            lv_obj_set_style_text_color(g_dryRunCalStatusLabel, lv_color_hex(COLOR_TEXT_PRIMARY_HEX), LV_PART_MAIN);
        } else {
            snprintf(line, sizeof(line), "Cal: idle");
            lv_obj_set_style_text_color(g_dryRunCalStatusLabel, lv_color_hex(COLOR_TEXT_MUTED_HEX), LV_PART_MAIN);
        }
        lv_label_set_text(g_dryRunCalStatusLabel, line);
    }

    lv_label_set_text(g_powerButtonLabel, g_powerOn ? "POWER ON" : "POWER OFF");
    lv_obj_set_style_bg_color(g_powerButton, lv_color_hex(g_powerOn ? COLOR_GOOD_HEX : COLOR_ALERT_HEX), LV_PART_MAIN);

    if (g_speedLabel != nullptr) {
        snprintf(line, sizeof(line), "Speed %u%%", static_cast<unsigned>(g_speedPercent));
        lv_label_set_text(g_speedLabel, line);
    }
    if (g_speedSlider != nullptr && lv_slider_get_value(g_speedSlider) != g_speedPercent) {
        lv_slider_set_value(g_speedSlider, g_speedPercent, LV_ANIM_OFF);
    }
    if (g_flowLockButtonLabel != nullptr) {
        lv_label_set_text(g_flowLockButtonLabel, "FLOW HOLD");
    }
    if (g_flowLockButton != nullptr) {
        lv_obj_set_style_bg_color(g_flowLockButton, lv_color_hex(g_fixedFlowEnabled ? COLOR_GOOD_HEX : COLOR_ALERT_HEX), LV_PART_MAIN);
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
        lv_obj_set_style_bg_color(g_feedQuickButton, lv_color_hex(g_feedActive ? COLOR_GOOD_HEX : COLOR_ALERT_HEX), LV_PART_MAIN);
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
        lv_obj_set_style_bg_color(g_scheduleQuickButton, lv_color_hex(g_scheduleEnabled ? COLOR_GOOD_HEX : COLOR_ALERT_HEX), LV_PART_MAIN);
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

    // Placeholder values are overridden when INA226 readings are available.
    g_telemetry.currentA = g_outputEnabled ? 1.2f : 0.0f;
    g_telemetry.voltageV = 24.1f;
    g_telemetry.tempC = 35.0f;
    updateIna226Telemetry();

    bool flowLockDryRunActive = false;
    if (g_fixedFlowEnabled && g_powerOn && !g_feedActive && g_fixedFlowTargetLph > 0U) {
        const float currentFlowLph = g_flowRateLpm * 60.0f;
        const float targetFlowLph = static_cast<float>(g_fixedFlowTargetLph);
        const float toleranceLph = max(targetFlowLph * FLOW_LOCK_BAND_RATIO, 40.0f);
        const float flowErrorAbsLph = fabsf(currentFlowLph - targetFlowLph);

        if (flowErrorAbsLph > toleranceLph) {
            if (g_flowLockOutOfBandSinceMs == 0U) {
                g_flowLockOutOfBandSinceMs = g_telemetry.tsMs;
            } else if ((g_telemetry.tsMs - g_flowLockOutOfBandSinceMs) >= FLOW_LOCK_ALARM_DELAY_MS) {
                flowLockDryRunActive = true;
            }
        } else {
            g_flowLockOutOfBandSinceMs = 0;
        }
    } else {
        g_flowLockOutOfBandSinceMs = 0;
    }

    bool currentDryRunActive = false;
    const bool canDetectDryRunCurrent =
        g_powerOn &&
        !g_feedActive &&
        !g_dryRunCalibrationActive &&
        g_dryRunWetCaptured &&
        g_dryRunDryCaptured;

    if (canDetectDryRunCurrent) {
        const float drySeverityPct = computeDryRunSeverityPct(g_speedPercent, g_telemetry.currentA);
        if (drySeverityPct >= static_cast<float>(g_dryRunTriggerPct)) {
            if (g_dryRunBelowSinceMs == 0U) {
                g_dryRunBelowSinceMs = g_telemetry.tsMs;
            } else if ((g_telemetry.tsMs - g_dryRunBelowSinceMs) >= DRYRUN_SHUTOFF_DELAY_MS) {
                const bool newlyLatched = !g_dryRunTripLatched;
                g_dryRunTripLatched = true;
                currentDryRunActive = true;
                g_powerOn = false;
                g_outputEnabled = false;
                g_feedActive = false;
                if (newlyLatched) {
                    if (g_dryRunRetryCount < g_dryRunMaxRetries) {
                        g_dryRunRetryAtMs = g_telemetry.tsMs + (static_cast<uint32_t>(g_dryRunRetryDelayMin) * 60000UL);
                    } else {
                        g_dryRunRetryAtMs = 0;
                    }
                }
            }
        } else {
            g_dryRunBelowSinceMs = 0;
        }
    } else {
        g_dryRunBelowSinceMs = 0;
    }

    if (g_dryRunTripLatched) {
        currentDryRunActive = true;
    }

    bool curveOverCurrentActive = false;
    g_wetCurveOverCurrentThresholdA = 0.0f;
    const bool canDetectCurveOverCurrent =
        g_powerOn &&
        !g_feedActive &&
        !g_dryRunCalibrationActive &&
        g_dryRunWetCaptured;

    if (canDetectCurveOverCurrent) {
        const float wetCurrentA = interpolateProfileValue(g_speedPercent, g_dryRunWetCurrentA, sizeof(DRYRUN_DUTY_STEPS));
        if (wetCurrentA > 0.05f) {
            const float thresholdA = wetCurrentA * (1.0f + (static_cast<float>(WET_CURVE_OVERCURRENT_PCT) / 100.0f));
            g_wetCurveOverCurrentThresholdA = thresholdA;
            if (g_telemetry.currentA >= thresholdA) {
                if (g_wetCurveOverCurrentSinceMs == 0U) {
                    g_wetCurveOverCurrentSinceMs = g_telemetry.tsMs;
                } else if ((g_telemetry.tsMs - g_wetCurveOverCurrentSinceMs) >= WET_CURVE_OVERCURRENT_DELAY_MS) {
                    curveOverCurrentActive = true;
                }
            } else {
                g_wetCurveOverCurrentSinceMs = 0;
            }
        } else {
            g_wetCurveOverCurrentSinceMs = 0;
        }
    } else {
        g_wetCurveOverCurrentSinceMs = 0;
    }
    g_wetCurveOverCurrentActive = curveOverCurrentActive;

    if (flowLockDryRunActive || currentDryRunActive) {
        g_telemetry.faultMask |= static_cast<uint16_t>(FaultBits::DryRun);
    } else {
        g_telemetry.faultMask &= ~static_cast<uint16_t>(FaultBits::DryRun);
    }

    if ((g_telemetry.currentA > g_config.limits.maxCurrentA) || curveOverCurrentActive) {
        g_telemetry.faultMask |= static_cast<uint16_t>(FaultBits::OverCurrent);
        g_outputEnabled = false;
    }

    if (g_telemetry.tempC > g_config.limits.maxTempC) {
        g_telemetry.faultMask |= static_cast<uint16_t>(FaultBits::OverTemp);
        g_outputEnabled = false;
    }

    // Voltage cutoffs are handled externally by UPS; keep telemetry but suppress this local fault.
    g_telemetry.faultMask &= ~static_cast<uint16_t>(FaultBits::UnderVoltage);

}

static void initPumpPwm() {
    g_pumpAppliedDutyPercent = 0.0f;
    if (PUMP_EN_DRIVE_ENABLED) {
        pinMode(PUMP_EN_PIN, OUTPUT);
        digitalWrite(PUMP_EN_PIN, PUMP_EN_ACTIVE_HIGH ? LOW : HIGH);
    }
    if (!reconfigurePumpPwm(g_pumpPwmFreqHz, g_pumpPwmResBits)) {
        Serial.println("[PWM] initial attach failed");
    }
    if (PUMP_EN_DRIVE_ENABLED) {
        Serial.printf("[EN] gpio=%d active_%s\n", PUMP_EN_PIN, PUMP_EN_ACTIVE_HIGH ? "high" : "low");
    } else {
        Serial.printf("[EN] disabled due to tach conflict on gpio=%d\n", PUMP_EN_PIN);
    }
}

static void initTachInput() {
    pinMode(TACH_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(TACH_PIN), onTachPulse, FALLING);
    g_tachLastSampleMs = millis();
    g_tachRpmFiltered = 0.0f;
    Serial.printf("[TACH] gpio=%d ppr=%u\n", TACH_PIN, static_cast<unsigned>(TACH_PULSES_PER_REV));
}

static void initFlowInput() {
    pinMode(FLOW_PULSE_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(FLOW_PULSE_PIN), onFlowPulse, FALLING);
    g_flowLastSampleMs = millis();
    g_flowPulsesPerSecond = 0.0f;
    g_flowRateLpm = 0.0f;
    Serial.printf("[FLOW] gpio=%d ppl=%.2f\n", FLOW_PULSE_PIN, static_cast<double>(FLOW_PULSES_PER_LITER));
}

static void updateTachRpm(uint32_t nowMs) {
    if ((nowMs - g_tachLastSampleMs) < TACH_SAMPLE_WINDOW_MS) {
        const uint32_t lastPulseUs = g_tachLastPulseUs;
        const uint32_t nowUs = static_cast<uint32_t>(micros());
        if (lastPulseUs != 0U && static_cast<uint32_t>(nowUs - lastPulseUs) > (TACH_SIGNAL_TIMEOUT_MS * 1000UL)) {
            g_tachRpm = 0.0f;
            g_tachRpmFiltered = 0.0f;
        }
        return;
    }

    uint32_t pulses = 0;
    uint32_t lastPulseUs = 0;
    noInterrupts();
    pulses = g_tachPulseCount;
    g_tachPulseCount = 0;
    lastPulseUs = g_tachLastPulseUs;
    interrupts();

    const uint32_t elapsedMs = nowMs - g_tachLastSampleMs;
    g_tachLastSampleMs = nowMs;

    if (pulses == 0U) {
        const uint32_t nowUs = static_cast<uint32_t>(micros());
        if (lastPulseUs != 0U && static_cast<uint32_t>(nowUs - lastPulseUs) > (TACH_SIGNAL_TIMEOUT_MS * 1000UL)) {
            g_tachRpm = 0.0f;
            g_tachRpmFiltered = 0.0f;
        }
        return;
    }

    const float pulsesPerMs = static_cast<float>(pulses) / static_cast<float>(elapsedMs);
    g_tachRpm = (pulsesPerMs * 60000.0f) / static_cast<float>(TACH_PULSES_PER_REV);
    if (g_tachRpmFiltered <= 0.0f || g_tachRpm <= 0.0f) {
        g_tachRpmFiltered = g_tachRpm;
    } else {
        g_tachRpmFiltered += TACH_RPM_FILTER_ALPHA * (g_tachRpm - g_tachRpmFiltered);
    }
}

static void updateFlowMetrics(uint32_t nowMs) {
    if ((nowMs - g_flowLastSampleMs) < FLOW_SAMPLE_WINDOW_MS) {
        return;
    }

    uint32_t pulses = 0;
    noInterrupts();
    pulses = g_flowPulseCount;
    g_flowPulseCount = 0;
    interrupts();

    const uint32_t elapsedMs = nowMs - g_flowLastSampleMs;
    g_flowLastSampleMs = nowMs;

    if (elapsedMs == 0U) {
        return;
    }

    g_flowPulsesPerSecond = (static_cast<float>(pulses) * 1000.0f) / static_cast<float>(elapsedMs);
    g_flowRateLpm = (FLOW_PULSES_PER_LITER > 0.0f) ? ((g_flowPulsesPerSecond / FLOW_PULSES_PER_LITER) * 60.0f) : 0.0f;

    if (pulses > 0U && FLOW_PULSES_PER_LITER > 0.0f) {
        g_flowTotalPulses += pulses;
        g_flowTotalLiters += static_cast<float>(pulses) / FLOW_PULSES_PER_LITER;
    }
}

static bool inaWriteRegister16(uint8_t reg, uint16_t value) {
    g_inaWire.beginTransmission(g_inaAddr);
    g_inaWire.write(reg);
    g_inaWire.write(static_cast<uint8_t>((value >> 8) & 0xFF));
    g_inaWire.write(static_cast<uint8_t>(value & 0xFF));
    return g_inaWire.endTransmission() == 0;
}

static bool inaReadRegister16(uint8_t reg, uint16_t &outValue) {
    g_inaWire.beginTransmission(g_inaAddr);
    g_inaWire.write(reg);
    if (g_inaWire.endTransmission(false) != 0) {
        return false;
    }

    const int bytes = g_inaWire.requestFrom(static_cast<int>(g_inaAddr), 2);
    if (bytes != 2) {
        return false;
    }

    const uint8_t msb = g_inaWire.read();
    const uint8_t lsb = g_inaWire.read();
    outValue = static_cast<uint16_t>((static_cast<uint16_t>(msb) << 8) | lsb);
    return true;
}

static void initIna226() {
    g_inaPresent = false;
    g_inaAddr = INA226_DEFAULT_ADDR;
    g_inaCurrentLsbA = 0.0f;

    g_inaWire.begin(INA_SDA_PIN, INA_SCL_PIN, 100000U);

    uint16_t reg = 0;
    g_inaAddr = INA226_DEFAULT_ADDR;
    if (inaReadRegister16(0x00, reg)) {
        g_inaPresent = true;
    } else {
        const uint8_t alternate = (INA226_DEFAULT_ADDR == 0x40) ? 0x41 : 0x40;
        g_inaAddr = alternate;
        if (inaReadRegister16(0x00, reg)) {
            g_inaPresent = true;
            Serial.printf("[INA226] found at alternate addr=0x%02X\n", g_inaAddr);
        }
    }

    if (!g_inaPresent) {
        Serial.printf("[INA226] not found on SDA=%d SCL=%d\n", INA_SDA_PIN, INA_SCL_PIN);
        return;
    }

    // 16x averaging, 1.1ms conversion, continuous shunt+bus conversion mode.
    const uint16_t configReg = 0x4527;
    if (!inaWriteRegister16(0x00, configReg)) {
        Serial.println("[INA226] config write failed");
        g_inaPresent = false;
        return;
    }

    g_inaCurrentLsbA = INA226_CURRENT_LSB_A;
    const float calibrationF = 0.00512f / (g_inaCurrentLsbA * INA226_SHUNT_OHMS);
    const uint16_t calibration = static_cast<uint16_t>(constrain(static_cast<int32_t>(lroundf(calibrationF)), 1, 65535));
    if (!inaWriteRegister16(0x05, calibration)) {
        Serial.println("[INA226] calibration write failed");
        g_inaPresent = false;
        return;
    }

    Serial.printf(
        "[INA226] addr=0x%02X SDA=%d SCL=%d shunt=%.4f max_current=%.2fA current_lsb=%.7fA\n",
        g_inaAddr,
        INA_SDA_PIN,
        INA_SCL_PIN,
        static_cast<double>(INA226_SHUNT_OHMS),
        static_cast<double>(INA226_MAX_CURRENT_A),
        static_cast<double>(g_inaCurrentLsbA)
    );
}

static void updateIna226Telemetry() {
    if (!g_inaPresent) {
        return;
    }

    uint16_t busRaw = 0;
    uint16_t shuntRaw = 0;
    uint16_t currentRaw = 0;

    const bool hasBus = inaReadRegister16(0x02, busRaw);
    const bool hasShunt = inaReadRegister16(0x01, shuntRaw);
    const bool hasCurrent = inaReadRegister16(0x04, currentRaw);
    g_inaHasBusRaw = hasBus;
    g_inaHasShuntRaw = hasShunt;
    g_inaHasCurrentRaw = hasCurrent;
    if (!hasBus && !hasShunt && !hasCurrent) {
        return;
    }

    if (hasBus) {
        g_inaBusRaw = static_cast<int16_t>(busRaw);
        g_telemetry.voltageV = static_cast<float>(static_cast<uint16_t>(g_inaBusRaw)) * 0.00125f;
    }

    float currentFromRegisterA = NAN;
    if (hasCurrent) {
        g_inaCurrentRaw = static_cast<int16_t>(currentRaw);
        currentFromRegisterA = static_cast<float>(g_inaCurrentRaw) * g_inaCurrentLsbA;
    }

    float currentFromShuntA = NAN;
    if (hasShunt && fabsf(INA226_SHUNT_OHMS) > 0.000001f) {
        g_inaShuntRaw = static_cast<int16_t>(shuntRaw);
        const float shuntVoltageV = static_cast<float>(g_inaShuntRaw) * 0.0000025f;
        currentFromShuntA = shuntVoltageV / INA226_SHUNT_OHMS;
    }

    g_inaCurrentFromRegA = isfinite(currentFromRegisterA) ? currentFromRegisterA : 0.0f;
    g_inaCurrentFromShuntA = isfinite(currentFromShuntA) ? currentFromShuntA : 0.0f;

    if (isfinite(currentFromShuntA)) {
        g_telemetry.currentA = currentFromShuntA;
    } else if (isfinite(currentFromRegisterA)) {
        g_telemetry.currentA = currentFromRegisterA;
    }
}

static void scanWireBus(TwoWire &wire, const char *label, int sdaPin, int sclPin) {
    Serial.printf("[I2C] scan start bus=%s SDA=%d SCL=%d\n", label, sdaPin, sclPin);
    uint8_t found = 0;

    for (uint8_t addr = 0x08; addr <= 0x77; ++addr) {
        wire.beginTransmission(addr);
        const uint8_t status = wire.endTransmission();
        if (status == 0) {
            Serial.printf("[I2C] bus=%s found addr=0x%02X\n", label, addr);
            found++;
        }
    }

    if (found == 0) {
        Serial.printf("[I2C] bus=%s no devices found\n", label);
    } else {
        Serial.printf("[I2C] bus=%s total=%u\n", label, static_cast<unsigned>(found));
    }
}

static void runI2cScanDiagnostics() {
    // Touch bus is on Wire1 with fixed board touch pin mapping.
    g_touchWire.begin(TOUCH_SDA_PIN, TOUCH_SCL_PIN, 100000U);
    scanWireBus(g_touchWire, "touch", TOUCH_SDA_PIN, TOUCH_SCL_PIN);

    // INA bus is on external header I2C pins.
    g_inaWire.begin(INA_SDA_PIN, INA_SCL_PIN, 100000U);
    scanWireBus(g_inaWire, "ina", INA_SDA_PIN, INA_SCL_PIN);

    if (g_inaPresent) {
        Serial.printf("[I2C] INA active addr=0x%02X\n", g_inaAddr);
    } else {
        Serial.println("[I2C] INA not active in firmware");
    }
}

static bool reconfigurePumpPwm(uint32_t freqHz, uint8_t resBits) {
    const uint32_t clampedFreqHz = static_cast<uint32_t>(constrain(static_cast<int32_t>(freqHz), static_cast<int32_t>(100), static_cast<int32_t>(20000)));
    const uint8_t clampedResBits = static_cast<uint8_t>(constrain(static_cast<int32_t>(resBits), static_cast<int32_t>(8), static_cast<int32_t>(15)));

    if (!ledcAttach(PUMP_PWM_PIN, clampedFreqHz, clampedResBits)) {
        return false;
    }

    g_pumpPwmFreqHz = clampedFreqHz;
    g_pumpPwmResBits = clampedResBits;
    g_pumpPwmMaxCount = (1UL << g_pumpPwmResBits) - 1UL;

    const uint32_t dutyPercent = static_cast<uint32_t>(constrain(g_pumpAppliedDutyPercent, 0.0f, 100.0f));
    const uint32_t dutyCounts = (dutyPercent * g_pumpPwmMaxCount) / 100UL;
    ledcWrite(PUMP_PWM_PIN, dutyCounts);

    Serial.printf("[PWM] gpio=%d freq=%luHz res=%ubit\n", PUMP_PWM_PIN, static_cast<unsigned long>(g_pumpPwmFreqHz), g_pumpPwmResBits);
    return true;
}

static void applyPumpPwm() {
    float commandedDutyPercent = 0.0f;
    if (g_outputEnabled) {
        commandedDutyPercent = static_cast<float>(g_speedPercent);
        commandedDutyPercent = constrain(commandedDutyPercent, 0.0f, static_cast<float>(g_config.limits.maxDutyPercent));
    }

    g_pumpAppliedDutyPercent = commandedDutyPercent;

    const uint32_t dutyPercent = static_cast<uint32_t>(constrain(g_pumpAppliedDutyPercent, 0.0f, 100.0f));
    const uint32_t dutyCounts = (dutyPercent * g_pumpPwmMaxCount) / 100UL;
    if (PUMP_EN_DRIVE_ENABLED) {
        const bool enOn = g_outputEnabled && (dutyCounts > 0UL);
        digitalWrite(PUMP_EN_PIN, enOn ? (PUMP_EN_ACTIVE_HIGH ? HIGH : LOW) : (PUMP_EN_ACTIVE_HIGH ? LOW : HIGH));
    }
    ledcWrite(PUMP_PWM_PIN, dutyCounts);
}

static void setStatusLedColor(bool redOn, bool greenOn, bool blueOn) {
#if defined(BOARD_HAS_RGB_LED) && defined(RGB_LED_R) && defined(RGB_LED_G) && defined(RGB_LED_B)
    const uint8_t onLevel = (RGB_LED_ACTIVE_LOW != 0) ? LOW : HIGH;
    const uint8_t offLevel = (RGB_LED_ACTIVE_LOW != 0) ? HIGH : LOW;
    if (TACH_PIN != RGB_LED_R && PUMP_EN_PIN != RGB_LED_R) {
        digitalWrite(RGB_LED_R, redOn ? onLevel : offLevel);
    }
    if (TACH_PIN != RGB_LED_G && PUMP_EN_PIN != RGB_LED_G) {
        digitalWrite(RGB_LED_G, greenOn ? onLevel : offLevel);
    }
    if (TACH_PIN != RGB_LED_B && PUMP_EN_PIN != RGB_LED_B) {
        digitalWrite(RGB_LED_B, blueOn ? onLevel : offLevel);
    }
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
    if (TACH_PIN != RGB_LED_R && PUMP_EN_PIN != RGB_LED_R) {
        pinMode(RGB_LED_R, OUTPUT);
    }
    if (TACH_PIN != RGB_LED_G && PUMP_EN_PIN != RGB_LED_G) {
        pinMode(RGB_LED_G, OUTPUT);
    }
    if (TACH_PIN != RGB_LED_B && PUMP_EN_PIN != RGB_LED_B) {
        pinMode(RGB_LED_B, OUTPUT);
    }
    Serial.printf("[LED] RGB pins R=%d G=%d B=%d active_low=%d\n", RGB_LED_R, RGB_LED_G, RGB_LED_B, RGB_LED_ACTIVE_LOW);
    if (TACH_PIN == RGB_LED_R || PUMP_EN_PIN == RGB_LED_R) {
        Serial.printf("[LED] Red channel disabled, pin reassigned (tach=%d en=%d)\n", TACH_PIN, PUMP_EN_PIN);
    }
    if (TACH_PIN == RGB_LED_G || PUMP_EN_PIN == RGB_LED_G) {
        Serial.printf("[LED] Green channel disabled, pin reassigned (tach=%d en=%d)\n", TACH_PIN, PUMP_EN_PIN);
    }
    if (TACH_PIN == RGB_LED_B || PUMP_EN_PIN == RGB_LED_B) {
        Serial.printf("[LED] Blue channel disabled, pin reassigned (tach=%d en=%d)\n", TACH_PIN, PUMP_EN_PIN);
    }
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
    Serial.print(static_cast<uint32_t>(g_tachRpmFiltered + 0.5f));
    Serial.print(" target_rpm=");
    Serial.print(g_telemetry.rpmEstimate);
    Serial.print(" i=");
    Serial.print(g_telemetry.currentA, 2);
    Serial.print(" v=");
    Serial.print(g_telemetry.voltageV, 2);
    Serial.print(" t=");
    Serial.print(g_telemetry.tempC, 1);
    Serial.print(" flow_lpm=");
    Serial.print(g_flowRateLpm, 3);
    Serial.print(" flow_hz=");
    Serial.print(g_flowPulsesPerSecond, 2);
    Serial.print(" flow_total_l=");
    Serial.print(g_flowTotalLiters, 3);
    Serial.print(" ina_addr=0x");
    Serial.print(g_inaAddr, HEX);
    Serial.print(" ina_ok=");
    Serial.print(g_inaPresent ? 1 : 0);
    Serial.print(" bus_raw=");
    Serial.print(g_inaHasBusRaw ? g_inaBusRaw : 0);
    Serial.print(" shunt_raw=");
    Serial.print(g_inaHasShuntRaw ? g_inaShuntRaw : 0);
    Serial.print(" curr_raw=");
    Serial.print(g_inaHasCurrentRaw ? g_inaCurrentRaw : 0);
    Serial.print(" ina_i_shunt=");
    Serial.print(g_inaCurrentFromShuntA, 3);
    Serial.print(" ina_i_reg=");
    Serial.print(g_inaCurrentFromRegA, 3);
    Serial.print(" faults=0x");
    Serial.println(g_telemetry.faultMask, HEX);

    const uint32_t now = millis();
    publishTelemetryWs();
    publishAlarmsIfChanged();

    if (g_wsConnected && (now - g_lastModuleStatusTxMs) >= STATUS_HEARTBEAT_MS) {
        sendModuleStatus("heartbeat");
    }
}

void setup() {
    Serial.begin(SERIAL_BAUD);
    delay(200);

#ifdef ARDUINO_USB_MODE
#ifdef ARDUINO_USB_CDC_ON_BOOT
    Serial.printf("[BOOT] usb_mode=%d usb_cdc_on_boot=%d\n", ARDUINO_USB_MODE, ARDUINO_USB_CDC_ON_BOOT);
#else
    Serial.printf("[BOOT] usb_mode=%d usb_cdc_on_boot=(default)\n", ARDUINO_USB_MODE);
#endif
#endif

    // Keep schedule evaluation deterministic using UTC source from ReefNet sent_at/timestamp_ms.
    setenv("TZ", "UTC0", 1);
    tzset();

    initPersistentSettings();

    if (UI_BRINGUP_ENABLED) {
        initDisplay();
        initUi();
    } else {
        Serial.println("[UI] Headless bring-up mode active; display init skipped");
    }

    WiFi.mode(WIFI_STA);
    WiFi.persistent(false);
    WiFi.setAutoReconnect(true);
    WiFi.setSleep(false);
    connectToWifi();
    configureWebSocket();

    g_lastCommandRxMs = millis();
    g_lastUserActivityMs = g_lastCommandRxMs;
    g_telemetry.faultMask = static_cast<uint16_t>(FaultBits::None);
    g_lastAlarmMask = g_telemetry.faultMask;

    initPumpPwm();
    initTachInput();
    initFlowInput();
    initIna226();
    initStatusLed();

    Serial.println("Pickle Pump controller booted");
}

void loop() {
    static uint32_t lvLastTickMs = millis();
    static uint32_t lastControlApplyMs = 0;

    const uint32_t now = millis();
    if (UI_BRINGUP_ENABLED) {
        lv_tick_inc(now - lvLastTickMs);
        lvLastTickMs = now;
    }

    serviceWifiConnection(now);
    g_wsClient.loop();

    // Temporary serial ingress until network command path is wired.
    if (TACH_PIN != 3 && Serial.available() > 0) {
        String line = Serial.readStringUntil('\n');
        line.trim();
        if (line.length() == 0) {
            // Ignore blank lines from terminal clients.
        } else if (line.startsWith("SET_PWM ")) {
            const uint8_t duty = clampPercent(static_cast<uint8_t>(line.substring(8).toInt()), 30, 100);
            g_manualUiControl = true;
            g_remoteCommandActive = false;
            g_feedActive = false;
            g_speedPercent = duty;
            g_powerOn = true;
            Serial.printf("[PWM] duty command set to %u%%\n", static_cast<unsigned>(g_speedPercent));
        } else if (line.equalsIgnoreCase("CALIBRATE_BASELINE") || line.equalsIgnoreCase("DRYRUN_BASELINE")) {
            startDryRunCalibrationWet();
        } else if (line.equalsIgnoreCase("DRYRUN_CONTINUE") || line.equalsIgnoreCase("CALIBRATE_DRY")) {
            startDryRunCalibrationDry();
        } else if (line.equalsIgnoreCase("CALIBRATE_ABORT") || line.equalsIgnoreCase("DRYRUN_ABORT")) {
            abortDryRunCalibration();
        } else if (line.startsWith("SET_RPM ")) {
            const uint16_t rpm = static_cast<uint16_t>(line.substring(8).toInt());
            const uint32_t percent = (static_cast<uint32_t>(rpm) * 100UL) / g_config.limits.maxRpm;
            g_manualUiControl = true;
            g_speedPercent = clampPercent(static_cast<uint8_t>(percent), 30, 100);
            g_powerOn = true;
            markSettingsDirty();
        } else if (line.equalsIgnoreCase("I2C_SCAN")) {
            runI2cScanDiagnostics();
        }
        else if (line.startsWith("STOP")) {
            g_powerOn = false;
            markSettingsDirty();
        }
        else if (line.startsWith("FEED ")) {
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
    serviceDryRunRetry(now);

    if ((now - lastControlApplyMs) >= 100) {
        if (!g_manualUiControl && g_remoteCommandActive && (now - g_lastCommandRxMs) <= g_config.commandTimeoutMs) {
            validateAndApplyCommand(g_remoteCmd);
        } else {
            g_remoteCommandActive = false;
            const uint8_t commandPercent = computeCommandPercent(now);
            const uint16_t targetRpm = static_cast<uint16_t>((static_cast<uint32_t>(g_config.limits.maxRpm) * commandPercent) / 100UL);

            PumpCommand cmd{};
            cmd.tsMs = now;
            cmd.targetRpm = targetRpm;
            cmd.feedMode = g_feedActive ? 1 : 0;
            cmd.enable = (commandPercent > 0U) ? 1 : 0;
            validateAndApplyCommand(cmd);
        }

        lastControlApplyMs = now;
    }

    updateTelemetry();
    applyPumpPwm();
    updateTachRpm(now);
    updateFlowMetrics(now);
    serviceDryRunCalibration(now);
    serviceScreensaver(now);

    if ((now - g_lastTelemetryTxMs) >= g_config.telemetryPeriodMs) {
        publishTelemetry();
        g_lastTelemetryTxMs = now;
    }

    if (UI_BRINGUP_ENABLED && !g_screenSaverActive && (now - g_lastUiUpdateMs) >= 100) {
        updateUi();
        g_lastUiUpdateMs = now;
    }

    saveSettingsIfDue(now);

    updateStatusLed(now);

    if (UI_BRINGUP_ENABLED) {
        lv_timer_handler();
    }

    delay(5);
}
