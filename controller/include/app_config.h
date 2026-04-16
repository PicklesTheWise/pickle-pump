#pragma once

#include <stdint.h>

struct SafetyLimits {
    float maxCurrentA;
    float maxVoltageV;
    float minVoltageV;
    float maxTempC;
    uint16_t maxRpm;
    uint8_t maxDutyPercent;
};

struct RuntimeConfig {
    uint16_t commandTimeoutMs;
    uint16_t telemetryPeriodMs;
    uint16_t rampRateRpmPerSec;
    SafetyLimits limits;
};

inline RuntimeConfig defaultConfig() {
    RuntimeConfig cfg{};
    cfg.commandTimeoutMs = 2000;
    cfg.telemetryPeriodMs = 250;
    cfg.rampRateRpmPerSec = 900;
    cfg.limits.maxCurrentA = 2.5f;
    cfg.limits.maxVoltageV = 26.0f;
    cfg.limits.minVoltageV = 10.5f;
    cfg.limits.maxTempC = 70.0f;
    cfg.limits.maxRpm = 4200;
    cfg.limits.maxDutyPercent = 100;
    return cfg;
}
