#pragma once

#include <stdint.h>

enum class FaultBits : uint16_t {
    None = 0,
    OverCurrent = 1 << 0,
    Stall = 1 << 1,
    OverTemp = 1 << 2,
    UnderVoltage = 1 << 3,
    SensorFault = 1 << 4,
    CommsTimeout = 1 << 5,
    InvalidConfig = 1 << 6,
    DryRun = 1 << 7
};

struct PumpCommand {
    uint32_t tsMs;
    uint16_t targetRpm;
    uint8_t feedMode;
    uint8_t enable;
};

struct PumpTelemetry {
    uint32_t tsMs;
    uint16_t rpmEstimate;
    float currentA;
    float voltageV;
    float tempC;
    uint16_t faultMask;
};
