#pragma once

// Pin map derived from MKS ESP32 FOC Mega schematic.

// 3PWM outputs into FD6287 control nets PA0/PB0/PC0.
static constexpr int PIN_PWM_U = 32;  // PA0
static constexpr int PIN_PWM_V = 33;  // PB0
static constexpr int PIN_PWM_W = 25;  // PC0

// Motor gate driver enable.
static constexpr int PIN_GATE_ENABLE = 12;  // M_EN
static constexpr bool GATE_ENABLE_ACTIVE_HIGH = true;

// No dedicated digital fault line is exposed in the schematic.
static constexpr int PIN_DRIVER_FAULT = -1;

// Current-sense amplifier outputs.
static constexpr int PIN_CS_A = 39;  // CS0_A -> SENSOR_VN
static constexpr int PIN_CS_B = 36;  // CS0_B -> SENSOR_VP

// Bus voltage measurement divider input.
static constexpr int PIN_VBUS_MEASURE = 13;  // VIN_MEA

// ADC and sensing calibration constants.
static constexpr float ADC_REF_VOLTAGE = 3.3f;
static constexpr float ADC_MAX_COUNTS = 4095.0f;
static constexpr float VIN_DIVIDER_RATIO = 8.5f;      // 7.5k over 1k divider
static constexpr float SHUNT_RESISTANCE_OHMS = 0.01f; // R17/R19
static constexpr float CURRENT_SENSE_GAIN = 50.0f;    // INA240A2
static constexpr float SAFE_PHASE_CURRENT_TRIP_A = 1.50f;
static constexpr float MAX_SAFE_OPEN_LOOP_VOLTAGE = 24.0f;

// Hardware assumptions for conservative bench bring-up.
static constexpr float SUPPLY_VOLTAGE = 24.0f;
static constexpr float VOLTAGE_LIMIT = 3.0f;
static constexpr float VELOCITY_LIMIT_RAD_S = 40.0f;
