#include <Arduino.h>
#include <SimpleFOC.h>
#include <math.h>
#include "board_pins.h"

#ifndef SERIAL_BAUD
#define SERIAL_BAUD 115200
#endif

static uint32_t lastHeartbeatMs = 0;
static float targetRpm = 0.0f;
static bool gateEnabled = false;
static bool gateActiveHigh = GATE_ENABLE_ACTIVE_HIGH;
static bool overCurrentLatched = false;
static float currentTripA = SAFE_PHASE_CURRENT_TRIP_A;
static float csOffsetAV = 0.0f;
static float csOffsetBV = 0.0f;
static uint32_t lastProtectionSampleMs = 0;
static float commandedVoltageLimit = VOLTAGE_LIMIT;
static bool holdModeEnabled = false;
static float holdRpm = 300.0f;
static uint32_t constRunMaxMs = 0;
static uint32_t constRunStartedMs = 0;
static bool phaseTestEnabled = false;
static float phaseTestVoltage = 1.0f;
static uint32_t phaseTestStepUs = 90000;
static int8_t phaseTestDirection = 1;
static uint8_t phaseTestState = 0;
static uint32_t phaseTestLastStepUs = 0;
static uint32_t phaseTestStartedMs = 0;
static constexpr uint16_t PHASE_TEST_MAX_RUN_MS = 3000;
static constexpr float PHASE_TEST_MAX_VOLTAGE = 2.0f;
static bool startupKickActive = false;
static uint32_t startupKickStartedMs = 0;
static uint16_t startupKickMs = 1400;
static float startupKickVoltage = 1.3f;
static uint32_t startupKickStepUs = 70000;
static int8_t startupKickDirection = -1;
static float constRunVoltage = 1.3f;
static uint32_t constRunStepUs = 70000;
static uint32_t constTargetStepUs = 70000;
static int8_t constRunDirection = -1;
static uint8_t constPolePairs = 2;
static bool constAutoStepEnabled = true;
static uint8_t phaseMapMode = 0;
static bool constSineMode = false;
static bool constDirectSineMode = false;
static bool constSineRampActive = false;
static uint32_t constSineRampStartedMs = 0;
static float constSineRampStartRpm = 120.0f;
static float directSineElecAngle = 0.0f;
static uint32_t directSineLastUpdateUs = 0;
static uint32_t constSineCtrlLastMs = 0;
static float lastAbsPhaseCurrentA = 0.0f;
static constexpr float CONST_SINE_GUARD_FRAC = 0.75f;
static bool constRampActive = false;
static uint32_t constRampStartedMs = 0;
static uint32_t constRampStartStepUs = 70000;
static uint32_t constRampStartStepUsMin = 12000;
static uint16_t constRampDurationMs = 2500;
static uint32_t constTrapCtrlLastMs = 0;
static bool constVoltageRampActive = false;
static uint32_t constVoltageRampStartedMs = 0;
static uint32_t constVoltageRampDurationMs = 0;
static float constRampStartVoltage = 1.3f;
static float constActiveVoltage = 1.3f;

static constexpr uint32_t CONST_MIN_STEP_US = 200;
static constexpr uint32_t CONST_MAX_STEP_US = 300000;

static BLDCMotor motor = BLDCMotor(2);
static BLDCDriver3PWM driver = BLDCDriver3PWM(PIN_PWM_U, PIN_PWM_V, PIN_PWM_W);

static uint32_t stepUsFromRpm(float rpm, uint8_t polePairs);
static float rpmFromStepUs(uint32_t stepUs, uint8_t polePairs);

static const char* holdModeName() {
  if (!constSineMode) {
    return "trap";
  }
  return constDirectSineMode ? "dsine" : "sine";
}

static uint16_t readAdcAveraged(int pin, uint8_t samples = 32) {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < samples; ++i) {
    sum += static_cast<uint32_t>(analogRead(pin));
  }
  return static_cast<uint16_t>(sum / samples);
}

static float adcToVolts(uint16_t raw) {
  return (static_cast<float>(raw) * ADC_REF_VOLTAGE) / ADC_MAX_COUNTS;
}

struct SensorSnapshot {
  float busVoltage;
  float currentA;
  float currentB;
  uint16_t rawVin;
  uint16_t rawCsA;
  uint16_t rawCsB;
};

static SensorSnapshot sampleSensors(uint8_t samples = 32) {
  SensorSnapshot s{};
  s.rawVin = readAdcAveraged(PIN_VBUS_MEASURE, samples);
  s.rawCsA = readAdcAveraged(PIN_CS_A, samples);
  s.rawCsB = readAdcAveraged(PIN_CS_B, samples);

  const float vinSense = adcToVolts(s.rawVin);
  const float csAVolts = adcToVolts(s.rawCsA);
  const float csBVolts = adcToVolts(s.rawCsB);

  s.busVoltage = vinSense * VIN_DIVIDER_RATIO;
  const float transimpedance = CURRENT_SENSE_GAIN * SHUNT_RESISTANCE_OHMS;
  s.currentA = (csAVolts - csOffsetAV) / transimpedance;
  s.currentB = (csBVolts - csOffsetBV) / transimpedance;
  return s;
}

static void forceGateOff(const char *reason) {
  gateEnabled = false;
  targetRpm = 0.0f;
  if (PIN_GATE_ENABLE >= 0) {
    digitalWrite(PIN_GATE_ENABLE, gateActiveHigh ? LOW : HIGH);
  }
  if (reason != nullptr) {
    Serial.printf("[SAFE] gate disabled: %s\n", reason);
  }
}

static void setGateState(bool enabled) {
  gateEnabled = enabled;
  if (PIN_GATE_ENABLE < 0) {
    return;
  }
  const int level = enabled ? (gateActiveHigh ? HIGH : LOW) : (gateActiveHigh ? LOW : HIGH);
  digitalWrite(PIN_GATE_ENABLE, level);
}

static void stopPhaseTest() {
  phaseTestEnabled = false;
  constRampActive = false;
  constSineRampActive = false;
  driver.setPwm(0.0f, 0.0f, 0.0f);
}

static void setMappedPwm(float ua, float ub, float uc) {
  switch (phaseMapMode) {
    case 1: driver.setPwm(ua, uc, ub); break; // U W V
    case 2: driver.setPwm(ub, ua, uc); break; // V U W
    case 3: driver.setPwm(ub, uc, ua); break; // V W U
    case 4: driver.setPwm(uc, ua, ub); break; // W U V
    case 5: driver.setPwm(uc, ub, ua); break; // W V U
    default: driver.setPwm(ua, ub, uc); break; // U V W
  }
}

static void applyPhaseTestStep() {
  if (!phaseTestEnabled || !gateEnabled) {
    return;
  }

  // Keep diagnostic phase-test capped low, but allow constant hold mode to use full configured voltage.
  const float maxV = holdModeEnabled ? MAX_SAFE_OPEN_LOOP_VOLTAGE : PHASE_TEST_MAX_VOLTAGE;
  const float v = constrain(phaseTestVoltage, 0.5f, maxV);
  float ua = 0.0f;
  float ub = 0.0f;
  float uc = 0.0f;

  switch (phaseTestState) {
    case 0: ua = v; ub = 0.0f; uc = 0.0f; break;
    case 1: ua = v; ub = v;   uc = 0.0f; break;
    case 2: ua = 0.0f; ub = v; uc = 0.0f; break;
    case 3: ua = 0.0f; ub = v; uc = v;   break;
    case 4: ua = 0.0f; ub = 0.0f; uc = v; break;
    default: ua = v; ub = 0.0f; uc = v;  break;
  }

  setMappedPwm(ua, ub, uc);
}

static void applyDirectSinePwm() {
  if (!gateEnabled) {
    setMappedPwm(0.0f, 0.0f, 0.0f);
    return;
  }

  const uint32_t nowUs = micros();
  if (directSineLastUpdateUs == 0U) {
    directSineLastUpdateUs = nowUs;
    return;
  }

  const float dt = static_cast<float>(nowUs - directSineLastUpdateUs) * 1e-6f;
  directSineLastUpdateUs = nowUs;

  const float mechRpm = max(0.0f, targetRpm);
  const float electricalRadPerSec = mechRpm * static_cast<float>(constPolePairs) * 0.1047197551f * static_cast<float>(constRunDirection);
  directSineElecAngle += electricalRadPerSec * dt;

  const float twoPi = 6.283185307f;
  while (directSineElecAngle >= twoPi) {
    directSineElecAngle -= twoPi;
  }
  while (directSineElecAngle < 0.0f) {
    directSineElecAngle += twoPi;
  }

  const float v = constrain(constActiveVoltage, 0.5f, MAX_SAFE_OPEN_LOOP_VOLTAGE);
  const float center = v * 0.5f;
  const float amp = v * 0.5f;

  const float ua = center + amp * sinf(directSineElecAngle);
  const float ub = center + amp * sinf(directSineElecAngle - 2.094395102f);
  const float uc = center + amp * sinf(directSineElecAngle + 2.094395102f);
  setMappedPwm(ua, ub, uc);
}

static void enterConstHoldStage(uint32_t now, bool fromKick) {
  // Both kick and no-kick paths start from a low voltage and ramp up.
  // Without this, no-kick dumps full hold voltage into a stationary coil
  // and immediately trips the overcurrent sensor.
  // No-kick: start from 0.5V to avoid dumping full voltage into stationary coil.
  // From kick: motor is already spinning at kickVoltage, so start ramp from there
  // to maintain torque continuity. No OC risk since direction is matched.
  const float startV = fromKick ? min(startupKickVoltage, constRunVoltage) : 0.5f;
  constRampStartVoltage = startV;
  constActiveVoltage = startV;
  constVoltageRampActive = (constRunVoltage > (startV + 0.01f)) && (constRampDurationMs > 0);
  // Voltage ramp completes at 25% of the speed ramp duration so the motor has
  // full torque available for the remaining 75% of the speed ramp against load.
  constVoltageRampDurationMs = constRampDurationMs / 4U;
  if (constVoltageRampDurationMs < 200U) constVoltageRampDurationMs = 200U;
  if (!constVoltageRampActive) {
    constActiveVoltage = constRunVoltage;
  }
  constVoltageRampStartedMs = now;

  if (fromKick) {
    // Preserve trap step angle for continuity: trap step 0-5 = 0-300° electrical.
    directSineElecAngle = static_cast<float>(phaseTestState) * (6.283185307f / 6.0f);
  } else {
    directSineElecAngle = 0.0f;
  }
  directSineLastUpdateUs = 0U;

  // Canonical hold path: after optional alignment kick, run SimpleFOC open-loop move() directly.
  stopPhaseTest();
  constRampActive = false;
  constSineRampActive = false;
  // Ramp voltage and speed simultaneously. Proportional ramps mean the motor
  // always gets appropriate voltage for its current speed with no over-driving
  // at the end of the ramp.
  constSineRampStartedMs = now;
  const float kickEquivalentRpm = rpmFromStepUs(startupKickStepUs, constPolePairs);
  // When no-kick, ramp from 50 RPM so the sine field builds up smoothly from rest
  // rather than jumping to full speed on the first loop iteration.
  const float startRpm = fromKick ? max(50.0f, min(kickEquivalentRpm, holdRpm)) : 50.0f;
  if (constRampDurationMs > 0 && (holdRpm - startRpm) > 1.0f) {
    constSineRampStartRpm = startRpm;
    targetRpm = startRpm;
    constSineRampActive = true;
  } else {
    targetRpm = holdRpm;
  }
  motor.voltage_limit = constActiveVoltage;
  if (phaseMapMode != 0) {
    Serial.println("[CONST] note: in canonical openloop hold, PHASEMAP affects kick/ptest only");
  }
  if (fromKick) {
    Serial.printf("[CONST] kick complete -> openloop hold %.1f rpm (mode=%s v=%.2f ramp_ms=%u start_rpm=%.1f)\n",
                  holdRpm,
                  holdModeName(),
                  constRunVoltage,
                  static_cast<unsigned int>(constRampDurationMs),
                  constSineRampActive ? constSineRampStartRpm : holdRpm);
  } else {
    Serial.printf("[CONST] no-kick -> openloop hold %.1f rpm (mode=%s v=%.2f ramp_ms=%u start_rpm=%.1f)\n",
                  holdRpm,
                  holdModeName(),
                  constRunVoltage,
                  static_cast<unsigned int>(constRampDurationMs),
                  constSineRampActive ? constSineRampStartRpm : holdRpm);
  }
}

static bool startConstantMode(float rpm) {
  if (overCurrentLatched) {
    Serial.println("[SAFE] overcurrent latch active. Send ZERO_CS before CONST");
    return false;
  }

  holdRpm = constrain(rpm, 50.0f, 5000.0f);
  if (constAutoStepEnabled) {
    constTargetStepUs = stepUsFromRpm(holdRpm, constPolePairs);
    constRunStepUs = constTargetStepUs;
  } else {
    constTargetStepUs = constRunStepUs;
  }
  holdModeEnabled = true;
  startupKickActive = (startupKickMs > 0U);
  constRampActive = false;
  constSineRampActive = false;
  constVoltageRampActive = false;
  constRampStartVoltage = startupKickVoltage;
  constActiveVoltage = startupKickVoltage;
  constVoltageRampStartedMs = 0;
  directSineLastUpdateUs = 0;
  constSineCtrlLastMs = 0;

  // In SimpleFOC sine mode, match voltage limit to CONST hold voltage.
  if (constSineMode && !constDirectSineMode) {
    motor.voltage_limit = constActiveVoltage;
  }

  const uint32_t now = millis();
  phaseTestVoltage = startupKickVoltage;
  phaseTestStepUs = startupKickStepUs;
  // Kick must always be in the same direction as hold, otherwise the handoff
  // causes a violent reversal and an immediate overcurrent trip.
  phaseTestDirection = constRunDirection;
  phaseTestState = 0;
  phaseTestEnabled = startupKickActive;
  phaseTestLastStepUs = 0;
  phaseTestStartedMs = now;
  constRunStartedMs = now;
  startupKickStartedMs = now;

  setGateState(true);
  targetRpm = holdRpm;
  if (startupKickActive) {
    Serial.printf("[CONST] startup kick then hold %.1f rpm (mode=%s v=%.2f step_us=%lu dir=%d pp=%u auto=%d)\n",
                  holdRpm,
                  holdModeName(),
                  constRunVoltage,
                  static_cast<unsigned long>(constTargetStepUs),
                  static_cast<int>(constRunDirection),
                  static_cast<unsigned int>(constPolePairs),
                  constAutoStepEnabled ? 1 : 0);
  } else {
    enterConstHoldStage(now, false);
  }
  return true;
}

static void calibrateCurrentOffsets() {
  const uint16_t rawA = readAdcAveraged(PIN_CS_A, 96);
  const uint16_t rawB = readAdcAveraged(PIN_CS_B, 96);
  csOffsetAV = adcToVolts(rawA);
  csOffsetBV = adcToVolts(rawB);
}

static float rpmToRadPerSec(float rpm) {
  return rpm * 0.1047197551f;
}

static uint32_t stepUsFromRpm(float rpm, uint8_t polePairs) {
  const float safeRpm = constrain(rpm, 50.0f, 6000.0f);
  const uint8_t pp = static_cast<uint8_t>(constrain(static_cast<int>(polePairs), 1, 30));
  const float stepsPerSecond = (safeRpm / 60.0f) * static_cast<float>(pp) * 6.0f;
  const float stepUs = 1000000.0f / stepsPerSecond;
  return static_cast<uint32_t>(constrain(stepUs, static_cast<float>(CONST_MIN_STEP_US), static_cast<float>(CONST_MAX_STEP_US)));
}

static float rpmFromStepUs(uint32_t stepUs, uint8_t polePairs) {
  const uint32_t safeStepUs = max<uint32_t>(stepUs, CONST_MIN_STEP_US);
  const uint8_t pp = static_cast<uint8_t>(constrain(static_cast<int>(polePairs), 1, 30));
  const float stepsPerSecond = 1000000.0f / static_cast<float>(safeStepUs);
  const float rpm = (stepsPerSecond / (static_cast<float>(pp) * 6.0f)) * 60.0f;
  return constrain(rpm, 0.0f, 6000.0f);
}

static String sanitizeCommandLine(const String &input) {
  String normalized = input;
  normalized.replace("\\n", " ");
  normalized.replace("\\r", " ");

  String cleaned;
  cleaned.reserve(normalized.length());
  for (size_t i = 0; i < normalized.length(); ++i) {
    const char c = normalized[i];
    const bool alphaNum = (c >= '0' && c <= '9') ||
                          (c >= 'A' && c <= 'Z') ||
                          (c >= 'a' && c <= 'z');
    if (alphaNum || c == ' ' || c == '.' || c == '-' || c == '_') {
      cleaned += c;
    }
  }
  cleaned.trim();
  return cleaned;
}

static void applyTarget() {
  float commandedRpm = targetRpm;
  if (holdModeEnabled) {
    // In hold mode, targetRpm may be ramped from kick-equivalent speed to holdRpm.
    // Preserve that ramp magnitude and only apply the configured rotation direction here.
    commandedRpm = fabsf(targetRpm);
    commandedRpm *= (constRunDirection >= 0) ? 1.0f : -1.0f;
  } else if (commandedRpm < 0.0f) {
    commandedRpm = 0.0f;
  }
  const float targetRadPerSec = rpmToRadPerSec(commandedRpm);
  if (!gateEnabled) {
    motor.move(0.0f);
    return;
  }
  motor.move(targetRadPerSec);
}

static void readSerialCommands() {
  if (!Serial.available()) {
    return;
  }

  const String line = Serial.readStringUntil('\n');
  if (line.length() == 0) {
    return;
  }

  String trimmed = line;
  trimmed = sanitizeCommandLine(trimmed);
  if (trimmed.length() == 0) {
    return;
  }

  if (trimmed.equalsIgnoreCase("STOP")) {
    targetRpm = 0.0f;
    holdModeEnabled = false;
    startupKickActive = false;
    stopPhaseTest();
    Serial.println("[FOC] STOP -> target_rpm=0");
    return;
  }

  if (trimmed.equalsIgnoreCase("ENABLE")) {
    if (overCurrentLatched) {
      Serial.println("[SAFE] overcurrent latch active. Send ZERO_CS before ENABLE");
      return;
    }
    setGateState(true);
    Serial.println("[FOC] gate enabled");
    return;
  }

  if (trimmed.equalsIgnoreCase("DISABLE")) {
    holdModeEnabled = false;
    startupKickActive = false;
    stopPhaseTest();
    forceGateOff("manual disable");
    Serial.println("[FOC] gate disabled");
    return;
  }

  if (trimmed.equalsIgnoreCase("ZERO_CS")) {
    calibrateCurrentOffsets();
    overCurrentLatched = false;
    Serial.printf("[SENSE] current offsets recalibrated: A=%.3fV B=%.3fV\n", csOffsetAV, csOffsetBV);
    return;
  }

  if (trimmed.startsWith("VOLT ")) {
    const float requested = trimmed.substring(5).toFloat();
    const float clamped = constrain(requested, 0.5f, MAX_SAFE_OPEN_LOOP_VOLTAGE);
    commandedVoltageLimit = clamped;
    motor.voltage_limit = commandedVoltageLimit;
    Serial.printf("[FOC] voltage_limit=%.2fV (requested %.2fV)\n", commandedVoltageLimit, requested);
    return;
  }

  if (trimmed.startsWith("ILIM ")) {
    const float requested = trimmed.substring(5).toFloat();
    currentTripA = constrain(requested, 0.30f, 6.00f);
    motor.current_limit = currentTripA;
    Serial.printf("[SAFE] current_trip=%.2fA (requested %.2fA)\n", currentTripA, requested);
    return;
  }

  if (trimmed.startsWith("ENPOL ")) {
    const int mode = trimmed.substring(6).toInt();
    gateActiveHigh = (mode != 0);
    stopPhaseTest();
    setGateState(false);
    Serial.printf("[FOC] gate polarity set to %s\n", gateActiveHigh ? "active-high" : "active-low");
    return;
  }

  if (trimmed.startsWith("PTESTV ")) {
    const float requested = trimmed.substring(7).toFloat();
    phaseTestVoltage = constrain(requested, 0.5f, PHASE_TEST_MAX_VOLTAGE);
    Serial.printf("[PTEST] voltage=%.2fV (requested %.2fV)\n", phaseTestVoltage, requested);
    return;
  }

  if (trimmed.startsWith("PTESTSTEP ")) {
    const float requestedMs = trimmed.substring(10).toFloat();
    const float clampedMs = constrain(requestedMs, 1.0f, 300.0f);
    phaseTestStepUs = static_cast<uint32_t>(clampedMs * 1000.0f);
    Serial.printf("[PTEST] step_ms=%.2f\n", clampedMs);
    return;
  }

  if (trimmed.startsWith("PTESTDIR ")) {
    const int requested = trimmed.substring(9).toInt();
    phaseTestDirection = (requested >= 0) ? 1 : -1;
    Serial.printf("[PTEST] direction=%d\n", static_cast<int>(phaseTestDirection));
    return;
  }

  if (trimmed.startsWith("CONSTV ")) {
    const float requested = trimmed.substring(7).toFloat();
    constRunVoltage = constrain(requested, 0.5f, MAX_SAFE_OPEN_LOOP_VOLTAGE);
    if (!constVoltageRampActive) {
      constActiveVoltage = constRunVoltage;
    }
    if (constSineMode && !constDirectSineMode) {
      motor.voltage_limit = constActiveVoltage;
    }
    Serial.printf("[CONST] hold_voltage=%.2fV\n", constRunVoltage);
    return;
  }

  if (trimmed.startsWith("CONSTSTEP ")) {
    const float requestedMs = trimmed.substring(10).toFloat();
    const float clampedMs = constrain(requestedMs, 0.5f, 300.0f);
    constRunStepUs = static_cast<uint32_t>(clampedMs * 1000.0f);
    constTargetStepUs = constRunStepUs;
    constAutoStepEnabled = false;
    Serial.printf("[CONST] hold_step_ms=%.3f (manual)\n", static_cast<double>(constRunStepUs) / 1000.0);
    return;
  }

  if (trimmed.startsWith("CONSTDIR ")) {
    const int requested = trimmed.substring(9).toInt();
    constRunDirection = (requested >= 0) ? 1 : -1;
    Serial.printf("[CONST] hold_direction=%d\n", static_cast<int>(constRunDirection));
    return;
  }

  if (trimmed.startsWith("CONSTPP ")) {
    const int requested = trimmed.substring(8).toInt();
    constPolePairs = static_cast<uint8_t>(constrain(requested, 1, 30));
    if (constAutoStepEnabled) {
      constTargetStepUs = stepUsFromRpm(holdRpm, constPolePairs);
      constRunStepUs = constTargetStepUs;
    }
    Serial.printf("[CONST] pole_pairs=%u\n", static_cast<unsigned int>(constPolePairs));
    return;
  }

  if (trimmed.startsWith("CONSTAUTO ")) {
    const int requested = trimmed.substring(10).toInt();
    constAutoStepEnabled = (requested != 0);
    if (constAutoStepEnabled) {
      constTargetStepUs = stepUsFromRpm(holdRpm, constPolePairs);
      constRunStepUs = constTargetStepUs;
    } else {
      constTargetStepUs = constRunStepUs;
    }
    Serial.printf("[CONST] auto_step=%d target_step_ms=%.3f\n",
                  constAutoStepEnabled ? 1 : 0,
                  static_cast<double>(constTargetStepUs) / 1000.0);
    return;
  }

  if (trimmed.startsWith("CONSTMS ")) {
    const int requested = trimmed.substring(8).toInt();
    constRunMaxMs = static_cast<uint32_t>(constrain(requested, 0, 600000));
    if (constRunMaxMs == 0U) {
      Serial.println("[CONST] timeout disabled");
    } else {
      Serial.printf("[CONST] timeout_ms=%lu\n", static_cast<unsigned long>(constRunMaxMs));
    }
    return;
  }

  if (trimmed.startsWith("CONSTMODE ")) {
    const String mode = trimmed.substring(10);
    if (mode.equalsIgnoreCase("SINE")) {
      constSineMode = true;
      constDirectSineMode = false;
      motor.foc_modulation = FOCModulationType::SinePWM;
      motor.voltage_limit = constActiveVoltage;
      stopPhaseTest();
      Serial.println("[CONST] mode=sine");
      return;
    }
    if (mode.equalsIgnoreCase("DSINE")) {
      constSineMode = true;
      constDirectSineMode = true;
      motor.foc_modulation = FOCModulationType::SinePWM;
      motor.voltage_limit = constActiveVoltage;
      stopPhaseTest();
      Serial.println("[CONST] mode=dsine (canonical open-loop)");
      return;
    }
    if (mode.equalsIgnoreCase("TRAP")) {
      constSineMode = false;
      constDirectSineMode = false;
      motor.foc_modulation = FOCModulationType::Trapezoid_120;
      motor.voltage_limit = constActiveVoltage;
      stopPhaseTest();
      Serial.println("[CONST] mode=trap");
      return;
    }
    Serial.println("[CONST] mode invalid. Use CONSTMODE SINE|DSINE|TRAP");
    return;
  }

  if (trimmed.startsWith("PHASEMAP ")) {
    const int requested = trimmed.substring(9).toInt();
    phaseMapMode = static_cast<uint8_t>(constrain(requested, 0, 5));
    Serial.printf("[FOC] phase_map=%u\n", static_cast<unsigned int>(phaseMapMode));
    return;
  }

  if (trimmed.startsWith("KICKV ")) {
    const float requested = trimmed.substring(6).toFloat();
    startupKickVoltage = constrain(requested, 0.5f, MAX_SAFE_OPEN_LOOP_VOLTAGE);
    Serial.printf("[CONST] kick_voltage=%.2fV\n", startupKickVoltage);
    return;
  }

  if (trimmed.startsWith("KICKSTEP ")) {
    const float requestedMs = trimmed.substring(9).toFloat();
    const float clampedMs = constrain(requestedMs, 1.0f, 500.0f);
    startupKickStepUs = static_cast<uint32_t>(clampedMs * 1000.0f);
    Serial.printf("[CONST] kick_step_ms=%.2f\n", clampedMs);
    return;
  }

  if (trimmed.startsWith("KICKMS ")) {
    const int requested = trimmed.substring(7).toInt();
    startupKickMs = static_cast<uint16_t>(constrain(requested, 0, 6000));
    Serial.printf("[CONST] kick_duration_ms=%u\n", static_cast<unsigned int>(startupKickMs));
    return;
  }

  if (trimmed.startsWith("KICKDIR ")) {
    const int requested = trimmed.substring(8).toInt();
    startupKickDirection = (requested >= 0) ? 1 : -1;
    Serial.printf("[CONST] kick_direction=%d\n", static_cast<int>(startupKickDirection));
    return;
  }

  if (trimmed.startsWith("RAMPMS ")) {
    const int requested = trimmed.substring(7).toInt();
    constRampDurationMs = static_cast<uint16_t>(constrain(requested, 0, 30000));
    Serial.printf("[CONST] ramp_duration_ms=%u\n", static_cast<unsigned int>(constRampDurationMs));
    return;
  }

  if (trimmed.startsWith("RAMPSTART ")) {
    const float requestedMs = trimmed.substring(10).toFloat();
    const float clampedMs = constrain(requestedMs, 0.5f, 200.0f);
    constRampStartStepUsMin = static_cast<uint32_t>(clampedMs * 1000.0f);
    Serial.printf("[CONST] ramp_start_step_ms=%.2f\n", clampedMs);
    return;
  }

  if (trimmed.equalsIgnoreCase("PTEST ON")) {
    startupKickActive = false;
    phaseTestEnabled = true;
    phaseTestStartedMs = millis();
    phaseTestLastStepUs = 0;
    phaseTestState = 0;
    Serial.println("[PTEST] started");
    return;
  }

  if (trimmed.equalsIgnoreCase("PTEST OFF")) {
    stopPhaseTest();
    Serial.println("[PTEST] stopped");
    return;
  }

  if (trimmed.equalsIgnoreCase("STATUS")) {
      Serial.printf("[FOC] status gate=%d oc_latch=%d rpm=%.1f vlim=%.2fV ilim=%.2fA enpol=%s phasemap=%u hold=%d holdmode=%s hold_rpm=%.1f holdv=%.2f activev=%.2f vramp=%d holdstep_ms=%.3f holdtarget_ms=%.3f holddir=%d holdpp=%u holdauto=%d kick=%d kickv=%.2f kickstep_ms=%.2f kickms=%u kickdir=%d rampstart_ms=%.2f rampms=%u ptest=%d pv=%.2f step_ms=%.3f dir=%d\n",
                  gateEnabled ? 1 : 0,
                  overCurrentLatched ? 1 : 0,
                  targetRpm,
                  commandedVoltageLimit,
                  currentTripA,
                  gateActiveHigh ? "high" : "low",
            static_cast<unsigned int>(phaseMapMode),
                  holdModeEnabled ? 1 : 0,
                  holdModeName(),
                  holdRpm,
                  constRunVoltage,
        constActiveVoltage,
        constVoltageRampActive ? 1 : 0,
                  static_cast<double>(constRunStepUs) / 1000.0,
                  static_cast<double>(constTargetStepUs) / 1000.0,
                  static_cast<int>(constRunDirection),
                  static_cast<unsigned int>(constPolePairs),
                  constAutoStepEnabled ? 1 : 0,
                  startupKickActive ? 1 : 0,
                  startupKickVoltage,
                  static_cast<double>(startupKickStepUs) / 1000.0,
                  static_cast<unsigned int>(startupKickMs),
                  static_cast<int>(startupKickDirection),
                  static_cast<double>(constRampStartStepUsMin) / 1000.0,
                  static_cast<unsigned int>(constRampDurationMs),
                  phaseTestEnabled ? 1 : 0,
                  phaseTestVoltage,
                  static_cast<double>(phaseTestStepUs) / 1000.0,
                  static_cast<int>(phaseTestDirection));
    return;
  }

  if (trimmed.equalsIgnoreCase("CONST OFF")) {
    holdModeEnabled = false;
    startupKickActive = false;
    constVoltageRampActive = false;
    constRunStartedMs = 0;
    stopPhaseTest();
    forceGateOff("const off");
    Serial.println("[CONST] disabled");
    return;
  }

  if (trimmed.startsWith("CONST ")) {
    const float requested = trimmed.substring(6).toFloat();
    startConstantMode(requested);
    return;
  }

  if (trimmed.startsWith("RPM ")) {
    const float parsed = trimmed.substring(4).toFloat();
    targetRpm = parsed;
    Serial.printf("[FOC] target_rpm=%.1f\n", targetRpm);
    return;
  }

  Serial.println("[FOC] unknown command. Use: ENABLE | DISABLE | RPM <value> | STOP | ZERO_CS | VOLT <0.5..24.0> | ILIM <0.30..3.00> | ENPOL <0|1> | PHASEMAP <0..5> | CONSTMODE SINE|DSINE|TRAP | CONST <rpm>|CONST OFF | CONSTV <0.5..24.0> | CONSTSTEP <0.5..300 ms> | CONSTDIR <-1|1> | CONSTPP <1..30> | CONSTAUTO <0|1> | CONSTMS <0..600000> | KICKV <0.5..24.0> | KICKSTEP <1..500 ms> | KICKMS <0..6000> | KICKDIR <-1|1> | RAMPSTART <0.5..200 ms> | RAMPMS <0..30000> | PTEST ON|OFF | PTESTV <0.5..2.0> | PTESTSTEP <1..300 ms> | PTESTDIR <-1|1> | STATUS");
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(300);

  if (PIN_GATE_ENABLE >= 0) {
    pinMode(PIN_GATE_ENABLE, OUTPUT);
    setGateState(false);
  }

  if (PIN_DRIVER_FAULT >= 0) {
    pinMode(PIN_DRIVER_FAULT, INPUT_PULLUP);
  }

  pinMode(PIN_VBUS_MEASURE, INPUT);
  pinMode(PIN_CS_A, INPUT);
  pinMode(PIN_CS_B, INPUT);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  calibrateCurrentOffsets();

  driver.voltage_power_supply = SUPPLY_VOLTAGE;
  driver.init();

  motor.linkDriver(&driver);
  motor.controller = MotionControlType::velocity_openloop;
  motor.foc_modulation = FOCModulationType::Trapezoid_120;
  motor.voltage_limit = commandedVoltageLimit;
  motor.velocity_limit = VELOCITY_LIMIT_RAD_S;
  motor.current_limit = currentTripA;
  motor.init();
  motor.enable(); // required: setPhaseVoltage() early-returns if !motor.enabled

  Serial.println();
  Serial.println("PicklePump ESP32 FOC SimpleFOC bring-up");
  Serial.printf("[FOC] pwm=(%d,%d,%d) en=%d fault=%d\n", PIN_PWM_U, PIN_PWM_V, PIN_PWM_W, PIN_GATE_ENABLE, PIN_DRIVER_FAULT);
  Serial.printf("[FOC] limits: supply=%.1fV voltage_limit=%.2fV vel_limit=%.2f rad/s current_trip=%.2fA\n", SUPPLY_VOLTAGE, commandedVoltageLimit, VELOCITY_LIMIT_RAD_S, currentTripA);
  Serial.printf("[SENSE] current offsets: A=%.3fV B=%.3fV\n", csOffsetAV, csOffsetBV);
  Serial.println("[FOC] serial commands: ENABLE | DISABLE | RPM <value> | STOP | ZERO_CS | VOLT <0.5..24.0> | ILIM <0.30..3.00> | ENPOL <0|1> | PHASEMAP <0..5> | CONSTMODE SINE|DSINE|TRAP | CONST <rpm>|CONST OFF | CONSTV <0.5..24.0> | CONSTSTEP <0.5..300 ms> | CONSTDIR <-1|1> | CONSTPP <1..30> | CONSTAUTO <0|1> | CONSTMS <0..600000> | KICKV <0.5..24.0> | KICKSTEP <1..500 ms> | KICKMS <0..6000> | KICKDIR <-1|1> | RAMPSTART <0.5..200 ms> | RAMPMS <0..30000> | PTEST ON|OFF | PTESTV <0.5..2.0> | PTESTSTEP <1..300 ms> | PTESTDIR <-1|1> | STATUS");
  Serial.println("[SENSE] phase current reading is low-bandwidth averaged; rely on PSU current-limit for first spin safety");
  Serial.println("[FOC] output starts disabled for safe sensing tests");
}

void loop() {
  uint32_t now = millis();
  uint32_t nowUs = micros();
  readSerialCommands();
  // Commands can update timestamps (e.g. CONST start) during this same loop iteration.
  // Refresh now/nowUs to avoid elapsed-time underflow in timeout/ramp checks.
  now = millis();
  nowUs = micros();

  if (PIN_DRIVER_FAULT >= 0 && digitalRead(PIN_DRIVER_FAULT) == LOW) {
    holdModeEnabled = false;
    startupKickActive = false;
    stopPhaseTest();
    forceGateOff("driver fault input");
  }

  if ((now - lastProtectionSampleMs) >= 20U) {
    lastProtectionSampleMs = now;
    const SensorSnapshot fast = sampleSensors(8);
    lastAbsPhaseCurrentA = max(fabsf(fast.currentA), fabsf(fast.currentB));
    if (gateEnabled && (fabsf(fast.currentA) > currentTripA || fabsf(fast.currentB) > currentTripA)) {
      overCurrentLatched = true;
      holdModeEnabled = false;
      startupKickActive = false;
      stopPhaseTest();
      forceGateOff("overcurrent trip");
      Serial.printf("[SAFE] trip ia=%.2fA ib=%.2fA limit=%.2fA\n", fast.currentA, fast.currentB, currentTripA);
    }
  }

  if (startupKickActive && (now - startupKickStartedMs) >= startupKickMs) {
    startupKickActive = false;
    enterConstHoldStage(now, true);
  }

  if (holdModeEnabled && gateEnabled && constRunMaxMs > 0U && constRunStartedMs > 0U) {
    if ((now - constRunStartedMs) >= constRunMaxMs) {
      holdModeEnabled = false;
      startupKickActive = false;
      constVoltageRampActive = false;
      constRunStartedMs = 0;
      stopPhaseTest();
      forceGateOff("const timeout");
      Serial.println("[CONST] timeout -> stopped");
    }
  }

  if (holdModeEnabled && gateEnabled && constVoltageRampActive && !startupKickActive) {
    const uint32_t elapsed = now - constVoltageRampStartedMs;
    if (elapsed >= constVoltageRampDurationMs) {
      constActiveVoltage = constRunVoltage;
      constVoltageRampActive = false;
      Serial.printf("[CONST] voltage ramp complete -> v=%.2f\n", constActiveVoltage);
    } else {
      const float progress = static_cast<float>(elapsed) / static_cast<float>(constVoltageRampDurationMs);
      constActiveVoltage = constRampStartVoltage + progress * (constRunVoltage - constRampStartVoltage);
    }

    motor.voltage_limit = constActiveVoltage;
  }

  if (holdModeEnabled && gateEnabled && constSineRampActive && !startupKickActive) {
    if (now < constSineRampStartedMs) {
      // Delay period not yet elapsed; hold at start RPM
      targetRpm = constSineRampStartRpm;
    } else {
      const uint32_t elapsed = now - constSineRampStartedMs;
      if (elapsed >= constRampDurationMs) {
        targetRpm = holdRpm;
        constSineRampActive = false;
        Serial.printf("[CONST] speed ramp complete -> rpm=%.1f\n", holdRpm);
      } else {
        const float progress = static_cast<float>(elapsed) / static_cast<float>(constRampDurationMs);
        targetRpm = constSineRampStartRpm + progress * (holdRpm - constSineRampStartRpm);
      }
    }
  }

  if (holdModeEnabled && phaseTestEnabled && constRampActive && !startupKickActive) {
    if (constTrapCtrlLastMs == 0U) {
      constTrapCtrlLastMs = now;
    }

    const float dt = static_cast<float>(now - constTrapCtrlLastMs) * 0.001f;
    constTrapCtrlLastMs = now;

    const float rampSec = max(0.5f, static_cast<float>(constRampDurationMs) * 0.001f);
    const float accelStepUsPerSec = max(50.0f, static_cast<float>(constRampStartStepUs - constTargetStepUs) / rampSec);
    const float decelStepUsPerSec = accelStepUsPerSec * 3.0f;
    const float guardA = currentTripA * CONST_SINE_GUARD_FRAC;

    float stepUsF = static_cast<float>(phaseTestStepUs);
    if (lastAbsPhaseCurrentA >= guardA) {
      // Load spike means rotor is slipping behind field: slow commutation immediately.
      stepUsF += decelStepUsPerSec * dt;
    } else {
      stepUsF -= accelStepUsPerSec * dt;
    }

    stepUsF = constrain(stepUsF, static_cast<float>(constTargetStepUs), static_cast<float>(constRampStartStepUs));
    phaseTestStepUs = static_cast<uint32_t>(stepUsF);

    if (phaseTestStepUs <= (constTargetStepUs + 2U)) {
      phaseTestStepUs = constTargetStepUs;
      constRampActive = false;
      Serial.printf("[CONST] ramp complete -> step_us=%lu\n", static_cast<unsigned long>(constTargetStepUs));
    }
  }

  if (phaseTestEnabled) {
    if (!holdModeEnabled && (now - phaseTestStartedMs) > PHASE_TEST_MAX_RUN_MS) {
      stopPhaseTest();
      forceGateOff("phase test timeout");
      Serial.println("[PTEST] timeout -> stopped");
    } else if ((nowUs - phaseTestLastStepUs) >= phaseTestStepUs) {
      phaseTestLastStepUs = nowUs;
      applyPhaseTestStep();
      int next = static_cast<int>(phaseTestState) + static_cast<int>(phaseTestDirection);
      if (next > 5) {
        next = 0;
      } else if (next < 0) {
        next = 5;
      }
      phaseTestState = static_cast<uint8_t>(next);
    }
  } else {
    if (holdModeEnabled && gateEnabled && !constSineRampActive) {
      targetRpm = holdRpm;
    }
    // DSINE hold: use custom direct-sine path so PHASEMAP works and we bypass
    // SimpleFOC's internal enabled-flag guard on setPhaseVoltage().
    // Guard on holdModeEnabled: without it, a stale constActiveVoltage from a
    // previous run would create a DC short across the coils between ENABLE and CONST.
    if (constSineMode && constDirectSineMode && holdModeEnabled) {
      applyDirectSinePwm();
    } else {
      applyTarget();
    }
  }

  if (now - lastHeartbeatMs >= 1000) {
    lastHeartbeatMs = now;
    const SensorSnapshot s = sampleSensors(32);
    Serial.printf(
      "[FOC] up=%lu gate=%d oc_latch=%d rpm=%.1f vin=%.2fV ia=%.2fA ib=%.2fA raw(v=%u a=%u b=%u)\n",
        static_cast<unsigned long>(now),
        gateEnabled ? 1 : 0,
      overCurrentLatched ? 1 : 0,
        targetRpm,
        s.busVoltage,
        s.currentA,
        s.currentB,
        static_cast<unsigned int>(s.rawVin),
        static_cast<unsigned int>(s.rawCsA),
        static_cast<unsigned int>(s.rawCsB));
  }
}
