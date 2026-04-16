# Explicit Fault Model

## Fault Classes
- Electrical: overcurrent, undervoltage, reverse polarity event.
- Mechanical: stall or abnormal drag.
- Thermal: controller or motor overtemperature.
- Sensor: ADC out-of-range, disconnected probe, invalid calibration.
- Comms: command timeout, malformed payload, protocol version mismatch.

## Fault Attributes
- code: stable machine-readable identifier.
- severity: info, warning, critical.
- active: true while fault condition persists.
- ack_required: whether operator acknowledgment is required.
- recovery_hint: deterministic next action.

## Latching Policy
- Critical faults latch until operator acknowledgment and health checks pass.
- Warning faults can auto-clear if condition resolves and hysteresis is met.
