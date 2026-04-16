# Test And Validation Pipeline

## 1) Bench Dry Tests
- No water load, current-limited supply, scope and thermal probes attached.
- Verify boot safety defaults and watchdog reset behavior.
- Sweep setpoint ramps and validate fault detection thresholds.

## 2) Controlled Wet Tests
- Start with conservative rpm/current caps.
- Increase limits in controlled increments while logging thermal rise.
- Validate stall and undervoltage behavior under realistic disturbances.

## 3) Long Soak Tests
- 24h and 72h stability runs for thermal and reconnect resilience.
- Power-cycle and broker-restart scenarios to validate recovery.

## 4) Regression Tests
- Contract tests for command/telemetry/alarm schema compatibility.
- Backend API tests for command validation and alarm workflows.
- HA and frontend integration tests for control and state fidelity.
