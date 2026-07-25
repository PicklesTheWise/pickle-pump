# Test And Validation Pipeline

## 1) Bench Dry Tests
- No water load, current-limited supply, scope and thermal probes attached.
- Verify boot safety defaults and watchdog reset behavior.
- Sweep setpoint ramps and validate fault detection thresholds.

## 2) Controlled Wet Tests
- Start with conservative rpm/current caps.
- Increase limits in controlled increments while logging thermal rise.
- Validate stall behavior under realistic disturbances.
- Validate UPS low-voltage protection behavior separately from controller alarm expectations.

## 3) Long Soak Tests
- 24h and 72h stability runs for thermal and reconnect resilience.
- Power-cycle and broker-restart scenarios to validate recovery.

## 4) Regression Tests
- Contract tests for command/telemetry/alarm schema compatibility.
- Backend API tests for command validation and alarm workflows.
- HA and frontend integration tests for control and state fidelity.

## 5) Current Sweep Capture
- Reuse firmware `CALIBRATE_BASELINE` sweep and capture per-step current stats with:
	- `python scripts/capture_current_sweep.py --port COM15 --baud 115200`
- Script writes a CSV in `docs/validation/` with duty, RPM average, and current stats.
