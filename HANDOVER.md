# Pickle Pump Handover Notes

Date: 2026-07-25

## 1) Scope And Goal
Build a fully local, cloud-free pump controller stack with deterministic control, telemetry, and safety behavior.

Current integration direction is:
- ReefNet over WebSocket only for this project.
- Home Assistant control/entities are handled by the main PickleReef controller (not this project).

## 2) What Was Created
Project root scaffold, now with real working components layered on top:
- controller/: Waveshare ESP32-S3 firmware — combined pump + flow controller, **in service and hardware-validated** (touch and flow confirmed working on real hardware). Currently mid-migration to the Waveshare 2.8 touch board (Phase 1 of 6 — see `docs/migration/waveshare-2.8-checklist.md`).
- firmware/esp32-foc-mega/: separate, parallel Makerbase MKS-ESP32FOC bring-up firmware (SimpleFOC-based, own serial CLI). Real and working as a standalone motor driver, not yet integrated with the shared WebSocket protocol.
- contracts/jsonschema/: versioned command, telemetry, and alarm schemas (currently missing the `flow_deviation` alarm code that firmware already emits).
- backend/: FastAPI service + ReefNet WebSocket bridge — **real and working**, not a scaffold (reconnect backoff/jitter, schema validation, telemetry/alarm buffering).
- frontend/: still placeholder-only, no code yet.
- ha/: reference-only (HA is out of scope here); has minimal real content under `ha/helpers/` and `ha/mqtt/`.
- docs/: architecture, protocol, safety, validation, migration plans.

## 3) Architecture Decisions Captured
- Local-only control loop, no cloud dependency.
- Primary transport: ReefNet WebSocket.
- Protocol envelope includes protocol/module_id/submodule_id/type/sent_at/payload (firmware) — backend's `ReefnetBridge` currently expects/emits `version`/`msg_type`/`timestamp_ms`/`payload` instead; this key mismatch (`type` vs `msg_type`) needs reconciling (see Known Gaps).
- Explicit fault model is documented (overcurrent, stall, overtemp, sensor fault, comms timeout, invalid config). Undervoltage is UPS-managed and deprecated in controller alarm emissions.
- Firmware has safe-state behavior on command timeout and limit violations.
- Pump control uses linear PWM by speed percent (30-100%), not RPM-target control. RPM-ratio-based dry-run detection was intentionally removed in favor of a wet/dry current-baseline calibration routine (`CALIBRATE_BASELINE`/`CALIBRATE_ABORT`).

## 4) Important Files To Start With
- README.md: top-level project orientation and decisions
- controller/src/main.cpp: firmware — pump/flow control, WebSocket client, LVGL/LovyanGFX UI, calibration workflow
- controller/include/app_config.h: default safety/config limits
- controller/include/protocol_types.h: wire-level command/telemetry structs and fault bits
- contracts/jsonschema/*.json: protocol contract baselines
- backend/src/main.py: API entrypoint
- backend/src/reefnet_bridge.py: WebSocket bridge (real, working)
- docs/protocol/reefnet-websocket.md: WebSocket handshake/message notes
- docs/protocol/websocket-message-inventory.md: current firmware message inventory
- docs/migration/waveshare-2.8-checklist.md: current migration phase/status
- docs/migration/session-handover-2026-04-19.md: most recent session handover detail
- docs/validation/test-pipeline.md: dry/wet/soak/regression testing flow

## 5) Current Implementation Status
Firmware (controller/, Waveshare ESP32-S3):
- Boots, runs the touch UI (LVGL + LovyanGFX), and drives the pump via real PWM/tach/flow-pulse IO — **not placeholder telemetry**.
- Touch input works but still reads the touch controller via legacy I2C register reads; the proper CST328 driver port is still pending.
- INA226 current/voltage sensing is not wired up yet — those telemetry fields are still placeholder values.
- Calibration workflow (wet/dry current baseline per PWM duty step) is implemented and validated; a serial command path (`SET_PWM`, `SET_RPM`, `CALIBRATE_*`, `I2C_SCAN`) still exists alongside the WebSocket path.
- Real motor control for the *separate* MKS-ESP32FOC board (firmware/esp32-foc-mega/) exists and works standalone (open-loop/sensorless BLDC, overcurrent protection) but has no shared-protocol integration yet.

Backend:
- FastAPI app with `/health`, `/telemetry/latest`, `/alarms/latest`, `/command` — **real, working**, not a scaffold.
- ReefNet WebSocket bridge has real exponential-backoff-with-jitter reconnect, idle receive-timeout detection, and schema validation on inbound telemetry/alarm before dispatch.
- Currently only routes inbound messages keyed by `msg_type`; needs to handle firmware's `type` key (see Known Gaps).
- Durable persistence beyond the in-memory ring buffers is still not implemented.

Protocol/Contracts:
- v1 JSON schemas exist for command, telemetry, and alarm envelopes.
- Schema is missing the `flow_deviation` alarm code firmware already emits.
- Firmware's actual message set is broader than the documented contracts: `hello`, `status`, `config`, `module_manifest`, `telemetry`, `alarm`, inbound `control`/`command` (see `docs/protocol/websocket-message-inventory.md`).

Frontend/HA:
- Frontend is still placeholder-only (no code).
- HA integration intentionally deferred to the main PickleReef controller.

## 6) Known Gaps And Risks
- Touch driver: still legacy I2C register reads; needs proper CST328 porting/validation and a pin-conflict check against pump/flow IO.
- INA226 current/voltage integration is not implemented; downstream current/voltage telemetry and any current-based interlocks are not yet real.
- Unified flow + pump telemetry/status data model (flow_lpm, pulse_rate_hz, total_liters alongside pump state) is not built yet.
- WebSocket contract drift: firmware keys frames by `type`, backend bridge currently routes by `msg_type` for telemetry/alarm — frames may be silently dropped until reconciled.
- `alarm.v1.schema.json` doesn't yet include `flow_deviation`.
- `controller/boards/waveshare-touch-2.8.json` targets a different MCU/pinout/touch controller than what `platformio.ini` + `controller/include/waveshare_lgfx.h` actually build; it's currently unused/aspirational, not the live board config.
- 4-tab UI (Gauges, Pump PWM, Feed, Schedule) is not implemented — UI currently boots with bring-up enabled but tab buildout is still pending.
- MKS-ESP32FOC firmware pin mapping is schematic-derived and still needs cross-checking against board silkscreen before sustained spin tests; it has no shared-protocol integration yet.
- Open naming/design decisions (see `docs/migration/waveshare-2.8-checklist.md`): final module_id/submodule_id for the combined unit, one combined telemetry message vs. two payload sections, and alarm key naming for future flow interlock trips.

## 7) Next Tasks (Recommended Order)
1. Port the CST328 touch driver stack properly (from Pickle_Flow) and verify no pin conflicts with pump/flow IO.
2. Wire up INA226 current/voltage integration, replacing placeholder telemetry values.
3. Build the unified flow + pump status/telemetry data model.
4. Reconcile the `type`/`msg_type` key drift and validate the WebSocket contract (status/telemetry/alarm) against existing consumers.
5. Add `flow_deviation` to `alarm.v1.schema.json`.
6. Resolve the board.json vs. platformio.ini/waveshare_lgfx.h pinout mismatch (retire or correct `controller/boards/waveshare-touch-2.8.json`).
7. Build the 4-tab UI (Gauges → Pump PWM → Feed → Schedule).
8. Run Phase 6 validation: bench pin IO, WS reconnect stability, telemetry rates/fields, flow accuracy, current/voltage accuracy against reference meter.
9. Decide the open naming/design questions above (module_id/submodule_id, combined vs. split telemetry payload, flow-interlock alarm keys).
10. If/when the MKS-ESP32FOC board is folded into the main stack: verify its pinout against silkscreen, add closed-loop mode, and add command/telemetry handling aligned with the shared contracts.

## 8) Current Safety/Config Defaults (controller/include/app_config.h)
- maxCurrentA: 2.5 A
- maxVoltageV: 26.0 V
- minVoltageV: 10.5 V (legacy config field; controller-side undervoltage alarm path is disabled — UPS handles it)
- maxTempC: 70 C
- maxRpm: 4200
- maxDutyPercent: 100
- commandTimeoutMs: 2000
- telemetryPeriodMs: 250
- rampRateRpmPerSec: 900

These are the values currently in code; re-validate against hardware before relying on them as hard safety limits.

## 9) Dev Run Notes
Backend (after creating a Python env and installing backend/requirements.txt):
- Run: uvicorn src.main:app --host 0.0.0.0 --port 8080 --reload

Controller:
- PlatformIO project is under controller/, active environment `waveshare28` in controller/platformio.ini.
- Flashing note: the VS Code Upload task intermittently reports a non-zero exit; `pio run --target upload --upload-port COM15` run directly in a terminal has worked reliably.

MKS-ESP32FOC (separate project):
- PlatformIO project is under firmware/esp32-foc-mega/, dedicated `mks_esp32_foc` environment.
- Run `pio run` / `pio device monitor -b 115200` from that folder; see its README for the serial command set.

## 10) Migration Plan Summary
Two migration efforts are currently tracked:

**Waveshare 2.8 board + combined pump/flow unit** (`docs/migration/waveshare-2.8-checklist.md`) — currently Phase 1 of 6:
- Phase 1: Board and pin migration (pins remapped, LovyanGFX display running; CST328 touch port still pending) — in progress.
- Phase 2: Sensor integration (INA226) — not started.
- Phase 3: Unified pump+flow data model — not started.
- Phase 4: WebSocket contract preservation/validation — not started.
- Phase 5: 4-tab UI buildout — not started.
- Phase 6: Bench/wet validation — not started.

**Operational cutover** (original shadow-mode plan, still applicable once the above is done):
- Phase 0: Shadow mode telemetry alongside existing setup
- Phase 1: Manual local control cutover
- Phase 2: Scheduled/automation cutover
- Phase 3: Full local operation, keep rollback path until soak criteria are met

## 11) Handover Checklist
- [ ] Port CST328 touch driver properly and verify no pin conflicts (Waveshare migration Phase 1 remainder)
- [ ] Wire up INA226 current/voltage integration (Phase 2)
- [ ] Build unified flow + pump telemetry/status model (Phase 3)
- [ ] Reconcile `type`/`msg_type` key drift and validate WS contract against existing consumers (Phase 4)
- [ ] Build 4-tab UI (Phase 5)
- [ ] Run bench/wet validation pass (Phase 6)
- [ ] Decide final module_id/submodule_id naming for the combined unit
- [ ] Decide combined vs. split telemetry payload structure
- [ ] Decide alarm key naming for future flow interlock trips
- [ ] Add `flow_deviation` to `alarm.v1.schema.json`
- [ ] Resolve `controller/boards/waveshare-touch-2.8.json` vs. actual platformio.ini/waveshare_lgfx.h pinout mismatch
