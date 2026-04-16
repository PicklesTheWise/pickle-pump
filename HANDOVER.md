# Pickle Pump Handover Notes

Date: 2026-04-06

## 1) Scope And Goal
Build a fully local, cloud-free pump controller stack with deterministic control, telemetry, and safety behavior.

Current integration direction is:
- ReefNet over WebSocket only for this project.
- Home Assistant control/entities are handled by the main PickleReef controller (not this project).

## 2) What Was Created
Project root scaffold was created as a sibling workspace folder:
- controller/: PlatformIO firmware skeleton for MKS-ESP32FOC target workflow
- contracts/jsonschema/: versioned command, telemetry, and alarm schemas
- backend/: FastAPI service scaffold + ReefNet WebSocket bridge skeleton
- frontend/: placeholder docs for local UI scope
- ha/: now marked as reference-only (HA is out of scope here)
- docs/: architecture, protocol, safety, validation, migration plans

## 3) Architecture Decisions Captured
- Local-only control loop, no cloud dependency.
- Primary transport: ReefNet WebSocket.
- Protocol envelope includes version, msg_type, timestamp_ms, payload.
- Explicit fault model is documented (overcurrent, stall, overtemp, undervoltage, sensor fault, comms timeout, invalid config).
- Firmware has safe-state behavior on command timeout and limit violations.

## 4) Important Files To Start With
- README.md: top-level project orientation and decisions
- controller/src/main.cpp: firmware loop skeleton with command parsing and safety checks
- controller/include/app_config.h: default safety/config limits
- contracts/jsonschema/*.json: protocol contract baselines
- backend/src/main.py: API entrypoint
- backend/src/reefnet_bridge.py: WebSocket integration skeleton
- docs/protocol/reefnet-websocket.md: WebSocket handshake/message notes
- docs/migration/staged-cutover.md: shadow mode and staged cutover
- docs/validation/test-pipeline.md: dry/wet/soak/regression testing flow

## 5) Current Implementation Status
Firmware:
- Boots, tracks command timeout, applies safe-state fallback.
- Placeholder telemetry generation exists.
- Serial test command parsing exists (SET_RPM, STOP) as temporary ingress.
- Real motor control loop and real sensor IO are not implemented yet.

Backend:
- FastAPI scaffold with /health, /telemetry/latest, /alarms/latest, /command.
- ReefNet WebSocket bridge now includes bounded reconnect backoff and heartbeat/receive timeout handling.
- Runtime schema validation is wired for outbound command envelopes and inbound telemetry/alarm envelopes.
- Durable persistence is still not complete.

Protocol/Contracts:
- v1 JSON schemas exist for command, telemetry, and alarm envelopes.
- Versioning strategy documented.

Frontend/HA:
- Frontend is intentionally placeholder-only.
- HA integration intentionally deferred to PickleReef main controller.

## 6) Known Gaps And Risks
- Motor control algorithm internals still need implementation and tuning for your exact pump/motor/driver electrical characteristics.
- Sensor scaling/calibration (current, voltage, temperature) is still placeholder.
- ReefNet exact payload field compatibility may need an adapter once the authoritative spec is confirmed.
- Backend reconnection behavior for WebSocket drops needs production-hardening.
- Latching alarm + acknowledgment + recovery workflow is documented but not fully wired in code.
- Safety limits are defaults only and must be bench-validated before wet tests.

## 7) First 10 Tasks (Recommended Order)
1. Confirm motor type and choose initial control mode path (BLDC strategy first, FOC later gate).
2. Replace firmware placeholder telemetry with real ADC/sensor readings and calibration constants.
3. Implement real control loop and enforce hard safety limits in-loop.
4. Replace serial command ingress with actual ReefNet/WebSocket command ingress path.
5. Add protocol validator in backend against contracts/jsonschema for all inbound/outbound messages.
6. Add WebSocket reconnect with bounded backoff and heartbeat/timeout handling.
7. Implement alarm lifecycle: raise, latch, acknowledge, recover.
8. Add persistence for config/safe defaults and migration-safe config versioning.
9. Execute dry bench tests and tune conservative limits.
10. Run controlled wet tests and then long soak tests before cutover.

## 8) Suggested Near-Term Bench Limits (Conservative Starting Point)
- maxCurrentA: 2.5 A
- maxVoltageV: 26.0 V
- minVoltageV: 10.5 V
- maxTempC: 70 C
- maxRpm: 4200
- maxDutyPercent: 80

These are starter defaults only. Tune after hardware characterization.

## 9) Dev Run Notes
Backend (after creating a Python env and installing backend/requirements.txt):
- Run: uvicorn src.main:app --host 0.0.0.0 --port 8080 --reload

Controller:
- PlatformIO project is under controller/
- Build/upload config is in controller/platformio.ini

## 10) Migration Plan Summary
- Phase 0: Shadow mode telemetry alongside existing setup
- Phase 1: Manual local control cutover
- Phase 2: Scheduled/automation cutover
- Phase 3: Full local operation, keep rollback path until soak criteria are met

## 11) Handover Checklist
- [ ] Confirm ReefNet server endpoint and auth model
- [ ] Confirm pump electrical envelope (startup current, sustained load, thermal envelope)
- [ ] Confirm exact motor control strategy (BLDC now vs FOC now)
- [ ] Confirm alarm severity/ack policies used by PickleReef orchestration
- [ ] Confirm final protocol field names and units used across stack
- [ ] Complete bench validation before any water-loaded testing
