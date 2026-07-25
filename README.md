# Pickle Pump

Local-first pump controller stack for deterministic control, telemetry, and safety without cloud dependencies.

## Hardware Targets
- **Waveshare ESP32-S3-Touch-LCD-2.8** — the combined pump + flow controller (`controller/`). **In service and hardware-validated**: touch input and flow pulse counting are confirmed working on real hardware. This board runs its own PWM/tach pump control directly (no separate FOC driver board in the loop) plus the touch UI, and is the thing this repo is actively developed against day to day.
- **Makerbase MKS-ESP32FOC** — a separate, parallel motor-driver bring-up (`firmware/esp32-foc-mega/`). Real SimpleFOC-based sensorless/open-loop BLDC firmware with its own serial CLI (`RPM`, `ENABLE`, `CONST`, overcurrent protection, phase-test mode). Intended for a different pump (return-pump use case) and is **not yet wired into the shared WebSocket protocol/contracts** — it's an independent PlatformIO project at this stage, still in bring-up/tuning.

## Project Goals
- Replace cloud-dependent pump control with fully local control loops.
- Enforce deterministic safety behavior at firmware and backend levels.
- Provide robust telemetry and alarm workflows for the backend and local UI. (Home Assistant entity exposure is explicitly out of scope for this project — see below.)

## Monorepo Layout
- `controller/` — Waveshare ESP32-S3 firmware: combined pump + flow control, LVGL/LovyanGFX touch UI, WebSocket telemetry/command client. **In service.** Currently mid-migration (Phase 1 of 6) to the Waveshare 2.8 board — see `docs/migration/waveshare-2.8-checklist.md`.
- `firmware/esp32-foc-mega/` — Makerbase MKS-ESP32FOC bring-up firmware. Real and working as a standalone serial-controlled motor driver, but a separate track, not yet protocol-integrated with the rest of the stack.
- `contracts/jsonschema/` — Versioned protocol schemas for commands, telemetry, and alarms. Known to be slightly behind current firmware (see Known Gaps).
- `backend/` — FastAPI service + ReefNet WebSocket bridge (`backend/src/reefnet_bridge.py`). **Real and working**: reconnect with exponential backoff + jitter, schema-validated inbound telemetry/alarm, `/health`, `/telemetry/latest`, `/alarms/latest`, `POST /command`.
- `frontend/` — Still placeholder-only (scope/stack notes in `frontend/README.md`, no code yet).
- `ha/` — Reference-only Home Assistant discovery/topic notes (`ha/helpers/topics.md`, `ha/mqtt/discovery_examples.yaml`). HA control/entity ownership belongs to the main PickleReef controller, not this project.
- `docs/` — Architecture, protocol, fault model, validation, and migration plans.

## Default Architecture Decisions (can be changed)
- Transport: ReefNet WebSocket as the primary command/telemetry interface.
- Main PickleReef controller owns Home Assistant control and entity exposure.
- This project only publishes/consumes ReefNet-compatible WebSocket payloads.
- The Waveshare controller drives its pump directly via linear PWM by speed percent (30-100%); RPM-target-based control and RPM-ratio dry-run detection were both removed by request in favor of the simpler linear path plus a wet/dry current-baseline calibration routine (`CALIBRATE_BASELINE`).

## Known Gaps
- Touch input works but still goes through legacy I2C register reads; the proper CST328 driver port (from the Pickle_Flow reference implementation) is still pending.
- INA226 current/voltage sensing is not wired up yet — telemetry current/voltage fields are still placeholders.
- `contracts/jsonschema/alarm.v1.schema.json` doesn't yet include the `flow_deviation` alarm code that firmware already emits.
- Firmware envelopes key the message kind as `type`; the backend bridge's receive loop currently routes only on `msg_type` for telemetry/alarm — frames may be silently dropped until this is reconciled.
- `controller/boards/waveshare-touch-2.8.json` targets a different MCU/pinout/touch controller than what `platformio.ini` and `controller/include/waveshare_lgfx.h` actually build against; it's currently unused/aspirational rather than the live board definition.
- Unified flow telemetry model (flow_lpm, pulse_rate_hz, total_liters) and the combined pump+flow status payload are not built yet.
- The required 4-tab UI (Gauges → Pump PWM → Feed → Schedule) is not implemented yet — UI bring-up currently boots but tab buildout is Phase 5 work.

## Next Build Steps
Waveshare pump + flow controller (see `docs/migration/waveshare-2.8-checklist.md` for full phase detail):
1. Port the CST328 touch driver stack properly and verify no pin conflicts with pump/flow IO.
2. Wire up INA226 current/voltage integration to replace placeholder telemetry values.
3. Build the unified flow + pump status/telemetry data model.
4. Validate the WebSocket contract (status/telemetry/alarm) against existing consumers, and resolve the `type`/`msg_type` key drift.
5. Build out the 4-tab UI, then run the Phase 6 bench/wet validation pass (pin IO, reconnect stability, flow accuracy, current/voltage accuracy).

MKS-ESP32FOC motor driver (see `firmware/esp32-foc-mega/README.md`):
1. Confirm pin mapping against board silkscreen and finalize board profile.
2. Add closed-loop mode behind a feature gate.
3. Add command/telemetry packet handling aligned with the shared repo contracts, if/when this board is integrated into the main stack.
