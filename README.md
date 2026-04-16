# Pickle Pump

Local-first pump controller stack for deterministic control, telemetry, and safety without cloud dependencies.

## Hardware Targets
- Motor controller: Makerbase MKS-ESP32FOC (ESP32 class)
- Screen/UI node: Waveshare ESP32-S3-Touch-LCD-2.8

## Project Goals
- Replace cloud-dependent pump control with fully local control loops.
- Enforce deterministic safety behavior at firmware and backend levels.
- Provide robust telemetry and alarm workflows for backend, Home Assistant, and UI.

## Monorepo Layout
- controller: Firmware for motor control and local command/telemetry API.
- contracts: Versioned protocol schemas for commands, telemetry, and alarms.
- backend: Local orchestration, validation, persistence, and integration gateway.
- frontend: Local UI controls and history views.
- ha: Home Assistant discovery/state mapping and helper templates.
- docs: Architecture, protocol, safety, validation, and migration plans.

## Default Architecture Decisions (can be changed)
- Transport: ReefNet WebSocket as primary command/telemetry interface.
- Main PickleReef controller owns Home Assistant control and entity exposure.
- This project only publishes/consumes ReefNet-compatible WebSocket payloads.
- Controller mode: Start with sensor-assisted BLDC control path and reserve FOC path as a future feature gate.

## Next Build Steps
1. Wire power domain protection and verify sensor calibration paths on bench supply.
2. Implement motor control loop internals for your exact pump motor and driver topology.
3. Implement backend command validator against contracts/jsonschema.
4. Add frontend charts and ReefNet WebSocket live controls.
5. Execute staged validation and migration plans in docs.
