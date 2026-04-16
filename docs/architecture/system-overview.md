# System Architecture Overview

## Principles
- Local-only control loop with no cloud dependency.
- Deterministic safety and bounded behavior on faults.
- Strict protocol versioning and contract validation.

## Topology
1. Controller MCU (MKS-ESP32FOC)
   - Runs motor loop and local safety limits.
   - Emits telemetry and alarm envelopes.
2. Screen/UI MCU (Waveshare ESP32-S3-Touch-LCD-2.8)
   - Optional local HMI node.
   - Can consume backend API or direct controller topics.
3. Backend
   - Source of truth for pump orchestration and durable history.
   - ReefNet WebSocket adapter and validation gateway.
4. Main PickleReef Controller
   - Owns Home Assistant control/entities and higher-level orchestration.
5. Frontend
   - Consumes backend APIs for live controls and charting.

## Data Flow
- Backend publishes commands over ReefNet WebSocket.
- Controller publishes telemetry and alarms over ReefNet WebSocket.
- Backend stores/curates data and exposes APIs for frontend.
- Main PickleReef controller handles HA mapping/control path.

## Failure Policy
- Comms loss: controller moves to safe state after timeout.
- Critical fault: output disabled until explicit recovery sequence.
- Invalid config: reject command and raise alarm event.
