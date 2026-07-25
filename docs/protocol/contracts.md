# Protocol Contracts

## Envelope
All payloads are wrapped as:
- version: semantic protocol version string (example: 1.0)
- msg_type: command, telemetry, alarm
- timestamp_ms: unix milliseconds
- payload: typed message body

## Versioning Rules
- Backward-compatible field additions: minor version bump.
- Breaking changes: major version bump.
- Controller and backend must reject unsupported major versions.

## Message Types
- command: target setpoint and operational mode.
- telemetry: measured state and estimated runtime values.
- alarm: fault activation, acknowledgment, and recovery metadata.

## Fault Codes
- overcurrent
- stall
- overtemp
- undervoltage (deprecated for controller emissions; retained as legacy-compatible code)
- sensor_fault
- comms_timeout
- invalid_config
