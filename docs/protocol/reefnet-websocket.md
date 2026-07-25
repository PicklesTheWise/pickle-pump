# ReefNet WebSocket Integration

## Scope
This project integrates with ReefNet over WebSocket only.
Home Assistant control and entity mapping are handled by the main PickleReef controller.

## Endpoint
- ws://<reefnet-host>/ws/reefnet

## Session Handshake
Client sends:
- version: 1.0
- msg_type: hello
- payload.client_id: unique backend client id
- payload.role: pump_backend

## Envelope Types
- command: backend to controller setpoint and mode updates.
- telemetry: controller to backend measured data stream.
- alarm: controller to backend fault lifecycle messages.

## Reliability Expectations
- Reconnect with bounded backoff after disconnect.
- Reject unsupported major protocol versions.
- Preserve safe-state behavior if command stream is interrupted.

## Security
- Optional bearer token in Authorization header.
- Run on trusted local network or behind TLS-terminating gateway.

## Implementation Inventory
- See websocket-message-inventory.md for a code-derived send/receive matrix and current interoperability gaps.
