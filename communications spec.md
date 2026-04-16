# PicklePump Communication Specification

This document defines how `PicklePump.Controller` should communicate with the PickleReef backend and UI.

It is intended as the canonical operational reference for:
- transport and envelope rules
- command and status behavior
- polling and timing expectations
- end-to-end data flow and troubleshooting

## 1) System Path

PicklePump traffic has three hops:

1. Pump module <-> backend module websocket bridge (`/ws`)
2. Backend state store/API (`/api/modules`, control endpoint)
3. Backend -> frontend live stream (`/ws-ui` with `status_update`)

The pump should be considered healthy only when all three are working.

## 2) Transport and Identity

- Protocol: `reefnet.v1`
- Pump `module_id`: `PicklePump.Controller`
- Pump `submodule_id`: `PicklePump.MainPump`
- Module websocket endpoint: `/ws`
- UI websocket endpoint: `/ws-ui`

All module control and telemetry frames must include:

```json
{
  "protocol": "reefnet.v1",
  "module_id": "PicklePump.Controller",
  "submodule_id": "PicklePump.MainPump",
  "type": "status|config|module_manifest|alarm|control",
  "sent_at": "2026-04-09T13:30:00Z",
  "payload": {}
}
```

## 3) Backend -> Pump Commands

### Required background commands

The backend should send:

- `status_request` every 5 seconds (default poll interval)
- `time_sync` every 60 seconds (default time-sync interval)
- `config_request` and `module_manifest_request` during handshake/connection

### Control command format

For PicklePump controls, backend should emit `set_param` with single-parameter payloads:

```json
{
  "protocol": "reefnet.v1",
  "module_id": "PicklePump.Controller",
  "type": "control",
  "payload": {
    "command": "set_param",
    "parameters": {
      "name": "speed_percent",
      "value": 60
    }
  }
}
```

The backend may also accept/forward `set_parameter` for compatibility, but PicklePump control writes should standardize on `set_param`.

## 4) Pump -> Backend Responses

The module should produce `type: "status"` frames that include:

- metadata (`uptime_s`, firmware, network, environment)
- `subsystems[]` with one entry where `key = "pump"`
- pump `setpoints`
- pump runtime state (`runtime.feed`, `runtime.schedule`)
- sensor values (RPM, Current, Voltage, Temperature, Fault Mask)

Expected behavior:

1. Respond to each backend `status_request` with a fresh status frame.
2. Emit status immediately after accepted parameter writes.
3. Keep `module_id` and `submodule_id` stable across all responses.

## 5) Writable Pump Parameters

Supported control keys:

- `power_on` (bool)
- `speed_percent` (int, 30-100)
- `feed_duration_min` (int, 1-30)
- `feed_active` (bool)
- `start_feed` (bool/int; true or 1 starts feed)
- `schedule_enabled` (bool)
- `schedule_hour` (int, 0-23)
- `schedule_minute` (int, 0-59)

Validation rules:

- Clamp all values to allowed ranges before send.

## 6) API and UI Expectations

### `/api/modules`

The pump entry should:

- appear as connected/online while websocket is active
- include recent `last_seen` values that advance with each inbound status
- expose latest `status_payload` and `config_payload`

If `last_seen` is stale while other modules update, pump ingress is unhealthy.

### `/ws-ui`

When backend receives pump status, it should broadcast to UI clients:

```json
{
  "type": "status_update",
  "module_id": "PicklePump.Controller",
  "data": { "...status payload...": true }
}
```

Frontend should merge this into local module state immediately to avoid waiting for REST refresh.

## 7) Trace-Level Health Criteria

Use `/api/debug/ws-trace` to verify communication.

Healthy pump behavior in trace:

- regular `tx` `status_request` entries for `PicklePump.Controller`
- corresponding `rx` `status` entries for `PicklePump.Controller`
- `rx` timestamps advancing at the poll cadence or faster

Unhealthy behavior:

- repeated `tx` `status_request`
- zero `rx` for `PicklePump.Controller`
- stale pump `last_seen` in `/api/modules`

## 8) Troubleshooting Order

1. Confirm backend is transmitting polls (`tx status_request` in trace).
2. Confirm any pump `rx` appears in trace.
3. Compare pump `last_seen` against other modules in `/api/modules`.
4. If trace has `rx` but UI is stale, verify `/ws-ui` client connection and frontend merge logic.
5. If no `rx`, debug module-side path (radio, websocket session, module firmware loop).

## 9) Minimal Verification Checklist

Run these checks after pump firmware or backend changes:

1. `status_request` sent every ~5 seconds.
2. Pump replies with `status` frames.
3. `last_seen` for `PicklePump.Controller` updates continuously.
4. Control write (`speed_percent`, for example) is reflected in next status frame.
5. UI receives live `status_update` and updates charts/cards without manual refresh.
