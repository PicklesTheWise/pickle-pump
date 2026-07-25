# PicklePump + Flow Combined Module WebSocket Setup

This document defines how to set up WebSocket communication for the combined pump/flow module so it works with current PickleReef backend and frontend behavior.

Use this as the implementation checklist for firmware, backend bridge, and UI validation.

## 1) Scope and Goal

The combined module must expose both pump and flow telemetry through the existing module WebSocket path and be visible in UI updates without custom frontend changes.

Target outcomes:
- Pump controls continue to work through existing control payloads.
- Flow charts and cards update from live status updates.
- One module can provide both pump and flow data reliably.

## 2) Required Endpoints

- Module bridge WebSocket: `/ws`
- UI stream WebSocket: `/ws-ui`
- Module state API for verification: `/api/modules`
- Trace API for debugging: `/api/debug/ws-trace`

## 3) Required Identity and Envelope

Use the normal reefnet frame envelope for every message:

```json
{
  "protocol": "reefnet.v1",
  "module_id": "PicklePump.Controller",
  "submodule_id": "PicklePump.Main",
  "type": "status|config|module_manifest|control|alarm",
  "sent_at": "2026-04-19T12:00:00Z",
  "payload": {}
}
```

Notes:
- Keep `module_id` stable for all frames.
- Keep `submodule_id` stable for all frames.
- Always include `sent_at` in ISO format.

## 4) Combined Subsystem Model (Required)

In status payloads, publish two subsystem entries:
- one pump subsystem
- one flow subsystem

Example status payload body:

```json
{
  "module_id": "PicklePump.Controller",
  "subsystems": [
    {
      "key": "pump",
      "kind": "pump",
      "label": "Main Pump",
      "runtime": {
        "measured_rpm": 2450,
        "target_rpm": 2500,
        "flow_lock_enabled": true,
        "flow_lock_setpoint_lph": 1200,
        "flow_lock_deviation_pct": -3.4,
        "feed": {
          "active": false,
          "remaining_s": 0
        },
        "schedule": {
          "enabled": true,
          "hour": 12,
          "minute": 0
        }
      },
      "setpoints": {
        "power_on": true,
        "speed_percent": 60,
        "feed_duration_min": 10,
        "schedule_enabled": true,
        "schedule_hour": 12,
        "schedule_minute": 0,
        "target_rpm": 2500,
        "fixed_flow_enabled": true,
        "fixed_flow_target_lph": 1200
      },
      "sensors": [
        { "label": "RPM", "key": "rpm", "value": 2450, "unit": "rpm" },
        { "label": "Target RPM", "key": "target_rpm", "value": 2500, "unit": "rpm" },
        { "label": "Current", "key": "current_a", "value": 1.9, "unit": "A" },
        { "label": "Voltage", "key": "voltage_v", "value": 24.2, "unit": "V" },
        { "label": "Temperature", "key": "temperature_c", "value": 31.4, "unit": "C" }
      ]
    },
    {
      "key": "flow",
      "kind": "flow",
      "label": "Inline Flow",
      "sensors": [
        { "label": "Flow Rate", "key": "flow_rate", "value": 1186, "unit": "L/h" },
        { "label": "Flow Deviation", "key": "flow_deviation_pct", "value": -3.4, "unit": "%" },
        { "label": "Total Volume", "key": "total_volume", "value": 1284.6, "unit": "L" }
      ]
    }
  ]
}
```

Why this shape:
- Pump parsing uses subsystem `kind/key` matching pump/actuator and runtime/setpoints/sensors.
- Flow parsing expects a subsystem with flow-identifying `kind/key/label` and a sensor label containing `Flow Rate`.

Live telemetry frame additions (also required):
- `payload.flow_lock_enabled` (bool)
- `payload.flow_lock_setpoint_lph` (number)
- `payload.flow_lock_deviation_pct` (number, signed)

Deviation convention:
- `flow_lock_deviation_pct = ((actual_lph - setpoint_lph) / setpoint_lph) * 100`
- Negative = below setpoint, positive = above setpoint.

## 5) Control Contract (Pump)

Backend -> module should continue using control commands in existing format:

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

Required writable parameters for compatibility:
- `power_on` (bool)
- `speed_percent` (int, 30-100)
- `feed_duration_min` (int, 1-30)
- `feed_active` (bool)
- `start_feed` (bool/int)
- `schedule_enabled` (bool)
- `schedule_hour` (int, 0-23)
- `schedule_minute` (int, 0-59)

Recommended for combined mode:
- `fixed_flow_enabled` (bool)
- `fixed_flow_target_lph` (int)

Note on naming:
- UI label is "Flow Hold", protocol key names remain `fixed_flow_enabled` and `fixed_flow_target_lph`.

## 6) Polling and Timing

Backend poll behavior expected by current stack:
- `status_request` every ~5 seconds
- `time_sync` every ~60 seconds
- `config_request` and `module_manifest_request` on connect/handshake

Module behavior required:
- Reply to each `status_request` with fresh status.
- Emit status immediately after accepting control writes.
- Do not delay updates when feed state or flow rate changes.
- While flow hold is active, keep publishing updated lock deviation percent.

Alarm behavior:
- Raise `flow_deviation` alarm when flow lock is active and measured flow remains outside +/-10% of setpoint.

## 7) Backend Forwarding to UI (`/ws-ui`)

When backend receives module status, it should emit:

```json
{
  "type": "status_update",
  "module_id": "PicklePump.Controller",
  "data": {
    "module_id": "PicklePump.Controller",
    "subsystems": [
      { "key": "pump", "kind": "pump" },
      { "key": "flow", "kind": "flow" }
    ]
  }
}
```

Important:
- Forward the full current status payload in `data` (not only subsystem keys).
- Keep names/keys stable to avoid parser misses.

## 8) Compatibility Rules

To avoid frontend regressions:
- Keep pump runtime keys: `runtime.measured_rpm`, `runtime.target_rpm`.
- Keep flow lock runtime keys: `runtime.flow_lock_enabled`, `runtime.flow_lock_setpoint_lph`, `runtime.flow_lock_deviation_pct`.
- Keep pump sensor label exactly `RPM` when possible.
- Keep flow sensor label containing `Flow Rate`.
- Keep units consistent (`L/h` preferred for flow rate).
- Keep flow deviation unit as `%`.
- Preserve existing keys while adding new ones; avoid renaming old keys.

## 9) Verification Checklist

After deploying firmware/backend changes, verify all of the following:

1. `/api/debug/ws-trace` shows regular `tx status_request` and matching `rx status` for `PicklePump.Controller`.
2. `/api/modules` shows advancing `last_seen` for the combined module.
3. Pump card updates RPM, feed state, and schedule live.
4. Flow chart/card updates from the same module without manual refresh.
5. Control write (for example `speed_percent`) appears in next status frame.
6. If fixed-flow mode is enabled, target L/h is reflected in status and UI.
7. `flow_lock_enabled`, `flow_lock_setpoint_lph`, and `flow_lock_deviation_pct` appear in both status/runtime and telemetry payloads.
8. Flow hold out-of-band condition produces `flow_deviation` alarm frames.

## 10) Quick Troubleshooting

If pump updates but flow does not:
- Confirm a flow subsystem exists in `subsystems[]`.
- Confirm at least one sensor label includes `Flow Rate`.
- Confirm flow value is numeric and unit is present.

If flow updates but pump controls do not:
- Confirm `type: control` with `set_param` reaches module.
- Confirm module echoes updated setpoints/runtime in next status.

If neither updates:
- Check `/api/debug/ws-trace` for missing `rx status`.
- Check `/api/modules` for stale `last_seen`.
- Check backend `/ws-ui` `status_update` forwarding.
