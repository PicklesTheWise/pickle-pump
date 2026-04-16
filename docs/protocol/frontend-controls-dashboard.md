# Frontend Controls Dashboard Contract

This document is a frontend handoff for building the Pickle Pump controls dashboard.
It describes:
- Which controls to render
- Which control commands to send
- Which status/config fields to read
- Suggested UI behavior and validation

This is aligned with current controller firmware behavior.

## 1) WebSocket Endpoint

- URL: `ws://192.168.4.1:80/ws`
- Protocol envelope for module frames:
  - `protocol`: `reefnet.v1`
  - `module_id`: `PicklePump.Controller`
  - `submodule_id`: `PicklePump.MainPump`
  - `type`: one of `status`, `config`, `module_manifest`, `alarm`
  - `sent_at`: UTC ISO-8601 string
  - `payload`: object

## 2) Inbound Controls (Frontend -> Module)

Send control frames as:

```json
{
  "protocol": "reefnet.v1",
  "module_id": "PicklePump.Controller",
  "type": "control",
  "payload": {
    "command": "set_param",
    "parameters": {
      "name": "<param_name>",
      "value": "<param_value>"
    }
  }
}
```

Also supported:
- `command: set_parameter`
- Parameter map form:

```json
{
  "protocol": "reefnet.v1",
  "module_id": "PicklePump.Controller",
  "type": "control",
  "payload": {
    "command": "set_param",
    "parameters": {
      "power_on": true,
      "speed_percent": 65
    }
  }
}
```

## 3) Supported Commands

- `status_request`
- `module_manifest_request`
- `config_request`
- `ping`
- `time_sync`
- `set_param`
- `set_parameter`

### time_sync payload

```json
{
  "protocol": "reefnet.v1",
  "module_id": "PicklePump.Controller",
  "type": "control",
  "payload": {
    "command": "time_sync",
    "parameters": {
      "unix_ms": 1770000000000,
      "utc_iso": "2026-02-02T12:34:56Z",
      "local_iso": "2026-02-02T12:34:56+00:00",
      "timezone_offset_minutes": 0
    }
  }
}
```

## 4) Writable Parameters (Controls)

These are frontend-writable parameters for `set_param` / `set_parameter`.

### Power
- `power_on` (bool)
- `speed_percent` (int, 30-100)

### Feed
- `feed_duration_min` (int, 1-30)
- `feed_active` (bool)
- `start_feed` (bool/int; `true` or `1` starts feed)

### Schedule
- `schedule_enabled` (bool)
- `schedule_hour` (int, 0-23)
- `schedule_minute` (int, 0-59)

## 5) Config Payload (Module -> Frontend)

`type: config`

Read from:
- `payload.pump.power_on`
- `payload.pump.speed_percent`
- `payload.pump.feed_duration_min`
- `payload.pump.feed_active`
- `payload.pump.schedule_enabled`
- `payload.pump.schedule_hour`
- `payload.pump.schedule_minute`

Use this payload to hydrate UI controls on load/reconnect.

## 6) Status Payload (Module -> Frontend)

`type: status`

### Core envelope payload
- `payload.uptime_s`
- `payload.firmware.version`
- `payload.firmware.build`
- `payload.network.*` (when Wi-Fi connected)
- `payload.environment.temperature_c`

### Pump subsystem
Read first subsystem where `key = "pump"`.

#### setpoints
- `setpoints.power_on`
- `setpoints.speed_percent`
- `setpoints.feed_duration_min`
- `setpoints.feed_active`
- `setpoints.schedule_enabled`
- `setpoints.schedule_hour`
- `setpoints.schedule_minute`
- `setpoints.clock_synced`
- `setpoints.clock_sync_epoch_ms`

#### runtime
- `runtime.output_enabled`
- `runtime.target_rpm`
- `runtime.wifi_connected`
- `runtime.ws_connected`

##### runtime.feed
- `runtime.feed.active`
- `runtime.feed.duration_min`
- `runtime.feed.remaining_s`
- `runtime.feed.end_ms`

##### runtime.schedule
- `runtime.schedule.enabled`
- `runtime.schedule.hour`
- `runtime.schedule.minute`
- `runtime.schedule.clock_synced`
- `runtime.schedule.next_epoch_ms` (if clock valid)

#### sensors
Array includes:
- RPM
- Current
- Voltage
- Temperature
- Fault Mask

## 7) Recommended Dashboard Controls

### Main Controls
- Toggle: Power (`power_on`)
- Slider: Speed % (`speed_percent`)
- Button/toggle: Feed active (`feed_active`) or trigger (`start_feed`)

### Feed Tab
- Numeric slider/roller: Feed duration (`feed_duration_min`)
- Toggle button: Feed active (`feed_active`)
- Read-only countdown from `runtime.feed.remaining_s`

### Schedule Tab
- Toggle: Schedule enabled (`schedule_enabled`)
- Hour picker: (`schedule_hour`)
- Minute picker: (`schedule_minute`)
- Read-only:
  - clock sync status from `setpoints.clock_synced`
  - next event from `runtime.schedule.next_epoch_ms`

## 8) Frontend Validation Rules

- Clamp before sending:
  - speed: 30-100
  - feed duration: 1-30
  - schedule hour: 0-23
  - schedule minute: 0-59
- Debounce rapid control sends (100-250 ms recommended).

## 9) Sync Strategy

On dashboard connect:
1. Send `module_manifest_request`
2. Send `config_request`
3. Send `status_request`

After each accepted control update, expect:
- `config` refresh
- `status` refresh

Use `status` for live display and `config` for authoritative control hydration.
