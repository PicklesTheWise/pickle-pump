# PickleNet Module Connection Template

Use this template when creating a new hardware module that connects to PickleNet.
Replace all placeholder values before shipping firmware.

---

## 1) Module Identity

- Module Name: `<Human-readable name>`
- Module ID: `<Vendor.Product or Project.Module>`
- Submodule ID(s): `<Same as module_id or logical subsystem IDs>`
- Firmware Version Field: `<semver string>`
- Protocol Version: `reefnet.v1`

Notes:
- Keep `module_id` stable across reboots.
- Do not reuse a `module_id` for different physical products.

---

## 2) Network and WebSocket Settings

### Access Point / LAN Target
- SSID: `<ReefNet>`
- Password: `<ReefController2026>`
- Host/IP: `<192.168.4.1>`
- Port: `<80>`
- Path: `</ws>`

### Connection URL

`ws://<host>:<port><path>`

Example:

`ws://192.168.4.1:80/ws`

### Reconnect Policy

- Wi-Fi reconnect interval: `<5000 ms>`
- WebSocket reconnect interval: `<5000 ms>`
- Backoff strategy: `<fixed|exponential>`
- Max reconnect delay: `<ms>`

Requirement:
- Local control loops must continue safely when disconnected.

---

## 3) Envelope Contract (Required)

All outbound module frames should follow this envelope:

```json
{
  "protocol": "reefnet.v1",
  "module_id": "<Module.ID>",
  "submodule_id": "<Module.ID or Subsystem.ID>",
  "type": "status|config|module_manifest|cycle_log|alarm",
  "sent_at": "2026-04-08T12:00:00Z",
  "payload": {}
}
```

Inbound control frame expectation:

```json
{
  "protocol": "reefnet.v1",
  "module_id": "<Module.ID>",
  "type": "control",
  "payload": {
    "command": "<command_name>",
    "parameters": {}
  }
}
```

---

## 4) Required Outbound Messages

### A) module_manifest (on connect and on request)

Purpose:
- Declare subsystem cards/capabilities so UI can render controls correctly.

Template:

```json
{
  "protocol": "reefnet.v1",
  "module_id": "<Module.ID>",
  "submodule_id": "<Module.ID>",
  "type": "module_manifest",
  "sent_at": "<UTC ISO-8601>",
  "payload": {
    "submodules": [
      {
        "key": "<heater|pump|flow|ato|roller|ups|custom>",
        "label": "<Display Name>",
        "kind": "<same as key or domain kind>",
        "submodule_id": "<Module.ID.Submodule>",
        "capabilities": ["<capability_1>", "<capability_2>"]
      }
    ]
  }
}
```

### B) config (on connect, on config_request, after accepted changes)

Purpose:
- Publish persisted setpoints/parameters used to hydrate UI controls.

Template:

```json
{
  "protocol": "reefnet.v1",
  "module_id": "<Module.ID>",
  "submodule_id": "<Module.ID>",
  "type": "config",
  "sent_at": "<UTC ISO-8601>",
  "payload": {
    "<domain>": {
      "<param_1>": "<value>",
      "<param_2>": "<value>"
    }
  }
}
```

### C) status (heartbeat, default 1 Hz)

Purpose:
- Publish live telemetry and actuator state.

Template:

```json
{
  "protocol": "reefnet.v1",
  "module_id": "<Module.ID>",
  "submodule_id": "<Module.ID>",
  "type": "status",
  "sent_at": "<UTC ISO-8601>",
  "payload": {
    "uptime_s": 123,
    "network": {
      "ip": "<ip>",
      "rssi_dbm": -60
    },
    "subsystems": [
      {
        "key": "<domain>",
        "label": "<Display Name>",
        "kind": "<domain>",
        "setpoints": {
          "<setpoint_name>": "<value>"
        },
        "sensors": [
          {
            "key": "<sensor_key>",
            "label": "<Sensor Label>",
            "value": 0,
            "unit": "<unit>"
          }
        ],
        "state": {
          "<state_key>": "<state_value>"
        }
      }
    ]
  }
}
```

### D) Optional but recommended

- `cycle_log`: emit when a cycle completes.
- `alarm`: emit when alarm transitions active/cleared.

---

## 5) Required Inbound Commands

Support at least these control commands:

- `config_request`: publish current `config`.
- `module_manifest_request`: publish current `module_manifest`.
- `status_request` or `request_status`: publish immediate `status`.
- `ping`: optionally respond with `status`.
- `time_sync`: set RTC/system time if your module has time-sensitive behavior.

Suggested `time_sync` payload support:

```json
{
  "command": "time_sync",
  "parameters": {
    "unix_ms": 1770000000000,
    "utc_iso": "2026-02-02T12:34:56Z",
    "local_iso": "2026-02-02T12:34:56+00:00",
    "timezone": "Europe/London",
    "timezone_offset_minutes": 0,
    "is_dst": false
  }
}
```

Notes:
- `timezone: Europe/London` automatically yields GMT in winter and BST in summer.
- Modules can apply `local_iso` directly when they need wall-clock local time behavior.

---

## 6) Firmware Behavior Rules

- On successful WebSocket connect:
  - Send `module_manifest`.
  - Send `config`.
  - Send `status`.
- On accepted param change:
  - Persist value.
  - Send fresh `config`.
- On disconnect:
  - Retry Wi-Fi and WebSocket according to policy.
  - Keep local safety/control loops running.
- On malformed inbound frame:
  - Ignore safely and log parse/validation error.

---

## 7) Module Checklist (Fill Before Release)

- [ ] Stable `module_id` implemented and verified.
- [ ] Connects to target SSID and opens `/ws`.
- [ ] Emits valid envelope with `protocol: reefnet.v1`.
- [ ] Sends `module_manifest` on connect.
- [ ] Sends `config` on connect and after setpoint changes.
- [ ] Sends `status` at target cadence.
- [ ] Handles `config_request`, `module_manifest_request`, and `status_request`.
- [ ] Handles `time_sync` (if RTC/time-based features exist).
- [ ] Reconnects automatically after AP reset/backend restart.
- [ ] No unsafe behavior during network outages.

---

## 8) Bring-Up Test Log Template

- Date:
- Firmware commit:
- Hardware revision:
- AP target:
- Backend host:
- Test operator:

### Test Results

1. Wi-Fi association: `<pass/fail + notes>`
2. WebSocket connect: `<pass/fail + notes>`
3. module_manifest visible in backend trace: `<pass/fail + notes>`
4. config visible in backend trace: `<pass/fail + notes>`
5. status cadence stable: `<pass/fail + notes>`
6. command round-trip (`config_request`): `<pass/fail + notes>`
7. reconnect after AP drop: `<pass/fail + notes>`
8. time_sync accepted and applied: `<pass/fail + notes>`

---

## 9) Project-Specific Overrides

Use this section for module-specific rules:

- Custom command names:
- Non-default status fields:
- Safety interlocks:
- Calibration dependencies:
- Known limitations:
