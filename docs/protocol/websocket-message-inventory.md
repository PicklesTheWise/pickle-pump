# WebSocket Message Inventory (As Implemented)

Date: 2026-04-28

This document records what the code currently sends and receives over WebSocket.
It is implementation-focused and may differ from the intended contract docs.

## Sources
- Controller firmware: controller/src/main.cpp
- Backend bridge: backend/src/reefnet_bridge.py

## Controller Outbound Messages

### 1) Hello
Sent by firmware on session bring-up.

Fields:
- version
- msg_type: hello
- timestamp_ms
- payload.client_id
- payload.role
- payload.module_id
- payload.submodule_id

### 2) Module Envelope Frames
Most controller operational frames are sent using this envelope shape:
- protocol
- module_id
- submodule_id
- type
- sent_at
- payload

The controller currently sends these type values:
- status
- config
- module_manifest
- telemetry
- alarm

#### type: status payload highlights
- uptime_s
- firmware.version
- firmware.build
- network.ip/mac/ssid/rssi_dbm (when connected)
- environment.temperature_c
- subsystems[] with pump/flow details
- runtime feed/schedule and ws/wifi state

#### type: config payload fields
- pump.power_on
- pump.speed_percent
- pump.feed_duration_min
- pump.feed_active
- pump.schedule_enabled
- pump.schedule_hour
- pump.schedule_minute
- pump.fixed_flow_enabled
- pump.fixed_flow_target_lph
- pump.dry_detect_pct
- pump.dry_retry_count
- pump.dry_retry_delay_min

#### type: module_manifest payload highlights
- command_set
- submodules[]
- commands[]
- writable_parameters[]

commands[] currently advertises:
- set_param
- set_parameter
- status_request
- module_manifest_request
- config_request
- ping
- time_sync

writable_parameters[] currently advertises:
- power_on
- speed_percent
- feed_duration_min
- feed_active
- start_feed
- schedule_enabled
- schedule_hour
- schedule_minute
- fixed_flow_enabled
- fixed_flow_target_lph
- dry_detect_pct
- dry_retry_count
- dry_retry_delay_min

#### type: telemetry payload fields
- timestamp_ms
- rpm
- target_rpm
- current_a
- voltage_v
- temperature_c
- fault_mask
- flow_lpm
- flow_lph
- flow_pulse_hz
- flow_total_liters
- flow_lock_enabled
- flow_lock_setpoint_lph
- flow_lock_deviation_pct
- curve_overcurrent_active
- curve_overcurrent_threshold_a
- curve_overcurrent_pct
- curve_overcurrent_delay_ms
- curve_overcurrent_elapsed_ms

Curve over-current rule implemented in firmware:
- Trigger when measured current stays >= 10% above wet calibrated curve for >= 5000 ms.
- On trigger, OverCurrent fault bit is asserted and pump output is disabled.

#### type: alarm payload fields
- code
- severity
- active
- ack_required
- timestamp_ms

Alarm code mapping currently emitted:
- overcurrent
- stall
- overtemp
- undervoltage
- sensor_fault
- comms_timeout
- invalid_config
- flow_deviation

## Controller Inbound Messages

The controller accepts three inbound styles:
- type: control + payload.command
- msg_type: control + payload.command
- msg_type: command + payload (legacy/simple command payload)

Message targeting:
- If module_id is present and not equal to MODULE_ID, message is ignored.
- If submodule_id is present and not equal to SUBMODULE_ID, message is ignored.

### Control commands accepted
- status_request
- request_status
- ping
- module_manifest_request
- config_request
- time_sync
- set_param
- set_parameter

### set_param / set_parameter parameters accepted
- power_on
- speed_percent
- feed_duration_min
- feed_active
- start_feed
- schedule_enabled
- schedule_hour
- schedule_minute
- fixed_flow_enabled
- fixed_flow_target_lph
- dry_detect_pct (also accepts aliases: dry_run_threshold_pct, dry_pct)
- dry_retry_count (also accepts aliases: dry_run_retry_count, dry_rtry_n)
- dry_retry_delay_min (also accepts aliases: dry_run_retry_delay_min, dry_rtry_m)

### Command examples (set all dry-run values)

Example control envelope using `type: control`:

```json
{
	"protocol": "reefnet.v1",
	"module_id": "PicklePump.Controller",
	"submodule_id": "PicklePump.Main",
	"type": "control",
	"payload": {
		"command": "set_param",
		"parameters": {
			"dry_detect_pct": 60,
			"dry_retry_count": 3,
			"dry_retry_delay_min": 5
		}
	}
}
```

Equivalent legacy-style envelope using `msg_type: control`:

```json
{
	"msg_type": "control",
	"payload": {
		"command": "set_parameter",
		"parameters": {
			"dry_detect_pct": 60,
			"dry_retry_count": 3,
			"dry_retry_delay_min": 5
		}
	}
}
```

Single-parameter form (supported):

```json
{
	"type": "control",
	"payload": {
		"command": "set_param",
		"parameters": {
			"name": "dry_retry_delay_min",
			"value": 7
		}
	}
}
```

### msg_type: command payload fields accepted
- target_rpm
- enable
- feed_mode
- ramp_rpm_per_sec (optional)

## Backend Outbound Messages

### 1) Hello
Sent by backend after connect.

Fields:
- version
- msg_type: hello
- timestamp_ms
- payload.client_id
- payload.role

### 2) Command
Sent by backend when POST /command is used.

Envelope fields:
- version
- msg_type: command
- timestamp_ms
- payload

## Backend Inbound Messages

Current backend receive loop only routes messages where msg_type is:
- telemetry
- alarm

Messages using only type (without msg_type) are ignored by backend/src/reefnet_bridge.py.

## Current Interop Gap

The firmware primarily transmits operational data using type-based module envelopes, while the backend currently consumes telemetry/alarm using msg_type.

This means controller telemetry/alarm/status/config/module_manifest may be dropped unless a transformer in the path remaps type -> msg_type.

## Suggested Next Refinement

Choose one canonical envelope strategy and apply it end-to-end:
- Option A: Firmware includes both type and msg_type during transition.
- Option B: Backend accepts either type or msg_type.
- Option C: Strictly standardize on one key and remove compatibility paths once migrated.
