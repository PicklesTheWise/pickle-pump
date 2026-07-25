# Waveshare 2.8 Combined Unit Checklist

Date: 2026-04-19
Scope: Merge pump + flow into one controller using Waveshare 2.8 touch screen hardware from Pickle_Flow.

## Fixed Hardware Inputs and Outputs

- Pump tach input: GPIO15
- Pump enable output: GPIO18
- Flow pulse input: GPIO44
- Pump PWM output: GPIO43
- Current/voltage sensor: same I2C meter approach as Pickle_UPS (INA226 class)

## Waveshare 2.8 Screen and Touch Baseline (from Pickle_Flow)

- LCD SCLK: GPIO40
- LCD MOSI: GPIO45
- LCD DC: GPIO41
- LCD CS: GPIO42
- LCD RST: GPIO39
- Backlight PWM: GPIO5
- Touch SDA: GPIO1
- Touch SCL: GPIO3
- Touch RST: GPIO2
- Touch INT: GPIO4

## WebSocket Compatibility Requirements

Keep existing envelope and key conventions used in current PicklePump controller and Pickle_Flow:

- Keep protocol envelope fields:
  - protocol
  - module_id
  - submodule_id
  - type
  - sent_at
  - payload
- Keep control command handling keys:
  - command
  - parameters
  - set_param / set_parameter
- Keep telemetry and status key continuity for existing consumers:
  - Pump keys currently emitted by PicklePump
  - Flow keys currently emitted by Pickle_Flow (Flow Rate, Pulse Rate, Total Volume, Total Pulses)

## UI Tab Plan (Required)

- Tab 1: Gauges
  - Gauge A: Pump RPM
  - Gauge B: Flow
- Tab 2: Pump Control
  - Same PWM control screen behavior as current PicklePump
- Tab 3: Feed
  - Same feed controls and countdown behavior
- Tab 4: Schedule
  - Same schedule controls and clock sync behavior

## Implementation Checklist

### Phase 1 - Board and Pin Migration

- [x] Create new pin constants for Waveshare 2.8 target in controller firmware
- [x] Rebind pump GPIOs to new assignments (tach 15, en 18, pwm 43)
- [x] Add flow pulse input on GPIO44 with debounced pulse counting
- [ ] Port display + touch driver stack from Pickle_Flow (LovyanGFX + CST328)
- [ ] Verify no pin conflicts between display, touch, pump, flow

Current bring-up note:
- Display backend is now migrated from TFT_eSPI to LovyanGFX and firmware is running with UI bring-up enabled.
- Touch stack is still using legacy I2C register reads and still needs CST328-specific porting/validation.

### Phase 2 - Sensor Integration

- [ ] Add INA226 integration path (I2C meter style from Pickle_UPS)
- [ ] Confirm I2C bus pin assignments on Waveshare 2.8 and meter address
- [ ] Replace placeholder current/voltage values with real INA226 readings
- [ ] Surface meter data in serial telemetry and websocket telemetry

### Phase 3 - Unified Data Model

- [ ] Extend runtime state with flow metrics:
  - flow_lpm equivalent
  - pulse_rate_hz equivalent
  - total_liters equivalent
- [ ] Keep pump state model intact (power, pwm percent, feed, schedule)
- [ ] Define combined status payload containing both subsystems

### Phase 4 - WebSocket Contract Preservation

- [ ] Keep current PicklePump message keys unchanged where already used
- [ ] Add flow subsystem using Pickle_Flow key conventions
- [ ] Keep command compatibility for existing ReefNet control paths
- [ ] Validate status, telemetry, and alarm messages against current consumers

### Phase 5 - UI Buildout

- [ ] Implement tab shell with 4 tabs in required order
- [ ] Build Tab 1 dual-gauge panel (RPM + Flow)
- [ ] Port Tab 2 pump PWM screen behavior
- [ ] Port Tab 3 feed screen behavior
- [ ] Port Tab 4 schedule screen behavior
- [ ] Confirm touch interactions and screen dimming behavior

### Phase 6 - Validation

- [ ] Bench test pin IO (tach, pwm, en, flow pulse)
- [ ] Validate websocket connect/reconnect stability
- [ ] Validate telemetry rates and field correctness
- [ ] Validate feed and schedule correctness after merge
- [ ] Validate flow pulse accuracy against known flow
- [ ] Validate current/voltage readings against meter reference

## Open Decisions

- [ ] Final module_id/submodule_id naming for combined unit
- [ ] Whether combined telemetry should emit one message with both subsystems or two separate payload sections
- [ ] Alarm key naming for future flow interlock trips
