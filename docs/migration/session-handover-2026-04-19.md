# Session Handover - 2026-04-19

## Repo and Branch State

- Repository: pickle-pump
- Active branch: waveshare-2.8
- Latest committed SHA on branch at handover: 07db05c
- Working tree status at handover:
  - Untracked: docs/migration/waveshare-2.8-checklist.md
  - No other local file modifications reported by git status

## Goal Context

Major direction changed from standalone pump to combined pump + flow unit on Waveshare 2.8 touch hardware.
Current-sensing is required long-term; RPM-based dry-run shutdown was removed as requested.

## What Was Completed This Session

### 1. Calibration and Data Capture Process Stabilized

- Calibration command flow standardized to:
  - CALIBRATE_BASELINE
  - CALIBRATE_ABORT
- Calibration state machine fixed so 30% step is explicitly sampled after warmup.
- Verified calibration now logs sample counts per duty step.

Key calibration artifact:
- docs/validation/wet-vs-dry-baseline-table.md

Latest table in artifact:
- 30: wet 522.2, dry 540.8
- 40: wet 809.0, dry 807.9
- 50: wet 1064.8, dry 1069.7
- 60: wet 1354.2, dry 1355.8
- 70: wet 1685.3, dry 1687.8
- 80: wet 2067.7, dry 2080.4
- 90: wet 2400.0, dry 2528.8
- 100: wet 2466.8, dry 3044.3

### 2. Control Path Returned to Linear PWM

- Output behavior set back to linear PWM by speed percent (30-100%) for pump control path.
- Target-RPM-based output mapping was removed from PWM actuation logic.

### 3. RPM-Based Dry Detection Removed

Per request, removed the RPM-ratio dry-run detection path including:
- Detector thresholds and state variables
- Detector evaluation function and telemetry hook
- Dry-run ratio/ref fields in serial and websocket telemetry
- Dry-run runtime status fields
- Dry-run fault code mapping from alarm bit translator

Calibration routine remains available and functional.

### 4. Branch and Push

- Experimental branch created and pushed:
  - waveshare-2.8
- Earlier push URL for PR creation:
  - https://github.com/PicklesTheWise/pickle-pump/pull/new/waveshare-2.8

## External Project Recon Summary (for combined design)

### Pickle_Flow findings

- Uses Waveshare 2.8 hardware stack:
  - LovyanGFX + CST328 touch
- Pin baseline from Pickle_Flow src/main.cpp:
  - LCD SCLK 40, MOSI 45, DC 41, CS 42, RST 39
  - BL PWM 5
  - Touch SDA 1, SCL 3, RST 2, INT 4
- Flow defaults and protocol style:
  - MODULE_ID and SUBMODULE_ID both PickleFlow.FlowMeter
  - Uses envelope keys: protocol/module_id/submodule_id/type/sent_at/payload
  - Status payload includes subsystems/sensors and flow-related setpoints

### Pickle_UPS findings

- INA226-based current/voltage measurement over I2C
- PINMAP docs include notes to avoid USB conflict pins on ESP32-C6
- INA226 integration style to be reused conceptually for combined unit

## Agreed Combined Unit Inputs/Outputs

User-stated fixed GPIOs for new merged unit:
- Tach: GPIO15
- Pump EN: GPIO18
- Flow pulse: GPIO44
- Pump PWM: GPIO43
- Current/voltage: INA226 class meter on I2C bus

## Planning Artifact Created

- docs/migration/waveshare-2.8-checklist.md

This checklist includes:
- Hardware mapping goals
- Websocket compatibility constraints
- Required 4-tab UI order:
  1) Gauges (Pump RPM + Flow)
  2) Pump PWM
  3) Feed
  4) Schedule
- Phased migration and validation tasks

## Known Tooling Notes

- VS Code Upload task intermittently reports non-zero exit in Upload terminal.
- Direct command in terminal repeatedly worked for flashing:
  - pio run --target upload --upload-port COM15

## Recommended Next Steps (Start of Next Session)

1. Commit checklist docs before deeper code work.
2. Begin Phase 1 in docs/migration/waveshare-2.8-checklist.md:
   - Remap pump pins to 15/18/43
   - Add flow pulse on 44
   - Port Waveshare 2.8 display/touch stack from Pickle_Flow
3. Keep websocket envelope and existing keys stable while adding flow subsystem data.
4. Implement INA226 input path (current/voltage) before dry-run/interlock logic v2.
5. Build Tab 1 dual gauges first (RPM + Flow), then preserve existing Pump/Feed/Schedule tab behavior.

## Useful Serial Commands for Validation

- Start full calibration:
  - CALIBRATE_BASELINE
- Abort calibration:
  - CALIBRATE_ABORT
- Set direct PWM percent:
  - SET_PWM <30-100>
- Stop pump:
  - STOP
