# ESP32 FOC Mega Firmware Starter

This folder is an isolated PlatformIO firmware project for the new ESP32 FOC Mega board bring-up.

## What is included
- `platformio.ini`: dedicated build target (`mks_esp32_foc`) with SimpleFOC library
- `src/main.cpp`: SimpleFOC open-loop velocity bring-up firmware
- `include/board_pins.h`: schematic-derived board pin mapping

## Commands over serial
- `RPM 200` sets the target to 200 rpm (open-loop velocity)
- `STOP` sets target to 0 rpm
- `ENABLE` drives `M_EN` high and allows motion commands
- `DISABLE` forces `M_EN` low and target rpm to 0
- `ZERO_CS` recalibrates current-sense zero offsets at present load
- `ILIM <amps>` sets overcurrent trip level (0.30 to 3.00 A)
- `PTEST ON` starts low-voltage phase excitation sequence (diagnostic mode)
- `PTEST OFF` stops phase excitation sequence
- `PTESTV <volts>` sets phase test voltage (0.5 to 2.0 V capped)
- `PTESTSTEP <ms>` sets phase step period (20 to 300 ms)
- `PTESTDIR <-1|1>` sets phase stepping direction
- `STATUS` prints gate/latch/test state
- `CONST <rpm>` starts safe startup kick then holds target RPM
- `CONST OFF` stops constant-run mode and disables gate
- `CONSTV <volts>` sets constant-mode hold voltage (0.5 to 24.0 V)
- `CONSTSTEP <ms>` sets constant-mode step period (2 to 300 ms, manual mode)
- `CONSTDIR <-1|1>` sets constant-mode stepping direction
- `CONSTPP <1..30>` sets motor pole pairs used for auto step-rate calculation
- `CONSTAUTO <0|1>` enables/disables auto step-rate from requested RPM
- `CONSTMS <0..600000>` sets constant-mode auto-stop timeout in milliseconds (`0` disables timeout)

On boot, gate output is disabled and the firmware prints measured VIN/current lines once per second.

Current protection is configured very conservatively for first motor hookup:
- Phase current hard trip: `1.50 A`
- Trip action: gate forced off, target rpm forced to 0, overcurrent latch set
- Recovery: run `ZERO_CS` (with motor idle), then `ENABLE`

Phase test mode has additional safeguards:
- Max phase-test voltage hard cap: `2.0 V`
- Auto-timeout: `3 s`
- Timeout action: phase test off + gate disable

## Build and monitor
Run from this folder:

```powershell
pio run
pio device monitor -b 115200
```

## Bring-up safety notes
- Start with motor uncoupled from load.
- Keep `VOLTAGE_LIMIT` conservative until pinout and wiring are verified.
- Confirm gate-enable polarity before spinning.

## Safe sensing test flow
1. Power board from current-limited bench supply and keep motor unloaded.
2. Open monitor and confirm stable `vin`, `ia`, `ib` values.
3. Send `ZERO_CS` if current channels are not near zero at idle.
4. Send `ENABLE` only when ready for short spin tests.
5. Send `RPM 50` for first motion test, then `STOP`, then `DISABLE`.
6. If overcurrent latch trips, verify wiring/load, run `ZERO_CS`, and retest at lower RPM.

## Phase test flow (no SMD probing)
1. Keep PSU current limit low (0.5 A to 0.7 A).
2. Send `ZERO_CS`, then `PTESTV 1.0`, `PTESTSTEP 100`, `ENABLE`, `PTEST ON`.
3. Watch for any rotor twitch or PSU current response.
4. Send `PTEST OFF`, then `DISABLE`.
5. Repeat with `PTESTDIR -1` and small voltage increments up to 2.0 V only.

## Constant return-pump mode
Use this for normal aquarium return operation after initial tuning:

1. `ZERO_CS`
2. `CONST 300` (or your chosen fixed RPM)

Behavior:
- Firmware runs a short startup kick (`1.3V`, `70ms`, reverse direction) for reliable spin-up.
- Then it stays in steady 6-step commutation hold.
- In default auto mode, requested `CONST <rpm>` updates hold step rate based on RPM and `CONSTPP`.
- Use `CONSTAUTO 0` and `CONSTSTEP` for manual low-level tuning.
- Use `CONSTMS` to enforce timed sweeps with automatic output shutdown.
- `CONST OFF` or `DISABLE` immediately shuts output off.

Recommended starting preset for this pump:
- `CONSTV 1.3`
- `CONSTSTEP 70`
- `CONSTDIR -1`
- `CONSTPP 2`

## Wiki status
Makerbase wiki pages could not be reliably scraped from this environment. Pin constants are currently derived from the local schematic and should still be cross-checked against board silkscreen before sustained spin tests.

Board-specific schematic notes and extracted pinouts are documented in `docs/architecture/mks-esp32-foc-mega-schematic-notes.md`.

## Next bring-up steps
1. Verify `PIN_PWM_U/V/W`, `PIN_GATE_ENABLE`, and `PIN_DRIVER_FAULT` in `include/board_pins.h`.
2. Confirm exact board profile/chip and update `board` in `platformio.ini` if needed.
3. Add current sense and bus-voltage read paths.
4. Add closed-loop mode (sensor/hall/encoder) behind a feature gate.
5. Add command/telemetry packet handling aligned with repo contracts.
