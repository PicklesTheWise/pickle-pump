# MKS ESP32 FOC Mega Schematic Notes

Date: 2026-04-13  
Source schematic: `MKS ESP32 FOC Mega_SCH.pdf`

This document captures board behavior and firmware-relevant pinouts inferred from the schematic.

## 1. High-level architecture

The board has three electrical domains:

1. VIN power domain for motor bridge and bulk energy storage.
2. 10V gate-drive domain for the 3-phase driver bootstrap path.
3. 3.3V logic domain for ESP32, sensors, and communication.

Core signal path:

- ESP32 generates phase control signals (PA0/PB0/PC0) and gate enable (`M_EN`).
- FD6287T drives six MOSFETs (three half-bridges) to produce A0/B0/C0 motor phases.
- Two INA240A2 amplifiers expose phase current feedback as `CS0_A` and `CS0_B` to ESP32 ADC.
- Bus voltage is divided down to `VIN_MEA` for ADC monitoring.

## 2. Confirmed firmware pin map

These are the pins currently encoded in firmware.

| Net | ESP32 GPIO | Firmware symbol | Notes |
|---|---:|---|---|
| PA0 | 32 | PIN_PWM_U | Phase control input to inverter driver |
| PB0 | 33 | PIN_PWM_V | Phase control input to inverter driver |
| PC0 | 25 | PIN_PWM_W | Phase control input to inverter driver |
| M_EN | 12 | PIN_GATE_ENABLE | Enables gate driver stage |
| CS0_A | 39 | PIN_CS_A | Current sense channel A (ADC input-only pin) |
| CS0_B | 36 | PIN_CS_B | Current sense channel B (ADC input-only pin) |
| VIN_MEA | 13 | PIN_VBUS_MEASURE | Divided bus-voltage measurement |

Reference implementation: `firmware/esp32-foc-mega/include/board_pins.h`

## 3. Inverter and sensing topology

Power stage and driver parts visible on schematic:

- 3-phase gate driver: FD6287T (`U9`)
- MOSFETs: AP30H80Q (`Q3`..`Q8`)
- Current amplifiers: INA240A2 (`U7`, `U8`)
- Current shunts: 10 mOhm parts in phase return paths (`R17`, `R19`)
- Motor phase connector (`J2`):
  - J2-1 = A0
  - J2-2 = B0
  - J2-3 = C0

Sensing implications:

- This is a 2-shunt measurement setup (A and B measured, C can be reconstructed in control code).
- INA240 outputs are referenced into ESP32 ADC domain (3.3V).

## 4. Voltage measurement path

Schematic divider on `VIN_MEA`:

- R10 = 7.5k from VIN to VIN_MEA
- R11 = 1k from VIN_MEA to GND

Approximate conversion:

- `Vadc = Vin * (1k / (7.5k + 1k)) = Vin / 8.5`
- `Vin ~= Vadc * 8.5`

Use calibration in firmware because resistor tolerance and ADC gain/offset error will shift this.

## 5. Utility and communication interfaces

### USB-UART

- CH340C is connected to TXD0/RXD0.
- DTR/RTS auto-program circuit is present to drive EN/BOOT via transistor network.

### Status LED

- WS2812B RGB LED (`LED3`) data line connected to GPIO2 (`IO2`).

### Exposed headers

`H1` (2x5, 2.54mm):

- 1 GND
- 2 IO34
- 3 3.3V
- 4 IO35
- 5 TXD1
- 6 IO21
- 7 RXD1
- 8 IO26
- 9 GND
- 10 IO27

`U6` (6P SPI-style breakout):

- 2 CS (GPIO5)
- 3 SCLK (GPIO18)
- 4 MISO (GPIO19)
- 5 MOSI (GPIO23)
- 6 3.3V

`J3` (4P):

- 1 3.3V
- 2 IO15
- 3 IO4
- 4 GND

## 6. Net alias caveats

The ESP32 block shows alias reuse on shared lines:

- `SDA0` and `MISO` appear on GPIO19 net.
- `SCL0` and `SCLK` appear on GPIO18 net.

Treat this as shared routing labels in this board design. Do not assign incompatible runtime roles to those nets at the same time.

## 7. What we can infer vs. what we cannot

Confident from schematic:

- Power-domain partitioning (VIN, 10V, 3.3V)
- Inverter topology and major parts
- Primary control/sense GPIO mapping
- Connector-level breakout pin identities

Not guaranteed by schematic alone:

- Safe/optimal PWM frequency and deadtime
- Correct startup sequence timing for all operating conditions
- Thermal limits under enclosure airflow constraints
- Final closed-loop control parameters for a specific motor

## 8. Bench bring-up sequence (recommended)

1. Power board from current-limited supply with motor disconnected.
2. Verify 3.3V rail and 10V rail before enabling outputs.
3. Keep `M_EN` low at boot and validate ADC readings for `CS0_A`, `CS0_B`, `VIN_MEA`.
4. Enable gate stage and command very low open-loop target first.
5. Confirm phase outputs at J2 with scope before loaded motor tests.
6. Add hard software cutoffs for overcurrent, overvoltage, and overtemp before sustained runs. Undervoltage protection may be delegated to UPS where present.

## 9. Related files

- `firmware/esp32-foc-mega/include/board_pins.h`
- `firmware/esp32-foc-mega/PINOUT.md`
- `firmware/esp32-foc-mega/src/main.cpp`
