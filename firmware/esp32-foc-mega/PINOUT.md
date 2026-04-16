# MKS ESP32 FOC Mega Pinout (From Schematic)

Source: `MKS ESP32 FOC Mega_SCH.pdf` in project root.

## Core motor-control nets

- PA0 -> GPIO32
- PB0 -> GPIO33
- PC0 -> GPIO25
- M_EN -> GPIO12
- CS0_A -> GPIO39 (SENSOR_VN)
- CS0_B -> GPIO36 (SENSOR_VP)
- VIN_MEA -> GPIO13

## Inverter/driver section notes

- Driver IC: FD6287T (3-phase gate driver)
- MOSFET stage: AP30H80Q devices in 3 half-bridges
- Phase outputs on terminal J2:
  - J2-1: A0
  - J2-2: B0
  - J2-3: C0
- Current shunts/amplifiers:
  - INA240A2 (U7) output CS0_A
  - INA240A2 (U8) output CS0_B

## Debug/expansion headers

- H1 (2x5):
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

- U6 (6P SPI-style):
  - 2 CS (GPIO5)
  - 3 SCLK (GPIO18)
  - 4 MISO (GPIO19)
  - 5 MOSI (GPIO23)
  - 6 3.3V

- J3 (4P):
  - 1 3.3V
  - 2 IO15
  - 3 IO4
  - 4 GND

## Important caveat

In the ESP32 block, labels SDA0/MISO share GPIO19 and SCL0/SCLK share GPIO18. Treat these as net aliases in the schematic, and avoid assigning conflicting runtime functions in firmware.
