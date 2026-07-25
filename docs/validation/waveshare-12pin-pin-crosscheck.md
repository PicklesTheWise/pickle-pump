# Waveshare 12-pin cross-check (from captured table)

Date: 2026-04-19
Source used: user-provided table image from Waveshare interface description

## Summary
- GPIO43 is mapped to TXD on the 12-pin connector in the board table and can be used as regular GPIO.
- Firmware uses GPIO43 as pump PWM, which is valid against the board table.
- GPIO44 is mapped to RXD on the 12-pin connector and is also general-purpose capable.
- Firmware uses GPIO44 as flow pulse input, which is valid against the board table.
- The table reserves I2C header pins as SCL=GPIO10 and SDA=GPIO11.
- Firmware touch currently uses I2C on GPIO1/GPIO3 for CST328, while the external header labels I2C on GPIO10/11.
- Current firmware behavior is hardware-validated as working (touch and flow confirmed).

## Pin-by-pin checklist

| Table pin label | Board function (from image) | Firmware assignment | Status | Notes |
| --- | --- | --- | --- | --- |
| SCL | GPIO10 (I2C only) | Touch SCL is GPIO3 in current firmware | Accepted (working) | External header I2C label differs from onboard touch wiring used by firmware. |
| SDA | GPIO11 (I2C only) | Touch SDA is GPIO1 in current firmware | Accepted (working) | External header I2C label differs from onboard touch wiring used by firmware. |
| TXD | GPIO43 (UART TX or GPIO) | Pump PWM on GPIO43 | Match | Valid use per table. |
| RXD | GPIO44 (UART RX or GPIO) | Flow pulse input on GPIO44 | Match | Valid use per table. |
| IO18 | GPIO18 | Pump enable on GPIO18 | Match | Valid use as spare GPIO. |
| IO15 | GPIO15 | Tach input on GPIO15 | Match | Valid use as spare GPIO. |
| D- | GPIO19 (USB differential) | Not reassigned in firmware | Match | Leave for USB unless intentionally repurposed in hardware design. |
| D+ | GPIO20 (USB differential) | Not reassigned in firmware | Match | Leave for USB unless intentionally repurposed in hardware design. |
| 3V3 | 3.3V output | N/A | Match | Power rail. |
| VBus | 5V | N/A | Match | Power rail. |
| GND | Ground | N/A | Match | Ground reference. |

## Firmware references
- controller/src/main.cpp
  - PUMP_PWM_PIN = 43
  - PUMP_EN_PIN = 18
  - TACH_PIN = 15
  - FLOW_PULSE_PIN = 44
  - TOUCH_SDA_PIN = 1
  - TOUCH_SCL_PIN = 3
  - TOUCH_RST_PIN = 2
  - TOUCH_INT_PIN = 4
  - LCD_BL_PIN = 5
- controller/include/waveshare_lgfx.h
  - LCD SCLK=40, MOSI=45, DC=41, CS=42, RST=39

## Recommendation
- Keep current firmware pin mapping as the baseline configuration.
- Only change touch I2C pins if you specifically need to route touch over the external 12-pin I2C header.
