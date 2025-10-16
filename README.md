# NAVISWIM PROJECT

## Overview
This project is a **wireless cue system** to help swimming coaches communicate with visually impaired swimmers.
It uses two **Seeed Studio XIAO nRF52840** boards — one as the **Host (coach button device)** and one as the **Client (swimmer wristband)** — connected via Bluetooth Low Energy (BLE).

- The **Host** has two buttons and an OLED screen.
- The **Client** has a vibration motor.
- When the coach presses a button, the swimmer feels a corresponding vibration pattern.

---

## Components

| Role | MCU | Interface | Power | Feedback |
|------|-----|------------|--------|-----------|
| **Host** | XIAO nRF52840 (Central) | OLED (SH1106 I²C), 2 control buttons, 1 power button | 3.7 V Li-ion via VBAT | RGB LED, OLED battery display |
| **Client** | XIAO nRF52840 (Peripheral) | Vibration motor driver, 1 power button | 3.7 V Li-ion via VBAT | Vibration motor patterns |

---
## Wiring
### Host (Coach Button Device)
3V3 ── OLED VCC
GND ── OLED GND
SCL ── OLED SCL (D7)
SDA ── OLED SDA (D6)
D2 ── Solid Button → GND
D3 ── Blink Button → GND
D6 ── Power Button → GND

### Client (Swimmer Wristband)
D6 ── Power Button → GND
D2 ── Flyback Diode → Vibration Motor Transistor
GND → Motor → NPN Transistor → 3V3
