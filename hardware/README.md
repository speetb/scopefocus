# Hardware

![The prototype with its case](../images/electronics.jpg)

## Parts

| Part | Pinout |
|---|---|
| [Seeeduino XIAO](https://wiki.seeedstudio.com/Seeeduino-XIAO/) | [seeeduino-xiao.jpg](pinouts/seeeduino-xiao.jpg) |
| [Fysetc TMC2130 v1.1](https://wiki.fysetc.com/docs/TMC2130) stepper motor driver | [tmc2130.png](pinouts/tmc2130.png) |
| [TMP36](https://www.analog.com/media/en/technical-documentation/data-sheets/TMP35_36_37.pdf) temperature sensor | [tmp36.jpg](pinouts/tmp36.jpg) |
| VS1838 infrared receiver (not used by the current firmware) | [vs1838.jpg](pinouts/vs1838.jpg) |
| Nema 17 stepper motor | |

## Board versions

The pins differ per board version. Select the set for your board at the top of the [sketch](../firmware/ScopeFocus/ScopeFocus.ino).

| Signal | Prototype and v1.0 (active by default) | v1.1 | v1.2 |
|---|---|---|---|
| Enable (EN) | 6 | 5 | 3 |
| Direction (DIR) | 5 | 4 | 2 |
| Step (STEP) | 4 | 3 | 1 |
| Chip select (CS) | 7 | 7 | 7 |
| Temperature sensor | A2 | A0 | A0 |
| Infrared receiver (not used) | 3 | 2 | unknown |
| Servo (not used) | 1 (v1.0) | 1 | unknown |

> **Warning:** do not use the v1.1 or v1.2 set on a prototype or v1.0 board. The motor won't move, and the firmware drives pins that are connected to the outputs of the temperature sensor and/or the infrared receiver, which can damage them.

## Drawings

The drawings are of v1.0. There are none of v1.1 and v1.2.

| Schematic | Circuit board |
|---|---|
| ![Schematic of v1.0](schematic-v1.0.png) | ![Circuit board of v1.0](pcb-v1.0.png) |

An early version of the KiCad files (`Focuser01.sch`, `Focuser01.kicad_pcb` and `Focuser01.pro`) is in the [history of this repository](https://github.com/speetb/scopefocus/tree/34145fb). These files are a day older than the drawings above, so compare them before you order a board.

## Wiring of v1.0

| XIAO pin | Connected to |
|---|---|
| D0 | TMC2130 DIAG1 (not used) |
| D1 | Servo signal (not used) |
| D2 / A2 | TMP36 output |
| D3 | VS1838 output (not used) |
| D4 | TMC2130 STEP |
| D5 | TMC2130 DIR |
| D6 | TMC2130 EN |
| D7 | TMC2130 CS |
| D8 (SCK) | TMC2130 SCK |
| D9 (MISO) | TMC2130 SDO |
| D10 (MOSI) | TMC2130 SDI |

| Connector | Pins |
|---|---|
| J1 Power in | 5.5 mm barrel connector, `+12V` in the schematic |
| J2 Motor | 1: M1B, 2: M1A, 3: M2A, 4: M2B |
| J3 Temperature sensor | 1: 3.3 V, 2: signal, 3: GND |
| J4 Servo | 1: 5 V, 2: signal, 3: GND |
| JP1 Motor power | 1-2: 5 V from USB, 2-3: barrel connector. Without motor power the focuser doesn't move |
