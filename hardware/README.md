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

| Signal | Prototype, v1.0, v1.3 and v2.0 (active by default) | v1.1 | v1.2 |
|---|---|---|---|
| Enable (EN) | 6 | 5 | 3 |
| Direction (DIR) | 5 | 4 | 2 |
| Step (STEP) | 4 | 3 | 1 |
| Chip select (CS) | 7 | 7 | 7 |
| Temperature sensor | A2 | A0 | A0 |
| Infrared receiver (not used) | 3 (none on v2.0) | 2 | unknown |
| Servo (not used) | 1 (none on v2.0) | 1 | unknown |

> **Warning:** do not use the v1.1 or v1.2 set on a prototype, v1.0, v1.3 or v2.0 board. The motor won't move, and the firmware drives pins that are connected to the outputs of the temperature sensor and/or the infrared receiver, which can damage them.

There are no drawings of v1.1 and v1.2.

## Circuit board v2.0

v2.0 is a compact version: 34.4 × 35.6 mm, against 41.9 × 40.6 mm for v1.0 and v1.3. It has only through-hole parts and no resistors. The infrared receiver, the servo header, the 5 V connection and the motor power jumper are gone: the motor always gets its power from the barrel jack, and the XIAO gets its power from USB. The pins are the same as on v1.0, so the firmware needs no change. It doesn't fit the v1.0 case; see [Case](#case) for a new one.

> **Not tested yet.** The design passes KiCad's electrical and design rule checks, but no board has been made yet. Before you order, print [the 1:1 drawing](kicad-v2.0/production/ScopeFocus-v2.0-print-1to1.pdf) at 100 % (no "fit to page") and lay the parts on it.

| Top | Bottom |
|---|---|
| ![Top of the v2.0 circuit board](pcb-v2.0-top.png) | ![Bottom of the v2.0 circuit board](pcb-v2.0-bottom.png) |

[Schematic of v2.0](schematic-v2.0.svg)

### Files

| File | Contents |
|---|---|
| [kicad-v2.0/ScopeFocus.kicad_pro](kicad-v2.0/ScopeFocus.kicad_pro) | KiCad project: open this file in KiCad 10 |
| [kicad-v2.0/ScopeFocus.kicad_sym](kicad-v2.0/ScopeFocus.kicad_sym), [kicad-v2.0/ScopeFocus.pretty](kicad-v2.0/ScopeFocus.pretty) | Symbols and footprints of the XIAO, the TMC2130 module and the headers. The project finds them by itself |
| [kicad-v2.0/production/ScopeFocus-v2.0-gerbers.zip](kicad-v2.0/production/ScopeFocus-v2.0-gerbers.zip) | Gerber and drill files to order the board |
| [kicad-v2.0/production/ScopeFocus-v2.0-BOM.csv](kicad-v2.0/production/ScopeFocus-v2.0-BOM.csv) | Parts list |
| [kicad-v2.0/production/ScopeFocus-v2.0-print-1to1.pdf](kicad-v2.0/production/ScopeFocus-v2.0-print-1to1.pdf) | Top side at actual size, to check the fit |

The board has 2 layers. Any board maker can produce it with its standard settings: 1.6 mm thick, smallest track and gap 0.2 mm, smallest hole 0.4 mm. Upload the zip file as it is.

### Changes from v1.3

- **Motor power always from the barrel jack** (7-24 V, centre positive). No jumper, no 5 V from USB, no servo header.
- **No infrared receiver**: the firmware doesn't use it. D3 stays free.
- **Only through-hole parts**: D1 is a 1N5819 (DO-41) and C1 is 6.3 mm wide.
- **No resistors and no small capacitors.** The firmware averages 64 temperature readings, so the TMP36 needs no filter (R1 and C2). The driver is off while its EN pin is open (Fysetc), so it needs no pull-up (R2); v1.0 had none either. C3 is left out as well: the XIAO and the driver module have their own decoupling capacitors.
- **No holes for DIAG0, DIAG1 and VREF**: the firmware doesn't use them. Solder the driver module without these three extra pins.
- **XIAO on pin headers** instead of soldered flat.
- **Ground planes on both sides**, 1.0 mm tracks for the motor power and 0.6 mm for the motor coils.

### Assembly notes

- Mount the XIAO and the driver module on female headers so you can swap them, or solder them on male headers. The XIAO's USB socket sticks out over the top edge.
- D1 stands upright: its band (cathode) at the bottom on the round pad, the bent lead in the hole marked **A**.
- C1: the long lead (+) goes in the hole marked **+**.
- J2 (motor) and J3 (TMP36) form a single row of 7 pins at 2.54 mm pitch: one 1 × 7 header, straight or right-angled, fits.
- The opening of the barrel jack is at the right edge.
- With USB only, the XIAO runs but the motor doesn't move. 1N5819 carries 1 A, which is enough for 1 A RMS coil current: the driver draws less from the supply than it sends through the coils.

### Case

A 3D-printable case for v2.0 slides over the back of the Nema 17 motor, like the case of the prototype. It is 46.6 × 46.6 mm and 39.6 mm high with the lid, and it covers the last 14 mm of the motor. One M3 screw holds it on the motor, and three M3 screws hold the lid.

> **Not tested yet.** The case was checked against a model of the board and its parts (no overlaps, the USB and power plugs pass through their openings), but it hasn't been printed yet.

| Closed | Open, with the board | Motor side | Lid, inside |
|---|---|---|---|
| ![Closed case](case-v2.0/case-closed.png) | ![Open case with the board](case-v2.0/case-open.png) | ![Motor side of the case](case-v2.0/case-motor-side.png) | ![Inside of the lid](case-v2.0/lid-inside.png) |

| File | Contents |
|---|---|
| [case-v2.0/ScopeFocus-v2.0-case.stl](case-v2.0/ScopeFocus-v2.0-case.stl), [case-v2.0/ScopeFocus-v2.0-lid.stl](case-v2.0/ScopeFocus-v2.0-lid.stl) | Ready to print, already in print orientation |
| [case-v2.0/ScopeFocus-v2.0-case.step](case-v2.0/ScopeFocus-v2.0-case.step), [case-v2.0/ScopeFocus-v2.0-lid.step](case-v2.0/ScopeFocus-v2.0-lid.step) | For Fusion or another CAD program, in assembled position |
| [case-v2.0/ScopeFocusCase](case-v2.0/ScopeFocusCase) | Fusion script that builds the case as an editable design |

**Changing sizes in Fusion.** In Fusion, open Utilities › Add-Ins › Scripts and Add-Ins (Shift+S), add the [ScopeFocusCase](case-v2.0/ScopeFocusCase) folder with the **+** button, and click Run. A new design opens with the bodies "Case" and "Lid". To change a size, edit the values in `P` at the top of `ScopeFocusCase.py` and run it again. The main ones:

| Value | Default | Change it when |
|---|---|---|
| `fit` | 0.3 mm | the case is too tight or too loose on the motor |
| `space` | 17 mm | you use Dupont plugs on J2 and J3: set it to 22 mm. The default fits wires soldered to the pins |
| `xiao_lift` | 8.5 mm | the XIAO sits on short male pins instead of female headers: set it to 2.5 mm, so the USB opening moves down |
| `sleeve` | 14 mm | the motor's cable connector is further from its back end: the case then covers more of the motor |

**Printing.**
- Print the case with the open end on the bed, and the lid with its flat side down. Neither needs supports.
- The floor between the motor and the board spans 42.6 mm. Most slicers bridge that well; if yours doesn't, use supports under the floor only.
- PETG or ASA stands the warmth of the motor better than PLA.

**Assembly.**
1. Lay the board in from the top, components up. Its supports keep it 3 mm above the floor.
2. Put the lid on. Its two clamps hold the board down.
3. Fix the lid with three M3 × 8 screws, which cut their own thread.
4. Turn the case so the cable slot faces the motor's cable, and slide it over the back of the motor.
5. Fix the case with an M3 × 8 screw in the hole on the side; tighten it gently. The TMP36 cable leaves through the same slot.

## Circuit board v1.3

v1.3 is a KiCad design of the v1.0 board with a few improvements. It uses the same parts, the same pins and the same outline, and the USB socket, power jack, connectors and infrared receiver are in the same places, so it fits the existing case and the firmware needs no change.

> **Not tested yet.** The design passes KiCad's electrical and design rule checks, but no board has been made yet. Before you order, print [the 1:1 drawing](kicad-v1.3/production/ScopeFocus-v1.3-print-1to1.pdf) at 100 % (no "fit to page") and lay the parts and the case on it.

| Top | Bottom |
|---|---|
| ![Top of the v1.3 circuit board](pcb-v1.3-top.png) | ![Bottom of the v1.3 circuit board](pcb-v1.3-bottom.png) |

[Schematic of v1.3](schematic-v1.3.svg)

### Files

| File | Contents |
|---|---|
| [kicad-v1.3/ScopeFocus.kicad_pro](kicad-v1.3/ScopeFocus.kicad_pro) | KiCad project: open this file in KiCad 10 |
| [kicad-v1.3/ScopeFocus.kicad_sym](kicad-v1.3/ScopeFocus.kicad_sym), [kicad-v1.3/ScopeFocus.pretty](kicad-v1.3/ScopeFocus.pretty) | Symbols and footprints of the XIAO, the TMC2130 module, the infrared receiver and the headers. The project finds them by itself |
| [kicad-v1.3/production/ScopeFocus-v1.3-gerbers.zip](kicad-v1.3/production/ScopeFocus-v1.3-gerbers.zip) | Gerber and drill files to order the board |
| [kicad-v1.3/production/ScopeFocus-v1.3-BOM.csv](kicad-v1.3/production/ScopeFocus-v1.3-BOM.csv) | Parts list |
| [kicad-v1.3/production/ScopeFocus-v1.3-print-1to1.pdf](kicad-v1.3/production/ScopeFocus-v1.3-print-1to1.pdf) | Top side at actual size, to check the fit |

The board is 41.9 × 40.6 mm with 2 layers. Any board maker can produce it with its standard settings: 1.6 mm thick, smallest track and gap 0.2 mm, smallest hole 0.4 mm. Upload the zip file as it is.

### Changes from v1.0

- **Reverse polarity protection**: a Schottky diode (D1) between the power jack and the motor power jumper. A reversed power supply no longer damages the driver. USB power does not pass through D1, so the motor still gets the full 5 V when the jumper is on USB.
- **Driver off at start-up**: R2 holds the driver's EN pin high until the firmware takes over, so the motor doesn't twitch when the XIAO starts or is being programmed.
- **Cleaner temperature reading**: R1 and C2 filter motor noise from the TMP36 signal. C3 decouples the 3.3 V supply at the driver.
- **Holes that fit pin headers**: the driver holes are 1.0 mm (0.76 mm in v1.0), so standard square header pins fit.
- **XIAO footprint for both ways of mounting**: solder the XIAO flat on the board (on its castellated edge) or on header pins.
- **Ground planes on both sides** and wide tracks (1.5 mm) for the motor power.
- **Labels** on the board for all connectors, the driver pins and the jumper.

### Assembly notes

- C2, C3, R1, R2 and D1 are 1206 and SMA parts with large pads for hand soldering. D1 has its cathode band towards the left (the jumper).
- Bend the leads of the infrared receiver so that it lies flat to the left, over the board, as in the prototype. It then looks up through the window in the case. The area under it is kept free of parts. You can leave it out: the firmware doesn't use it yet.
- C1 can stand upright, or lie flat towards the infrared receiver if the case is too low.
- JP1 selects the motor power: jumper on **USB** (pins 1-2) for 5 V from USB, or on **EXT** (pins 2-3) for the power jack (7-24 V, centre positive). Without a jumper the motor doesn't move.
- The motor and sensor connectors can be straight or right-angled pin headers. J3, J4 and JP1 sit next to each other at 2.54 mm pitch, so a single 3 × 3 right-angled header fits as well.
- The three small holes next to the driver's EN pin fit the extra pins of the Fysetc module. As in v1.0, the one furthest from EN (pin 19) is connected to D0 as DIAG1. The firmware doesn't use it, so you can leave these three pins off.

## Board v1.0

![Schematic of v1.0](schematic-v1.0.png)

![Circuit board of v1.0](pcb-v1.0.png)

An early version of the v1.0 KiCad files (`Focuser01.sch`, `Focuser01.kicad_pcb` and `Focuser01.pro`) is in the [history of this repository](https://github.com/speetb/scopefocus/tree/34145fb). These files are a day older than the drawings above. In them, VM and GND of the driver are swapped. v1.3 follows the drawings and the Fysetc pinout.

### Wiring of v1.0, v1.3 and v2.0

| XIAO pin | Connected to |
|---|---|
| D0 | TMC2130 DIAG1 (not used; not connected in v2.0) |
| D1 | Servo signal (not used; not connected in v2.0) |
| D2 / A2 | TMP36 output (through R1 in v1.3) |
| D3 | VS1838 output (not used; not connected in v2.0) |
| D4 | TMC2130 STEP |
| D5 | TMC2130 DIR |
| D6 | TMC2130 EN (with pull-up R2 in v1.3) |
| D7 | TMC2130 CS |
| D8 (SCK) | TMC2130 SCK |
| D9 (MISO) | TMC2130 SDO |
| D10 (MOSI) | TMC2130 SDI |

| Connector | Pins |
|---|---|
| J1 Power in | 5.5 mm barrel connector, centre positive. v1.0: 12 V; v1.3 and v2.0: 7-24 V |
| J2 Motor | 1: M1B, 2: M1A, 3: M2A, 4: M2B. One coil is M1A-M1B, the other M2A-M2B |
| J3 Temperature sensor | 1: 3.3 V, 2: signal, 3: GND |
| J4 Servo (not in v2.0) | 1: 5 V, 2: signal, 3: GND |
| JP1 Motor power (not in v2.0) | 1-2: 5 V from USB, 2-3: barrel connector. Without motor power the focuser doesn't move. v2.0 always uses the barrel connector |

> Never connect or disconnect the motor while the power is on. That can damage the driver.
