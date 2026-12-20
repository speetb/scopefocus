# Scopefocus

To reduce the amount of wires and additional modules on the telescope, this focuser controller is implemented on the back of a stepper motor and requires only 1 connection (USB)
At the same time, it will allow the use of more power and the connection to a temperature sensor and a RC servo (for future work).
The stepper driver is powered from either the USB or from an 5.5 mm barrel connector (up to 24 V) selectable by a jumper.

Currently works:
- Stepper motor control
- Reading temperature (in the background, every second while the motor stands still)
- Communication with EKOS using Moonlite protocol https://indilib.org/media/kunena/attachments/1/HighResSteppermotor107.pdf
- Backlash compensation: the final approach is always made from the same direction

Using hardware:
- Seeeduino XIAO https://wiki.seeedstudio.com/Seeeduino-XIAO/
- Fysetc TMC2130 v1.1 stepper motor driver https://wiki.fysetc.com/TMC2130
- TMP36 temperature sensor connected via a three-pin connector https://www.analog.com/media/en/technical-documentation/data-sheets/TMP35_36_37.pdf
- VS1838 IR receiver (on the v1.0 board, but not used by the current firmware: IR support was removed in June 2024)
- Nema 17 stepper motor

No extra libraries are needed. The firmware compiles with Seeed SAMD Boards 1.8.5 (board: Seeeduino XIAO).

## Installing

Download the whole repository and open `Seeeduino_TMC2130_accelstepper/Seeeduino_TMC2130_accelstepper.ino` in the Arduino IDE. Keep `FastStepper.h` and `FastStepper.cpp` in the same folder: they are the stepper library of this project. It replaces AccelStepper and makes the steps in a timer interrupt, see the explanation at the top of `FastStepper.h`.

## Board versions

The pins differ per board version. Before uploading, check that the pin definitions at the top of `Seeeduino_TMC2130_accelstepper.ino` match your board: uncomment the set for your version and comment out the others. **The v1.2 set is active by default.**

| Signal | Prototype and v1.0 | v1.1 | v1.2 (default) |
|---|---|---|---|
| Enable (EN) | 6 | 5 | 3 |
| Direction (DIR) | 5 | 4 | 2 |
| Step (STEP) | 4 | 3 | 1 |
| Chip select (CS) | 7 | 7 | 7 |
| Temperature sensor | A2 | A0 | A0 |

With the wrong set the motor will not move. Do not use the v1.1 or v1.2 set on a v1.0 board: it drives pins that are connected to the outputs of the temperature sensor and/or the IR receiver.

`Schematic.PNG` and `PCB01.PNG` show v1.0. There are no drawings of v1.1 and v1.2 in this repository.

An early version of the v1.0 KiCad files is available in the [history of this repository](https://github.com/speetb/scopefocus/tree/34145fb) (`Focuser01.sch`, `Focuser01.kicad_pcb` and `Focuser01.pro`). They are from the day before the final `Schematic.PNG` and `PCB01.PNG`, so check them against those images before ordering a board.

## TODO

- ~~Implement faster IR recieve library. Maybe: https://github.com/NicoHood/IRLremote~~ Library only for AVR/ ESP boards
- ~~Make temp reading fast (fast analog read) and non-blocking (example: BlinkWithOutDelay).~~ Done
- ~~Reduce/ eliminate floating point math.~~ Done
- ~~Create own fast stepper library using:~~ Done, see `FastStepper.h`
  - ~~Direct port manipulation https://forum.seeedstudio.com/t/direct-port-access-in-arduino-ide/253807/6~~
  - ~~50 % duty cycle step pulsewidth as needed for TMC2130 mycroplyer https://download.mikroe.com/documents/datasheets/TMC220x_TMC222x_Datasheet.pdf#page=59~~
  - Not done: microstepping to low value for fast moves and more micro-stepping in the last phase of movement. The TMC2130 already interpolates the steps to 256 microsteps and making the steps takes the XIAO only a few percent of its time, so it would add a risk of position errors for little gain.
- ~~Eliminate backlash by always moving from one direction as the final move.~~ Done
 
Not for now, but something to think about:
- Use the servo output and enable 'mirror lock' as a functionality (bool MirrorLock = true/ false) for Schmidt-Cassegrain telescopes.

Code originally adopted from https://github.com/orlyandico/arduino-focuser-moonlite

The settings and the current formula for the TMC2130 come from the TMC2130Stepper library by teemuatlut (MIT license) https://github.com/teemuatlut/TMC2130Stepper


Here is the prototype connected to my 8" Celestron:
![Focuser attached to telescope](https://raw.githubusercontent.com/speetb/scopefocus/main/Installed.jpg)
