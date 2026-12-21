# ScopeFocus

A small motor focuser for telescopes. The electronics sit on the back of the stepper motor, so it needs only one cable: USB. It works with EKOS (KStars/INDI) as a MoonLite focuser.

![ScopeFocus on an 8" Celestron](images/installed.jpg)

> **Status (December 2026):** the firmware has been largely rewritten: motor control, motor driver and temperature measurement. It compiles for all board versions and passed the tests in a simulator, but it has **not been tested on a real motor yet**, see [Next steps](#next-steps). The last version before these changes is [877cc9c](https://github.com/speetb/scopefocus/tree/877cc9c) (June 2024).

## Features

- Control from EKOS over USB, with the Moonlite protocol
- Smooth and quiet motor control, with steps that are not delayed by USB traffic
- Backlash compensation: the final approach is always made from the same direction
- Temperature measurement, every second while the motor stands still
- Checks before every move that the motor driver responds, so the position stays right without motor power
- Power from USB or from a 5.5 mm barrel connector (up to 24 V), selected with a jumper
- No extra Arduino libraries needed

The board also has an infrared receiver and a connector for an RC servo. The current firmware doesn't use them.

## Contents

| Folder | Contents |
|---|---|
| [firmware/ScopeFocus](firmware/ScopeFocus) | The Arduino sketch, with its own stepper library `FastStepper` |
| [hardware](hardware/README.md) | Parts, pins per board version, wiring, the KiCad designs of circuit boards v1.3 and v2.0, and a 3D-printable case for v2.0 |
| [images](images) | Photos |

## Installing

1. Download or clone the whole repository.
2. In the Arduino IDE, add this address under *File > Preferences > Additional boards manager URLs*: `https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json`
3. Install **Seeed SAMD Boards** in the boards manager (tested with 1.8.5) and select the board **Seeeduino XIAO**.
4. Open `firmware/ScopeFocus/ScopeFocus.ino`. Keep the `FastStepper` files in the same folder.
5. **Select the pins of your board version** at the top of the sketch: uncomment the set for your board and comment out the others. The set for the prototype, v1.0, v1.3 and v2.0 is active by default.
6. Upload the sketch.

> **Warning:** the wrong pin set can damage the temperature sensor or the infrared receiver. See the [pins per board version](hardware/README.md#board-versions).

## Settings

The settings are at the top of the sketch, each with a short explanation. These are the ones you are most likely to change:

| Setting | Default | Meaning |
|---|---|---|
| `TurnDir` | `true` | Direction of rotation |
| `RunCurrent` | 1000 | Motor current when moving, in mA |
| `HoldCurrent` | 100 | Motor current when standing still, in mA |
| `MaxSpeed` | 3000 | Speed in microsteps/s |
| `MaxAcc` | 6000 | Acceleration in microsteps/s² |
| `Microsteps` | 16 | Microsteps per full step |
| `Backlash` | 500 | How far to go too far on outward moves, in microsteps |

The sketch doesn't compile if a speed, current or microstep setting is not possible, and tells you which one.

## Using it with EKOS

Select the **MoonLite** focuser and the serial port of the Seeeduino XIAO. The baud rate doesn't matter, because the XIAO has a USB connection of its own.

Positions are in microsteps. The focuser doesn't remember its position without power: it always starts at 10000, so that there is room to move both ways.

- **Motor power:** you can switch it on before or after connecting USB. Without motor power the focuser refuses to move. EKOS may still report that the focuser reached the requested position, but the position it shows doesn't change. Switch on the power and repeat the move.
- **Backlash:** the firmware already compensates for it. EKOS has its own backlash and overscan settings: use either those or the `Backlash` setting of the firmware, not both.
- **Temperature compensation:** use *Adaptive Focus* in EKOS, with the focuser as the temperature source.

### Supported commands

| Command | Function |
|---|---|
| `:GP#` | Get the current position |
| `:GN#` | Get the target position |
| `:SNxxxx#` | Set the target position |
| `:FG#` | Start the move, if there is motor power |
| `:FQ#` | Stop. The motor brakes first, at full speed this takes 750 microsteps |
| `:GI#` | Is the motor moving? `01` or `00` |
| `:SPxxxx#` | Give the current position a new number, without moving |
| `:PH#` | Same, with position 10000 |
| `:GT#` | Get the temperature in half degrees Celsius |
| `:GV#` | Get the firmware version (`12`) |
| `:GB#` `:GC#` `:GD#` `:GH#` | Always give the same answer: `00`, `02`, `04` and `00` |

All numbers are hexadecimal, temperatures below zero are two's complement. Garbled commands are ignored, and so are other commands, such as those for speed, half steps and temperature compensation. The [INDI driver](https://github.com/indilib/indi/blob/master/drivers/focuser/moonlite.cpp) shows how EKOS uses the protocol.

## How it works

- **Steps** are made in a timer interrupt. See the explanation at the top of [FastStepper.h](firmware/ScopeFocus/FastStepper.h).
- **The motor driver** (TMC2130) forgets its settings without motor power. That is why the firmware sends them again before every move, and reads one back to check that the driver responds.
- **Microsteps:** the driver interpolates the steps to 256 microsteps by itself. That is why the firmware doesn't change the microstep setting during a move: it would add a risk of position errors for little gain.
- **The temperature** is averaged over 64 readings by the analog-to-digital converter itself. The firmware only picks up the result.

## Known issues

- If the motor power fails during a move, the firmware doesn't notice. The position is then no longer right.

## Next steps

The new firmware is on the `faststepper` branch. Test it on a telescope before merging it into `main`:

- [ ] Short outward move, for example 200 steps: it turns the right way, goes 500 steps too far and comes back.
- [ ] Long move both ways and back to the start: the focuser ends exactly where it began.
- [ ] Stop halfway through a long move: it brakes within about half a second and stays there.
- [ ] Temperature: EKOS shows the right value.
- [ ] Move without motor power: the position stays the same. After switching on the power, the same move works.
- [ ] The motor runs quietly and doesn't get hotter than before.

If the focuser refuses every move, the reply of the motor driver doesn't arrive. Check the motor power and the wire between D9 and SDO.

When everything works: remove the status notice at the top and this section, and merge the branch.

## Ideas

- Remember the position without power.
- Use the servo connector for a mirror lock on Schmidt-Cassegrain telescopes.
- Bring back the infrared remote control, which was removed in June 2024. [IRLremote](https://github.com/NicoHood/IRLremote) is fast, but only works on AVR and ESP boards. [IRremote](https://github.com/Arduino-IRremote/Arduino-IRremote) uses the same timer (TC3) as `FastStepper` by default, so it needs another one.

## Credits

- Originally based on [arduino-focuser-moonlite](https://github.com/orlyandico/arduino-focuser-moonlite) by orlyandico.
- The settings and the current formula for the TMC2130 come from the [TMC2130Stepper](https://github.com/teemuatlut/TMC2130Stepper) library by teemuatlut (MIT license).

ScopeFocus is available under the [BSD 2-Clause license](LICENSE).
