<div align="center">

# ReamerBoi

**Automated Drill / Reamer Control System**

[![license: MIT](https://img.shields.io/badge/license-MIT-blue.svg?style=flat-square)](LICENSE)

</div>

---

## Overview

Firmware and app definition for ReamerBoi, an automated drill/reamer built on the Teknic ClearCore platform. A ClearPath-SD motor drives the Z feed axis and a second drives the spindle, with torque-based crash and overload protection, a home proximity sensor and a light curtain e-stop.

**Designed to work with:** [BR Equipment Control App](https://github.com/bluerobotics/br-equipment-control-app) - A Python/Tkinter GUI for controlling and monitoring ReamerBoi and other Blue Robotics manufacturing equipment.

## Features

- **Z feed + spindle control** - Step/dir ClearPath-SD motors on M-0 (Z) and M-1 (spindle)
- **Drill cycles** - Feed down to a target depth with optional dwell, then retract
- **Sensor homing** - Homes to a proximity sensor on DI-6, with torque-only fallback
- **Light curtain e-stop** - Fail-safe NPN curtain on DI-7 latches an e-stop if anything moves while blocked
- **Load protection** - Spindle overload/stall and Z crash detection from HLFB measured torque
- **Pause/resume/reset** - Feed hold and fault recovery from the app
- **USB Serial communication** - Plain text command protocol with periodic telemetry

---

## Repository Layout

| Path | Contents |
|------|----------|
| `firmware/reamerboi/reamerboi.ino` | ClearCore firmware (Arduino IDE) |
| `definition/` | Device definition for the BR Equipment Control App: commands, telemetry, GUI and operator view |
| `scripts/` | Job scripts (`run_job.breq`) and per-part profiles (`profiles/`) |

---

## Building

### Requirements

- **Arduino IDE** with the **Teknic ClearCore** board package installed

### Build and Flash

1. Open `firmware/reamerboi/reamerboi.ino` in the Arduino IDE
2. Select the ClearCore board and its USB port
3. Upload

### Motor Setup (MSP)

Both motors need:

- Step and Direction input
- HLFB mode "Measured Torque" at 482 Hz, so torque is reported continuously while enabled
- MSP homing **off** on Z (the firmware homes itself)

Machine settings (steps/mm, limits, speeds, homing, curtain and torque thresholds) are constants at the top of `reamerboi.ino` and must match MSP and the mechanics.

---

## Communication Protocol

The firmware uses a plain text line protocol over USB serial:

- Commands: `home`, `move_z <position> <speed>`, `jog_z <distance> <speed>`, `drill <end_z> <feed> <dwell>`, `spindle_on <rpm>`, `spindle_off`, `idle_z`, `pause`, `resume`, `reset`, `disable`
- Status: `REAMERBOI_DONE: <command>`, `REAMERBOI_ERROR: <command> - <message>`
- Telemetry: `REAMERBOI_TELEM: state=...;homed=...;z_pos=...;...`

See `definition/commands.json` and `definition/telemetry.json` for the full command and telemetry reference.

---

## Hardware Configuration

### Motors
- **M-0**: Z feed axis. 0 = top hard stop, positive = down
- **M-1**: Spindle. Positive = cutting direction

### Inputs
- **DI-6**: Home proximity sensor (NPN N.O., AutomationDirect DW-AS-611-M12)
- **DI-7**: Light curtain (JLCMC LE066ANCPE02G, NPN N.C.)

**Note:** Z has no position feedback and falls when unpowered, so its position is treated as unknown until re-homed any time the Z motor loses power.

---

## Contributing

For issues, feature requests, or contributions, please open an issue or pull request on GitHub.

---

<div align="center">

Made with 💙 by the Blue Robotics team and contributors worldwide

---

<img src="assets/logo.png" alt="Blue Robotics" width="300">

**[bluerobotics.com](https://bluerobotics.com)** | Manufacturing Equipment Control

</div>
