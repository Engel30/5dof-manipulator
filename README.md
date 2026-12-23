# Desk companion arm

[![CI](https://github.com/Engel30/5dof-manipulator/actions/workflows/ci.yml/badge.svg)](https://github.com/Engel30/5dof-manipulator/actions/workflows/ci.yml)

A 3D-printed 5-DOF arm that will hang from the shelf above a desk and point a USB camera where it is needed: at the person, at
a sheet of paper, or at both. An ESP32-S3 runs kinematics, motion and the control page on its own; vision will run on a PC.

![Simulation of the arm hanging above the desk, with the camera frustum and the simulated camera view](docs/images/simulation.jpg)

*Browser simulation used to choose where to mount the arm. The green volume is the camera's field of view; bottom right, what
the camera would see.*

## Status

| Part | State |
|---|---|
| Firmware: kinematics, motion, safety states, web page | Works; first moves on the real arm done |
| Mounting study and simulation | Done; room measurements come from photos (about ±3 cm) |
| Electronics enclosure | Designed and load-tested in simulation; not printed yet |
| Camera, tracking, gestures | Planned, see the [roadmap](docs/roadmap.md) |

Known problems, also in the roadmap: jerky motion at low speed and unexplained resets of the ESP32.

## What is inside

- **Kinematics on the microcontroller.** Forward kinematics, damped least squares IK and a look-at solver that aims the camera
  at a point with only five joints. [Details](docs/kinematics.md)
- **Motion that can be interrupted.** A 50 Hz control task with velocity- and acceleration-limited profiles, a state machine
  that starts with the servos off, and collision checks before a move. [Details](docs/firmware.md)
- **A control page served by the ESP32**, with a 3D twin built from the CAD. It needs no internet connection.
- **Tests without hardware.** The kinematics and the firmware logic run on a PC against a simulated PCA9685; the same code
  drives a fake arm, so the page can be tried with nothing connected.
- **A mounting study in the browser**: collisions with the real shape of the arm, camera view and legibility of text on the
  desk. [Details](docs/simulation.md)

![Control page connected to the fake arm](docs/images/control-page.jpg)

*Control page (in Italian) connected to the fake arm.*

## How it fits together

```mermaid
flowchart LR
  subgraph PC
    B["Browser: control page"]
    C["braccio.py: command line"]
    V["Vision (planned)"]
  end
  subgraph ESP["ESP32-S3"]
    W["Web server and WebSocket"] --> K["Commander: IK, path and collision checks"]
    K --> M["Controller: 50 Hz motion"]
  end
  B <-->|JSON| W
  C <-->|"JSON over WiFi or serial"| K
  V -.->|"JSON (planned)"| W
  M -->|I2C| P["PCA9685"]
  P -->|PWM| S["5 servos"]
  U["USB camera (planned)"] -.-> V
```

The servos send no position feedback: every angle the firmware reports is **commanded**, not measured.

## Try it without hardware

You need Python 3, a C++17 compiler and [PlatformIO](https://platformio.org/install/cli).

```bash
cd firmware
pio test -e native               # 68 tests on the PC; also downloads ArduinoJson
python3 tools/braccio_finto.py   # fake arm: http://127.0.0.1:8765
```

For the mounting simulation:

```bash
cd simulation
python3 -m http.server 8000      # then open http://127.0.0.1:8000/simulazione.html
```

## Run it on the arm

```bash
cd firmware
cp include/secrets.example.h include/secrets.h   # set WiFi name and password; not tracked by git
pio run -t upload                                # native "USB" connector of the ESP32-S3-DevKitC-1
python3 tools/braccio.py diag
python3 tools/braccio.py bench 3                 # one servo alone, before the first arm
```

The control page is at `http://esp32-manipolatore.local`.

**Before powering the servos:**

1. Support the arm and keep the area clear. At power-up the outputs are off (`disarmed`).
2. Put the arm by hand in the pose shown by `status`, switch on the 5 V supply, then `arm`. Joints switch on one at a time, but
   each one moves to its commanded angle at full speed.
3. Never switch on 5 V while the arm is already armed: all servos would jump together. `release` first.
4. `release` cuts the pulses, so **the arm can fall**. `hold` stops it and keeps it powered.
5. Restarting the ESP32 does not release the servos: the pose is read back from the PCA9685. `release` before flashing.

`firmware/include/Installation.h` describes where the arm is mounted and what it must not hit. It still describes the test bench.

## Repository

| Path | Content |
|---|---|
| [`firmware/`](firmware) | ESP32-S3 firmware (PlatformIO), tests, control page, PC tools |
| [`hardware/`](hardware) | CAD of the arm, DH drawings, parametric sources of the electronics enclosure |
| [`simulation/`](simulation) | Mounting study in the browser |
| [`docs/`](docs) | [Firmware](docs/firmware.md) · [Protocol](docs/protocol.md) · [Kinematics](docs/kinematics.md) · [Hardware](docs/hardware.md) · [Simulation](docs/simulation.md) · [Roadmap](docs/roadmap.md) |

Documentation is in English; code comments and user interfaces are in Italian.

## Credits

The arm's mechanical design is the [Educative robotic cell](https://www.thingiverse.com/thing:4365085) by DIY-Robotics,
[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The meshes in the control page and in the simulation are converted
from it. Third-party web assets are listed in [`firmware/web/vendor/README.md`](firmware/web/vendor/README.md).
