# 5-DOF manipulator (ESP32-S3)

Firmware for a 3D-printed 5-DOF arm: 4x MG996R and one 9 g servo, driven by a PCA9685. The ESP32-S3 runs kinematics,
motion and the web interface on its own. The arm is becoming a wall-mounted desk companion that carries a USB camera;
vision runs on the PC.

The servos send no position feedback: every angle reported by the firmware is **commanded**, not measured.

## Wiring

| ESP32-S3 | PCA9685 | |
|---|---|---|
| 3V3 | VCC | logic supply, separate from the servo supply |
| GND | GND | shared with the 5 V supply |
| GPIO 8 | SDA | |
| GPIO 9 | SCL | |

| Joint | 0 base | 1 shoulder | 2 elbow | 3 forearm roll | 4 wrist |
|---|---|---|---|---|---|
| PCA9685 channel | 7 | 0 | 1 | 2 | 3 |

Servos use an external 5 V / 10 A supply on V+.

## Build

```bash
cp include/secrets.example.h include/secrets.h   # then set WiFi name and password
pio run -t upload                                # use the native "USB" connector of the DevKitC-1
pio test -e native                               # unit tests on the PC, no hardware needed
```

Open `http://esp32-manipolatore.local`, or use the command line client (standard library only):

```bash
python3 tools/braccio.py diag
python3 tools/braccio.py bench 3    # one servo alone, in small pulse steps: use it before the first arm
python3 tools/braccio.py arm
python3 tools/braccio.py lookat -300 -500 0
```

The page needs no internet: three.js, fonts and models are served by the ESP32 (about 0.8 MB of flash). To work on it without
the arm, run `pio test -e native` once (it downloads ArduinoJson), then:

```bash
python3 tools/braccio_finto.py      # http://127.0.0.1:8765, reload to see changes in web/
```

## Before powering the servos

1. Support the arm and keep the area clear. At power-up the outputs are off (`disarmed`).
2. Put the arm by hand in the pose shown by `status`, switch on 5 V, then `arm`. Joints switch on one at a time, but each
   one moves to its commanded angle at full speed.
3. Never switch on 5 V while the arm is already armed: all servos would jump together. `release` first.
4. `release` cuts the pulses, so **the arm can fall**. `hold` stops it and keeps it powered.
5. Restarting the ESP32 does not release the servos: the pose is read back from the PCA9685. `release` before flashing.

## Layout

| Path | Content |
|---|---|
| `lib/arm_core/` | Plain C++: DH parameters, FK, damped least squares IK, look-at, trajectories, collision checks |
| `src/Controller.cpp` | 50 Hz control task and state machine; the only code that talks to the PCA9685 |
| `src/Commander.cpp` | Commands, IK and path checks, outside the control task |
| `include/Installation.h` | Where the arm is mounted and what it must not hit. **Still the old bench setup** |
| `web/` | Control page: `index.html`, `stile.css`, `comandi.js` (state, commands, safety), `scena.js` (3D twin), `braccio.bin` (real CAD meshes), `vendor/` |
| `src/WebInterface.cpp` | Serves the page from flash, `/config` and the WebSocket |
| `tools/genera_web.py` | `web/` → `include/WebAssets.h` (gzip). Runs by itself at every `pio run`; the header is not in git |
| `tools/esporta_mesh.py` | STEP → `web/braccio.bin`. Only needed if the CAD changes |
| `tools/braccio_finto.py` | Fake arm on 127.0.0.1: the real firmware logic compiled for the PC, to try the page without hardware |
| `tools/braccio.py` | PC client |
| `PROTOCOLLO.md` | JSON protocol, states and safety behaviour (Italian) |
| `hardware/` | CAD, documents and DH drawings |

Mechanical design: [Educative robotic cell](https://www.thingiverse.com/thing:4365085) by DIY-Robotics, CC BY 4.0.
