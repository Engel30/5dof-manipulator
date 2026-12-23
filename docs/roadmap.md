# Roadmap

The goal is a desk companion: the arm hangs under a shelf, carries a USB camera, looks at what you ask it to and reacts to
gestures. This page separates what works from what is only planned.

## Works today

| Area | State |
|---|---|
| Kinematics | Forward kinematics, damped least squares IK and look-at ([kinematics.md](kinematics.md)) |
| Motion | Per-joint velocity and acceleration limits, synchronized moves, path collision checks |
| Firmware | State machine and web interface on the ESP32-S3 ([firmware.md](firmware.md), [protocol.md](protocol.md)) |
| Tests | 68 unit tests that run on the PC, plus a fake arm that runs the firmware logic without hardware |
| Real arm, on the bench | First moves made. All five channels and directions match the model. Rest pose and aim of one pose checked by eye |
| Simulation | Mounting position chosen: hanging under a shelf ([simulation.md](simulation.md)) |

Limits of the above:

- The servos give no feedback. Every angle is commanded, not measured.
- The new web interface has sent commands only to the fake arm. On the real arm it has been checked while disarmed.
- The arm is not mounted on the shelf. `Installation.h` still describes the bench setup.
- The camera is not bought or mounted. There is no vision code.

## Open problems

### ESP32 resets

Two resets were observed on 2026-12-23. The evidence points to a brief loss of power rather than a firmware crash.
Suspects: switching on the 5 V servo supply, or the USB cable. No reset happened during the `arm` sequence with five servos.

This matters because the PCA9685 takes its 3.3 V logic supply from the ESP32: a power loss while armed would let the arm
fall.

Next test: with the arm disarmed, cycle the 5 V supply three times and check the uptime after each.

### Jitter at low speed

Observed: below about 50% of speed the motion is not smooth; above it, it is.

Hypothesis (not confirmed): PCA9685 resolution.

| Quantity | Value |
|---|---|
| 12 bit at 50 Hz | one step is 4.88 us of pulse width |
| In servo angle, with 500 to 2500 us over 180 degrees | about 0.44 degrees |
| In the image, at 1080p and 65 to 75 degrees of field of view | about 12 px |
| Speed needed for at least one step every 20 ms cycle | 22 deg/s |

22 deg/s is, as a share of each joint's maximum speed: base 37%, shoulder 63%, elbow 49%, forearm roll and wrist 24%. This
is consistent with what is seen, but friction in the servos, the power supply and play or flex in the printed parts are not
ruled out. The web interface currently limits its speed slider from below for this reason.

Tests planned to separate the causes: hold still while armed, push the tip gently to measure play, repeat the same move at
three speeds, one joint at a time, and add a load of about 100 g.

If the PCA9685 is the cause, one option is to drive the servos directly from the ESP32 LEDC peripheral (14 bit, 1.22 us,
about 0.11 degrees), trying one joint first. The gain with these servos is not guaranteed.

### Other checks still to do

- Current draw of the 5 V rail, idle and moving.
- Servo pulse range: 500 to 2500 us is used, the original project used 600 to 2400. Joint angles need a goniometer check.
- PCA9685 oscillator frequency: assumed 25 MHz, not measured.
- DH lengths `a2` and `d3` differ from the CAD by about 4 mm and need a caliper measurement.
- Behaviour when power is cut, with the arm supported.
- Tape measurements of the shelves before mounting.

## Planned

**Nothing in this section is started.**

```mermaid
flowchart LR
    CAM["USB camera<br/>(planned)"]:::planned
    subgraph PC["PC, later possibly a small computer"]
        VIS["Vision: markers, homography<br/>(planned)"]:::planned
        GES["Gestures and tracking<br/>(planned)"]:::planned
        VID["Video on the local network<br/>(planned)"]:::planned
    end
    subgraph ARM["Arm"]
        ESP["ESP32-S3 firmware<br/>(working on the bench)"]
        PCA["PCA9685 and servos<br/>(working on the bench)"]
    end
    CAM -. "USB" .-> VIS
    CAM -. "USB" .-> VID
    VIS -.-> GES
    GES -. "commands over Wi-Fi" .-> ESP
    ESP --> PCA
    classDef planned stroke-dasharray: 6 4,fill:#f2f2f2,color:#333,stroke:#777
```

In the diagram, dashed boxes and dashed arrows are planned.

| Step | Plan | Status |
|---|---|---|
| Mounting | Hang the arm under the shelf with an electronics box between shelf and base, fill in `Installation.h` with measured obstacles, including the whole range where the monitor can move | Not started on the shelf |
| Park command | `park` moves the arm slowly to the pose where it would hang unpowered, before the supply is switched off | Not started |
| Camera | USB UVC camera with autofocus, at least 5 MP, 65 to 80 degrees. Portrait bracket, ideally turnable by 90 degrees | Not bought |
| Calibration | Lens calibration with a checkerboard, then camera position on the arm | Not started |
| Markers | ArUco 4x4 markers on the desk and monitor to locate the desk plane and correct the arm's position error | Not started |
| Homography | Flatten sheets and convert pixels to centimetres | Not started |
| Gestures | Hand gestures, for example "come closer" towards the indicated point, stopping at forbidden volumes | Not started |
| Tracking | Arm for large moves, image crop for small ones. Horizon levelled by the video receiver using the roll reported by look-at | Not started |
| Small computer | One Linux program for camera, streaming, gestures and arm commands, developed on the PC and later moved to a board next to the arm | Not started |

Design notes, from calculations and not from tests:

- A marker needs about 30 px across its 6 modules. In a wide view that is about 3 cm on the desk for 1080p video, and about
  1.5 cm on top of the monitor, facing up. The far left corner of the desk mat is hidden by the monitor, so three corner
  markers have to be enough.
- A level crop at any roll angle is 1694 x 953 from a 2592 x 1944 frame, against 941 x 529 from 1080p, so capturing at
  full resolution and cropping is preferred. The achievable frame rate is unverified.
- Text is read and photos are taken with the arm still.
- A homography straightens a sheet but adds no detail. See the legibility figures in
  [simulation.md](simulation.md#legibility-pixels-per-millimetre).

The hardware itself is described in [hardware.md](hardware.md).
