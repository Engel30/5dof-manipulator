# Hardware

## Arm

The mechanics are the [Educative robotic cell](https://www.thingiverse.com/thing:4365085) by DIY-Robotics, licensed
[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). This project drives five of its axes with its own
electronics and firmware.

| Part of the arm | Approximate size (mm) |
|---|---|
| Base | 125 x 125 x 60, plus 10 mm feet if used |
| J1 | 90 x 90 x 80 |
| J2 | 163 x 50 |
| J3 | 76 x 76 x 67 |
| J4 | 165 x 68 x 45 |

The plan is to hang it from a shelf above a desk, base upward, with a USB camera at the end. The frames and joint
parameters are in [kinematics.md](kinematics.md).

## Bill of materials

### Arm and control electronics

| Qty | Part | Note |
|---|---|---|
| 1 | Printed arm parts | from the STEP files in [`hardware/step`](../hardware/step) |
| 4 | MG996R servo | |
| 1 | 9 g micro servo | |
| 1 | ESP32-S3 DevKit | 16 MB flash, 8 MB PSRAM |
| 1 | PCA9685 16-channel PWM board | I2C address 0x40 |
| 1 | 5 V, 15 A power adapter | |
| 1 | DC jack 5.5 x 2.1 mm with screw terminals | rated 5 A |
| 1 | Inline mini blade fuse holder with 5 A fuse | plus spares |
| 1 | Rocker switch | |
| | Lever connectors (WAGO type) | 5 V and ground distribution |
| | Servo extension leads | |

The original project's documents in [`hardware/documenti`](../hardware/documenti) list different electronics (an
Arduino-based controller board). They are not the wiring of this arm.

### Additions for the hanging enclosure (designed, not built)

| Qty | Part |
|---|---|
| 3 printed | enclosure shell, drawer, top plate |
| 4 | M4 threaded rod, cut to about 104 mm |
| 12 | M4 self-locking nut |
| 8 | M4 washer |
| 4 | M4 wide washer, 12 mm |
| 2 | M3 x 12 countersunk screw (drawer) |
| 4 + 4 | M2 x 5 and M2.5 x 5 self-tapping screws (boards) |
| 1 | perfboard, two 2.54 mm female header strips, 4-pin male header |
| 4 | short Dupont jumpers |
| 3 | cable ties, plus thick double-sided tape |

### Camera (selected, not yet in hand)

A USB (UVC) OV5640 5 MP autofocus module. The figures available come from the seller's listing and have not been
tested, and the listing gives two different fields of view (60 and 76 degrees). The camera connects to the computer, not
to the ESP32. Its cable is short (about 50 cm), so a USB extension along the arm will be needed.

## Wiring

| From | To | Note |
|---|---|---|
| Adapter 5 V, via DC jack | fuse, then switch, then lever connectors | positive |
| DC jack ground | lever connectors | |
| Lever connectors 5 V and GND | PCA9685 screw terminal (V+ and GND) | servo power |
| ESP32-S3 3V3 | PCA9685 VCC | logic supply, separate from V+ |
| ESP32-S3 GND | PCA9685 GND | ground shared with the 5 V supply |
| ESP32-S3 GPIO 8 | PCA9685 SDA | |
| ESP32-S3 GPIO 9 | PCA9685 SCL | |

| Joint | 0 base | 1 shoulder | 2 elbow | 3 forearm roll | 4 wrist |
|---|---|---|---|---|---|
| PCA9685 channel | 7 | 0 | 1 | 2 | 3 |

```mermaid
flowchart LR
    PSU["5 V 15 A adapter"] --> JACK["DC jack, rated 5 A"]
    JACK --> FUSE["5 A mini blade fuse"]
    FUSE --> SW["Switch"]
    SW --> BUS["Lever connectors: 5 V and GND"]
    JACK -- "GND" --> BUS
    BUS -- "V+ and GND" --> PCA["PCA9685"]
    ESP["ESP32-S3"] -- "3V3 and GND" --> PCA
    ESP -- "SDA on GPIO 8, SCL on GPIO 9" --> PCA
    PCA -- "PWM, channels 7 0 1 2 3" --> SERVO["4 x MG996R and 1 x 9 g servo"]
    BUS -. "enclosure design: 5 V and GND" .-> ESP
    PC["Computer"] -. "USB" .-> CAM["USB camera (planned)"]
```

The firmware is uploaded through the native USB port of the DevKit. The enclosure design also feeds the board's 5 V pin
from the lever connectors (dashed line); this arrangement, including its use together with a USB cable, has not been
verified.

The 15 A adapter is far above what the jack and wiring are rated for. The 5 A fuse is meant to protect them against a
short circuit and should not be replaced with a larger one. Current draw has not been measured. If the fuse blows during
normal use, the connector needs upgrading, not the fuse.

## Electronics enclosure

A flat box shaped like a ceiling rose, mounted between the underside of the shelf and the base of the arm.

![Enclosure under the shelf with the arm base, and the open drawer](images/enclosure.png)

*CAD model: left, enclosure (blue) and arm base (red) under the shelf; right, the drawer with the electronics.*

**Status: designed, not printed and not tested.** Several component dimensions were taken from a photo and may be off
by about 2 mm.

```mermaid
flowchart TB
    P["Top plate, on the shelf"] --- S["Shelf: 50 mm hollow core panel"]
    S --- B["Enclosure shell with sliding drawer"]
    B --- A["Arm base, hanging"]
    R["4 x M4 threaded rods, 100 x 100 mm pattern"] -. "clamps the whole stack" .- P
    R -. "passes through" .- A
```

| Item | Design value |
|---|---|
| Shell | 128 x 128 x 33 mm, PLA or PETG, 4 walls, 30% infill |
| Drawer | slides out of the front, held by 2 M3 screws; PLA or PETG, 3 walls, 25% infill |
| Top plate | 124 x 124 x 9 mm, PETG, 5 walls, 40% infill |
| Rods | 4 x M4, 100 x 100 mm spacing |
| Shelf holes | 10.5 mm, filled by spacers printed on the plate so the nuts do not crush the hollow panel |

The drawer carries the ESP32-S3 (plugged into headers, so it can be removed), the PCA9685, the lever connectors, the
jack, the switch and the fuse holder. Both USB ports are reachable from the front. Servo cables enter from the back and
are tied down for strain relief.

The sources are in [`hardware/enclosure`](../hardware/enclosure).

## Load test results

These are **simulations with assumed loads**, not physical tests. The pass criterion is a safety factor of 2 or more.

- Static: 2 kg at 20 cm from the base, held for 1000 hours.
- Impact: 6 kg downward and 5 kg sideways, at 25 cm.

| Part | Static factor | Impact factor |
|---|---|---|
| Arm base, PLA, 3 walls, 20% infill (assumed settings) | 1.81 **fail** | 1.66 **fail** |
| Arm base, PLA, 6 walls, 50% infill | 3.16 pass | 2.91 pass |
| Arm base, PETG, 6 walls, 50% infill | 3.48 pass | 1.47 **fail** |
| Top plate, PETG | not run | 2.19 pass |

- The runs were made on an earlier 22 mm version of the enclosure; the base, top plate and supports are unchanged.
- The weak spot is the printed layers around the nuts under the arm base.
- For the light base the result ranges from 1.1 to 2.75 depending on how the support is modelled, so these numbers are
  indicative.
- Not simulated: the shelf itself, repeated vibration, heat.

The base that hangs from these rods should be printed with at least 6 walls and 50% infill in PLA. The shelf's load
rating (10 kg for the one considered) has to cover the arm and everything else on it.

## Safety notes

- The servos give no feedback. The firmware does not know where the arm is if it has been moved by hand or has fallen.
- **The arm can fall** after `release`, when servo power is removed, when the fuse blows, or when the PCA9685 loses
  power. Support it and keep the area below clear.
- Put the arm by hand in the pose shown by `status`, switch on the 5 V, then `arm`. Joints are enabled one at a time
  (400 ms apart), but each one goes to its commanded angle at full servo speed.
- Do not switch on the 5 V while the arm is already armed: all servos would jump together. `release` first. The firmware
  does not measure the 5 V and cannot detect this.
- A restart of the ESP32 is meant to leave the pulses running, and the pose is read back from the PCA9685. A loss of
  power to the ESP32 also removes the PCA9685 logic supply.
- The BOOT button on the board acts as a physical `hold`.
- The obstacle checks do not cover the camera or cables. See [kinematics.md](kinematics.md#path-and-collision-checks).
- Before hanging the arm: check inside the shelf for metal brackets before drilling, have one person hold the arm until
  the nuts are tight, and recheck the nuts after some use.

More on states and commands in [protocol.md](protocol.md) and [firmware.md](firmware.md).

## Not measured or not verified yet

| Topic | State |
|---|---|
| Current draw, idle, holding and moving | not measured; decides whether the 5 A jack and fuse are adequate |
| Brief power losses of the ESP32 | observed twice, cause unknown (5 V switch-on or USB cable suspected) |
| Jitter and uneven motion at low speed | cause not isolated: PWM resolution, servos, supply or flex |
| Servo pulse range and joint limits | taken from the original code, not calibrated |
| PCA9685 oscillator frequency | assumed 25 MHz |
| Link lengths $a_2$ and $d_3$ | CAD and firmware differ by about 4 mm |
| Weight of the arm and payload with camera | not measured |
| Behaviour when unpowered and hanging | not tried |
| Enclosure fit, strength, temperature | not printed |
| Obstacle model at the final location | still describes the test bench |
| Camera mount | not designed |

Next steps are in [roadmap.md](roadmap.md). The simulation of the mounting position is described in
[simulation.md](simulation.md).
