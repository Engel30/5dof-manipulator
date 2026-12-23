# Firmware

The ESP32-S3 runs the whole arm: command parsing, inverse kinematics, path checks, trajectory generation, the PWM driver
and the web page. A PC is only a client.

The servos return no position. Every angle the firmware reports, draws or stores is the angle it **commanded**, not a
measurement. Much of the design below follows from that.

Related documents: [protocol](protocol.md), [kinematics](kinematics.md), [hardware](hardware.md),
[simulation](simulation.md), [roadmap](roadmap.md). Source paths below are relative to `firmware/`.

Code comments, error strings and the web page are in Italian.

## Layout

| Path | Role |
|---|---|
| `lib/arm_core/` | Plain C++ with no Arduino dependency: joint parameters, kinematics, trajectory generator, obstacle checks |
| `src/Controller.cpp` | Control task and state machine. The only code that uses the I2C bus and moves the arm |
| `src/Commander.cpp` | Turns a command into an order: validation, IK, path checks, pose storage, status and diagnostics |
| `src/Protocol.cpp` | JSON parser, token comparison, `Host` header check |
| `src/Pca9685.cpp` | Minimal PCA9685 driver in which every I2C transaction is checked |
| `src/WebInterface.cpp` | HTTP server and WebSocket. It reassembles messages and does not interpret them |
| `src/main.cpp` | Start-up, WiFi, mDNS, serial, status LED, periodic status |
| `include/Installation.h` | Everything that depends on where the arm is mounted |

## Tasks and data flow

```mermaid
flowchart LR
    subgraph clients["Clients"]
        page["Web page"]
        py["braccio.py"]
        ser["Serial line"]
    end
    subgraph core0["Core 0"]
        tcp["AsyncTCP: WebInterface"]
    end
    subgraph core1["Core 1"]
        loop["Arduino loop: WiFi, serial, LED, status"]
        cmd["Task 'comandi', priority 2: parse result, IK, path checks"]
        ctl["Task 'controllo', priority 15, 50 Hz: state machine, trajectories"]
    end
    page --> tcp
    py --> tcp
    ser --> loop
    py -. "optional USB serial" .-> ser
    tcp -- "Commander receive" --> cmd
    loop -- "Commander receive" --> cmd
    cmd -- "order queue" --> ctl
    ctl -- "snapshot" --> cmd
    ctl -- "I2C 100 kHz" --> pca["PCA9685"]
    pca -- "50 Hz PWM" --> servos["5 servos"]
    cmd -. "stored pose" .-> nvs["NVS flash"]
```

- **Control task.** Runs every 20 ms, one update per servo PWM frame, and is registered with the task watchdog. It records
  jitter and execution time for `diag`. After a stall of two periods or more it does not replay the missed cycles, because
  running them back to back would make the arm jump.
- **Command task.** Does the slow work (IK, trajectory pre-check, flash writes) below the control task's priority. The job
  queue holds 24 entries and the order queue 16.
- **Loop task.** Sends `status` every 100 ms to serial and to all WebSocket clients, drives the RGB LED, retries WiFi every
  20 s. Control starts first and does not depend on WiFi.
- **Shared state.** Other tasks read a `Snapshot` copied under a critical section. They write only through the order queue
  and a few atomics for `hold`, `release` and diagnostics.

`hold` and `release` do not wait in line. They bump an **epoch** counter as soon as the message is received; any command
created before that point carries an older epoch and is discarded, wherever it is in the pipeline.

## State machine

```mermaid
stateDiagram-v2
    [*] --> disarmed
    [*] --> holding : pose adopted from PCA9685
    disarmed --> arming : arm
    arming --> ready : all 5 joints on
    arming --> holding : hold or bus loss
    ready --> holding : hold, track timeout or bus loss
    holding --> ready : motion command, all joints on
    holding --> arming : arm, some joints off
    arming --> disarmed : release
    ready --> disarmed : release
    holding --> disarmed : release
    disarmed --> bench : bench with confirm
    bench --> disarmed : release, 60 s idle or bus loss
    arming --> fault : PCA9685 reset
    ready --> fault : PCA9685 reset
    holding --> fault : PCA9685 reset
    bench --> fault : PCA9685 reset
    fault --> arming : arm with confirm
    fault --> disarmed : release
```

Arming switches on one joint every 400 ms so that start-up current peaks do not add up. If the PCA9685 is absent, `arm`
from `disarmed` runs in **simulation**: the same states and trajectories, with no pulses. Simulation is never entered from
`fault`, because there is a real arm to account for.

The status LED shows blue for `disarmed`, yellow for `arming`, green for `ready`, orange for `holding` and red for `fault`,
and blinks when WiFi is down. `bench` has no colour of its own and shows blue.

## Path of a command

```mermaid
sequenceDiagram
    participant C as Client
    participant R as Commander receive
    participant W as Command task
    participant K as Control task
    participant P as PCA9685
    C->>R: JSON over WebSocket or serial
    R->>R: parse, token, message age
    alt hold or release
        R->>K: epoch bump and request flag
    else other commands
        R->>W: job queue
        W->>W: IK if needed, path checks
        W->>K: order queue
        K->>K: epoch and drift check, set targets
        K-->>W: applied, cancelled, drifted or refused
        W-->>C: ack
    end
    loop every 20 ms
        K->>K: step trajectories
        K->>P: write changed counts over I2C
    end
```

An `ack` means the order was accepted, not that the motion has finished. Clients watch `moving` in `status` for that.

The last stage is in `include/Pwm.h`. An angle becomes a pulse width (500 to 2500 us over 0 to 180 degrees, plus a per-joint
trim), then a 12-bit count using the real period given by the integer prescaler, with a nominal 25 MHz oscillator. One count
is about 0.44 degrees, so slow moves visibly step. The driver writes a channel only when its count changes.

## Trajectory generation

`JointMotion` produces a velocity- and acceleration-limited profile per joint. It is not a feedback controller: with no
encoder there is no error to correct.

| Joint | 0 base | 1 shoulder | 2 elbow | 3 forearm roll | 4 wrist |
|---|---|---|---|---|---|
| Max velocity, deg/s | 60 | 35 | 45 | 90 | 90 |
| Max acceleration, deg/s² | 120 | 70 | 90 | 200 | 200 |

The values are in `lib/arm_core/src/ArmConfig.h`; shoulder and elbow are slower because they carry the weight.

- The stopping speed is computed for discrete 20 ms steps. The continuous `sqrt(2ad)` form overshoots and then chatters.
- **Synchronised moves** (`home`, `move`, `pose`, `ik`, `lookat`): all joints follow one normalised profile set by the most
  constrained joint, so from rest they arrive together along a straight line in joint space. A joint already in motion makes
  the synchronisation approximate; per-joint limits still hold. `speed` scales velocity linearly and acceleration
  quadratically.
- **Tracking** (`track`): each joint chases a moving target at its own full limits, with no synchronisation.
- **Hold:** all joints brake over the same time, so the arm stops on the line it was following.

### Checking a path before moving

Obstacles are a floor plane and axis-aligned boxes, with a link radius of 45 mm around the joint line. Before an order is
posted, the command task checks the final pose and, for synchronised moves, the straight joint-space path. It then
**simulates the trajectory with the same code the control task runs**, since a moving arm or a tracking target does not
follow a straight line. Near obstacles it samples every 5 mm and requires a 2.5 mm margin. If the arm has drifted more than
3 degrees from the verified start when the order arrives, the order is discarded and checked once more.

## Safety behaviour

| Event | Response |
|---|---|
| Power-up | Outputs off. Nothing arms by itself |
| Pose unknown | `arm` is refused until the client confirms the arm was placed by hand at the listed angles |
| `hold`, or the BOOT button | Brake and stay powered |
| `track` stream stops for 500 ms | `hold` |
| Motion command older than 2 s, judged by `seen` | Refused |
| PCA9685 stops answering | It normally keeps producing the last pulses: stop, stay in `holding`, refuse motion, retry. Never release |
| PCA9685 lost its configuration | Pulses are already gone: `fault`, manual `arm` required |
| ESP32 restarts, PCA9685 stays powered | Pose read back from the PCA9685 channels, resume in `holding` without writing |
| `release` while the bus is down | Stays pending, and the reply says the pulses are still active |
| `bench` abandoned or bus lost | Switch off: a single hand-supported servo is safer unpowered |
| Unknown web page or host | HTTP and WebSocket require `Host` to be the arm's IP or mDNS name, and a browser `Origin` to match it |

The bus is checked once a second, and a single failed reading is retried before acting on it. I2C recovery after an
interrupted transfer uses a START and STOP condition instead of clocking out dummy bits, which could write garbage into the
chip's registers.

The stored pose is in NVS. A "moving" mark is written before motion (flash writes stall the control task, so never during
it) and cleared after the arm has been still for 30 s. If the mark is found at boot, the stored angles are not trusted.

### What this does not cover

- No position, current or voltage sensing. A stalled, slipping or unpowered servo goes unnoticed, and so does the state of
  the 5 V servo supply.
- At the first `arm`, each servo jumps at full speed from wherever it is to the commanded angle. The confirmation step
  relies on the person placing the arm correctly.
- `release` cuts the pulses and the arm can fall. There is no brake.
- With the documented wiring the PCA9685 logic is fed by the ESP32's 3.3 V. Pose adoption works after a restart that keeps
  that rail up, not after a power loss.
- Path checks are only as good as `include/Installation.h`, which currently describes the test bench, not the final
  mount. Camera and cables are not modelled, and there is no self-collision check.
- This is a hobby project, not a certified safety system. The optional API token travels in clear text over HTTP, and `hold`
  needs no token by design.

## Web interface

The page is served entirely from flash: no internet connection or external CDN.

- `tools/genera_web.py` runs before every build and turns `web/` into `include/WebAssets.h`, gzip-compressed. The header is
  generated and not tracked in git.
- `index.html` has the stylesheet and `comandi.js` inlined, so the stop button and commands arrive in the first response
  even if the 3D view never loads.
- three.js, two fonts, the CAD meshes and `scena.js` carry a content hash in their names and are cached for a year. The page
  itself is revalidated with an ETag.
- `/config` returns joint parameters, limits, floor and boxes from the compiled firmware, so the page keeps no copy of them.

On the client side, motion commands are sent only if the last status is under 1 s old. Escape is `hold`. The page warns if a
`hold` is not acknowledged within 900 ms, and reconnects by itself. Dragging a dial sends at most 10 `move` commands per
second. Saved poses stay in the browser's local storage. Up to 6 WebSocket clients are accepted.

## Testing on the PC

```bash
cd firmware
pio test -e native
```

| Suite | Tests | Covers |
|---|---|---|
| `test/test_core` | 34 | Trajectory limits, kinematics, obstacle and path checks |
| `test/test_firmware` | 34 | Parser, state machine, bus faults, restarts, tracking timeout, bench mode, diagnostics |

`test_firmware` compiles the real `Controller`, `Commander`, `Protocol` and `Pca9685` sources against stand-ins in
`test/test_firmware/fake`. They replace Arduino, FreeRTOS queues, NVS and the I2C bus. The simulated PCA9685 models
registers, auto-increment, sleep and the full-off bit, and can be unplugged, power-cycled or made to fail single
transactions. Time advances only when the test says so.

Not covered on the host: `WebInterface.cpp`, `main.cpp`, real task scheduling across two cores, and anything electrical or
mechanical.

### The fake arm

```bash
python3 tools/braccio_finto.py             # http://127.0.0.1:8765
python3 tools/braccio_finto.py --senza-pca # no PCA9685, arm runs in simulation
BRACCIO_HOST=127.0.0.1:8765 python3 tools/braccio.py status
```

It compiles the same firmware logic into a PC program and puts a small Python web server in front of it, listening on
localhost only. It needs `g++` and ArduinoJson, which `pio test -e native` downloads. Faults can be injected over HTTP to
see how the page reacts: `/_finto/bus/0` and `/_finto/bus/1`, `/_finto/reset`, `/_finto/muto/1`, `/_finto/cade`.

Its web server is a stand-in, so it does not exercise the `Host` and `Origin` checks.

## Building

```bash
cp include/secrets.example.h include/secrets.h   # WiFi credentials, optional API token
pio run -t upload                                # native "USB" connector of the DevKitC-1
```

Platform and library versions are pinned in `platformio.ini`. Before powering the servos, read the ordering rules in the
[protocol](protocol.md).
