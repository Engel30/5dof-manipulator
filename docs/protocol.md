# Control protocol

One JSON object per message, identical over WebSocket (`ws://esp32-manipolatore.local/ws`) and over serial (one line per
message, 115200 baud; lines starting with `#` are logs). At most 512 bytes.

The `error`, `fault`, `warning` and `diagnosis` strings sent by the firmware are in Italian. Programs should rely on `ok`,
`state` and the boolean fields, not on the text. See [firmware](firmware.md) for how commands are processed.

> **Power-up order.** First `release`, then the servo 5 V, then `arm`. If 5 V is applied while the PCA9685 is already armed,
> pulses are already present on every channel and all five servos jump together. The firmware cannot detect this: it does
> not measure the 5 V.

## Commands

| `cmd` | Fields | Effect |
|---|---|---|
| `arm` | `confirm` | Switches the servos on, one joint at a time |
| `release` | — | Removes the pulses: the servos go free and **the arm can fall** |
| `hold` (alias `stop`) | — | Brakes along the current path and stays in position with the servos powered |
| `home` (alias `reset`) | `speed` | Returns to the rest pose |
| `move` | `id` 0-4, `angle`, `speed` | Moves one joint |
| `pose` | `angles` [5], `speed` | Moves all joints, with synchronised arrival |
| `track` | `angles` [5] | Continuous target (10-50 Hz). If the stream stops for 500 ms: `hold` |
| `ik` | `x` `y` `z`, `speed` | End effector to the point (mm, base frame) |
| `lookat` | `x` `y` `z`, `speed` | Camera aimed at the point (mm, base frame) |
| `bench` | `id` 0-4, `us` 500-2500, `confirm` | Test of **a single servo**, in pulse widths in µs (see below) |
| `status` | — | Immediate status |
| `diag` | — | I2C scan, PCA9685 check and control loop timing |

Common fields, all optional:

- `req` (integer): returned unchanged in the reply.
- `speed`: from 0.05 to 1 (default 1). The web page slider goes from 0.5 (10%) to 1 (100%): slower than that the motion is
  jerky.
- `seen` (integer): `uptime_ms` of the last status received. If it is more than 2 s old the command is refused: whoever
  sent it is not seeing the arm. Ignored by `hold`, `release`, `status` and `diag`.
- `token`: required if `API_TOKEN` in `secrets.h` is not empty, except for `hold`, `status` and `diag`. At most 64
  characters.

Rules:

- `hold` and `release` act immediately, jump the queue, cancel every command received before them and are valid even if the
  other fields of the message are wrong (`release` still needs the token, if enabled). The message must still be a JSON
  object.
- `move` and `pose` outside the joint limits are an error; `track` is clamped to the limits.
- After a `hold`, a `track` stream already in progress keeps being refused until it pauses for 1 s.
- Every motion command is checked against the obstacles in `include/Installation.h` before it starts. `bench` is not.
- The BOOT button on the board is a physical `hold`.

## Known pose and `confirm`

The servos do not report their position. `pose_known` says whether the commanded angles match where the arm really is: it is
false after `release`, after a `fault` and after every start-up in which the PCA9685 was not already holding the arm.

With `pose_known` false, `arm` is refused with `"confirm_required":true` and the `angles` to reach. Put the arm **by hand**
in that pose and repeat with `"confirm":true`. This is not needed in simulation.

## Bench test (`bench`)

Used to find a servo's real channel, direction and end stops before using `arm`. Only from `disarmed`, with the PCA9685
present.

- The first command requires `"confirm":true` and **always switches the servo on at its rest pose** (`restDeg` in
  `lib/arm_core/src/ArmConfig.h`), whatever `us` is requested: it snaps there, so put it close to that position by hand
  first. The other four channels stay off.
- After that it moves by at most 100 µs per command, with a ramp of 300 µs/s. Without `us` it returns to the rest pose,
  which is always allowed.
- `hold` stops it where it is; `release` switches it off. To change joint or to arm, `release` first.
- Here, when in doubt, the firmware **switches off**, unlike with the armed arm: after 60 s without a `bench` command, when
  the ESP32 starts again after a restart, or as soon as possible if the PCA9685 stops answering. The arm must therefore be
  supported.
- It does not check obstacles or joint limits: it does not know where the arm is.
- The µs values are nominal: they hold only if the PCA9685 oscillator really runs at `OSC_HZ` (`include/Pwm.h`).

`python3 firmware/tools/braccio.py bench 3` runs the guided test and switches the servo off on exit.

## Replies

- `{"type":"ack","req":1,"ok":true}` or `{"type":"ack","req":1,"ok":false,"error":"..."}`. Extra fields:
  - `ik`: `angles`, `pos_err_mm`; `lookat`: `angles`, `aim_err_deg`, `roll_err_deg` (these can also appear on an error
    reply, when a solution was found but the path was then rejected);
  - `arm`: `sim` if it starts in simulation, `confirm_required` and `angles` if confirmation is needed;
  - `bench`: `us` and `channel`, or `confirm_required` with the starting `angle` and `us`;
  - `release`: `pending` and `warning` if the PCA9685 does not answer and **the pulses are still active** (if the command
    queue is full, `pending` is sent without `warning`);
  - `track`: `skipped` if superseded by a more recent one;
  - any command that needs the token: `auth_required` if it is missing or wrong.
- `status` (`"type":"status"`), at 10 Hz and on request:

| Field | Meaning |
|---|---|
| `state` | see below |
| `fault` | reason for the fault, otherwise empty |
| `warning` | notice while the arm is still supported (bus missing, `release` pending, pose recovered...) |
| `driver` | PCA9685 present and configured |
| `sim` | armed in simulation |
| `moving` | at least one joint has not yet reached its target |
| `powered` | how many joints are switched on (0-5). Motion requires 5 |
| `bench` | `id` and `us` of the servo under test, otherwise `null` |
| `pose_known` | see above |
| `angles`, `target` | **commanded** current and destination angles, not measured |
| `pos` | end point (`x` `y` `z`, mm) computed from the commanded angles |
| `auth` | the firmware requires a token |
| `uptime`, `uptime_ms` | seconds and milliseconds since start-up (the latter is used for `seen`) |

- `diag` (`"type":"diag"`):
  - `i2c`: pins, levels at rest, external pull-up test at boot and now, addresses found;
  - `pca`: `mode1`, `prescale`, `prescale_expected`;
  - `diagnosis`: a hypothesis, not a certainty;
  - `control`: `jitter_max_us`, `exec_max_us`, `late_cycles` and `cycles` since the last `diag`;
  - `system`: reset reason, free and minimum heap, chip temperature, WiFi state, IP and RSSI.

## States

`disarmed` (no pulses) → `arming` → `ready` ⇄ `holding`. A `hold` during `arming` suspends the switch-on: `arm` resumes it
from the next joint. `disarmed` ⇄ `bench` for the single-servo test. `fault` is described below.

**The PCA9685 does not answer.** Normally it keeps generating the last pulses on its own, so nothing is switched off: motion
stops, the state is `holding` with `driver` false and a `warning`, and motion commands are refused. When it comes back, the
same counts are written again and the arm stays in `holding`. A `release` requested in the meantime is executed as soon as
the chip returns; a later `hold` cancels it.

**The PCA9685 has reset** (3.3 V dropped): the pulses are already gone. State `fault`, `arm` is required. It never re-arms
automatically.

**The ESP32 has restarted and the PCA9685 has not**: if the chip is generating this firmware's pulses, the pose is read back
from it and the arm resumes in `holding` without switching anything off or writing anything. If only some joints were on,
`arm` completes the others (with `confirm`). A restart therefore does **not** switch the servos off: that is what `release`
is for.

Without a PCA9685, `arm` from `disarmed` works in simulation (`sim: true`).

## HTTP

`/` is the control page, `/config` the geometry. The page files (`/three.<hash>.js`, `/braccio.<hash>.bin`...) are stored
compressed in flash and can be cached indefinitely: the name changes with the content. HTTP and WebSocket answer only if the
`Host` header is the arm's IP or `esp32-manipolatore.local`. A WebSocket or page request carrying an `Origin` header must
also come from that same host; programs that send no `Origin` are accepted. At most 6 WebSocket clients are served.
