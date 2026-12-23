# Kinematics

How the firmware maps servo commands to poses and back. The code is plain C++ with no dynamic allocation, in
[`firmware/lib/arm_core/src`](../firmware/lib/arm_core/src), so it runs both on the ESP32-S3 and in unit tests on a PC.

The servos return no position, so every angle in this document is a **commanded** angle, not a measured one.

Units are millimetres and degrees; radians appear only inside the solver.

## Frames and DH parameters

The model uses standard (distal) Denavit-Hartenberg parameters:

```math
T_i = R_z(\theta_i)\, T_z(d_i)\, T_x(a_i)\, R_x(\alpha_i), \qquad \theta_i = k_i\, q_i - \theta_{0,i}
```

$q_i$ is the servo angle (0 to 180 degrees), $k_i$ a per-joint scale and $\theta_{0,i}$ an offset.

| Joint | Name | $a$ (mm) | $\alpha$ (deg) | $d$ (mm) | $\theta_0$ (deg) | $k$ | PCA9685 channel | Rest $q$ (deg) | Max speed (deg/s) | Max acceleration (deg/s²) |
|---|---|---|---|---|---|---|---|---|---|---|
| 0 | base | -17.2 | -90 | 56.5 | 90 | 1 | 7 | 90 | 60 | 120 |
| 1 | shoulder | 120 | 0 | 0 | 207 | 1.135 | 0 | 180 | 35 | 70 |
| 2 | elbow | 40 | 90 | 0 | 90 | 1 | 1 | 10 | 45 | 90 |
| 3 | forearm roll | 0 | 90 | 165 | 90 | 1 | 2 | 90 | 90 | 200 |
| 4 | wrist | 38 | 0 | 0 | -7 | 1 | 3 | 90 | 90 | 200 |

The table is [`ArmConfig.h`](../firmware/lib/arm_core/src/ArmConfig.h). Speeds and accelerations are in servo degrees;
the shoulder and elbow are slower because they carry the weight.

The DH origin is on the shaft of the base servo, 53.5 mm above the mounting face of the base.

The axes and signs were checked against the assembly STEP file, and channels and directions were checked on the real
servos. Two lengths differ between CAD and firmware by about 4 mm ($a_2$: about 43.4 in CAD, 40 in code; $d_3$: about
169 in CAD, 165 in code) and still need a caliper.

### Axis assignment drawings

These are the working sketches used to choose the frames. They number the frames from 0 and are not all drawn from the
same viewpoint. Where a number written on a sketch differs from the table above, the table is what the firmware runs.

| Frames 0 and 1 | Frames 1 and 2 |
|---|---|
| ![DH frames 0 and 1](../hardware/dh/J0-J1.png) | ![DH frames 1 and 2](../hardware/dh/J1-J2.png) |

| Frames 2 and 3 | Frames 3 and 4 |
|---|---|
| ![DH frames 2 and 3](../hardware/dh/J2-J3.png) | ![DH frames 3 and 4](../hardware/dh/J3-J4.png) |

## Forward kinematics

`forward()` chains the five transforms, propagating the frame axes $x, y, z$ and the origin $p$ as vectors instead of
multiplying 4x4 matrices. It returns:

- the origin of every DH frame (used by the collision checks),
- the rotation axis of every joint (used by the Jacobian),
- the axes $e_x, e_y, e_z$ of the last frame (used to aim the camera).

As a reference, the rest pose (90, 180, 10, 90, 90) puts the end effector at about (-93.9, 0.0, 123.0) mm in the base
frame.

A separate `Mount` (rotation and translation) relates the base frame to a world frame with $z$ up.

## Inverse kinematics: damped least squares

`inverse()` brings the end effector to a point. The unknowns are the five servo angles. With a 3D position target there
are two redundant degrees of freedom, resolved only by the damping and by the starting seed.

### Step

The Jacobian column of joint $i$ for a point $p$ is geometric, with the DH scale applied:

```math
J_i = k_i \, z_i \times (p - p_i)
```

Each step solves the damped normal equations (a 5x5 system, Cholesky):

```math
(J^\top J + \lambda I)\, \Delta q = -J^\top r
```

with $r$ the position error expressed in units of 100 mm, so that residuals and Jacobian entries stay near 1 in single
precision.

### Safeguards

| Mechanism | Behaviour |
|---|---|
| Damping | starts at $10^{-2}$; multiplied by 0.2 after an accepted step (floor $10^{-5}$), by 5 after a rejected one, by 10 if Cholesky fails |
| Acceptance | a step is kept only if it lowers the cost (Levenberg-Marquardt) |
| Joint limits | a joint at its limit and pushing outward is removed and the step is solved again for the others; the result is also clamped |
| Step size | the whole step is scaled down if any joint would move more than 0.5 rad |
| Stop | target tolerance reached (2 mm by default), step below $3 \cdot 10^{-4}$ rad, or relative gain below 0.1% |
| Budget | at most 40 iterations per seed and 250 in total, which bounds the computation time |

### Seeds

The first attempt starts from the current pose. If it fails or ends in a forbidden pose, 11 fixed seeds are tried (base
left and right, elbow open and closed, stretched forward). They are constants, so the same request from the same pose
gives the same answer.

The result is one of `ok`, `collision`, `no_convergence` or `invalid_input`.

## Look-at: aiming a camera with five joints

`lookAt()` points the camera at a 3D point. The camera is modelled on the last DH frame: the optical axis is $e_x$, the
image "up" is $\pm e_z$ (`CameraConfig::upSign`), and the camera centre is the end effector. This is an assumption until
a camera is mounted. A camera rotated 90 degrees about its optical axis (portrait mounting) cannot be described by the
current `CameraConfig`.

### What can be controlled

A full camera pose has six parameters and the arm has five joints, so position and orientation cannot all be imposed.
`lookAt()` leaves the camera position free and ranks three goals:

| Priority | Goal | Weight |
|---|---|---|
| 1 | the point is on the optical axis | 1 |
| 2 | the horizon is level | 0.15 |
| 3 | stay close to the preferred pose (the firmware passes the current one) | 0.01 |

The weights multiply the residuals, so their effect on the cost is squared.

### Aiming residual

With $u$ the unit vector from the camera to the point and $\varphi$ the angle between $e_x$ and $u$, the two residuals
are the components of $u$ across the optical axis, rescaled so that their length is the whole angle:

```math
r_{aim} = \frac{\varphi}{\sqrt{(u \cdot e_y)^2 + (u \cdot e_z)^2}} \begin{pmatrix} u \cdot e_y \\ u \cdot e_z \end{pmatrix}
```

Using the sine alone would make a point behind the camera look almost centred. The Jacobian also includes the motion of
the camera centre, which changes $u$ and matters for nearby points.

### Roll

With $w$ the world "up" direction, the part of it visible in the image is $r_y = w \cdot e_y$ and
$r_z = s (w \cdot e_z)$, where $s$ is `upSign`. The roll is $\mathrm{atan2}(r_y, r_z)$, weighted by

```math
h = \sqrt{r_y^2 + r_z^2}
```

$h$ goes to zero when the camera looks straight up or down, where "horizon" has no meaning, so the roll term fades out.

Because roll is a secondary goal, the joint limits and the arm geometry can leave a residual tilt. The solver reports it
as `roll_err_deg`, next to `aim_err_deg`. The intended remedy is to rotate the image on the computer that receives the
video (not implemented here). Cropping costs field of view: for a 16:9 frame cropped to 16:9, about 77% of each side
remains at 10 degrees and about 65% at 20 degrees (calculated).

### Solution choice

For each seed (current pose, preferred pose, then the 11 fixed ones) the solver runs up to 30 iterations with all terms,
then up to 6 with the aiming term only, because the secondary terms pull the aim off by a few tenths of a degree. A
solution is valid if the aim error is within 1 degree and the pose is collision free. The search stops at the first
valid solution with roll within 5 degrees; a later solution replaces an earlier valid one only if it improves roll by
more than 10 degrees. This avoids changing arm configuration for a marginal gain.

## Path and collision checks

Implemented in [`Workspace.cpp`](../firmware/lib/arm_core/src/Workspace.cpp).

### Model

- Forbidden volumes are a floor plane and up to 8 axis-aligned boxes, all in the **base frame**.
- The arm is a chain of segments between DH origins, inflated by a radius: 45 mm, a conservative estimate from the STL
  files. The fixed base segment is excluded.
- Segment to box distance is computed exactly; penetration depth is computed too, so that a pose already inside an
  obstacle can be told apart from one moving deeper.
- **Camera and cables are not included, and there is no self-collision check.**

The values in [`Installation.h`](../firmware/include/Installation.h) still describe the test bench (floor at
$z = -53.5$ mm and one box for the electronics). They must be replaced before the arm is used where it will be mounted.
The floor is a lower bound on base-frame $z$, so a hanging installation needs a different obstacle set.

### Paths

`pathBlocked()` checks a straight line in joint space, not just its two ends. The distance any point of the arm can
travel is bounded by

```math
\Delta_{max} = \sum_i R_i \, |k_i \, \Delta q_i|
```

with $R_i$ the maximum distance of the arm from axis $i$ and $\Delta q_i$ in radians. If the clearance at the start of
an interval plus the clearance at its end is at least the largest motion inside it, no point in between can touch the
obstacle. Steps therefore grow far from obstacles and shrink near them (down to about 1 mm of motion). The number of
evaluations is capped; if the cap is reached the path is rejected. A path that starts inside an obstacle is accepted only
if it leaves without going deeper and without entering another one.

Joints are synchronised to share one normalised velocity profile, so a move that starts from rest really follows that
straight line. When the arm is already moving, or is following a stream of targets, the line is no longer true: the
firmware then simulates the trajectory with the same code as the control loop and checks where it actually goes
(see [firmware.md](firmware.md)). The solver works with obstacles inflated by a further 5 mm, so that the poses it
returns still pass verification.

These checks are computed on the model and on commanded angles. They reduce the risk of a collision and do not rule it
out.

## Servo mapping and resolution

[`Pwm.h`](../firmware/include/Pwm.h) converts a servo angle to a pulse and then to a PCA9685 count:

```math
t_{pulse} = 500\,\mu s + \frac{q + trim}{180} \cdot 2000\,\mu s, \qquad count = \mathrm{round}\left(\frac{t_{pulse} \cdot f_{osc}}{prescale + 1}\right)
```

| Quantity | Value |
|---|---|
| Assumed oscillator $f_{osc}$ | 25 MHz (nominal, not measured) |
| Prescale | 121 |
| One count | 4.88 µs |
| PWM period | 4096 counts, about 19.99 ms (50 Hz) |
| Counts from 500 µs to 2500 µs | about 410 |
| One count, in servo degrees | about 0.44 |
| One count at the shoulder ($k = 1.135$) | about 0.50 degrees of joint angle |

The inverse conversion is used to recover the pose from the chip after the ESP32 restarts.

Effect of a single count at the end effector, computed from the DH model as the largest value found over random poses
(backlash, flex and the servo's own dead band are not included):

| Joint | 0 | 1 | 2 | 3 | 4 |
|---|---|---|---|---|---|
| Displacement (mm, up to about) | 2.6 | 2.9 | 1.6 | 0.3 | 0.3 |

For the camera, 0.44 degrees is roughly 12 pixels in a 1080p image with a 65 to 75 degree field of view (estimate).

The control loop runs at 50 Hz, so motion advances by at least one count per cycle only above about 22 deg/s of servo
speed. Below roughly half speed the real arm does not move smoothly; this quantisation is one possible cause and has not
been isolated from servo friction. See [roadmap.md](roadmap.md).

The 500 to 2500 µs range and the 0 to 180 degree limits come from the original code and have not been calibrated with a
protractor. The shoulder scale of 1.135 may partly reflect this.
