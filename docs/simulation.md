# Mounting and camera simulation

Where should a 5-DOF arm with a camera be mounted around a desk, so that it can see what it needs to without hitting a
shelf or a monitor? The code in [`simulation/`](../simulation/README.md) answers this in the browser, before anything is
drilled. All results on this page are simulated: the camera is not bought or mounted, and the arm is not on the shelf.

## Files

| File | Role |
|---|---|
| [`spazio.js`](../simulation/spazio.js) | Geometry: room boxes, DH chain, collision tests, visibility, mounting candidates and their poses. Runs in the browser and in Node |
| [`simulazione.html`](../simulation/simulazione.html) | Animated comparison of the mounting candidates, 3D room, camera view and comparison table |
| [`spazio.html`](../simulation/spazio.html) | Explorer: sliders for base position and joints, collision status, reachable points, share of poses that see each target |
| [`braccio-mesh.js`](../simulation/braccio-mesh.js) | Arm geometry generated from the STEP assembly: render meshes and the surface points used for collisions |
| [`braccio3d.js`](../simulation/braccio3d.js) | Draws the real arm shape with three.js |
| [`prova.js`](../simulation/prova.js) | Node script: checks the geometry and prints collision statistics for trial mounts |

```mermaid
flowchart LR
    STEP["STEP assembly of the arm"] --> MESH["braccio-mesh.js<br/>meshes and collision points"]
    CFG["Firmware DH table<br/>ArmConfig.h, copied by hand"] --> SP["spazio.js<br/>FK, obstacles, visibility"]
    ROOM["Shelf, desk, monitor boxes"] --> SP
    MESH --> SP
    SP --> EXP["spazio.html<br/>explorer"]
    SP --> SIM["simulazione.html<br/>comparison and camera view"]
    SP --> CHK["prova.js<br/>checks"]
```

## Coordinate frame and kinematics

Right-handed, in centimetres, matching three.js:

| Axis | Direction | Origin |
|---|---|---|
| X | along the desk | left edge of the desk |
| Y | up | desk surface |
| Z | away from the wall | wall |

The firmware works in millimetres with its own base frame (see [kinematics.md](kinematics.md)). `spazio.js` holds a copy
of the DH table from `ArmConfig.h`, converted to centimetres, including the 1.135 scale on the shoulder angle. If the
firmware table changes, this copy must be updated by hand.

The DH origin sits on the base servo shaft, 53.5 mm above the mounting face of the base (taken from the STEP). A mount is
a position, a heading `phi` and one of three types: `parete` (base against the wall), `staffa` (base flat on a bracket)
and `appeso` (hanging, first axis pointing down).

The optical axis is assumed to be the x axis of the last DH frame, with the camera at the end-effector origin. No camera
offset or mount is modelled.

## Collision model

Obstacles are axis-aligned boxes: two monitors (the rotated one is split into four slices), light bar, a vertical pole,
two wall shelves, the desk top and the electronics box of the arm. A keep-out volume above the lower shelf is added when
checking poses and paths.

Shelf and desk measures were read from photos and are **estimates, about 3 cm accuracy**. The monitor boxes were measured
with a tape. In the code, `stima: true` marks the boxes that still need measuring.

Two tests exist:

| Test | How it works | Used for |
|---|---|---|
| `urto` | Samples the joint-to-joint segments every 1.5 cm with a 4.5 cm radius. The wall counts from the elbow on | Sanity check in `prova.js` |
| `urtoVero` | Places the surface points taken from the CAD model on each moving link (between 90 and 402 per link) and grows every obstacle by a margin, 1 cm by default | Statistics, pose status, animated paths |

The fixed base is not tested. Because `urtoVero` tests points and not triangles, a thin obstacle could pass between two
points. Self-collision of the arm is not checked.

## How mounting positions were searched and compared

1. Candidate positions and headings were explored with a random search (about 250 combinations, 2 cm collision margin).
   The search script is not part of this folder. Percentages obtained this way carry about 10 points of uncertainty.
2. A keep-out rule was fixed: nothing may enter the space above the lower shelf (x 0 to 99, height 68 to 98, 26 deep).
3. For each surviving candidate, a pose was selected for four shots, in portrait (3:4) and landscape (4:3) camera
   orientation: person from the front, person from the side, desk only, person and desk together.
4. The chosen poses are stored in `spazio.js`. `simulazione.html` recomputes the table below from them when it loads.

The metrics:

- **Front, side**: horizontal angle between the camera and the gaze direction of a seated person (0 degrees is straight
  ahead). Height difference is not included in this angle.
- **Desk**: share of 147 grid points on the desk that are inside the frame and not hidden by an obstacle, in the
  desk-only pose.
- **Work**: the same for the grid points of the work area (x between 45 and 140), in the person-and-desk pose.

## Results (simulated, portrait camera)

| Mount (base position: x by height) | Front | Side | Desk | Work | Ends up on monitor or light bar when unpowered |
|---|---|---|---|---|---|
| Wall on the right (137 x 78) | 29 deg | 61 deg | 95% | 74% | 0 of 150 |
| **Hanging under the upper shelf (x 137, 10 cm from the wall)** | 31 deg | 58 deg | 91% | 70% | 0 of 150 |
| Wall near the lower shelf (108 x 76) | 45 deg (28 in landscape) | 47 deg | 78% | 78% | 139 of 150 |

**Chosen: hanging under the upper shelf.** The base is 33 mm below the shelf to leave room for the electronics box, its
back faces the wall, and the camera is in portrait so that head and work area fit in one frame. It gives up a few points
of coverage against the right-hand wall mount, which was kept as the alternative. The mount near the lower shelf looked
better while the space above that shelf was free to use; with the keep-out rule it gives a less frontal view and less desk
coverage, and the unpowered arm mostly ends up on the monitor or light bar.

The last column comes from a separate descent towards minimum potential energy, from random poses, with estimated link
weights and no inertia. That script is not included here. It says where the arm comes to rest, not what it brushes on the
way down.

With the keep-out volume in place, side angles below roughly 20 to 25 degrees were not obtained without losing the other
shots: the wrist behind the camera does not fit between the shelf and the face.

## Camera view

`simulazione.html` renders a second view from the end effector with an assumed 72 degree diagonal field of view. It can:

- level the horizon in software, by rotating the image by the roll computed from the kinematics, which crops the frame;
- simulate a 16:9 "webcam" crop around the face;
- show on the desk which points are currently visible;
- move between poses along collision-free paths, searched with random intermediate poses, at the joint speed limits of the
  firmware (60, 35, 45, 90, 90 deg/s).

This path search exists only in the simulation. It is not the firmware motion planner.

## Legibility: pixels per millimetre

Assumptions: full still of 2592 x 1944 pixels, 72 degree diagonal field of view, flat sheet, closest collision-free pose.
In 1080p video there are 26% fewer pixels.

The detailed table was computed for a wall mount with the base at x 115, height 80, **not** for the chosen hanging mount:

| Target (x, z on the desk) | Distance | px per mm |
|---|---|---|
| Far left of the desk (24, 45) | 99 cm | 1.6 |
| Keyboard (80, 45) | 63 cm | 3.1 |
| In front of the monitor (100, 40) | 55 cm | 4.0 |
| Right side (125, 45) | 55 cm | 3.8 |
| Sheet lifted 30 cm and turned to the camera | 27 cm | 8.3 |

For the hanging mount the distances are longer. The last column is an upper bound for a surface seen face-on, from the
pinhole model (focal length about 2230 px); oblique viewing lowers it.

| Target, hanging mount | Distance | px per mm, upper bound |
|---|---|---|
| Left of the desk | 111 cm | 2.0 |
| Keyboard | 73 cm | 3.1 |
| In front of the monitor | 63 cm | 3.5 |
| Right side | 58 cm | 3.8 |
| Lifted sheet | 40 cm | 5.6 |

Reading text needs roughly 20 px per letter, which for 2.5 mm handwriting means about 8 px per mm. From the hanging mount,
paper has to be brought closer, put on a stand or written larger. The limit is the reach of the arm: moving the monitor
gains only 1 to 3 cm. An example rendering with an assumed 0.6 px blur was used as a visual check; a real lens may be
worse.

## How to run

```bash
cd simulation
python3 -m http.server      # then open http://localhost:8000/simulazione.html
node prova.js               # geometry checks and statistics
```

three.js (r128) and its orbit controls load from a CDN, so the pages need a network connection. The interface is in
Italian.

`prova.js` checks one forward-kinematics point (the rest pose) and the obstacle test, then prints free-pose percentages
for a set of trial mounts. It does not evaluate the three candidates of the results table.

## Assumptions and limits

- Nothing here is validated on the physical setup. Shelf and desk measures are photo estimates.
- The field of view is an assumption; no camera has been calibrated. Lens distortion is ignored.
- The arm and the person are not treated as occluders in the visibility count.
- Cables, camera body and camera bracket are not part of the collision model.
- The arm is assumed to reach commanded angles exactly. Backlash, flex and servo error are not modelled.
- The "share of poses that see a target" in `spazio.html` uses random joint angles, an 8 degree tolerance and does not apply
  the keep-out volume.
- The mount type menu of `spazio.html` lists only the wall and bracket types, although the page starts on the hanging mount.
