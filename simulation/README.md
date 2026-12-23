# Simulation

Browser model of the arm in its room, used to choose where to mount it and what a camera on it would see. Method,
results and limits: [docs/simulation.md](../docs/simulation.md).

## Open

```bash
cd simulation
python3 -m http.server
```

- <http://localhost:8000/simulazione.html>: comparison of the mounting candidates and camera view. Start here.
- <http://localhost:8000/spazio.html>: move the base and the joints, see collisions and reachable points.

three.js loads from a CDN, so a network connection is needed. **The user interface is in Italian.**

## Check

```bash
node prova.js
```

Checks the rest pose position and the obstacle test, prints statistics for trial mounts and ends with `geometria ok`.

## Files

`spazio.js` geometry and measures (centimetres), `braccio-mesh.js` generated arm geometry (do not edit), `braccio3d.js`
3D drawing. The DH table in `spazio.js` is a copy of the firmware's `ArmConfig.h` and has to be kept in step by hand.

The arm is the [Educative robotic cell](https://www.thingiverse.com/thing:4365085) by DIY-Robotics, CC BY 4.0.
