# Hardware

See [docs/hardware.md](../docs/hardware.md) for the bill of materials, wiring, enclosure and safety notes.

| Folder | Content |
|---|---|
| [`step/`](step) | CAD of the arm: general assembly and single parts |
| [`stl/`](stl) | Own additions: 10 mm feet and an electronics tray |
| [`dh/`](dh) | Sketches of the axis assignment for the DH parameters, explained in [docs/kinematics.md](../docs/kinematics.md) |
| [`documenti/`](documenti) | Original manual, bill of materials and schematic. The schematic is for the original Arduino controller, not for this ESP32-S3 and PCA9685 setup |
| [`enclosure/`](enclosure) | Hanging electronics enclosure: designed, not printed or tested |

## About the enclosure files

`enclosure/*.txt` are parametric CAD sources copied from an online CAD tool: `*.part.txt` (parts), `main.asm.txt`
(assembly), `*.test.txt` (load studies) and `*.tab.txt` (view and assembly instructions, in Italian). `design.json` holds
the design metadata. **They are not directly printable files**: there are no meshes here. The arm base part imports a
STEP file of the original base (`step/Robot - Base.stp`) under a different file name.

## Attribution

`step/` and `documenti/` come unmodified from the
[Educative robotic cell](https://www.thingiverse.com/thing:4365085) by DIY-Robotics, licensed
[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).

The full set of original STL and 3MF print files is not in the repository; a slicer can work from the STEP files.
