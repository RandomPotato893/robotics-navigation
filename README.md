<img src="assets/icon.svg" width="64" height="64" alt="">

# Robotics navigation

A simulator for the **Dining Room autonomous task** in BEST Robotics 2026 *Byte to Bite*.
Your real VEXcode V5 Python file runs here unchanged against a simulated robot, field, and
VEX AI Vision sensor. Then you download the same file to the robot.

## Quick start

```bash
# Run a robot program (writes a replay to runs/latest.json)
python3 -m sim.run examples/demo_auto.py

# The camera-guided delivery program
python3 -m sim.run examples/deliver_plate.py --occupied 0,4

# Same code, 20 random runs (motor noise, start position, camera noise all change)
python3 -m sim.run examples/demo_auto.py --runs 20

# Does it still work if the real robot isn't quite what the sim assumes? (see below)
python3 -m sim.stress examples/deliver_plate.py

# The same program on our shop practice field, whose tags are in the wrong spots (see below)
python3 -m sim.run examples/deliver_plate.py --door top-right --field shop

# What would the camera report with the robot parked here? (x, y, heading)
python3 -m sim.snapshot --pose=-54,60,290

# Watch a replay in 3D
python3 -m http.server 8000      # then open http://localhost:8000/viewer/
```

Useful `sim.run` options: `--door top-right` (start doorway), `--seed 7`, `--press A@0.5`
(when the driver presses a button), `--occupied 4,1` (tables that already have a meal),
`--time 30`, `--no-jitter`, `--field shop` (which tags are stuck where).

## Files

| Path | What it is |
|---|---|
| `sim/robot_config.py` | **Edit this.** Your robot's ports, parts (18" round base, wheels, caster), speeds, claw, camera mount. Values marked ESTIMATE came from photos: measure them. |
| `sim/field.py` | Tag positions and obstacles, measured from the official field CAD. |
| `sim/camera.py` | The AI Vision sensor emulator. |
| `sim/world.py` | Robot physics, lift/claw/plate, collisions, scoring, and the clock. |
| `sim/vex.py` | Fake `vex` module matching VEX's official Python API. |
| `examples/demo_auto.py` | A simple autonomy demo (scores ~60% of runs with the placeholder robot). |
| `sim/stress.py` | Reruns a program with the robot and camera changed in ways the real ones might differ. |
| `examples/deliver_plate.py` | Camera-only plate delivery to an open table for the round robot, with the camera out over the plate. A to start, B to stop. |
| `Final Code.v5python` | The real robot's VEXcode project: driver control, plus two autonomous routines you program by hand in inches and degrees using IR wheel sensors on three-wire ports D and E (tap B or Y to start or stop them; see the comment block at the top). Open it in VEXcode V5 and download it to the brain. |
| `Wheel Sensor Test.v5python` | Run on the **real** robot (brain slot 2) to check the IR wheel sensors on ports D and E before using `drive()` and `turn()`. Instructions are at the top of the file. |
| `examples/camera_probe.py` | Run on the **real** robot to measure the real sensor. |
| `examples/drive_probe.py` | Run on the **real** robot to measure the three drive numbers `deliver_plate.py` needs. |
| `viewer/` | 3D replay viewer with the simulated camera's view and detections. |

## Writing robot code that works on both

- One file, starting with `from vex import *`. VEXcode only downloads `main.py`.
- The brain runs **MicroPython 1.13**: no f-strings, no numpy. Use `"%d" % x` formatting.
- Device ports in your code must match `ports` in `sim/robot_config.py`.
- Time only passes in the sim when your code calls `wait()` (or makes lots of API calls),
  same as a loop on the brain.
- Supported devices: `Motor55`, `Servo`, `Limit`/`Bumper`, `Potentiometer`, `AiVision`,
  `Controller`, `Brain`, `Timer`, `Thread`, `Competition`.

## Field coordinates

Inches, origin at the field center. +x is right, +y is toward the Blue/Red side (top of the
fiducial map on page 7 of the Field Drawings). Heading is degrees counter-clockwise from +x.

```
                 9 (-18,66)      10 (18,66)
  20 (-66,54)  ┌──────────────────────────────────────┐  11 (66,54)
               │  0 (-36,36)   1 (0,36)   2 (36,36)   │
  19 (-66,18)  │                                      │  12 (66,18)
               │  3 (-36,0)    4 (0,0)    5 (36,0)    │
  18 (-66,-18) │                                      │  13 (66,-18)
               │  6 (-36,-36)  7 (0,-36)  8 (36,-36)  │
  17 (-66,-54) └──────────────────────────────────────┘  14 (66,-54)
                 16 (-18,-66)    15 (18,-66)

  Doorways: the 4 corners, between x = ±42 and x = ±66.
  Wall tags are centered 9" up. Table tags lie flat, 3.625" up.
```

## How realistic is the camera?

| Behavior | Source |
|---|---|
| Tag positions, sizes, which way they face | Official CAD + Field Drawings (exact) |
| 320x240 image, ~74° horizontal field of view | VEX documentation |
| Output fields (`id`, `centerX`, `width`, `angle`, `tag.x/y` corners...) | VEX's official SDK |
| Results sorted widest first, max 8 by default | VEX documentation |
| ~10 new frames/s for AprilTags | VEX staff on the forum (5-15 fps) |
| Box = the 4.25" light square inside the black ring | Tag design + VEX forum, and it matches our camera recording |
| Walls, tables, and your own plate, meal, and the plate's stem block the view | Ray tests against the CAD shapes |
| Small, edge-on, blurred, or partly off-screen tags are missed | Estimate, tune it |
| A tag lying flat on a table only reads from about 20" or less | Our Nov 12 camera recording: read at 52-58 degrees off straight-down, not at 59-61 |
| Pixel noise, latency, random dropouts | Estimate, tune it |

Things VEX doesn't document that you should check with `examples/camera_probe.py` on the real
robot: corner order, which way `angle` turns, the real frame rate, what `timestamp()` does, and
how far away tags still detect. Then update `CAMERA` in `sim/robot_config.py` (the guesses for
the undocumented ones are at the bottom of it).

## Before trusting it on the real robot

The sim is only as right as `sim/robot_config.py`, and a lot of that file is estimates.
`python3 -m sim.stress examples/deliver_plate.py` shows which estimates matter: it reruns the
program with one thing changed at a time (motors half as fast, camera tilted 3 degrees more,
lens 6% off...) and prints how often it still scores. Measure these on the real robot, in this
order, and put what you find in `robot_config.py` and at the top of `deliver_plate.py`:

1. **What the sensor really reports** (`camera_probe.py`). Corner order, frame rate, and what
   comes back with no tag in view are undocumented. `deliver_plate.py` no longer cares about
   those three, but it does need `obj.tag.x` / `obj.tag.y` to exist.
2. **How far and how side-on tags still read** (`camera_probe.py`). This is the big unknown.
   The delivery needs a tag lying flat on a table to read with the wheel axle 23.5" to 26.5"
   from it (our recording says it does, but not from much further: `max_view_angle_flat`),
   and wall tags from about 90". If the real sensor can't, `max_view_angle` and
   `min_module_px` are too generous and the plan needs changing.
3. **The drive** (`drive_probe.py`): `DEADBAND`, `TURN_GAIN`, `DRIVE_GAIN`.
4. **The camera mount and lens**: height with a tape, tilt with a phone level, then compare
   what the real camera reports with `sim.snapshot` from the same spot (`camera_probe.py`
   explains how). Tags the wrong size everywhere: fix `focal_px`. Right in the middle of the
   picture but wrong near its edges: that's lens distortion, try `distortion_k1` of -0.05 or
   -0.1. Copy both into `FOCAL_PX` and `LENS_K1` in `deliver_plate.py`.
5. **The plate, for real**: run a few deliveries on the practice field. If the plate keeps
   landing short of the tag's center, lower `CLAW_REACH` by that much; if it lands past it,
   raise it. (The plate covers the tag out to 2.2" off center.)
6. **The lift and claw**: which way `lift.spin(REVERSE)` moves, how long it takes to reach the
   table, and which servo angle opens the claw. The sim's values are placeholders.

## If the robot says the tags don't match the map

`deliver_plate.py` stops before driving ("the tags in view don't match the map", or CHECK
FIELD TAGS on the controller) when its first look doesn't put it at a doorway. That means
tags are stuck in the wrong spots. Check the walls against the map above: standing in the
room, the ids count up clockwise, 9 and 10 on the Blue/Red short wall, 11 to 14 on the long
wall after it, and so on. Table ids read left to right, top row first, like a book.

Our shop field had the wall tags one spot round from their places (the recordings show 10,
11, 14, 15, 19 and 20, each where the next id up belongs, and 20 where 9 belongs), and table
tags 7 and 6 on the corner tables where 2 and 0 belong. The robot took itself to be somewhere
else in the room and drove into a wall. `--field shop` plays that back in the sim.

What the sim doesn't have: other robots in the room, meals arriving while you drive, tables
that slide when bumped, and lens distortion (`distortion_k1` is 0 until you measure it).

## Rebuilding the 3D field

`viewer/assets/field.glb` is generated from the official CAD (`Byte to Bite Field CAD.zip`
from the Dallas hub share, kept out of git in `resources/`):

```bash
npm install --prefix tools
unzip "resources/Byte to Bite Field CAD.zip" Field.step -d /tmp/field
node tools/export_field_glb.mjs /tmp/field/Field.step viewer/assets/field.glb
```
