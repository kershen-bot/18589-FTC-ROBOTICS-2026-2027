# Drive CR simulator

**UNVERIFIED for the real robot.** Everything here was checked in software only. Nothing was compared with a log from the real robot yet, so test on the robot before you trust a number.

Drive CR is a robot simulator that runs in a web browser. You load your own FTC Java files, press INIT and START on a simulated Driver Station, and watch the robot play a match on the 2026-2027 field.

**Open the simulator:** https://claude.ai/artifact/WctVfSNKWaZzaS67M3b96U

## What is in this folder

| Folder | What it is |
|---|---|
| `src/` | The simulator code (JavaScript) |
| `java/` | Java programs to load in the simulator |
| `tests/` | Automatic checks |
| `tools/` | Build scripts and a small local web server |
| `vendor/three/` | three.js, the 3D drawing library |
| `docs/` | How it works, and what was tested |

## What is left out, and why

This repo is public and the robot design is private to the team. So these are **not** here:

- the 3D model of the robot and the field (`dist2/`)
- the robot's measurements, such as mass, motors and shot tables (`dist/`)
- the POLLEN detector (`dist3/`), and the MuJoCo, AprilTag and LiteRT libraries (`vendor/`)

**This folder does not run by itself.** To drive the robot, use the link above. The Java compiler and its tests do work from this folder.

## How to use the simulator

1. Open the link. Loading usually takes 5 to 20 s.
2. In the Driver Station bar, load your autonomous in the AUTO slot and your TeleOp in the TELEOP slot. The `@Autonomous` or `@TeleOp` line in the file decides the slot.
3. In the code screen, pick the robot configuration your code uses. `GameAuto.java` and `GameTeleOp.java` need **newwiring**.
4. Choose a full match, press INIT, then START.
5. In the 8 s between AUTO and TeleOp, press INIT for your TeleOp. Press START when TeleOp begins.

Only the files you load move the robot. An empty slot means the robot sits still. Reloading the page clears the slots.

### Keys

| Key | Gamepad 1 |
|---|---|
| W A S D, Q E | Sticks |
| Space / I | Right trigger / left trigger |
| J, V, X, T | A, B, X, Y |
| O / Z | Left bumper / right bumper |
| R F G H | D-pad |
| Enter | START button |

Others: F6 acts as gamepad 2, 1 to 4 change the camera, P pauses, Esc opens the menu, F7 and F8 show the Limelight, F2 hides the key list and F3 shows it.

## Java files

| File | What it does |
|---|---|
| `GameAuto.java` | Test autonomous that shoots and tips the HIVE. Uses the Pinpoint |
| `GameTeleOp.java` | Test TeleOp that plays the rest of the match by itself |
| `Auto_Limelight_V16.java` | Autonomous that aims with the Limelight |
| `TeleOp_Limelight_V16.java` | Limelight TeleOp. The turret learns which way it turns |

## Run the tests

You need Node.js 22. From this folder:

```
node tests/test_javac.mjs
node tests/test_javalang.mjs
node tests/test_units.mjs
node tests/test_station.mjs
```

The other tests need the files that are left out, so they stop with a "cannot find module" error here.

## More

- [How it works](docs/how-it-works.md)
- [What was fixed and tested](docs/fixes-and-tests.md)
- [Other people's work used here](docs/third-party.md)
