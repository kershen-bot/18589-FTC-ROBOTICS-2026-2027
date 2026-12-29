# Blocks programs

Only the three programs in **Nebula driving** were switched on when they were saved. The others are switched off, so turn them on in the Blocks page before you look for them on the Driver Hub.

## Nebula driving

| Program | Notes |
|---|---|
| `Biobuzz Basic Driving` | Mecanum driving with gamepad 1. The intake and its servos always run, and the launcher runs at 65%. A and B turn the servo `shooter_servo` one way or the other |
| `Biobuzz Basic Driving(1)` | The same program, but the servo is called `windmillServo` |
| `drive test` | Gamepad 2 drives. Intake, launcher and intake servos always run at full power. Hold gamepad 1 A for the windmill servo |

## HuskyLens

Autonomous programs for a robot with a HuskyLens camera and motors `FL`, `FR`, `BL`, `BR`. The camera is checked once a second.

| Program | Notes |
|---|---|
| `huskylens` | Drives forward while the object looks small (far away), and stops when it looks big (close) |
| `huskylens-DEA` | Turns slowly to line up with the object, then uses its size to decide whether to drive |
| `huskylens + autonomous` | First try at adding encoder moves (600 ticks) to the camera program |
| `huskylens + autonomous edited` | Sets its target of 600 ticks before the loop. Changes the wheel targets if the object is far |
| `huskylens + autonomous (video reference)` | Adds a `drive` function that moves each wheel by a number of ticks. Its front wheel targets are never updated, so check that before using it |

The last three stop after one pass through the loop.

## Encoder autos

| Program | Notes |
|---|---|
| `Red_Autonomous altered` | Sets a mecanum move of 1,400 ticks at half power. The program ends right after setting it, so the robot may not finish the move |
| `Samson` | One move of 1,200 ticks at 70% power, with a `move` function you can use again. It waits with a separate block that checks all four motors |

## Two-motor drive

| Program | Notes |
|---|---|
| `AnalogueTank` | Tank drive: left stick for the left wheel, right stick for the right wheel |
| `test` | One stick drives, the other turns |
| `koushaapp` | Drives both motors at a steady 250 ticks per second. No controller |
| `koushatank` | Drives with a joystick wired to the hub's analog ports (`xaxis`, `yaxis`) instead of a gamepad |

## Part tests

| Program | Part | What it does |
|---|---|---|
| `motor test` | Motor `motor1` | Full power |
| `intake test` | Motor `motor` | Full power |
| `intaketest` | Motors `Inta`, `shooter`, `transfer` | Intake and shooter always run. Hold X for the transfer |
| `intaketest2` | Servos `intake`, `Intakeflip` | Both spin at full power |
| `Test1` | Motor `motor` | The left stick sets the power |
| `Test Lift` | Motor `Arm` | Y goes up and A goes down, between 0 and 5,000 ticks |
| `RGB Test` | Light `RGB` | Sets one colour (position 0.5) |
| `SA33 Servo Test` | Servo `SA33` | Spins forward for 5 s, then reverses for only a moment before it repeats |
| `totally productive stuff` | Motors `Monkeyy`, `idk` | Hold A and use the left stick to run `Monkeyy`. The `idk` part is not connected, so it does nothing |
| `auto_blocks` | None | An empty autonomous |

## Old camera programs

These use TensorFlow and Vuforia, which newer versions of the FTC app no longer have. Keep them to read, not to run.

| Program | Notes |
|---|---|
| `TF Sample` | The FTC example that lists the objects it sees |
| `TF Test1` | Counts the rings (Single or Quad), then turns or drives for half a second. Saved as a TeleOp |
| `TF Test2` | The same as `TF Test1`, but saved as an autonomous and with the camera zoom switched off |
| `SeekSkyStone` | Drives to a Skystone and grabs it. From the 2019-2020 season |
