# How it works

## The three parts

1. **Your code.** `src/javac.js` turns your Java file into JavaScript, using `javaparse.js`, `javaflow.js`, `javastubs.js` and `javalib.js`. `src/javarun.js` runs it and connects it to the simulated hub.
2. **The physics.** `src/sim.js` drives MuJoCo 4.0.1, a physics engine, in steps of 0.5 ms. Your code and the motors are updated every 10 ms.
3. **The picture.** `src/main.js`, `src/scene.js` and `src/app.js` draw the robot and field with three.js.

`src/match.js` is the Driver Station: 30 s AUTO, 8 s transition, 2 min TeleOp, and the score.

## What your code can see

The simulator does not tell your code where the robot or a POLLEN is. Your code gets only:

- **Odometry** from a simulated goBILDA Pinpoint, with noise and drift (`src/pinpoint.js`)
- **Readings of the simulated parts**: motor encoders, IMU, battery voltage, colour and distance sensors (`src/colorsens.js`)
- **The Limelight 3A**, which looks at the simulated picture and answers late, like a real camera (`src/limelight.js`, `src/ll3a.js`)

Device names must match the robot configuration, as on the real Driver Hub (`src/robotconfig.js`).

## How the robot touches the field

This is `stiffBody()` in `src/sim.js`.

- **The body** is a box as wide as the CAD robot (222 mm from the centre to each side). It touches the walls, the HIVE frame and the FLOWERS.
- **Stiffness.** MuJoCo lets shapes sink into each other a little. How far depends on the speed and on a "contact time". The default is 20 ms, which let the robot sink about 10 mm. The body now uses 6 ms, which gives 2 to 4 mm.
- **The wheels** are simulated as balls 52 mm in radius. They stick out 26 mm past the sides of the robot, so they now touch only the floor and parts low enough to roll over (20 mm or less).
- **POLLEN and NECTAR** keep their own bounce and grip.

The 6 ms is an estimate, chosen to keep the robot out of the wall. No real hit was measured.

To check it on the real robot, cheapest first:

1. Push the robot by hand against a wall, sideways, and measure from its centre to the wall with a ruler. The simulator says about 220 mm.
2. Film a drive into the wall at a known speed in slow motion, and compare how far it bounces back.

## Known limits

- Java threads are refused.
- Road Runner and Pedro Pathing calls do nothing.
- Hub timing, motor friction, colour sensor values and Limelight delay include estimates.
- If a test places the robot inside a field part, the physics throws it out. This cannot happen while driving.
- The Java translator is not a security sandbox. Load only files you trust.
