# What was fixed and tested

Thu, Dec 24, 2026. Simulator results only, not robot data.

## The robot sank into the field

Two causes: the contacts were too soft, and the round wheel shapes stuck out past the robot.

Deepest sink in a hit at about 1.3 to 1.5 m/s:

| Hit | Before | Now |
|---|---|---|
| Walls | up to 10.8 mm | 3.2 mm at most |
| FLOWERS | 9.3 to 9.6 mm | 2.6 to 2.8 mm |
| HIVE frame, long rail | 9.8 to 14.4 mm | 2.6 to 4.1 mm |
| HIVE frame, foot | 8.3 to 8.6 mm | 2.3 to 2.5 mm |

FLOWERS and HIVE were hit with the front, back, left and right of the robot. The walls also with a corner.

The robot never reaches the moving part of the HIVE: it starts 749 mm above the floor.

**Did it change the POLLEN?** One POLLEN was thrown at each part with the old and the new version. On a FLOWER the paths match to about 0.01 mm. On the walls and the HIVE frame, the POLLEN was at most 2 mm away after 0.6 s of bouncing.

**Did it change the grip?** The robot's body slides on a FLOWER with a friction of 0.3 instead of 0.2. The 0.2 was a number for POLLEN. Both are estimates.

## Test results

| Test | What it checks | Result |
|---|---|---|
| `test_javac` | Java compiler | 228 of 228 |
| `test_javalang` | Java language details | 107 of 107 |
| `test_station` | Driver Station and match flow | 28 of 28 |
| `test_sdk` | FTC SDK calls | 24 of 24 |
| `test_devices` | Motors, sensors, Pinpoint | 23 of 23 |
| `test_collision` | Hits on walls, HIVE and FLOWERS | 20 of 20 |
| `test_units` | Units and directions | 15 of 15 |
| `test_headless` | The whole simulator without a page | 7 of 7 |
| `test_spec84` | Driving tests | 7 of 7 |

These are results from the complete simulator. In this folder one `test_station` check is skipped, because it needs a file that is left out. `test_fps` was not run again after this change.

One `test_devices` check was changed. It used to put the robot down inside the HIVE frame. It now uses a clear spot, and its limit is stricter: 2 mm instead of 50 mm.

## Full matches

With `GameAuto.java` and `GameTeleOp.java`:

- Full matches without a browser, 3 start spots: 43 points and 2 HIVE tips each, the same as before the fix.
- AUTO alone, 12 start spots: the HIVE tips 12 of 12 times, the same as before.
- Full matches in a real browser, 2 start spots: 43 and 45 points, 2 HIVE tips each, no page errors.

One weak point of the test autonomous: if one AUTO shot misses, the HIVE does not tip, the far CELL stays down, and the match can end at 7 points. This was seen from one start spot in the browser with the version before this one.
