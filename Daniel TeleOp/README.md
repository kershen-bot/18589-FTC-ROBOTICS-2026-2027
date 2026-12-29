# Daniel TeleOp

Driver code for Nebula II, in two groups:

- **Driving:** you turn the lazy susan by hand.
- **Limelight:** the same controls, plus the Limelight turns the lazy susan toward an AprilTag by itself.

**Newest here:** Limelight V10. A newer one, `TeleOp_Limelight_V16.java`, is in [Drive CR simulator/java](../Drive%20CR%20simulator/java/). V16 was tested in the simulator only.

## Driving

| Version | Name on the Driver Hub | Notes |
|---|---|---|
| V81 | `V81_Robot_then_Field` | Starts robot-centric. Share switches to field-centric. L2 runs the intake, the ramp and the 2 feed servos together |
| V83 | `V83_L1_Feed` | The feed servos move to their own button, L1. L2 runs only the intake and ramp. The Driver Hub shows the list of controls |
| V85 Field | `V85_FIELD_centric` | Always field-centric. Share only sets the front. Intake and lazy susan at full power (they were 0.6 and 0.3). The sign moves faster |

## Limelight

| Version | Name on the Driver Hub | Notes |
|---|---|---|
| V7 | `Limelight_V7` | The V85 buttons, but it starts robot-centric. Auto-aims at AprilTags 38 to 45. Stops at an estimated 30 degrees each side |
| V8 | `Limelight_V8` | Steadier. Aims at the middle of all the tags it sees. The 30 degree limit is off, because the angle is only a guess. Changes direction if it turns the wrong way |
| V9 | `Limelight_V9` | No more stopping every 0.8 s. Keeps turning for 0.4 s after it loses a tag. Pad 2 Y switches BLUE and RED. Starts on BLUE |
| V10 | `Limelight_V10` | Locks onto one tag and ignores the others until that tag is gone for 0.5 s. Pad 2 right-stick press releases the lock |

## Controls (V83 and newer)

| Pad 1 (PlayStation) | What it does |
|---|---|
| Left stick / right stick | Drive / turn |
| Share | Set the front, and turn on field-centric |
| Cross | Slow |
| L2 | Intake and ramp |
| L1 | Feed servos |
| Square | Intake and feed servos out |
| Circle | Ramp reverse |
| R2 | Flywheel |
| D-pad up / down (hold) | Launch angle |
| D-pad left / right | Flywheel power down / up 5% |

Pad 2 (Xbox) has the same intake, feed, ramp, flywheel and D-pad controls. Its right stick turns the lazy susan, and A moves the sign.

## Good to know

- The RED tag numbers in V9 and V10 (0 to 7) are a guess in the code. Check them in the game manual.
- The first comment in V81, V83 and V85 says the Driver Hub shows "TeleOp_Final v6:00". That comment is old. The names in the table are right.
- The lazy susan angle on the screen is an estimate and drifts.
