# Kershen Auto

Autonomous programs that shoot and then drive by time. They keep the robot straight with the hub's IMU. Each one shows its version number on the Driver Hub.

**Newest:** v25. **Newest one planned to finish in 30 s:** v24 (see the v25 note).

v13 and v21 are not in this repo.

## Routes

- **v12 to v23:** start at W1, shoot, forward, back, left, forward.
- **v24 and v25:** start at 0W, slide right half a tile, shoot 3 POLLEN, forward to row 1, slide left to 1U, forward to park at 4.5U.

## Notes for each version

| Version | What changed from the one before |
|---|---|
| v12 | Oldest version here. Launcher at 2,887.5 RPM. Drive power 0.3. Only shoots if the launcher reaches its speed |
| v14 | Same as v12, only the version number changed |
| v15 | Slower: drive power 0.225 with longer times. Launcher 2,377.5 RPM, and it now spins the other way. Ramp at 75% |
| v16 | Last forward move is longer: 2.0 s instead of 1.33 s |
| v17 | Adds the flap servo (called `flap`). It goes up before shooting |
| v18 | The flap goes up as soon as you press INIT. The Driver Hub lists the servo names |
| v19 | The flap servo is now called `blade_servo`. If it is missing, the code looks for a name with "blade" or "flap" in it |
| v20 | The flap servo is now called `sign` |
| v22 | The flap servo is now called `celtics`, as in the TeleOp. It always shoots, even if the launcher is not at full speed. It holds the lazy susan and launch angle still |
| v23 | Launcher slower: 1,650 RPM |
| v24 | New route from 0W, ending in the park zone. The launcher starts spinning while driving. Shoots for 6 s instead of 10 s |
| v25 | Same route at half the drive power, so every move takes twice as long |

## Good to know

- **v25 runs out of time.** Its own numbers add up to about 41 s, and AUTO is 30 s. It would stop about 3 s into the last move, before it parks. v24 adds up to about 24 s.
- The robot drives for a set time, not a set distance. A fuller battery or a different floor changes where it ends up. Set `TILE_FORWARD_SECONDS` and `TILE_STRAFE_SECONDS` on the real field.
- These versions select a TeleOp for after AUTO that is not in this repo: `TeleOp_Final_Daniel` (v12 to v20) and `Limelight_V13` (v22 to v25). Pick your TeleOp by hand if the robot does not have it.
