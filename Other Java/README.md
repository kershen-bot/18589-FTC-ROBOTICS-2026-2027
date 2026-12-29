# Other Java

| Program | Drive | Notes |
|---|---|---|
| `KershenIsMadNow.java` | 2 motors (`Fl`, `Fr`) | Left stick drives, right stick turns. X switches the two servos on or off, Y the launcher. Hold left trigger for the servos, right trigger for the launcher, left bumper for both. The launcher runs at full power. Shows RPM and current |
| `Mecanum drive only/MecanumTeleOp.java` | 4 mecanum motors | First version. Only drives. Shows the RPM and power of each motor |
| `Mecanum with ramp/MecanumTeleOp.java` | 4 mecanum motors | Second version. The left trigger also runs a ramp motor (`Ramp`): squeeze harder to go faster |

The two mecanum programs have the same class name, so the robot can hold only one at a time. The second one was called `MecanumTeleOp(1).java`. It was renamed because a Java file must have the same name as its class.
