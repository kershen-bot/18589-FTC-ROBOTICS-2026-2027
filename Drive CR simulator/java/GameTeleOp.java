// Written by tools/export_game_java.mjs from src/gamecode.js. SIMULATED only, not checked on a real robot.
// Driver Station: open the code screen and choose the "newwiring" configuration (it has the Pinpoint) before INIT.
@TeleOp(name="Game teleop")
public class GameTeleOp extends LinearOpMode {
  // where the robot is set down, field metres and degrees (0 = facing +y, + = turned left)
  static final double START_X = 0.98, START_Y = 1.6408, START_H = 180;
  // the two blue CELL openings, field metres
  static final double CELL_X = 0.324, CELL_Y = 0.403;
  // shot table: distance from the turret to the opening (m) -> launcher speed (rpm)
  static final double[] DIST = {0.9, 1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5};
  static final double[] RPM = {2410, 2428, 2453, 2572, 2694, 2841, 2963, 3084};

  // wheel-speed trim on the shot table, like ShotSolver.CALIBRATION. In the simulator 1.03 put the most POLLEN in over 8
  // slightly different set-ups; 1.045 missed. NOT checked on a real robot: measure it there
  static final double TRIM = 1.03;
  DcMotor lf, rf, lb, rb, intake, ramp;
  CRServo handoff;   // the feed servo next to the wheel
  DcMotorEx launcher;
  GoBildaPinpointDriver odo;
  double fx = START_X, fy = START_Y, fh = START_H;
  DistanceSensor top, second;
  boolean loading = false;

  void locate() {
    odo.update();
    double x = odo.getPosX(DistanceUnit.MM) / 1000.0, y = odo.getPosY(DistanceUnit.MM) / 1000.0;
    double a = Math.toRadians(START_H + 90);
    fx = START_X + Math.cos(a) * x - Math.sin(a) * y;
    fy = START_Y + Math.sin(a) * x + Math.cos(a) * y;
    fh = START_H + odo.getHeading(AngleUnit.DEGREES);
  }
  double wrap(double d) { while (d > 180) d -= 360; while (d < -180) d += 360; return d; }
  double clip(double v, double m) { return Math.max(-m, Math.min(m, v)); }
  void drive(double y, double x, double turn) {
    double big = Math.max(1, Math.abs(y) + Math.abs(x) + Math.abs(turn));
    lf.setPower((y + x + turn) / big);
    rf.setPower((y - x - turn) / big);
    lb.setPower((y - x + turn) / big);
    rb.setPower((y + x - turn) / big);
  }
  // one step towards a field pose; returns the distance still to go (m)
  double steer(double x, double y, double h, double top) {
    locate();
    double dx = x - fx, dy = y - fy, a = Math.toRadians(fh);
    double fwd = -Math.sin(a) * dx + Math.cos(a) * dy;
    double right = Math.cos(a) * dx + Math.sin(a) * dy;
    double dist = Math.hypot(dx, dy);
    double speed = Math.min(top, 0.08 + 1.6 * dist);
    double turn = clip(-wrap(h - fh) * 0.018, 0.5);
    drive(dist < 0.01 ? 0 : speed * fwd / dist, dist < 0.01 ? 0 : speed * right / dist, turn);
    return dist;
  }
  void goTo(double x, double y, double h, double tol, double top, double limit) {
    ElapsedTime t = new ElapsedTime();
    while (opModeIsActive() && t.seconds() < limit) {
      double left = steer(x, y, h, top);
      if (left < tol && Math.abs(wrap(h - fh)) < 3) break;
      if (loading) load();
      idle();
    }
    drive(0, 0, 0);
  }
  // drive into a POLLEN that lies at (x, y), intake running
  void collect(double x, double y) {
    if (!opModeIsActive()) return;
    locate();
    double h = Math.toDegrees(Math.atan2(-(x - fx), y - fy));
    double a = Math.toRadians(h);
    launcher.setVelocity(0);   // stopped, so the ramp can run without firing
    intake.setPower(1);
    loading = true;
    goTo(x + 0.45 * Math.sin(a), y - 0.45 * Math.cos(a), h, 0.06, 0.6, 3);
    goTo(x + 0.06 * Math.sin(a), y - 0.06 * Math.cos(a), h, 0.04, 0.3, 2);
    ElapsedTime settle = new ElapsedTime();
    while (opModeIsActive() && settle.seconds() < 0.3) { load(); idle(); }
    loading = false;
    carry(0);
  }
  // a POLLEN against the wall (the garden): drive straight at the wall until the intake reaches it
  void collectWall(double x, double wallY) {
    if (!opModeIsActive()) return;
    double out = wallY > 0 ? -1 : 1, h = wallY > 0 ? 0 : 180;
    launcher.setVelocity(0);
    intake.setPower(1);
    loading = true;
    goTo(x, wallY + out * 0.55, h, 0.06, 0.6, 4);
    goTo(x, wallY + out * 0.17, h, 0.03, 0.25, 2);
    ElapsedTime settle = new ElapsedTime();
    while (opModeIsActive() && settle.seconds() < 0.3) { load(); idle(); }
    goTo(x, wallY + out * 0.45, h, 0.06, 0.4, 2);
    loading = false;
    carry(0);
  }
  // drive a straight line with the intake running, taking whatever lies on it
  void sweep(double x0, double y0, double x1, double y1) {
    if (!opModeIsActive()) return;
    double h = Math.toDegrees(Math.atan2(-(x1 - x0), y1 - y0));
    launcher.setVelocity(0);
    intake.setPower(1);
    loading = true;
    goTo(x0, y0, h, 0.10, 0.7, 4);
    goTo(x1, y1, h, 0.08, 0.35, 8);
    loading = false;
    carry(0);
  }
  double rpmFor(double d) {
    if (d <= DIST[0]) return RPM[0];
    for (int i = 1; i < DIST.length; i++)
      if (d <= DIST[i]) return RPM[i - 1] + (d - DIST[i - 1]) / (DIST[i] - DIST[i - 1]) * (RPM[i] - RPM[i - 1]);
    return RPM[RPM.length - 1];
  }
  // turn the whole robot at the opening (the turret stays straight ahead), spin up, and feed while the wheel is on speed
  void shoot(double side, double seconds) {
    if (!opModeIsActive()) return;
    drive(0, 0, 0);
    intake.setPower(0);
    carry(0);
    ElapsedTime t = new ElapsedTime();
    boolean aimed = false;
    double fed = 0;
    ElapsedTime feed = new ElapsedTime();
    while (opModeIsActive() && t.seconds() < 7 && fed < seconds) {
      locate();
      double a = Math.toRadians(fh);
      double px = fx + 0.05 * Math.sin(a), py = fy - 0.05 * Math.cos(a);
      double want = Math.toDegrees(Math.atan2(-(CELL_X - px), side * CELL_Y - py));
      double rpm = TRIM * rpmFor(Math.hypot(CELL_X - px, side * CELL_Y - py));
      launcher.setVelocity(rpm * 28 / 60.0);
      double err = wrap(want - fh);
      drive(0, 0, clip(-err * 0.018, 0.4));
      double now = launcher.getVelocity() * 60 / 28.0;
      boolean ready = Math.abs(err) < 1.5 && Math.abs(now - rpm) < 40;
      if (ready) aimed = true;
      if (aimed && Math.abs(now - rpm) < 60) { carry(1); intake.setPower(1); }
      else { carry(0); intake.setPower(0); }
      fed = aimed ? feed.seconds() : 0;
      if (!aimed) feed.reset();
      telemetry.addData("aim", "%.1f deg, %.0f of %.0f rpm", err, now, rpm);
      telemetry.update();
      idle();
    }
    drive(0, 0, 0);
    carry(0);
    intake.setPower(0);
    launcher.setVelocity(0);
  }
  // the ramp and the feed servo at its top move together
  void carry(double p) { ramp.setPower(p); handoff.setPower(p > 0 ? 1 : 0); }
  // while collecting: the ramp carries POLLEN up until both upper places are full (the two colour sensors)
  void load() {
    boolean one = top.getDistance(DistanceUnit.CM) < 3, full = one && second.getDistance(DistanceUnit.CM) < 3.5;
    boolean stopped = launcher.getVelocity() * 60 / 28.0 < 300;   // never carry into a turning wheel
    carry(full || !stopped ? 0 : one ? 0.3 : 1);   // slow behind a parked POLLEN, so it is not pushed past the wheel
  }

  public void runOpMode() {
    lf = hardwareMap.get(DcMotor.class, "left_front_drive");
    rf = hardwareMap.get(DcMotor.class, "right_front_drive");
    lb = hardwareMap.get(DcMotor.class, "left_back_drive");
    rb = hardwareMap.get(DcMotor.class, "right_back_drive");
    intake = hardwareMap.get(DcMotor.class, "intake");
    ramp = hardwareMap.get(DcMotor.class, "ramp");
    handoff = hardwareMap.get(CRServo.class, "feed_servo_1");
    launcher = hardwareMap.get(DcMotorEx.class, "launcher");
    odo = hardwareMap.get(GoBildaPinpointDriver.class, "odometry");
    top = hardwareMap.get(DistanceSensor.class, "color_sensor_1");      // at the feeder
    second = hardwareMap.get(DistanceSensor.class, "color_sensor_2");   // the place below it
    lf.setDirection(DcMotor.Direction.REVERSE);
    lb.setDirection(DcMotor.Direction.REVERSE);
    ramp.setDirection(DcMotor.Direction.REVERSE);
    launcher.setDirection(DcMotor.Direction.REVERSE);   // as in the team's TeleOp
    odo.setOffsets(-84.0, -168.0, DistanceUnit.MM);
    odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
    odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);
    // the Pinpoint keeps the pose the autonomous left it with
    waitForStart();

    // far side: the fourth floor POLLEN and the far garden
    collect(0.234, -0.978);
    goTo(-1.10, -1.20, 180, 0.15, 0.8, 4);
    collectWall(-1.58, -1.8288);
    collectWall(-1.44, -1.8288);
    goTo(0.95, -1.40, 45, 0.08, 0.8, 5);
    shoot(-1, 2.2);
    // near side floor spread, back to the far CELL
    goTo(1.35, -0.60, 0, 0.15, 0.8, 4);
    goTo(1.35, 1.30, 90, 0.15, 0.8, 4);
    collect(-0.234, 0.978);
    collect(-0.414, 1.278);
    collect(-0.774, 1.278);
    goTo(-0.20, 1.45, -90, 0.15, 0.7, 3);
    goTo(1.35, 1.30, 180, 0.15, 0.8, 4);
    goTo(1.35, -0.60, 180, 0.15, 0.8, 4);
    goTo(0.95, -1.40, 45, 0.08, 0.7, 3);
    shoot(-1, 2.2);
    // near side again: the fourth floor POLLEN and the near garden, still into the far CELL
    goTo(1.35, -0.60, 0, 0.15, 0.8, 4);
    goTo(1.35, 1.30, 90, 0.15, 0.8, 4);
    collect(-0.954, 0.978);
    collectWall(1.58, 1.8288);
    collectWall(1.44, 1.8288);
    goTo(1.35, 1.30, 180, 0.15, 0.8, 4);
    goTo(1.35, -0.60, 180, 0.15, 0.8, 4);
    goTo(0.95, -1.40, 45, 0.08, 0.7, 3);
    shoot(-1, 2.2);
    // top up: misses and spills lie under the far CELL. If it has not tipped yet, these are usually enough to tip it
    sweep(1.30, -0.90, 0.00, -0.90);
    goTo(0.95, -1.40, 45, 0.08, 0.7, 4);
    shoot(-1, 2.2);
    // the far CELL has tipped: sweep the floor under it, where its load fell, and take that to the near CELL
    sweep(0.00, -1.20, 1.20, -1.20);
    goTo(1.35, -0.60, 0, 0.15, 0.8, 4);
    goTo(1.35, 1.30, 180, 0.15, 0.8, 4);
    goTo(0.98, 1.55, 150, 0.08, 0.7, 4);
    shoot(1, 2.2);
    // time left over: one more top-up of the far CELL, in case it was a POLLEN or two short of tipping
    goTo(1.35, 1.30, 180, 0.15, 0.8, 3);
    goTo(1.35, -0.60, 180, 0.15, 0.8, 4);
    sweep(1.30, -0.90, 0.00, -0.90);
    goTo(0.95, -1.40, 45, 0.08, 0.7, 4);
    shoot(-1, 2.2);
    drive(0, 0, 0);
    launcher.setVelocity(0);
    while (opModeIsActive()) idle();
  }
}
