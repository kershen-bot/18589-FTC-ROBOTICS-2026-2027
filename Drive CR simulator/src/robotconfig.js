// Drive CR browser copy: the ROBOT CONFIGURATION (what "Configure Robot" on the Driver Hub holds): device name -> device type -> what it drives
// in the sim. hardwareMap.get(Class, name) only finds a name listed here, with a matching type, exactly like the real SDK (see javarun.js device()).
// One source for the config screen (ui.js) and the Java runner (javarun.js). Names are copied from the team's own files, NOT read off the Driver Hub:
//  - 'v15': the config screen's table (ui.js), used by TeleOp V81..V88, Auto_HighScore_V1, the Limelight TeleOps.
//  - 'newwiring': auto_newwiring/RobotConfig.java (the 2026-12-04 rewire list; several entries there are marked CONFIRM by the team).
// type: motor | servo | crservo | imu | limelight | color | pinpoint. What each name drives in the sim is still decided by javarun.js classify(name)
// (unchanged from before, so a name that drove the turret before still does); a name it cannot place is on the robot but not simulated.
export const DEVICE_TYPES = {
  motor: ['DcMotor', 'DcMotorEx', 'DcMotorSimple', 'DcMotorImpl', 'DcMotorImplEx', 'HardwareDevice', 'Object'],
  servo: ['Servo', 'ServoImpl', 'ServoImplEx', 'PwmControl', 'HardwareDevice', 'Object'],
  crservo: ['CRServo', 'CRServoImpl', 'CRServoImplEx', 'DcMotorSimple', 'PwmControl', 'HardwareDevice', 'Object'],
  imu: ['IMU', 'BHI260IMU', 'BNO055IMU', 'BNO055IMUNew', 'HardwareDevice', 'Object'],
  limelight: ['Limelight3A', 'HardwareDevice', 'Object'],
  color: ['ColorSensor', 'DistanceSensor', 'NormalizedColorSensor', 'RevColorSensorV3', 'ColorRangeSensor', 'OpticalDistanceSensor', 'LightSensor', 'HardwareDevice', 'Object'],
  pinpoint: ['GoBildaPinpointDriver', 'HardwareDevice', 'Object'],
};
const common = [
  ['left_front_drive', 'motor'], ['right_front_drive', 'motor'], ['left_back_drive', 'motor'], ['right_back_drive', 'motor'],
  ['intake', 'motor'], ['ramp', 'motor'], ['launcher', 'motor'],
  ['rgb_control', 'servo'], ['rgb_expansion', 'servo'],
  ['limelight', 'limelight'], ['imu', 'imu'],
  ['color_sensor_1', 'color'], ['color_sensor_2', 'color'],
  ['windmillServo', 'crservo'],   // (used by Test and Auto_Park; the old windmill CR servo)
];
export const CONFIGS = {
  v15: { label: 'CR v15 / V88 (the config screen)', devices: [...common,
    ['left_intake_servo', 'crservo'], ['right_intake_servo', 'crservo'], ['feed_servo_1', 'crservo'],
    ['lazy_susan_right', 'crservo'], ['lazy_susan_left', 'crservo'], ['celtics', 'servo']] },
  newwiring: { label: 'NewWiring (RobotConfig.java, 12-04 list: entries marked CONFIRM there are guesses)', devices: [...common,
    ['ramp_servo', 'servo'], ['lazy_susan_left', 'crservo'], ['lazy_susan_2', 'servo'], ['feed_servo_1', 'crservo'],
    ['lazy_susan_right', 'crservo'], ['angle_servo', 'servo'], ['servo_0', 'servo'], ['odometry', 'pinpoint']] },
};
export const DEFAULT_CONFIG = 'v15';
export const WHAT_TEXT = { FL: 'front-left wheel', FR: 'front-right wheel', BL: 'back-left wheel', BR: 'back-right wheel', shooter: 'shooter wheel', intake: 'intake', transfer: 'transfer / ramp', feeder: 'feeder (into the shooter wheel)', gate: 'gate', turret: 'turret (CR servo)', angle: '(launch-angle flap: not simulated)' };
// type check: does the class the code asked for fit the configured device type?
export function typeFits(type, cls) { const c = String(cls).replace(/^.*\./, ''); return (DEVICE_TYPES[type] || []).includes(c); }
