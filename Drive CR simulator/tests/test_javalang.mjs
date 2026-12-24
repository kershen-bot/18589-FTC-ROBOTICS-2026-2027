// The Java runner against a stub robot (no physics): Java language rules, the SDK's gamepad and motor calls, and what an OpMode may not reach.
import { JavaRunner } from '../src/javarun.js';
import { check, finish } from './lib/check.mjs';
globalThis.location ??= { href: 'HOST' };
function stub() {
  const wheels = ['FL', 'FR', 'BL', 'BR'].map((name, i) => ({ name, joint: { qadr: i, vadr: i }, command: 0, motor: { free: 600 }, ratio: 0.05 }));
  const mt = { d: { time: 0, qpos: [0, 0, 0, 0], qvel: [0, 0, 0, 0] }, wheels, P: { battery_open_circuit_V: 12, drive_encoder_ticks_per_rev: 560, lazy_susan_crservo_dps: 90 }, turretDeg: () => 0, setTurret() {}, setShooterRpm(v) { mt.rpm = v; }, shooterRpm: () => 0, setGate() {}, setDrive(a) { if (!a) for (const w of wheels) w.command = 0; }, busVolts: () => 12, allBalls: [], info: { ball_radius_m: .03555 } };
  return mt;
}
function run(body, { fields = '', n = 3, pads = () => null, step = () => {}, methods = '' } = {}) {
  const mt = stub(), j = new JavaRunner(mt);
  const src = `package x;\nimport com.qualcomm.robotcore.eventloop.opmode.*;\n@TeleOp(name="t")\npublic class T extends OpMode {\n${fields}\n${methods}\n@Override public void init() {}\n@Override public void loop() {\n${body}\n}\n}`;
  if (!j.load(src)) return { err: j.error, mt, j }; if (!j.start()) return { err: j.error, mt, j };
  j.tick(0, new Set(), null, null); j.pressStart(); const seen = [];
  for (let i = 0; i < n && j.running; i++) { mt.d.time += 0.01; step(mt, i); j.tick(mt.d.time * 1000, new Set(), pads(i), null); if (j.shown?.length) seen.push(j.shown.join('|')); }
  return { out: seen[seen.length - 1] || '', seen, err: j.error, mt, j };
}
const ex = (e, want, o) => { const r = run(`telemetry.addData("v", ${e});`, o); check(`${e} = ${want}`, r.out === 'v: ' + want, r.err || r.out); };
ex('(byte) 255', -1); ex('(int) 1e12', 2147483647); ex('(int) -2.7', -2); ex('(int) (3.9 * 2)', 7); ex('(short) 40000', -25536); ex('7 / 2', 3); ex('-7 / 2', -3); ex('7 % 4', 3); ex('(int) 5.5 / 2', 2);
ex('(double) 7 / 2', 3.5); ex('(int) a[1]', 4, { fields: 'double[] a = {1.5, 4.9};' }); ex('(int) Math.round(2.5)', 3); ex('(char) 65', 'A'); ex("(int) 'A'", 65); ex("(char) ('A' + 1)", 'B');
ex('String.format("%.2f", 1.005)', '1.01'); ex('String.format("%.1f", 0.25)', '0.3'); ex('String.format("%.0f", 2.5)', '3'); ex('String.format("%.2f", 12.0)', '12.00'); ex('String.format("%05.1f", -3.14159)', '-03.1');
ex('Integer.parseInt("12")', 12); ex('Double.parseDouble("1.5")', 1.5); ex('Boolean.parseBoolean("True")', 'true');
{ const r = run('int z = 0; int q = 5 / z;'); check('5 / 0 stops with ArithmeticException', /ArithmeticException: divide by zero/.test(r.err), r.err); }
{ const r = run('int z = 0; int q = 5 % z;'); check('5 % 0 stops with ArithmeticException', /ArithmeticException/.test(r.err), r.err); }
{ const r = run('int q = Integer.parseInt("12x");'); check('parseInt("12x") stops with NumberFormatException', /NumberFormatException/.test(r.err), r.err); }
{ const r = run('String s = "no"; try { Integer.parseInt("x"); } catch (NumberFormatException e) { s = "caught"; }\ntelemetry.addData("v", s);'); check('NumberFormatException can be caught', r.out === 'v: caught', r.err || r.out); }
{ const r = run('throw new IllegalStateException("bad");'); check('throw new IllegalStateException keeps its name and text', /IllegalStateException: bad/.test(r.err), r.err); }
for (const g of ['location.href', 'document.title', 'localStorage.length', 'fetch', 'window.__mt', 'globalThis.location']) { const r = run(`telemetry.addData("v", ${g});`); check(`an OpMode cannot reach ${g}`, /is not defined/.test(r.err || ''), r.err || r.out); }
{ const r = run('HashMap<String, Integer> m = new HashMap<>();\nm.put("a", 3);\ntelemetry.addData("v", m.get("a") + m.size());'); check('HashMap', r.out === 'v: 4', r.err || r.out); }
const btn = (...on) => ({ axes: [0, 0, 0, 0], buttons: Array.from({ length: 17 }, (_, i) => ({ pressed: on.includes(i), value: on.includes(i) ? 1 : 0 })) });
{ const r = run('if (gamepad1.aWasPressed()) n++;\nif (gamepad1.a && !prev.a) m++;\nprev.copy(gamepad1);\ntelemetry.addData("v", n + "," + m + "," + gamepad1.cross);', { fields: 'int n = 0; int m = 0; Gamepad prev = new Gamepad();', n: 8, pads: i => btn(...(i % 4 < 2 ? [0] : [])) });
  check('aWasPressed(), previous.copy(gamepad1) and cross', r.out === 'v: 2,2,false' && r.seen[0] === 'v: 1,1,true', r.err || r.seen.join(' ')); }
const M = 'DcMotorEx m;', get = 'if (m == null) { m = hardwareMap.get(DcMotorEx.class, "right_front_drive"); }\n';
{ const r = run(get + 'm.setVelocity(300);', { fields: M }); check('drive setVelocity() turns the wheel', r.mt.wheels[1].command > 0, r.err || r.mt.wheels[1].command); }
{ const r = run(get + 'm.setVelocity(1500);', { fields: M, n: 300, step: mt => { const w = mt.wheels[1]; mt.d.qvel[1] += (w.command * 30 - 4 - mt.d.qvel[1]) * 0.05; mt.d.qpos[1] += mt.d.qvel[1] * 0.01; } });
  const v = r.mt.d.qvel[1] * 560 / (2 * Math.PI); check('drive setVelocity(1500) settles at 1500 ticks/s against a load', Math.abs(v - 1500) < 20, r.err || v); }
{ const r = run(get + 'telemetry.addData("v", m.getVelocity());', { fields: M, step: mt => { mt.d.qvel[1] = 10; } }); check('drive getVelocity() at 10 rad/s (891 ticks/s) reads as the hub sends it: a whole step of 20, 880 or 900', [880, 900].includes(+r.out.slice(3)), r.err || r.out); }
{ const r = run(get + 'm.setPower(.7); m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);', { fields: M }); check('STOP_AND_RESET_ENCODER stops the motor', r.mt.wheels[1].command === 0, r.err || r.mt.wheels[1].command); }
{ const r = run(get + 'if (k++ == 3) m.setDirection(DcMotorSimple.Direction.REVERSE);\ntelemetry.addData("v", m.getCurrentPosition());', { fields: M + ' int k = 0;', n: 6, step: (mt, i) => { if (i === 2) mt.d.qpos[1] = 1; } }); check('reversing a motor reverses its count (89 to -89)', r.seen[2] === 'v: 89' && r.out === 'v: -89', r.err || r.seen.join(' ')); }
{ const j = new JavaRunner(stub()), src = 'package x;\npublic class T extends OpMode {\npublic void init() { c = hardwareMap.get(NormalizedColorSensor.class, "color_sensor_1"); telemetry.addData("v", c.getGain()); c.setGain(5); }\npublic void loop() {}\nNormalizedColorSensor c;\n}'; const got = [];
  for (let i = 0; i < 2; i++) { j.load(src); j.start(); j.tick(0, new Set(), null, null); got.push(j.shown.join() + ' ' + j.devices.get('color_sensor_1')?.slot); j.stop(); } check('colour sensor: same slot and gain 1 on every run', got.join() === 'v: 1.0 feeder,v: 1.0 feeder', j.error || got.join()); }
const LANG=[
['uninit field','int c; double d; boolean b;','c++; d+=1.5; telemetry.addLine(""+c+" "+d+" "+b);','1 1.5 false'],
['this setter','double x=1; void setX(double x){ this.x = x; }','setX(5); telemetry.addLine(""+x);','5.0'],
['pid class','static class PID { double kp; double sum=0; PID(double kp){ this.kp=kp; } double calc(double e){ sum+=e; return kp*e+sum; } }\n PID pid = new PID(2);','telemetry.addLine(""+(pid.calc(3)+pid.calc(1)+pid.kp));','17.0'],
['two instances','class C { int n; void inc(){ n++; } int get(){ return n; } }\n C a = new C(), b = new C();','a.inc(); a.inc(); b.inc(); telemetry.addLine(a.get()+" "+b.n);','2 1'],
['enum values','enum M { A, B, C }','telemetry.addLine(""+M.values().length+M.values()[1]+M.B.ordinal()+M.valueOf("C").name());','3B1C'],
['enum body','enum E { A(3), B(4); int n; E(int n){ this.n = n; } int v(){ return n*2; } }\n E e = E.B;','String s=""; switch(e){ case A: s="a"; break; case B: s="b"; break; } telemetry.addLine(s+e.v()+e.n+E.A);','b84A'],
['lambda','interface F { double f(double x); }\n F g = x -> x*2;','telemetry.addLine(""+g.f(4));','8.0'],
['short','','short x=32767; x+=1; telemetry.addLine(""+x);','-32768'],
['int+=dbl','','int x=1; x+=3e10; telemetry.addLine(""+x);','2147483647'],
['ushift','','int x=-1; x>>>=28; int y=-1>>>0; telemetry.addLine(x+" "+y);','15 -1'],
['div0','','int x=5; x/=2.5; telemetry.addLine(""+x);','2'],
['set','','List<Integer> a=new ArrayList<>(); a.add(4); int o=a.set(0,9); telemetry.addLine(o+" "+a.get(0));','4 9'],
['keyset','','Map<String,Integer> m=new HashMap<>(); m.put("a",1); m.put("b",2); m.keySet().remove("a"); m.values().removeIf(v -> v==2); telemetry.addLine(""+m.size());','0'],
['sb','','StringBuilder s=new StringBuilder(4); s.append("x").append(1.5).reverse(); telemetry.addLine(s.toString());','5.1x'],
['floormod','','String s="no"; try { int z=0; Math.floorMod(5,z); } catch (ArithmeticException e) { s="yes"; } telemetry.addLine(s+Math.floorDiv(-7,2));','yes-4'],
['oob','','String s="no"; try { List<String> l=new ArrayList<>(); l.get(0); } catch (IndexOutOfBoundsException e) { s="yes"; } telemetry.addLine(s);','yes'],
['double print','','double d=5; float f=2; telemetry.addLine(""+d+" "+f); telemetry.addData("k", d);','5.0 2.0|k : 5.0'],
['iterator','','List<Integer> l=new ArrayList<>(Arrays.asList(3,1,2)); Collections.sort(l); Iterator<Integer> it=l.iterator(); int t=0; while(it.hasNext()) t=t*10+it.next(); telemetry.addLine(""+t);','123'],
['array default','','int[] a=new int[3]; a[1]+=2; double[][] g=new double[2][2]; g[1][1]=3; telemetry.addLine(a[0]+" "+a[1]+" "+g[1][1]+" "+g[0][0]);','0 2 3.0 0.0'],
['static nested consts','static class K { static final double V = 2.5; static final int N = 3; }','telemetry.addLine(""+(K.V*K.N));','7.5'],
['do while','','int i=0; do { i++; } while(i<5); telemetry.addLine(""+i);','5'],
['ternary/char','','char c=(char)(65+1); telemetry.addLine(""+c+(true?1:2));','B1'],
['string methods','','String s="a,b,c"; String[] p=s.split(","); telemetry.addLine(p.length+p[2]+s.substring(2,3)+s.indexOf("c")+"X".equals("X")+s.replace(",","-")+String.join("|",p));','3cb4truea-b-ca|b|c'],
['long','','long t=System.currentTimeMillis(); long d=System.nanoTime(); telemetry.addLine(""+(t>=0)+(d>=0));','truetrue'],
['multi catch','','String s=""; try { throw new IllegalStateException("m"); } catch (IllegalArgumentException | IllegalStateException e) { s=e.getMessage(); } finally { s+="f"; } telemetry.addLine(s);','mf'],
['catch types','','String s=""; try { throw new IllegalStateException("m"); } catch (IllegalArgumentException e) { s="wrong"; } catch (RuntimeException e) { s="right"; } telemetry.addLine(s);','right'],
];

for (const [name, fields, body, want] of LANG) { const r = run(body, { fields }), got = r.seen?.[0] || ''; check('Java: ' + name, got.replace(' : ', ': ') === want.replace(' : ', ': ') && !r.j.unknown.size, r.err || got); }
{ const r = run('', { fields: 'class P { void go(){ sleep(5); } }\nP p = new P();' }); check('a class that sleeps is refused, not guessed', /calls sleep\(\)/.test(r.err), r.err); }
const hwMotor = () => { const r = run('if (m == null) m = hardwareMap.get(DcMotorEx.class, "launcher");', { fields: 'DcMotorEx m;' }); return r.j.devices.get('launcher'); };
const turn = (name, cls, body, o = {}) => run(`if (m == null) { m = hardwareMap.get(${cls}.class, "${name}"); ${o.once || ''} }\n${body}`, { fields: cls + ' m;', n: 3 }).mt;
{ const R = 'm.setDirection(DcMotorSimple.Direction.REVERSE);';
  check('launcher: REVERSE + positive power shoots, FORWARD turns it backwards', turn('launcher', 'DcMotorEx', 'm.setPower(0.5);', { once: R }).shooterOpen === 0.5 && turn('launcher', 'DcMotorEx', 'm.setPower(0.5);').shooterOpen === -0.5, '');
  check('launcher setVelocity(): 1400 ticks/s = 3000 rpm', turn('launcher', 'DcMotorEx', 'm.setVelocity(1400);', { once: R }).rpm === 3000, '');
  check('intake setDirection(REVERSE) and setVelocity()', turn('intake', 'DcMotorEx', 'm.setPower(1);', { once: R }).intakePower === -1, '');
  check('feed servos: the right one is mounted mirrored', turn('right_intake_servo', 'CRServo', 'm.setPower(1);', { once: R }).feederPower === 1 && turn('left_intake_servo', 'CRServo', 'm.setPower(1);').feederPower === 1 && turn('left_intake_servo', 'CRServo', 'm.setPower(-1);').feederPower === -1, ''); }
ex('a*a', 628345345, { fields: 'int a = 500000001;' }); ex('b', 628345345, { fields: 'int a = 500000001; int b = a*a;' }); ex('a*2+a*a%7', 1000000007, { fields: 'int a = 500000001;' }); ex('2.5*a', 5.0.toFixed(1), { fields: 'int a = 2;' });
{ const r = run('t.reset(); telemetry.addLine(t.getResolution() + " " + s + " " + (u.time() < 5));', { fields: 'ElapsedTime t = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS), u = new ElapsedTime(); String s = "" + ElapsedTime.Resolution.SECONDS;' }); check('ElapsedTime(Resolution.MILLISECONDS)', r.out === 'MILLISECONDS SECONDS true', r.err || r.out); }
for (const [n, f, b, want] of [['array index past the end stops the program', 'double[] a = new double[3]; int i = 3;', 'a[i] = 1;', /ArrayIndexOutOfBoundsException: Index 3 out of bounds for length 3/], ['negative index', 'int[] a = {1,2};', 'telemetry.addLine("" + a[a.length - 3]);', /Index -1 out of bounds for length 2/], ['2D index', 'int[][] g = new int[2][3];', 'g[1][2] = 5; g[1][3]++;', /Index 3 out of bounds for length 3/]]) { const r = run(b, { fields: f }); check(n, want.test(r.err || ''), r.err || r.out); }
{ const r = run('g[k % 2][k++ % 3] += 2; a[g[0][0] > 0 ? 0 : 1]++; telemetry.addLine(g[0][0] + "," + g[1][1] + "," + a[0] + "," + names[names.length - 1]);', { fields: 'int k = 0; int[][] g = new int[2][3]; int[] a = {0, 0}; String[] names = {"x", "y"};' }); check('indexing still works: 2D, compound, ++ inside', r.seen[0] === '2,0,1,y' && !r.err, r.err || r.seen[0]); }
{ check('a motor holds no way into the simulator', !('mt' in (hwMotor() || {})), ''); }
{ const m = 'DcMotorEx m;', g = 'if (m == null) m = hardwareMap.get(DcMotorEx.class, "launcher"); ';
  let r = run(g + 'm.setCurrentAlert(2, CurrentUnit.AMPS); telemetry.addLine(m.getCurrentAlert(CurrentUnit.AMPS) + " " + m.getCurrentAlert(CurrentUnit.MILLIAMPS));', { fields: m }); check('setCurrentAlert is kept, in amps or milliamps', /^2(\.0)? 2000(\.0)?$/.test(r.out), r.err || r.out);
  r = run(g + 'm.setPower(0.6); m.setMotorDisable(); telemetry.addLine("" + m.isMotorEnabled());', { fields: m }); check('setMotorDisable() cuts the power', r.mt.shooterOpen === 'coast' && r.out === 'false', r.err || String(r.mt.shooterOpen)); }
{ let enter = new Set(['Enter']); const src = 'package x; @TeleOp public class T extends OpMode { int n = 0; public void init() {} public void loop() { if (gamepad1.startWasPressed()) n++; telemetry.addLine("" + n); } }';
  const mt = stub(), j = new JavaRunner(mt); j.load(src); j.start(); let t = 0; const step = keys => { mt.d.time += 0.01; j.tick(t += 10, keys, null, null); }; step(new Set()); j.pressStart(); step(enter); step(enter); const a = j.shown[0]; step(new Set()); step(enter); step(enter); check('the Enter that means START is not a press of gamepad1.start', a === '0' && j.shown[0] === '1', a + ' then ' + j.shown[0]);
  j.stop(); const bad = j.load('package x;\nimport org.firstinspires.ftc.teamcode.Gone;\n@TeleOp public class U extends OpMode { public void loop() {} }'); check('a program that does not load leaves no old name behind', !bad && j.tr === null, ''); }
// ---- helper .java files of the same package run with the OpMode
const T = 'org.firstinspires.ftc.teamcode', opm = (imp, fields, body) => `package ${T};\n${imp}\n@TeleOp(name="t") public class Main extends OpMode {\n${fields}\npublic void init() {}\npublic void loop() {\n${body}\n}\n}`;
function withFiles(files, imp, fields, body, n = 3) {
  const mt = stub(), j = new JavaRunner(mt); j.setExtraFiles(Object.entries(files).map(([k, src]) => ({ name: k + '.java', src })));
  if (!j.load(opm(imp, fields, body)) || !j.start()) return { err: j.error, j }; j.pressStart(); const seen = [];
  for (let i = 0; i < n && j.running; i++) { mt.d.time += 0.01; j.tick(mt.d.time * 1000, new Set()); if (j.shown.length) seen.push(j.shown.join('|')); } return { seen, out: seen[0] || '', err: j.error, unknown: [...j.unknown], j, mt };
}
const P = `package ${T};\n`, hf = (name, files, imp, fields, body, want) => { const r = withFiles(files, imp, fields, body); check('helper files: ' + name, want instanceof RegExp ? want.test(r.err || '') : r.out === want && !r.err && !r.unknown.length, `${r.err || r.out} ${r.unknown || ''}`); return r; };
hf('constants in any file order, int arithmetic', { C: P + 'public class C { static final int N = D.VALUE + 1; static final int H = 7 / 2; static final int Q = (int) 3.7; static final double X = D.VALUE / 3; }', D: P + 'public class D { static final int VALUE = 4; }' }, '', '', 'telemetry.addLine(C.N + "," + C.H + "," + C.Q + "," + C.X + "," + C.N / 2);', '5,3,3,1.0,2');
hf('int constant halves like an int in a double sum', { C: P + 'public class C { public static final int TICKS = 537; public static int half() { return TICKS / 2; } }' }, '', 'double d;', 'd = C.TICKS / 2; telemetry.addLine(d + "," + C.half());', '268.0,268');
hf('an enum in its own file', { State: P + 'public enum State { OFF, ON }' }, '', 'State s = State.ON;', 'switch (s) { case ON: telemetry.addLine("on " + s + s.ordinal() + State.values().length); break; case OFF: telemetry.addLine("off"); }', 'on ON12');
hf('an enum with values in its own file', { Speed: P + 'public enum Speed { SLOW(0.3), FAST(1.0); public final double p; Speed(double p) { this.p = p; } }' }, '', 'Speed s = Speed.FAST;', 'switch (s) { case FAST: telemetry.addLine(s.p + s.name()); break; default: telemetry.addLine("no"); }', '1.0FAST');
hf('static import of one lower-case field, and of everything', { Config: P + 'public class Config { public static double maxSpeed = 0.8; public static final int A = 2; static int twice(int x) { return x * A; } }' }, `import static ${T}.Config.maxSpeed;\nimport static ${T}.Config.*;`, '', 'telemetry.addLine(maxSpeed + "," + A + "," + twice(4));', '0.8,2,8');
hf('a static field the program changes', { Config: P + 'public class Config { public static double gain = 1; static double get() { return gain * 2; } }' }, '', '', 'Config.gain += 1; telemetry.addLine("" + Config.get());', '4.0');
hf('a helper class made with new: constructor, fields, methods', { Pid: P + '/** a class that holds gains */\npublic class Pid {\n  private final double kP; private double last = 0; public static final double LIMIT = 1;\n  public Pid(double kP) { this.kP = kP; }\n  public double step(double e) { double out = kP * e + last; last = e; return Math.min(LIMIT * 100, out); }\n}' }, `import ${T}.Pid;`, 'Pid pid = new Pid(2);', 'telemetry.addLine(pid.step(3) + "," + pid.step(1));', '6.0,5.0');
{ const r = hf('a helper that owns the motors', { Drive: P + 'import com.qualcomm.robotcore.hardware.*;\npublic class Drive { private DcMotorEx fly; public Drive(HardwareMap hw) { fly = hw.get(DcMotorEx.class, "launcher"); fly.setDirection(DcMotorSimple.Direction.REVERSE); } public void spin(double p) { fly.setPower(p); } }' }, '', 'Drive d;', 'if (d == null) d = new Drive(hardwareMap); d.spin(0.4); telemetry.addLine("ok");', 'ok'); check('helper files: its motor turns', r.mt && r.mt.shooterOpen === 0.4, String(r.mt && r.mt.shooterOpen)); }
hf('nested enum and class inside a helper', { Cfg: P + 'public class Cfg { static final int K = 3; public enum Mode { A, B } public static class Pt { double x; Pt(double x) { this.x = x * K; } } }' }, '', 'Cfg.Mode m = Cfg.Mode.B; Cfg.Pt p = new Cfg.Pt(2);', 'switch (m) { case B: telemetry.addLine("B" + p.x); break; default: telemetry.addLine("?"); }', 'B6.0');
hf('constants in an interface', { Ports: P + 'public interface Ports { String FLY = "launcher"; int N = 5 / 2; }' }, '', '', 'telemetry.addLine(Ports.FLY + Ports.N);', 'launcher2');
hf('arrays and maths in constants', { C: P + 'public final class C { private C() {} public static final double[] D = {1.5, 2.5}; public static final double R = Math.toRadians(180) / Math.PI, S = D[1] * 2; }' }, '', '', 'telemetry.addLine(C.D.length + "," + C.D[0] + "," + C.R + "," + C.S);', '2,1.5,1.0,5.0');
hf('a file nobody uses cannot stop the program', { Other: P + 'public class Other extends Something { void x() { sleep(5); } }' }, '', '', 'telemetry.addLine("fine");', 'fine');
hf('a constant that is not there', { C: P + 'public class C { static final int A = 1; }' }, '', '', 'telemetry.addLine("" + C.speed);', /C\.speed, but C\.java has no static speed/);
hf('a class that is not loaded', {}, '', 'Drivetrain d = new Drivetrain();', 'telemetry.addLine("x");', /uses Drivetrain, but Drivetrain\.java is not loaded/);
hf('a static import that is not loaded names the class', {}, `import static ${T}.Config.maxSpeed;`, '', 'telemetry.addLine("x");', /uses Config, but Config\.java/);
hf('a constant missing inside a helper', { C: P + 'public class C { static final int A = LOST_ONE + 1; }' }, '', '', 'telemetry.addLine("" + C.A);', /C\.java line 2: LOST_ONE is not defined/);
hf('a helper that sleeps is refused', { D: P + 'public class D { void go() { sleep(5); } }' }, '', 'D d = new D();', 'd.go();', /class D calls sleep\(\)/);
{ const get = 'if (m == null) { m = hardwareMap.get(DcMotorEx.class, "launcher"); m.setTargetPosition(0); m.setMode(DcMotor.RunMode.RUN_TO_POSITION); } m.setPower(0.5);'; const r = run(get, { fields: 'DcMotorEx m;' }); check('launcher RUN_TO_POSITION at its target stands still', Math.abs(r.mt.shooterOpen) < 1e-9, String(r.mt.shooterOpen)); }
{ const r = run('if (m == null) { m = hardwareMap.get(DcMotorEx.class, "ramp"); m.setDirection(DcMotorSimple.Direction.REVERSE); } m.setPower(0.5);', { fields: 'DcMotorEx m;' }); check('the ramp does not start feed servos the program never uses', r.mt.transferPower === 0.5 && r.mt.feederPower === 0, r.mt.feederPower + ''); }
finish('javalang');
