import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import { checkProfile, storedObject } from '../src/profile.js';
import { MatchFlow } from '../src/match.js';
import { LimelightSim } from '../src/limelight.js';

function station() {
  const mt = { d:{time:0}, reset(){}, setPractice(){}, officialScore:()=>({total:23,rows:[]}), tips:1, endClock:Match.prototype.endClock, judgeAuto(){ this.autoEnd={leave:true,tips:1}; } };
  const java = { setExtraFiles(){}, load(){ this.stop(); return true; },
    start(){ this.running=true; this.started=false; return true; },
    pressStart(){ this.started=true; this.onStart?.(); }, stop(){ this.running=false; } };
  const codeUI = { root:{querySelector:()=>({value:''})}, extraFiles:()=>[] };
  class Station extends MatchFlow { build(){} render(){} refresh(){} }
  const m = new Station({mt,java,codeUI});
  m.put('@Autonomous class Auto {}'); m.put('@TeleOp class Drive {}');
  m.startMatch();
  return m;
}

test('START requires INIT when an AUTO is loaded',()=>{
  const m=station(); m.start(); assert.equal(m.phase,'pre');
});
test('a second INIT cannot stop a running AUTO',()=>{
  const m=station(); m.init('auto'); m.start();
  assert.equal(m.init('teleop'),false); assert.equal(m.java.running,true);
  assert.equal(m.init('auto'),false); assert.equal(m.java.running,true);
});
test('empty AUTO and early return keep driver controls disabled',()=>{
  for(const empty of [true,false]){
    const m=station(); if(empty) m.slots.auto=null; else m.init('auto');
    m.start(); m.java.stop(); m.tick();
    assert.equal(m.phase,'auto'); assert.equal(m.mt.disabled,true);
  }
});
test('transition blocks START, preserves AUTO score and releases at 8 s',()=>{
  const m=station(); m.init('auto'); m.start(); m.mt.d.time=30; m.mt.over=true; m.tick();
  assert.equal(m.mt.autoCarry.total,23); m.init('teleop'); m.start();
  assert.equal(m.java.started,false);
  m.mt.d.time=37.99; m.tick(); assert.equal(m.phase,'transition');
  m.mt.d.time=38; m.tick(); assert.equal(m.phase,'teleop'); m.start(); assert.equal(m.java.started,true);
  m.mt.over=true; m.tick(); assert.equal(m.phase,'end'); assert.equal(m.java.running,false);
});
test('field reset stops the active program',()=>{
  const m=station(); m.init('auto'); m.start(); m.externalReset(); assert.equal(m.java.running,false);
});
function camera(){
  const ll=Object.assign(Object.create(LimelightSim.prototype),{pending:new Map(),downscale:{},mt:{turretDeg:()=>0},
    camPose:()=>({yawDeg:0,F:[1,0,0]}),worker:{postMessage(){}},render:()=>new Uint8Array(4)});
  ll.resetQueue(); return ll;
}
test('a previous match cannot supply a detection or preview after reset',()=>{
  const ll=camera(); ll.capture(0,'apriltag',{}); const id=ll.queue[0].id;
  ll.resetQueue(); ll.capture(0,'apriltag',{}); ll.onWorker({type:'frame',id,preview:new ArrayBuffer(3),error:'old'});
  assert.equal(ll.queue[0].pending,true); assert.ok(!ll.preview);
});
test('failed pixel readback cannot stall physics',()=>{
  const ll=camera(); ll.render=()=>{throw Error('readback')};
  ll.capture(0,'apriltag',{ready:0}); assert.equal(ll.pending.size,0); assert.equal(ll.queue[0].pending,false);
});

import { JavaRunner } from '../src/javarun.js';
import { CodeScreen } from '../src/codescreen.js';
import { Match } from '../src/sim.js';
import { DriveLog } from '../src/review.js';

test('editor cannot replace the active AUTO with TeleOp',()=>{
  const m=station(); m.init('auto'); m.start();
  const input={value:'@TeleOp class Other {}'};
  CodeScreen.prototype.run.call({station:m,java:m.java,mt:m.mt,root:{querySelector:()=>input},status(){}});
  assert.equal(m.java.running,true); assert.equal(m.active,'auto'); assert.equal(m.phase,'auto');
});
test('Java INIT runs callbacks and commands the parts like the real hub, except while a match has the robot disabled',()=>{
  let writes=0, loops=0;
  const mt={d:{time:0},setDrive(){},setShooterRpm(){}};
  const j=Object.assign(Object.create(JavaRunner.prototype),{mt,running:true, tr:{isLinear:false},
    fillPad(){}, tickIterative(){loops++},apply(){writes++}});
  mt.disabled=true; j.tick(0); assert.equal(loops,1); assert.equal(writes,0);
  mt.disabled=false; j.tick(10); assert.equal(writes,1);
  j.started=true; j.tick(20); assert.equal(writes,2);
});
test('standalone AUTO shows 30 seconds in INIT and STOP freezes the AUTO clock and score',()=>{
  const m=station(); m.externalReset(); m.init('auto');
  assert.equal(Match.prototype.clock.call(m.mt),30); m.start(); m.mt.d.time+=5; m.stop();
  assert.equal(m.mt.autoLimit,30); assert.equal(m.mt.over,true); m.mt.d.time+=3; assert.equal(Match.prototype.clock.call(m.mt),25);
});
test('late readback never posts pixels to the next match',async()=>{
  const ll=camera(); let finish, sent=0;
  ll.worker.postMessage=()=>sent++;
  ll.render=()=>new Promise(resolve=>finish=resolve);
  ll.capture(0,'apriltag',{}); ll.resetQueue(); finish(new Uint8Array(4));
  await new Promise(resolve=>setImmediate(resolve)); assert.equal(sent,0);
});
test('asynchronous worker send failure releases the frame',async()=>{
  const ll=camera(); ll.render=async()=>new Uint8Array(4);
  ll.worker.postMessage=()=>{throw Error('unavailable')};
  ll.capture(0,'apriltag',{ready:0}); await new Promise(resolve=>setImmediate(resolve));
  assert.equal(ll.pending.size,0); assert.equal(ll.queue[0].pending,false);
});

test('the finished match totals AUTO once and counts only new tips',()=>{
  const mt={autoCarry:{total:23,tips:1},tips:2,bluePoints:()=>[0,2,0],over:true};
  const score=Match.prototype.officialScore.call(mt);
  assert.equal(score.total,47); assert.equal(score.final,true);
});
test('a rejected readback releases the waiting queue',async()=>{
  const ll=camera(); ll.R={}; ll.render=async()=>{throw Error('GPU')};
  ll.capture(0,'apriltag',{ready:0}); assert.equal(ll.mustWait(0),true);
  await new Promise(resolve=>setImmediate(resolve)); assert.equal(ll.mustWait(0),false);
});

test('lost GPU callback cannot freeze a match or become a later detection',()=>{
  const ll=camera(); ll.R={}; ll.render=()=>new Promise(()=>{});
  ll.capture(0,'apriltag',{ready:0}); const q=ll.queue[0];
  assert.equal(ll.mustWait(0),true); q.wallStart-=2100;
  assert.equal(ll.mustWait(0),false); assert.equal(ll.syncRead,true);
  assert.equal(q.valid,false); assert.equal(ll.pending.size,0);
  ll.onWorker({type:'frame',id:q.id,preview:new ArrayBuffer(3)});
  assert.ok(!ll.preview);
});

function practiceStation(){ const m=station(); m.mt.practice=true; m.mt.setPractice=function(on){this.practice=on;}; m.externalReset(); return m; }
test('TeleOp after an autonomous is practice again, with a running stopwatch',()=>{
  const m=practiceStation(); m.init('auto'); m.start(); m.mt.d.time=30; m.mt.over=true; m.java.stop(); m.active=null;
  assert.equal(m.init('teleop'),true); assert.equal(m.mt.practice,true); assert.equal(m.mt.autoLimit,0);
  m.start(); assert.equal(m.mt.t0,30);
});
test('a finished match does not block the next INIT',()=>{
  for(const kind of ['auto','teleop']){
    const m=station(); m.phase='end'; m.mt.over=true; m.mt.autoCarry={total:23,tips:1};
    assert.equal(m.init(kind),true); assert.equal(m.phase,'off');
    if(kind==='teleop'){ assert.equal(m.mt.over,false); assert.equal(m.mt.autoCarry,null); }
  }
});
test('STOP in TELEOP keeps the AUTO points in the score',()=>{
  const m=station(); m.phase='teleop'; m.mt.autoCarry={total:23,tips:1}; m.init('teleop'); m.start(); m.stop();
  assert.equal(m.phase,'teleop'); assert.equal(m.java.running,false); assert.equal(m.init('teleop'),true);
  m.stop(); m.stop(); assert.equal(m.mt.autoCarry.total,23); assert.equal(m.mt.over,true);
  m.mt.autoLimit=30; m.stop(); assert.equal(m.mt.autoLimit,30);
});
test('the driving review saves the official score, AUTO included',()=>{
  const mt={time:0,practice:false,shots:0,heldCount:()=>0,bluePoints:()=>[20,0,0],officialScore:()=>({total:mt.total}),total:0,pose:()=>[0,0,0]};
  const l=new DriveLog(mt); for(let i=0;i<200;i++){ mt.time+=0.1; if(i===50){ mt.total=23; mt.shots=4; } l.tick({forward:1,strafe:0,turn:0,shoot:false}); }
  assert.equal(l.summary().pts,23); assert.equal(l.summary().shots,4);
  l.begin(); for(let i=0;i<200;i++){ mt.time+=0.1; if(i===50){ mt.total=43; mt.shots=7; } l.tick({forward:1,strafe:0,turn:0,shoot:false}); }   // a second drive on the same field counts only its own
  assert.equal(l.summary().pts,20); assert.equal(l.summary().shots,3);
});
test('loading a newer copy of a helper file replaces the old one',()=>{
  const c=Object.create(CodeScreen.prototype), f=(n,v)=>({name:n+'.java',src:`package a.b;\npublic class ${n} { static final int V = ${v}; }`});
  const both=c.mergeFiles('',[f('Cfg',1),f('Other',5)]), next=c.mergeFiles(both,[f('Cfg',2)]);
  assert.deepEqual(c.extraFiles(next).map(x=>x.name).sort(),['Cfg.java','Other.java']);
  assert.match(next,/V = 2/); assert.doesNotMatch(next,/V = 1/);
  // comments that say "class holds", files with no package line, enum-only files and free text all survive
  const A={name:'A.java',src:'// This class holds numbers\npublic class A { static final int X = 1; }'}, B={name:'B.java',src:'/* This class holds more */\nclass B { static final int Y = 2; }'}, E={name:'Alliance.java',src:'public enum Alliance { RED, BLUE }'};
  let t=c.mergeFiles('some notes',[A]); t=c.mergeFiles(t,[B]); t=c.mergeFiles(t,[E]); t=c.mergeFiles(t,[{...A,src:A.src.replace('= 1','= 9')}]);
  assert.deepEqual(c.extraFiles(t).map(x=>x.name).sort(),['A.java','Alliance.java','B.java']); assert.match(t,/some notes/); assert.match(t,/X = 9/); assert.doesNotMatch(t,/X = 1/);
  assert.deepEqual(c.extraFiles('// licence\npackage a;\nclass P {}\npackage a;\nclass Q {}').map(x=>x.name),['P.java','Q.java']);
});
test('STOP in the transition only stops the program',()=>{
  const m=station(); m.phase='transition'; m.mt.autoCarry={total:23,tips:1}; m.init('teleop'); m.stop();
  assert.equal(m.phase,'transition'); assert.equal(m.mt.autoCarry.total,23); assert.equal(m.init('teleop'),true);
});
test('START names the program that was initialised, not a newer file in the slot',()=>{
  const m=station(); m.externalReset(); m.init('teleop'); m.put('@TeleOp(name="New") class New {}'); m.start(); assert.match(m.mt.message,/Drive/);
});
test('text without a class never replaces a loaded program',()=>{
  const m=station(); assert.equal(m.put('',''),null); assert.equal(m.put('// class'),null); assert.equal(m.slots.teleop.name,'Drive');
});
const PROFILE=new URL('../dist/robot_profile.json',import.meta.url), NO_PROFILE=!fs.existsSync(PROFILE)&&'the robot measurement file (dist/) is left out of this public folder';
test('broken saved data and impossible robot numbers are refused',{skip:NO_PROFILE},()=>{
  for(const [v,n] of [['null',0],['[1]',0],['5',0],['{bad',0],['{"a":1}',1]]){ globalThis.localStorage={getItem:()=>v}; assert.equal(Object.keys(storedObject('x')).length,n,v); }
  delete globalThis.localStorage;
  const p=JSON.parse(fs.readFileSync(PROFILE)); assert.deepEqual(checkProfile(p),[]);
  for(const k of ['control_tick_s','robot_mass_kg','battery_open_circuit_V']){ const q=structuredClone(p); q.params[k].value=0; assert.equal(checkProfile(q).length,1,k); }
});

test('STOP before START gives no score and no MATCH OVER',()=>{
  for(const match of [true,false]){
    const m=station(); if(!match) m.phase='off'; m.init('auto'); m.stop();
    assert.equal(m.phase,'off'); assert.ok(!m.mt.over); assert.ok(!m.mt.autoEnd); assert.match(m.mt.message,/stopped before START/);
  }
});
test('a helper file goes with the other files, not in a slot',()=>{
  const m=station(), got=[]; m.codeUI.addFile=(n,s)=>got.push(n); const drive=m.slots.teleop;
  for(const s of ['class Cfg { static double kP = 1; }','public class Robot { String s = "@TeleOp"; }','public abstract class Base extends LinearOpMode { }','enum Side { RED }']) if(/class/.test(s)) assert.equal(m.put(s,'X.java'),'extra');
  assert.equal(got.length,3); assert.equal(m.slots.teleop,drive);
  assert.equal(m.put('public class Bare extends LinearOpMode { }','Bare.java'),'extra'); m.slots={auto:null,teleop:null}; assert.equal(m.put('public class Bare extends LinearOpMode { }','Bare.java'),'teleop'); assert.equal(m.put('@TeleOp public class T extends Base { }','T.java'),'teleop'); assert.equal(m.put('@Autonomous public class T extends Base { }','T.java'),'auto');
});

test('files that use each other: base class, RedAuto extends BlueAuto, a static of the AUTO, a browser copy',()=>{
  const m=station(), cx={value:''}; m.codeUI=Object.assign(Object.create(CodeScreen.prototype),{root:{querySelector:()=>cx},status(){}}); m.slots={auto:null,teleop:null}; const names=k=>m.packageFiles(k).map(f=>f.name).sort();
  assert.equal(m.put('public class TeamBase extends LinearOpMode { }','TeamBase.java'),'teleop'); assert.equal(m.put('@TeleOp public class Tele extends TeamBase { double x = Blue.endX; }','Tele.java'),'teleop'); assert.deepEqual(names('teleop'),['TeamBase.java']);
  m.put('@Autonomous public class Blue extends LinearOpMode { static double endX; }','Blue.java'); assert.deepEqual(names('teleop'),['Blue.java','TeamBase.java']);
  m.put('@Autonomous public class Red extends Blue { }','Red.java'); assert.equal(m.slots.auto.name,'Red'); assert.deepEqual(names('auto'),['Blue.java','TeamBase.java']);
  m.put('class Cfg { static int P = 1; }','Cfg.java'); m.put('class Cfg { static int P = 3; }','Cfg (1).java'); const c=m.packageFiles('auto').filter(f=>f.name==='Cfg.java'); assert.equal(c.length,1); assert.match(c[0].src,/P = 3/);
  assert.equal(m.put('public enum Side { RED }','Side.java'),'extra');
});

test('STOP in the AUTO of a match stops the program, the match goes on; a second STOP ends it',()=>{
  const m=station(); m.phase='auto'; m.mt.autoLimit=30; m.mt.t0=0; m.java.running=true; m.java.started=true; m.stop();
  assert.equal(m.phase,'auto'); assert.equal(m.java.running,false); assert.ok(!m.mt.over); m.stop(); assert.equal(m.phase,'off');
});
