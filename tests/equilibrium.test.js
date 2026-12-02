import test from 'node:test';
import assert from 'node:assert/strict';
import {cinematicaPort as p} from '../index.js';
const z=[0,0,0],body=(id,pos)=>({id,positionM:pos,massKg:1,fixed:false,velocityMps:z,angularMomentum:z,orientation:[1,0,0,0],shape:{kind:'sphere',radiusM:.125},friction:0,restitution:0});
function fixture(workUJ=10000000){
 let s=p.create({gravityMps2:z,bodies:[body('a',z),body('b',[.25,0,0])],actuators:[{body:'a',maxForceN:100,maxTorqueNm:10,workUJ}]});
 s=p.attachJoint(s,{ownerBody:'a',id:'j',a:'a',b:'b',kind:'hinge',contactIndex:0,axisWorld:[1,0,0],min:-.2,max:.2,limitTolerance:.005,maxAxisErrorRad:.1,maxGapM:.02,maxForceN:100,maxTorqueNm:10,maxMotorEffort:0});
 s.bodies[1].positionM[0]+=.002;s.bodies[1].orientation=[Math.cos(.01),0,0,Math.sin(.01)];return s;
}
const opts={durationS:.004,actuationSteps:2,iterations:32,skinM:.001,equilibrium:{gain:.1,maxLinearMps:.1,maxAngularRadps:1}};
test('EQU-01–04: bounded reciprocal error targets reduce admitted hinge drift and charge positive row work',()=>{
 let s=fixture(),before=p.observe(s).joints[0],paid=0;
 for(let i=0;i<20;i++){const o=p.step(s,opts);paid+=o.report.workUJ;assert.ok(Math.abs(o.report.closureJ)<1e-8);assert.ok(o.report.constraints.every(x=>x.joints.every(j=>j.peakForceN<=100+1e-8&&j.peakTorqueNm<=10+1e-8)));s=o.state;}
 const after=p.observe(s).joints[0];assert.ok(after.axisErrorRad<before.axisErrorRad*.5);assert.ok(after.anchorGapM<before.anchorGapM*.5);assert.ok(paid>0);assert.equal(s.actuators[0].spentUJ,paid);for(let i=0;i<3;i++)assert.ok(Math.abs(s.bodies.reduce((n,b)=>n+b.massKg*b.velocityMps[i],0))<1e-10);
});
test('EQU-04: insufficient correction funding refuses without changing original snapshot',()=>{const s=fixture(0),snap=JSON.stringify(s);assert.throws(()=>p.step(s,opts),/equilibrium work budget/);assert.equal(JSON.stringify(s),snap);});
test('EQU-01: joint refusal names the actual constraint and preserves the cap',()=>{const s=fixture();s.bodies[1].orientation=[Math.cos(.1),0,0,Math.sin(.1)];assert.throws(()=>p.step(s,opts),/joint axis drift: j axis=.* cap=0.1/);});
