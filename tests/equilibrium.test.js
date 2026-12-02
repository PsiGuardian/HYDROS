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
test('EQU-01: joint refusal names the actual constraint and preserves the cap',()=>{const s=fixture();s.bodies[1].orientation=[Math.cos(.06),0,0,Math.sin(.06)];assert.throws(()=>p.step(s,opts),/joint axis drift: j axis=.* cap=0.1/);});

test('EQU-05: closed four-ball-joint loop converges from an admitted geometric perturbation',()=>{
 let s=p.create({gravityMps2:z,bodies:[body('a',z),body('b',[.25,0,0]),body('c',[.25,.25,0]),body('d',[0,.25,0])],actuators:[{body:'a',maxForceN:100,maxTorqueNm:10,workUJ:1e7}]});
 for(const [a,b] of [['a','b'],['b','c'],['c','d'],['d','a']])s=p.attachJoint(s,{ownerBody:'a',id:a+b,a,b,kind:'ball',contactIndex:0,maxForceN:100,maxTorqueNm:10,maxGapM:.02});
 s.bodies[2].positionM[0]+=.001;s.bodies[2].positionM[1]+=.001;
 const gap=x=>Math.max(...p.observe(x).joints.map(j=>j.anchorGapM)),initial=gap(s);let paid=0;
 for(let i=0;i<30;i++){const o=p.step(s,opts);paid+=o.report.workUJ;assert.ok(Math.abs(o.report.closureJ)<1e-8);s=o.state;}
 assert.ok(gap(s)<initial*.5);assert.equal(s.actuators[0].spentUJ,paid);for(let i=0;i<3;i++)assert.ok(Math.abs(s.bodies.reduce((n,b)=>n+b.massKg*b.velocityMps[i],0))<1e-9);
});

test('EQU-08: conservative sweep leaves an admissible remainder rather than a sub-minimum tail',()=>{
 const s=p.create({gravityMps2:z,bodies:[{...body('a',z),fixed:true},{...body('b',[.25,0,0]),velocityMps:[1,0,0]}],actuators:[]});
 const durationS=.000250005,o=p.step(s,{durationS,skinM:.001,iterations:32,profile:true});
 assert.equal(o.state.timeS,durationS);assert.ok(Math.abs(o.state.bodies[1].positionM[0]-(.25+durationS))<1e-12);
 assert.ok(o.report.execution.some(e=>e.sweptTailRepartitions>0));assert.ok(Math.abs(o.report.closureJ)<1e-8);
});
test('EQU-05: physical relaxation time remains fixed under subdivision refinement',()=>{
 const original=fixture(),config={relaxationS:.02,maxLinearMps:.25,maxAngularRadps:2},run=dt=>{let s=structuredClone(original);for(let i=0;i<Math.round(.08/dt);i++)s=p.step(s,{...opts,durationS:dt,actuationSteps:2,equilibrium:config}).state;return p.observe(s).joints[0];};
 const coarse=run(.004),fine=run(.002),initial=p.observe(original).joints[0];for(const f of [coarse,fine]){assert.ok(f.axisErrorRad<initial.axisErrorRad*.5);assert.ok(f.anchorGapM<initial.anchorGapM*.5);}
 assert.ok(Math.abs(coarse.axisErrorRad-fine.axisErrorRad)<.005);
 assert.throws(()=>p.step(original,{...opts,equilibrium:{...config,gain:.1}}),/equilibrium options/);
});
