import test from 'node:test';
import assert from 'node:assert/strict';
import {autonomiaPort as a,stabilitasPort as st,cinematicaPort as cin} from '../index.js';
import {createArticulatioFixture} from '../examples/articulatio-fixture.js';
const equilibrium={gain:.1,maxLinearMps:.25,maxAngularRadps:2};
const cfg={aequilibrium:{stanceYawScale:.25}};
test('AUT: no compute credits means exact reactive step',()=>{
 const s=createArticulatioFixture(cfg),o=a.step(s,{creditCap:0,initialCredits:0,equilibrium});
 assert.equal(o.decision.strategy,'reactive');assert.equal(o.decision.creditSpent,0);
 assert.deepEqual(o.state,st.step(s,{compiled:true,equilibrium}).state);
 assert.equal(o.memory.credits,0);
});
test('AUT: predictive budget, exact replay and clock-bound memory',()=>{
 const s=createArticulatioFixture(cfg),snap=JSON.stringify(s),opts={creditCap:14,initialCredits:14,riskThreshold:0,noveltyFloor:0,highRisk:0,maxHorizon:8,equilibrium};
 const o=a.step(s,opts);assert.deepEqual(o,a.step(JSON.parse(snap),opts));assert.equal(JSON.stringify(s),snap);
 assert.equal(o.decision.strategy,'predictive');assert.equal(o.decision.horizon,2);
 assert.ok(o.memory.shadowSolves<=14);assert.equal(o.memory.credits,14-o.decision.creditSpent);
 assert.equal(o.receipt.workUJ,o.state.event.mechanics.actuators[0].spentUJ);
 assert.throws(()=>a.step(s,opts,o.memory),/memory clock/);
 const n=a.step(o.state,opts,o.memory);assert.ok(n.memory.shadowSolves<=14);assert.equal(n.memory.nextTick,2);
});
test('AUT: actual inter-organism collision in a single native world, reciprocal momentum',()=>{
 const body=(id,x,v)=>({id,positionM:[x,0,0],shape:{kind:'sphere',radiusM:.125},massKg:1,fixed:false,velocityMps:[v,0,0],angularMomentum:[0,0,0],orientation:[1,0,0,0],friction:0,restitution:0});
 const w=cin.create({gravityMps2:[0,0,0],bodies:[body('a',-.125,1),body('b',.125,-1)],actuators:[]});
 const groups=[{id:'one',bodyIds:['a'],contractions:[]},{id:'two',bodyIds:['b'],contractions:[]}],snap=JSON.stringify(w);
 const o=a.stepShared(w,groups,{durationS:.004,actuationSteps:2,iterations:48,skinM:.001});
 assert.equal(JSON.stringify(w),snap);assert.equal(o.report.model,'shared-native-world');
 assert.ok(Math.abs(o.state.bodies[0].velocityMps[0])<.9);
 assert.ok(Math.hypot(...o.report.momentumResidualKgMps)<1e-8);
 assert.equal(o.report.workUJ,0);
 assert.throws(()=>a.stepShared(w,[groups[0]],{durationS:.004}),/complete mobile partition/);
});
test('AUT: two articulated mechanisms, disjoint owner ledgers on a shared floor',()=>{
 const s=createArticulatioFixture(cfg),m=s.event.mechanics,bodies=[m.bodies.find(b=>b.fixed)],actuators=[];
 const groups=[];
 for(const [id,z] of [['a',-.8],['b',.8]]){
  const prefix=x=>id+'/'+x,bs=m.bodies.filter(b=>!b.fixed).map(b=>({...b,id:prefix(b.id),positionM:[b.positionM[0],b.positionM[1],b.positionM[2]+z]}));
  bodies.push(...bs);actuators.push({body:prefix('pelvis'),maxForceN:400,maxTorqueNm:100,workUJ:5e10});
  groups.push({id,bodyIds:bs.map(b=>b.id),contractions:st.commands(s).map(f=>({...f.command,jointId:prefix(f.command.jointId)}))});
 }
 let w=cin.create({gravityMps2:m.gravityMps2,bodies,actuators});
 for(const g of groups)for(const j of m.joints){const pref=x=>g.id+'/'+x;w=cin.attachJoint(w,{...j,id:pref(j.id),a:pref(j.a),b:pref(j.b),ownerBody:pref(j.ownerBody),axisWorld:j.axisALocal,contactIndex:'centroid'});}
 const o=a.stepShared(w,groups,{durationS:.004,actuationSteps:2,iterations:48,skinM:.001,equilibrium});
 assert.equal(o.state.joints.length,16);assert.equal(o.report.groups.length,2);
 assert.ok(o.report.groups.every(g=>g.workUJ>0));assert.ok(Math.hypot(...o.report.momentumResidualKgMps)<1e-7);
});
