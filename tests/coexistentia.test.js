import test from 'node:test';
import assert from 'node:assert/strict';
import {coexistentiaPort as coe,societasPort as soc,autonomiaPort as aut,cinematicaPort as cin} from '../index.js';
import {createSocietasFixture} from '../examples/societas-fixture.js';
const eq={gain:.1,maxLinearMps:.25,maxAngularRadps:2};
test('COE: stopped member remains mobile and passive while neighbour advances',()=>{
 const s=createSocietasFixture(),c=s.members[0].controller;
 c.mode='stalled';c.reason='test-stop';c.event.status='stalled';
 const snap=JSON.stringify(s);
 assert.throws(()=>soc.step(s,{equilibrium:eq}),/member stalled/);
 const o=coe.step(s,{equilibrium:eq,globalShadowBudget:0});
 assert.equal(JSON.stringify(s),snap);assert.equal(o.state.tick,1);
 assert.equal(o.state.members[0].controller.mode,'stalled');
 assert.equal(o.state.members[0].controller.event.tick,1);
 assert.equal(o.state.members[1].controller.event.tick,1);
 assert.equal(o.state.members[0].controller.event.completedSteps,0);
 assert.ok(o.report.members[0].receipt.passive);
 assert.equal(o.report.members[0].receipt.measurements.length,0);
 assert.equal(o.state.world.bodies.length,s.world.bodies.length);
 assert.equal(o.state.world.joints.length,s.world.joints.length);
 assert.ok(o.state.world.bodies.filter(b=>s.members[0].bodyIds.includes(b.id)).every(b=>!b.fixed));
 assert.ok(Math.hypot(...o.report.momentumResidualKgMps)<1e-7);
 assert.equal(o.report.workUJ,o.report.members.reduce((n,m)=>n+m.receipt.workUJ,0));
 assert.deepEqual(o,coe.step(JSON.parse(snap),{equilibrium:eq,globalShadowBudget:0}));
});
test('COE: near group detection and strict shadow budget',()=>{
 const s=createSocietasFixture({spacing:.76}),snap=JSON.stringify(s);
 const p=coe.proximity(s);assert.equal(p.length,1);assert.ok(p[0].risk>0);
 const o=coe.step(s,{equilibrium:eq,globalShadowBudget:1});
 assert.equal(o.report.shadowSolves,0);assert.equal(JSON.stringify(s),snap);
 const q=coe.step(s,{equilibrium:eq});
 assert.ok(q.report.shadowSolves<=2);assert.equal(JSON.stringify(s),snap);
 assert.equal(q.state.tick,1);
});
test('COE: actual 8 and 16 group native worlds (unarticulated bodies)',()=>{
 for(const count of [8,16]){
  const bodies=Array.from({length:count},(_,i)=>({id:'b'+i,positionM:[i*.5,0,0],shape:{kind:'sphere',radiusM:.125},massKg:1,fixed:false,velocityMps:[0,0,0],angularMomentum:[0,0,0],orientation:[1,0,0,0],friction:0,restitution:0}));
  const w=cin.create({gravityMps2:[0,0,0],bodies,actuators:[]});
  const o=aut.stepShared(w,bodies.map(b=>({id:b.id,bodyIds:[b.id],contractions:[]})),{durationS:.004,actuationSteps:1,iterations:32,skinM:.001,islands:true,observeMobileReactions:true});
  assert.equal(o.report.groups.length,count);assert.equal(o.report.workUJ,0);assert.ok(Math.hypot(...o.report.momentumResidualKgMps)<1e-7);
 }
});
