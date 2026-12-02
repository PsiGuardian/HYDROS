import test from 'node:test';
import assert from 'node:assert/strict';
import {societasPort as soc,autonomiaPort as aut,cinematicaPort as cin} from '../index.js';
import {createSocietasFixture} from '../examples/societas-fixture.js';
const opts={equilibrium:{gain:.1,maxLinearMps:.25,maxAngularRadps:2}};
test('SOC: two eight-motor controllers advance from one shared solve, exact replay',()=>{
 const s=createSocietasFixture(),snap=JSON.stringify(s),a=soc.step(s,opts);
 assert.deepEqual(a,soc.step(JSON.parse(snap),opts));assert.equal(JSON.stringify(s),snap);
 assert.equal(a.state.tick,1);assert.equal(a.state.world.joints.length,16);assert.equal(a.state.members.length,2);
 assert.ok(a.state.members.every(m=>m.controller.event.tick===1&&!('mechanics' in m.controller.event)));
 assert.ok(Math.abs(a.report.closureJ)<1e-7);assert.ok(Math.hypot(...a.report.momentumResidualKgMps)<1e-7);
 assert.ok(a.report.members.every(m=>Math.hypot(...m.receipt.momentumResidualKgMps)<1e-7));
 assert.equal(a.report.workUJ,a.report.members.reduce((n,m)=>n+m.receipt.workUJ,0));
 assert.throws(()=>soc.step(s,{...opts,maxIterations:1}),/global iteration budget/);
});
test('SOC: native mobile contact impulse is reciprocal and explicitly reported',()=>{
 const body=(id,x,v)=>({id,positionM:[x,0,0],shape:{kind:'sphere',radiusM:.125},massKg:1,fixed:false,velocityMps:[v,0,0],angularMomentum:[0,0,0],orientation:[1,0,0,0],friction:0,restitution:0});
 const w=cin.create({gravityMps2:[0,0,0],bodies:[body('a',-.125,1),body('b',.125,-1)],actuators:[]});
 const r=aut.stepShared(w,[{id:'a',bodyIds:['a'],contractions:[]},{id:'b',bodyIds:['b'],contractions:[]}],{durationS:.004,actuationSteps:2,iterations:48,skinM:.001,observeMobileReactions:true});
 const j=r.report.solver.constraints.flatMap(c=>c.mobileContactReactions).reduce((n,c)=>n+c.impulseOnBNs[0],0);
 assert.ok(Math.abs(j)>0.1);assert.ok(Math.abs(r.state.bodies.find(b=>b.id==='b').velocityMps[0]+1-j)<1e-8);
});
