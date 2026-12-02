import test from 'node:test';
import assert from 'node:assert/strict';
import {multitudoPort as mu,cinematicaPort as cin,autonomiaPort as aut} from '../index.js';
import {createSocietasFixture} from '../examples/societas-fixture.js';
test('MUL: legacy world refuses population body count; opt-in persists',()=>{
 const bodies=Array.from({length:129},(_,i)=>({id:'b'+i,positionM:[i*.5,0,0],shape:{kind:'sphere',radiusM:.125},massKg:1,fixed:false,velocityMps:[0,0,0],angularMomentum:[0,0,0],orientation:[1,0,0,0],friction:0,restitution:0}));
 const cfg={gravityMps2:[0,0,0],bodies,actuators:[]};
 assert.throws(()=>cin.create(cfg),/body cap/);assert.equal(cin.create({...cfg,populationProfile:mu.profile}).populationProfile,mu.profile);
});
test('MUL: common native solve with heterogeneous local iteration budgets',()=>{
 const s=createSocietasFixture({count:2,populationProfile:mu.profile,iterationsByMember:[32,48]}),snap=JSON.stringify(s),a=mu.step(s);
 assert.equal(JSON.stringify(s),snap);assert.deepEqual(a,mu.step(JSON.parse(snap)));
 assert.equal(a.state.tick,1);assert.equal(a.state.world.populationProfile,mu.profile);
 assert.ok(a.report.islandExecution.some(e=>e.islands.localSkippedPasses>0));
 assert.equal(a.report.workUJ,a.report.members.reduce((n,m)=>n+m.receipt.workUJ,0));
});
test('MUL: native islands merge on contact and separate when no longer constrained',()=>{
 const body=(id,x,v)=>({id,positionM:[x,0,0],shape:{kind:'sphere',radiusM:.125},massKg:1,fixed:false,velocityMps:[v,0,0],angularMomentum:[0,0,0],orientation:[1,0,0,0],friction:0,restitution:1});
 let w=cin.create({populationProfile:mu.profile,gravityMps2:[0,0,0],bodies:[body('a',-.125,1),body('b',.125,-1)],actuators:[]});
 const g=[{id:'a',bodyIds:['a'],contractions:[]},{id:'b',bodyIds:['b'],contractions:[]}],opts={durationS:.004,actuationSteps:1,iterations:32,skinM:.001,islands:true,islandIterationRequests:{a:16,b:32},observeMobileReactions:true};
 assert.throws(()=>aut.stepShared(w,g,{...opts,islandIterationRequests:{a:33}}),/island iteration requests/);
 const a=aut.stepShared(w,g,opts);
 assert.ok(a.report.solver.execution.some(e=>e.islands.maxMobileBodies===2));
 assert.ok(Math.hypot(...a.report.momentumResidualKgMps)<1e-8);
 w=a.state;for(let i=0;i<4;i++){const o=aut.stepShared(w,g,opts);w=o.state;if(o.report.solver.execution.every(e=>e.islands.maxMobileBodies<2))return;}
 assert.fail('contact islands did not separate');
});
