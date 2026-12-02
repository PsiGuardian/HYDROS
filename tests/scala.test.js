import test from 'node:test';
import assert from 'node:assert/strict';
import {scalaPort as sc,societasPort as soc} from '../index.js';
import {createSocietasFixture} from '../examples/societas-fixture.js';
const eq={gain:.1,maxLinearMps:.25,maxAngularRadps:2};
test('SCA: equilibrium and island budgets, native debit and deterministic replay',()=>{
 const s=createSocietasFixture({count:2,populationProfile:sc.profile,iterationsByMember:[32,48]}),snap=JSON.stringify(s),a=sc.step(s,{equilibrium:eq});
 assert.equal(JSON.stringify(s),snap);assert.deepEqual(a,sc.step(JSON.parse(snap),{equilibrium:eq}));
 assert.equal(a.state.tick,1);assert.equal(a.state.world.populationProfile,sc.profile);
 assert.ok(a.report.scala.rowPasses>0);assert.ok(a.report.islandExecution.some(e=>e.islands.localSkippedPasses>0));
 assert.ok(Math.abs(Object.values(a.report.scala.memberRowPassShares).reduce((a,b)=>a+b,0)-a.report.scala.rowPasses)<1e-7);
 assert.equal(a.report.workUJ,a.report.members.reduce((n,m)=>n+m.receipt.workUJ,0));
 assert.throws(()=>sc.step(s,{equilibrium:eq,exactSleep:true}),/equilibrium\/sleep/);
 assert.throws(()=>sc.step(s,{equilibrium:eq},a.memory),/memory context/);
 const b=sc.step(a.state,{equilibrium:eq},a.memory);assert.equal(b.memory.nextTick,2);
});
test('SCA: uniform native island versus unpartitioned equilibrium on separated groups',()=>{
 const s=createSocietasFixture({count:2,populationProfile:sc.profile}),a=sc.step(s,{equilibrium:eq,localIterations:false}),b=soc.step(s,{compiled:true,equilibrium:eq,passiveStalled:true});
 assert.deepEqual(a.state,b.state);assert.equal(a.report.workUJ,b.report.workUJ);assert.ok(a.report.scala.rowPasses>0);assert.ok(a.report.scala.partitionAvailable);
});
