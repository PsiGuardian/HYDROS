import test from 'node:test';
import assert from 'node:assert/strict';
import {praevisioPort as p,stabilitasPort as st,stepStabilitasCorrected} from '../index.js';
import {createArticulatioFixture} from '../examples/articulatio-fixture.js';
const equilibrium={gain:.1,maxLinearMps:.25,maxAngularRadps:2},opts={equilibrium,horizon:2,period:1};
const fixture=()=>createArticulatioFixture({aequilibrium:{stanceYawScale:.25}});
test('PRA: rank diagnostic on known independent and degenerate matrices',()=>{
 assert.equal(p.condition([[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1],[0,0,0,0],[0,0,0,0]]).rank,4);
 assert.equal(p.condition(Array.from({length:6},()=>[1,1,1,1])).rank,1);
 assert.equal(p.condition(null).pivotRatio,null);
});
test('PRA: bounded correction, zero delta equivalent to nominal native sample',()=>{
 const s=fixture(),exec={compiled:true,equilibrium};
 const a=stepStabilitasCorrected(s,exec,[0,0,0,0]),b=st.step(s,exec);
 assert.deepEqual(a.state,b.state);assert.equal(a.receipt.workUJ,b.receipt.workUJ);
 assert.throws(()=>stepStabilitasCorrected(s,exec,[.2,0,0,0]),/predictive correction bound/);
});
test('PRA: deterministic finite horizon, immutable state, exact live debit',()=>{
 const s=fixture(),snap=JSON.stringify(s),a=p.step(s,opts);
 assert.equal(JSON.stringify(s),snap);assert.deepEqual(a,p.step(JSON.parse(snap),opts));
 assert.equal(a.receipt.workUJ,a.state.event.mechanics.actuators[0].spentUJ);
 assert.ok(a.prediction.executions<=14);
 if(a.prediction.applied){assert.ok(a.prediction.candidate.cost<a.prediction.baseline.cost);assert.deepEqual(a.prediction.candidate.regimes,a.prediction.baseline.regimes);}
 else assert.deepEqual(a.state,st.step(s,{compiled:true,equilibrium}).state);
});
