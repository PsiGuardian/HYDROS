import test from 'node:test';
import assert from 'node:assert/strict';
import {stabilitasPort as st,cinematicaPort as cin} from '../index.js';
import {createArticulatioFixture} from '../examples/articulatio-fixture.js';
test('AEQ: support feedback opt-in and bounded; native ledger and replay',()=>{
 const s=createArticulatioFixture({aequilibrium:{stanceYawScale:.25}}),snap=JSON.stringify(s);
 const a=st.step(s),b=st.step(JSON.parse(snap));
 assert.deepEqual(a,b);assert.equal(JSON.stringify(s),snap);
 assert.ok(Array.isArray(a.receipt.homoeostasis.support.supportHullXZ));
 assert.equal(a.receipt.workUJ,a.state.event.mechanics.actuators[0].spentUJ);
 assert.throws(()=>createArticulatioFixture({aequilibrium:{stanceYawScale:2}}),/aequilibrium config/);
});
test('AEQ: each motor executes a funded reciprocal native sample',()=>{
 const s=createArticulatioFixture(),m=s.event.mechanics;
 for(const j of cin.observe(m).joints){
  const target=j.kind==='hinge'?.03:j.id.startsWith('leg')?-.01:.01;
  const f=cin.feedback(m,{jointId:j.id,target,kp:100,kd:0,activationCostW:.1});
  const o=cin.step(m,{durationS:.002,actuationSteps:1,iterations:48,skinM:.001,contractions:[f.command]});
  assert.ok(o.report.workUJ>0);assert.equal(o.report.workUJ,o.state.actuators[0].spentUJ);
  assert.ok(Math.abs(o.report.closureJ)<1e-7);
 }
});
