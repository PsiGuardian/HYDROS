import test from 'node:test';
import assert from 'node:assert/strict';
import {cinematicaPort as cin,stabilitasPort as st} from '../index.js';
import {createArticulatioFixture} from '../examples/articulatio-fixture.js';
test('ART: eight unique native motor tracks, correct endpoints and funded capacity',()=>{
 const s=createArticulatioFixture(),m=s.event.mechanics,obs=cin.observe(m),cmd=st.commands(s);
 assert.equal(obs.joints.length,8);assert.equal(cmd.length,8);
 assert.equal(new Set(cmd.map(x=>x.command.jointId)).size,8);
 for(const j of obs.joints){
  const target=j.kind==='hinge'?.03:j.id.startsWith('leg')?-.01:.01;
  const f=cin.feedback(m,{jointId:j.id,target,kp:100,kd:0,activationCostW:.1});
  assert.ok(Number.isFinite(f.measurement.boundedEffort));
  assert.ok(Math.abs(f.measurement.boundedEffort)<=j.maxMotorEffort);
  assert.notEqual(f.measurement.boundedEffort,0);
 }
});
test('ART: predictive feedback is bounded and does not mutate mechanics',()=>{
 const s=createArticulatioFixture({perturbationMps:.04}),before=JSON.stringify(s);
 s.event.phase='advance';const snap=JSON.stringify(s),cmd=st.commands(s);
 assert.equal(cmd.length,8);assert.ok(cmd.find(c=>c.command.jointId==='side0').target>0);
 assert.ok(cmd.find(c=>c.command.jointId==='side1').target<0);
 assert.equal(JSON.stringify(s),snap);assert.notEqual(before,snap);
});
