import test from 'node:test';
import assert from 'node:assert/strict';
import {eventLocomotioPort as p} from '../index.js';
import {createEventFixture,runEventFixture} from '../examples/locomotio-event-fixture.js';
test('LOCOMOTIO II: four event-gated alternating steps advance COM with native impulses and work',()=>{
 const {state,report:r}=runEventFixture();assert.equal(r.completedSteps,4);assert.ok(r.displacementM[0]>.04);assert.equal(r.landings.length,4);assert.deepEqual(r.landings.map(x=>x.swingFootId),['foot0','foot1','foot0','foot1']);assert.ok(r.maxClearanceM.every(x=>x>.004));assert.ok(r.maxMomentumResidual<1e-7);assert.ok(r.maxClosureJ<1e-7);assert.equal(r.workUJ,state.mechanics.actuators[0].spentUJ);assert.equal(r.workUJ,r.activationUJ+r.mechanicalWorkUJ);
 assert.ok(r.landings[3].centreOfMassM[0]-r.landings[1].centreOfMassM[0]>.02);assert.ok(r.landings[3].jointCoordinates.every((q,i)=>Math.abs(q-r.landings[1].jointCoordinates[i])<.025));
 for(const t of r.transitions.filter(t=>t.from==='advance')){const foot=t.feet.find(f=>f.id===t.swingFootId);assert.ok(foot.clearanceM>.002&&foot.meanVerticalReactionN<2&&t.witnessSamples>=2);}
});
test('LOCOMOTIO II: frictionless control cannot gain horizontal COM momentum or displacement',()=>{const {report:r}=runEventFixture({floorFriction:0},4,185);assert.ok(Math.hypot(r.displacementM[0],r.displacementM[2])<1e-8);assert.ok(r.maxMomentumResidual<1e-7);});
test('LOCOMOTIO II: no timer-driven phase skipping; timeout reports stall and pure refusal',()=>{let s=createEventFixture({maxPhaseSamples:2});const snap=JSON.stringify(s),a=p.step(s);assert.deepEqual(a,p.step(JSON.parse(snap)));assert.equal(JSON.stringify(s),snap);assert.equal(a.state.phase,'support');const b=p.step(a.state);assert.equal(b.state.status,'stalled');assert.equal(b.state.completedSteps,0);assert.equal(b.receipt.transition.reason,'phase-timeout');assert.throws(()=>p.step(b.state),/stalled/);});
test('LOCOMOTIO II: empty energy reserve and invalid thresholds refuse without mutation',()=>{const s=createEventFixture({workUJ:0}),snap=JSON.stringify(s);assert.throws(()=>p.step(s),/budget/);assert.equal(JSON.stringify(s),snap);assert.throws(()=>p.create(s.mechanics,{...s.profile,liftClearanceM:0}),/thresholds/);});
