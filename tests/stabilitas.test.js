import test from 'node:test';
import assert from 'node:assert/strict';
import {stabilitasPort as p,cinematicaPort as cin} from '../index.js';
import {createStabilitasFixture,runStabilitasFixture} from '../examples/stabilitas-fixture.js';
test('STA-01/08: batch feedback equals individual calls and controller replays exactly',()=>{const s=createStabilitasFixture(),c=p.commands(s);assert.deepEqual(c.map(x=>x.command),s.event.profile.legs.flatMap(l=>[{...l.advance,target:0},{...l.lift,target:s.event.profile.extensionM}]).map(x=>cin.feedback(s.event.mechanics,x).command));const snap=JSON.stringify(s);assert.deepEqual(p.step(s),p.step(JSON.parse(snap)));assert.equal(JSON.stringify(s),snap);});
test('STA-04: bounded timeout recovery restores double support without counting an interrupted step',()=>{let s=createStabilitasFixture({maxPhaseSamples:2,maxRecoveryAttempts:1});s=p.step(s).state;const a=p.step(s);assert.equal(a.state.mode,'recovering');assert.equal(a.state.event.completedSteps,0);assert.equal(a.receipt.transition.reason,'phase-timeout');s=a.state;let restored=false;for(let i=0;i<120&&s.mode==='recovering';i++){const r=p.step(s);s=r.state;if(r.receipt.transition?.reason==='double-support-restored')restored=true;}assert.ok(restored);assert.equal(s.event.phase,'unload');assert.equal(s.event.completedSteps,0);assert.equal(s.recoveryTotal,1);});
test('STA-05/07: baseline and refined sample complete four steps with work and momentum accounting',()=>{for(const sampleS of [.004,.002]){const {state,report:r}=runStabilitasFixture({sampleS});assert.equal(r.completedSteps,4);assert.ok(r.displacementM[0]>.03);assert.equal(r.workUJ,state.event.mechanics.actuators[0].spentUJ);assert.equal(r.workUJ,r.activationUJ+r.mechanicalWorkUJ);assert.ok(r.maxMomentumResidual<1e-7&&r.maxClosureJ<1e-7);assert.ok(r.joulesPerForwardMetre>0);}});
test('STA-02/03: direction envelope is observational safety guard, not a pose correction',()=>{const s=createStabilitasFixture({maxLateralM:.001});s.originM[2]=-.01;const o=p.step(s);assert.equal(o.state.mode,'stalled');assert.equal(o.receipt.transition.reason,'direction-envelope');assert.equal(o.state.event.completedSteps,0);assert.ok(o.receipt.direction.lateralOffsetM>.001);assert.throws(()=>p.step(o.state),/stalled/);});

test('STA-02/03: measured-state stride correction reduces peak and terminal lateral drift on an eight-step fixture',()=>{
 const a=runStabilitasFixture({},8).report,b=runStabilitasFixture({steering:true},8).report;
 assert.equal(a.completedSteps,8);assert.equal(b.completedSteps,8);
 assert.ok(b.maxLateralM<a.maxLateralM*.8);assert.ok(Math.abs(b.displacementM[2])<Math.abs(a.displacementM[2])*.8);
 assert.ok(b.displacementM[0]>.15);assert.ok(b.maxMomentumResidual<1e-7&&b.maxClosureJ<1e-7);
 const events=b.transitions.filter(t=>t.completedStep);assert.equal(events.length,8);assert.ok(events.every(t=>t.steering&&Math.abs(t.steering.boundedBiasM)<=.01&&t.steering.nextStrideM>=.015&&t.steering.nextStrideM<=.035));
});
test('STA-04: exhausted recovery limit refuses to declare an interrupted step successful',()=>{let s=createStabilitasFixture({maxPhaseSamples:2,maxRecoveryAttempts:0});s=p.step(s).state;const o=p.step(s);assert.equal(o.state.mode,'stalled');assert.equal(o.state.event.completedSteps,0);assert.equal(o.state.recoveryTotal,0);assert.equal(o.receipt.transition.reason,'phase-timeout');});
