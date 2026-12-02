import test from 'node:test';
import assert from 'node:assert/strict';
import {stabilitasPort as p,cinematicaPort as cin} from '../index.js';
import {createStabilitasFixture} from '../examples/stabilitas-fixture.js';
const config={strideRateMps:.15,supportGainMPerN:.00002,supportMaxOffsetM:.001,anticipationS:.08,recoveryFraction:.8};
const make=()=>createStabilitasFixture({steering:true,perpetuitas:config});
const opts={equilibrium:{relaxationS:.012,maxLinearMps:.25,maxAngularRadps:2}};
test('PER-01/02: continuous stride targets depend on measured lateral state and retain native limits',()=>{
 const s=make();s.event.phase='advance';s.originM[2]=-.04;const before=JSON.stringify(s),a=p.commands(s);
 assert.ok(a[0].target>s.event.profile.strideM);assert.ok(a[0].target-s.event.profile.strideM<=config.strideRateMps*s.event.profile.sampleS+1e-12);
 assert.equal(JSON.stringify(s),before);
 s.event.phase='land';assert.equal(p.commands(s)[0].target,s.event.profile.strideM);
});
test('PER-03: measured support load changes bounded lift target; swing lift remains unmodified',()=>{
 const s=make();s.event.phase='unload';s.lastFeet=s.event.profile.feet.map((id,i)=>({id,meanVerticalReactionN:i===0?0:10,clearanceM:0}));const c=p.commands(s);
 assert.equal(c[1].target,s.event.profile.retractionM);assert.ok(c[3].target<s.event.profile.extensionM);assert.ok(s.event.profile.extensionM-c[3].target<=config.supportMaxOffsetM);
});
test('PER-04: predicted envelope recovery is bounded by the original hard guard',()=>{
 const s=make();s.event.phase='advance';s.originM[2]=-.26;
 const o=p.step(s,opts);assert.equal(o.state.mode,'stalled');assert.equal(o.receipt.transition.reason,'direction-envelope');assert.equal(o.state.event.completedSteps,0);
});
test('PER-05: physical relaxation on gait preserves budget and deterministic replay',()=>{
 const s=make(),a=p.step(s,opts),b=p.step(JSON.parse(JSON.stringify(s)),opts);
 assert.deepEqual(a,b);assert.equal(a.receipt.workUJ,a.state.event.mechanics.actuators[0].spentUJ);assert.ok(Math.abs(a.receipt.solver.closureJ)<1e-8);
 assert.throws(()=>p.create(s.event.mechanics,s.event.profile,{...s.config,perpetuitas:{...config,supportMaxOffsetM:.021}}),/perpetuitas config|support correction range|support vs lift target/);
});

import {perpetuitasEnsemblePort as ensemble} from '../index.js';
test('PER-08: ensemble shares a clock, reconciles member ledgers and refuses atomically',()=>{
 const a=make(),b=make(),s=ensemble.create([{id:'a',state:a},{id:'b',state:b}]);
 const before=JSON.stringify(s),o=ensemble.step(s,[opts,opts]);
 assert.equal(JSON.stringify(s),before);assert.equal(o.state.tick,1);assert.equal(o.state.members[0].state.event.mechanics.timeS,o.state.members[1].state.event.mechanics.timeS);
 assert.deepEqual(o.state.members[0].state,p.step(a,opts).state);assert.deepEqual(o.state.members[1].state,p.step(b,opts).state);
 assert.equal(o.report.workUJ,o.state.members.reduce((n,m)=>n+m.state.event.mechanics.actuators[0].spentUJ,0));
 assert.throws(()=>ensemble.step(s,[opts,{...opts,equilibrium:{relaxationS:0}}]),/equilibrium options/);assert.equal(JSON.stringify(s),before);
});
