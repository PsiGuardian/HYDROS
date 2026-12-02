import test from 'node:test';
import assert from 'node:assert/strict';
import {stabilitasPort as st} from '../index.js';
import {createArticulatioFixture} from '../examples/articulatio-fixture.js';
const config={aequilibrium:{stanceYawScale:.25},cohaerentia:{minIterations:32,maxIterations:64,warningFraction:.1,pathGain:.5,recoveryFraction:.75,anticipationS:.12}};
test('COH: bounded adaptive sample, deterministic ledger and immutable input',()=>{
 const s=createArticulatioFixture(config),snap=JSON.stringify(s),opts={equilibrium:{gain:.1,maxLinearMps:.25,maxAngularRadps:2}};
 const a=st.step(s,opts);assert.deepEqual(a,st.step(JSON.parse(snap),opts));assert.equal(JSON.stringify(s),snap);
 assert.ok(a.receipt.cohaerentia.iterations>=32&&a.receipt.cohaerentia.iterations<=64);
 assert.equal(a.state.event.profile.iterations,48);assert.equal(a.receipt.workUJ,a.state.event.mechanics.actuators[0].spentUJ);
 assert.throws(()=>createArticulatioFixture({...config,cohaerentia:{...config.cohaerentia,maxIterations:65}}),/cohaerentia config/);
});
