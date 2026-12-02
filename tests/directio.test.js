import test from 'node:test';
import assert from 'node:assert/strict';
import {stabilitasPort as st} from '../index.js';
import {createArticulatioFixture} from '../examples/articulatio-fixture.js';
const config={aequilibrium:{stanceYawScale:.25},directio:{swingGain:.5,stanceGain:.2,rollGain:.02,yawMomentumGain:.1,decoupleStride:true}};
test('DIR: native pressure and angular momentum telemetry, ledger and replay',()=>{
 const s=createArticulatioFixture(config),snap=JSON.stringify(s),opts={equilibrium:{gain:.1,maxLinearMps:.25,maxAngularRadps:2}};
 const a=st.step(s,opts);assert.deepEqual(a,st.step(JSON.parse(snap),opts));assert.equal(JSON.stringify(s),snap);
 const d=a.receipt.directio;assert.ok(d.angularMomentumKgM2ps.every(Number.isFinite));assert.ok(d.pressure.pointXZ===null||d.pressure.pointXZ.every(Number.isFinite));assert.equal(a.receipt.workUJ,a.state.event.mechanics.actuators[0].spentUJ);
 assert.throws(()=>createArticulatioFixture({...config,directio:{...config.directio,rollGain:-1}}),/directio config/);
});
