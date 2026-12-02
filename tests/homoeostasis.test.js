import test from 'node:test';
import assert from 'node:assert/strict';
import {stabilitasPort as st} from '../index.js';
import {createStabilitasFixture} from '../examples/stabilitas-fixture.js';
test('HOM: refuses absent lateral/yaw degrees of freedom rather than imposing motion',()=>{
 const s=createStabilitasFixture();
 const legs=[0,1].map(i=>({lateral:{jointId:'side'+i,kp:500,kd:30,activationCostW:.1},yaw:{jointId:'turn'+i,kp:20,kd:4,activationCostW:.1}}));
 assert.throws(()=>st.create(s.event.mechanics,s.event.profile,{...s.config,homoeostasis:{legs,captureGain:.5,transferGain:.2,headingGain:.5,maxLateralTargetM:.03,maxYawRad:.1}}),/homoeostasis native track/);
});
test('HOM: existing gait remains opt-in and deterministic',()=>{
 const s=createStabilitasFixture(),o=st.step(s);
 assert.equal(st.commands(s).length,4);
 assert.equal(o.receipt.homoeostasis,undefined);
 assert.deepEqual(o,st.step(JSON.parse(JSON.stringify(s))));
});
