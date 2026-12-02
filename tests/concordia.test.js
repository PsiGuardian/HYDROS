import test from 'node:test';
import assert from 'node:assert/strict';
import {stabilitasPort as st} from '../index.js';
import {createArticulatioFixture} from '../examples/articulatio-fixture.js';
const config={aequilibrium:{stanceYawScale:.25},directio:{swingGain:.5,stanceGain:.2,rollGain:.02,yawMomentumGain:.1,decoupleStride:true},concordia:{pressureGain:.2,maxPressureOffsetM:.008,effortFraction:.95,coactivationScale:0,momentumWeight:.5}};
test('CON: accepted pressure persists and replay is exact',()=>{
 const s=createArticulatioFixture(config),snap=JSON.stringify(s),opts={equilibrium:{gain:.1,maxLinearMps:.25,maxAngularRadps:2}};
 const a=st.step(s,opts);assert.deepEqual(a,st.step(JSON.parse(snap),opts));assert.equal(JSON.stringify(s),snap);
 assert.deepEqual(a.state.pressureXZ,a.receipt.directio.pressure.pointXZ);
 assert.equal(a.receipt.workUJ,a.state.event.mechanics.actuators[0].spentUJ);
 assert.throws(()=>createArticulatioFixture({...config,concordia:{...config.concordia,effortFraction:1.1}}),/concordia config/);
});
test('CON: effort allocation respects separate force and torque owner caps',()=>{
 const s=createArticulatioFixture(config),m=s.event.mechanics;
 for(const kind of ['slider','hinge']){
 const total=st.commands(s).reduce((a,x)=>{const j=m.joints.find(j=>j.id===x.command.jointId);return a+(j.kind===kind?(x.command.positive+x.command.negative)*j.maxMotorEffort:0);},0);
 assert.ok(total<=.95*(kind==='slider'?400:100)+1e-10);
 }
});
