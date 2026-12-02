import test from 'node:test';
import assert from 'node:assert/strict';
import {optimumStep,validateOptimum} from '../optimum.js';
import {stabilitasPort as st} from '../index.js';
import {createArticulatioFixture} from '../examples/articulatio-fixture.js';
const q={scales:[1,.8,.6],driftWeight:100,maxDriftFraction:.7,minForwardM:.01,trialsPerCandidate:1};
const x={forwardM:.1,workUJ:1e6,driftFraction:.1,unsafe:false,phase:'gait',tracks:Array.from({length:4},()=>({rate:0,effort:.1}))};
test('OPT: bilateral boundaries, lower cost candidate and rejected unsafe candidate',()=>{
 let s=optimumStep(null,q,{...x,completed:1});assert.equal(s.active,0);assert.equal(s.cycles,0);
 s=optimumStep(s,q,{...x,completed:2});assert.equal(s.active,1);
 s=optimumStep(s,q,{...x,completed:4,workUJ:5e5});assert.equal(s.active,2);
 s=optimumStep(s,q,{...x,completed:6,unsafe:true});assert.equal(s.active,1);assert.equal(s.history[2].bad,1);assert.ok(validateOptimum(s,q));
});
test('OPT: native sample deterministic, funded, no change to physical caps',()=>{
 const s=createArticulatioFixture({aequilibrium:{stanceYawScale:.25},directio:{swingGain:.5,stanceGain:.2,rollGain:.02,yawMomentumGain:.1,decoupleStride:true},concordia:{pressureGain:.2,maxPressureOffsetM:.008,effortFraction:.95,coactivationScale:0,momentumWeight:.5},optimum:q});
 const snap=JSON.stringify(s),opts={equilibrium:{gain:.1,maxLinearMps:.25,maxAngularRadps:2}},a=st.step(s,opts);
 assert.deepEqual(a,st.step(JSON.parse(snap),opts));assert.equal(JSON.stringify(s),snap);assert.ok(validateOptimum(a.state.optimum,q));assert.equal(a.receipt.workUJ,a.state.event.mechanics.actuators[0].spentUJ);
});
