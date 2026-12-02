import test from 'node:test';
import assert from 'node:assert/strict';
import {stabilitasPort as st} from '../index.js';
import {adaptResponse,validateAdaptResponse} from '../adaptatio.js';
import {createArticulatioFixture} from '../examples/articulatio-fixture.js';
const adaptatio={minScale:.5,responseTimeS:.08,adjustRatePerS:.5,minEffort:.05,deadband:.05};
const config={aequilibrium:{stanceYawScale:.25},directio:{swingGain:.5,stanceGain:.2,rollGain:.02,yawMomentumGain:.1,decoupleStride:true},concordia:{pressureGain:.2,maxPressureOffsetM:.008,effortFraction:.95,coactivationScale:0,momentumWeight:.5},adaptatio};
test('ADA: adverse observed response reduces gains, comparable phases only, bounded and reversible',()=>{
 let r=adaptResponse(undefined,{rate:0,effort:1},.01,adaptatio,false);
 for(let i=1;i<=200;i++)r=adaptResponse(r,{rate:-i*.01,effort:1},.01,adaptatio,true);
 assert.equal(r.scale,.5);assert.ok(r.sensitivity<0);assert.ok(validateAdaptResponse(r,adaptatio));
 const frozen=adaptResponse(r,{rate:10,effort:1},.01,adaptatio,false);assert.equal(frozen.scale,r.scale);assert.equal(frozen.samples,r.samples);
 for(let i=1;i<=300;i++)r=adaptResponse(r,{rate:-2+i*.01,effort:1},.01,adaptatio,true);
 assert.equal(r.scale,1);assert.ok(r.sensitivity>0);
});
test('ADA: native replay preserves adaptive snapshot and ledger',()=>{
 let s=createArticulatioFixture(config);const opts={equilibrium:{gain:.1,maxLinearMps:.25,maxAngularRadps:2}};
 for(let i=0;i<4;i++){const snap=JSON.stringify(s),a=st.step(s,opts);assert.deepEqual(a,st.step(JSON.parse(snap),opts));assert.equal(JSON.stringify(s),snap);assert.equal(a.receipt.adaptatio.length,4);assert.ok(a.state.adaptatio.every(r=>validateAdaptResponse(r,adaptatio)));assert.equal(a.receipt.workUJ,a.state.event.mechanics.actuators[0].spentUJ-s.event.mechanics.actuators[0].spentUJ);s=a.state;}
 assert.throws(()=>createArticulatioFixture({...config,adaptatio:{...adaptatio,minScale:0}}),/adaptatio config/);
});
