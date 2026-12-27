import test from 'node:test';
import assert from 'node:assert/strict';
import {sampleScalarPuff as sample} from '../scalar-puff.js';
const base={originM:[0,0,0],pointM:[0,0,0],windMps:[1,0,0],ageS:2,massKg:3,varianceM2:1,diffusivityM2s:.5,decayPerS:.1};
test('advection moves the peak and diffusion broadens it',()=>{const peak=sample({...base,pointM:[2,0,0]}),old=sample(base);assert.ok(peak.concentrationKgM3>old.concentrationKgM3);assert.equal(peak.varianceM2,3);assert.ok(Math.abs(peak.remainingMassKg-3*Math.exp(-.2))<1e-12);});
test('symmetry, zero mass and invalid inputs',()=>{const a=sample({...base,pointM:[2,1,0]}),b=sample({...base,pointM:[2,-1,0]});assert.equal(a.concentrationKgM3,b.concentrationKgM3);assert.equal(sample({...base,massKg:0}).concentrationKgM3,0);assert.throws(()=>sample({...base,varianceM2:0}),RangeError);});
