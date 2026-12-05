import test from 'node:test';import assert from 'node:assert/strict';
import {observeColumnGeometry} from '../spatial-matter.js';
import {screenPlanarWheelSupport} from '../kinematics.js';
import {loadCapability} from '../plugin.js';
test('native material geometry conserves stock and observes settlement; excess water remains',()=>{
 const base={solidM3:.00375,liquidM3:0,areaM2:.0625,porosity:.4};const a=observeColumnGeometry(base),b=observeColumnGeometry({...base,porosity:.25});assert.ok(Math.abs(a.heightM-.1)<1e-12);assert.ok(Math.abs(b.heightM-.08)<1e-12);const wet=observeColumnGeometry({...base,liquidM3:.004,porosity:.25});assert.ok(wet.excessLiquidM3>0);assert.ok(Math.abs(wet.volumeM3-.00775)<1e-12);
});
test('actual patch heights screen fixed-plane validity without averaging away a local depression',async()=>{
 const patch={referenceHeightM:0,areaM2:.025,cells:[{areaM2:.02,heightM:0},{areaM2:.005,heightM:-.002}]};const patches=Array.from({length:4},()=>structuredClone(patch));const a=screenPlanarWheelSupport({patches,maxDeviationM:.005});assert.ok(a.accepted);patches[0].cells[1].heightM=-.02;const b=screenPlanarWheelSupport({patches,maxDeviationM:.005});assert.equal(b.reason,'fixed-plane-invalid');assert.equal(b.maxObservedDeviationM,.02);assert.ok(Math.abs(b.wheels[0].meanDeviationM)<.005);assert.throws(()=>screenPlanarWheelSupport({patches,maxDeviationM:.005,maxCells:4}),/support cells/);patches[0].cells.pop();assert.throws(()=>screenPlanarWheelSupport({patches,maxDeviationM:.005}),/area conservation/);assert.equal(await loadCapability('spatial-matter.observeColumnGeometry'),observeColumnGeometry);assert.equal(await loadCapability('kinematics.screenPlanarWheelSupport'),screenPlanarWheelSupport);
});
