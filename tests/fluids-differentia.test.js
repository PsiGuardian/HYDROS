import {test} from 'node:test';
import assert from 'node:assert/strict';
import {HydrosFluidsPreview3D} from '../fluids-preview3d.js';
const pair=options=>[new HydrosFluidsPreview3D(options),new HydrosFluidsPreview3D({...options,blockReduction:false})];
function compare(a,b){const x=a.snapshot(),y=b.snapshot();assert.equal(x.time,y.time);assert.deepEqual(x.solid,y.solid);for(const field of ['u','v','w','marker','pressure'])for(let k=0;k<x[field].length;k++)assert.equal(x[field][k],y[field][k],`${field}[${k}]`);assert.equal(a.diagnostics().markerVolume,b.diagnostics().markerVolume);assert.equal(a.diagnostics().kineticEnergy,b.diagnostics().kineticEnergy);}
function band(size,axis=1,offset=0){return Float64Array.from({length:size**3},(_,k)=>{const c=Math.floor(k/size**axis)%size;return (c+offset)%size===0?.12:.025;});}
test('DIFF: exact local velocity reduction in nonuniform periodic shear',()=>{
 const size=32,[a,b]=pair({size,u:band(size),viscosity:1e-6,marker:Float64Array.from({length:size**3},(_,k)=>k%7/7)});
 for(let i=0;i<5;i++){a.step(.01);b.step(.01);compare(a,b);const w=a.workReport().lastStep;assert.ok(w.locallyReducedCellVisits>0);assert.ok(w.velocityStencilSlots<w.velocityFaceSlots);assert.equal(w.pressureProjections,w.substeps);}
});
test('DIFF: periodic seam and ragged edge tiles preserve dense result',()=>{
 for(const size of [13,17,25]){const [a,b]=pair({size,w:band(size,0,1),viscosity:0,acceleration:[0,0,.1]});for(let i=0;i<3;i++){a.step(.02);b.step(.02);compare(a,b);}}
});
test('DIFF: obstacle forcing and non-solenoidal input never suppress global pressure',()=>{
 const size=16,n=size**3,solid=new Uint8Array(n);solid[0]=1;solid[17]=1;const [a,b]=pair({size,solid,u:band(size),v:Float64Array.from({length:n},(_,k)=>Math.sin(k/9)*.01),acceleration:[.2,0,0]});
 for(let i=0;i<3;i++){a.step(.01);b.step(.01);compare(a,b);assert.equal(a.workReport().lastStep.pressureProjections,a.workReport().lastStep.substeps);}
});
test('DIFF: tiny perturbation near periodic seam is not discarded',()=>{
 const size=24,u=new Float64Array(size**3).fill(.05);for(let z=0;z<size;z++)for(let x=0;x<size;x++)u[(z*size+size-1)*size+x]+=1e-9;
 const [a,b]=pair({size,u,viscosity:0});a.step(.02);b.step(.02);compare(a,b);assert.ok(a.workReport().lastStep.locallyReducedCellVisits>0);assert.ok(a.sampleCell(1,size-1,2).u>.05);
});
test('DIFF: failed step is atomic even after a local block scan',()=>{
 const size=24,[a]=pair({size,u:band(size),viscosity:.005});a.step(.005);const snapshot=a.snapshot(),work=a.workReport();assert.throws(()=>a.step(1,{maxSubsteps:1}),/budget/);assert.deepEqual(a.snapshot(),snapshot);assert.deepEqual(a.workReport(),work);assert.throws(()=>new HydrosFluidsPreview3D({blockReduction:'yes'}),/boolean/);
});
test('DIFF: entire nonuniform dense field and small grid reference agree',()=>{
 for(const size of [4,8,16]){const n=size**3,[a,b]=pair({size,u:Float64Array.from({length:n},(_,k)=>Math.sin(k/5)*.1),v:Float64Array.from({length:n},(_,k)=>Math.cos(k/7)*.03)});a.step(.005);b.step(.005);compare(a,b);assert.equal(a.workReport().lastStep.locallyReducedCellVisits,0);}
});
test('DIFF: exact zero-divergence projection and empty marker avoid unnecessary arithmetic',()=>{
 const size=16,[a,b]=pair({size,u:band(size),viscosity:0});for(let i=0;i<3;i++){a.step(.02);b.step(.02);compare(a,b);const w=a.workReport().lastStep;assert.equal(w.pressureZeroRhs,w.substeps);assert.equal(w.pressureProjections,w.substeps);assert.equal(w.markerFaceSlots,0);assert.ok(b.workReport().lastStep.markerFaceSlots>0);}
});
test('DIFF: nonzero marker is transported; nonzero divergence is projected',()=>{
 const size=16,n=size**3,marker=new Float64Array(n);marker[0]=1e-12;
 const [a,b]=pair({size,u:band(size),marker,viscosity:0});a.step(.02);b.step(.02);compare(a,b);assert.ok(a.workReport().lastStep.markerFaceSlots>0);assert.ok(a.snapshot().marker[1]>0);
 const [c,d]=pair({size,u:Float64Array.from({length:n},(_,k)=>.1*Math.sin(Math.floor(k/size)%size)),v:Float64Array.from({length:n},(_,k)=>.1*Math.sin(k%size)),w:new Float64Array(n)});c.step(.02);d.step(.02);compare(c,d);assert.equal(c.workReport().lastStep.pressureZeroRhs,0);
});
