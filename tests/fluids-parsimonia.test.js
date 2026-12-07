import {test} from 'node:test';
import assert from 'node:assert/strict';
import {HydrosFluidsPreview3D} from '../fluids-preview3d.js';
const size=8,n=size**3,fill=x=>new Float64Array(n).fill(x);
const pair=options=>[new HydrosFluidsPreview3D(options),new HydrosFluidsPreview3D({...options,uniformReduction:false})];
function compare(a,b,tolerance=2e-12){
 const x=a.snapshot(),y=b.snapshot();assert.equal(x.time,y.time);assert.deepEqual(x.solid,y.solid);
 for(const field of ['u','v','w','marker','pressure'])for(let k=0;k<x[field].length;k++)assert.ok(Math.abs(x[field][k]-y[field][k])<=tolerance,`${field}[${k}]: ${x[field][k]} != ${y[field][k]}`);
 const da=a.diagnostics(),db=b.diagnostics();for(const key of ['maxDivergence','kineticEnergy','markerVolume'])assert.ok(Math.abs(da[key]-db[key])<=tolerance*Math.max(1,Math.abs(db[key])),key);
}
test('PAR: implicit uniform rest has no grid allocation or projection',()=>{
 const [a,b]=pair({size:32});assert.equal(a.workReport().ownedTypedArrayBytes,56);for(let i=0;i<5;i++){assert.equal(a.step(.03).substeps,b.step(.03).substeps);compare(a,b);}
 assert.equal(a.workReport().lastStep.pressureProjections,0);assert.equal(a.workReport().lastStep.velocityFaceSlots,0);assert.ok(b.workReport().ownedTypedArrayBytes>2_000_000);
});
test('PAR: constant forcing, nonzero uniform marker and signed velocities',()=>{
 const [a,b]=pair({size,u:fill(.7),v:fill(-.23),w:fill(.42),marker:fill(.37),viscosity:.015,acceleration:[.2,-.4,.8]});
 for(let i=0;i<25;i++){assert.equal(a.step(.035).substeps,b.step(.035).substeps);compare(a,b);}
 assert.equal(a.workReport().representation,'uniform');assert.equal(a.workReport().lastStep.pressureProjections,0);
});
test('PAR: uniform velocity with heterogeneous marker shares the existing transport',()=>{
 const [a,b]=pair({size,u:fill(.7),v:fill(-.21),w:fill(.32),marker:Float64Array.from({length:n},(_,k)=>k%9===0?.8:.1),acceleration:[-.6,.2,-.1]});const volume=a.diagnostics().markerVolume;
 for(let i=0;i<20;i++){assert.equal(a.step(.025).substeps,b.step(.025).substeps);compare(a,b);}
 assert.equal(a.workReport().representation,'uniform-velocity');assert.equal(a.workReport().ownedTypedArrayBytes,56+n*8);assert.equal(a.workReport().lastStep.pressureProjections,0);assert.ok(a.workReport().lastStep.markerFaceSlots>0);assert.ok(Math.abs(a.diagnostics().markerVolume-volume)<2e-12);
});
test('PAR: fixed obstacles and stationary heterogeneous marker sleep, forcing wakes dense solver',()=>{
 const solid=new Uint8Array(n);solid[0]=1;solid[44]=1;const marker=Float64Array.from({length:n},(_,k)=>k%5/5);const [a,b]=pair({size,solid,marker});
 for(let i=0;i<4;i++){assert.equal(a.step(.03).substeps,b.step(.03).substeps);compare(a,b);assert.equal(a.workReport().lastStep.mode,'rest');}
 a.setAcceleration([.25,.1,0]);b.setAcceleration([.25,.1,0]);assert.equal(a.step(.025).substeps,b.step(.025).substeps);compare(a,b);assert.equal(a.workReport().lastStep.mode,'dense');assert.ok(a.diagnostics().kineticEnergy>0);
});
test('PAR: tiny nonuniform velocity is not merged or put to sleep',()=>{
 const u=fill(.5);u[7]+=1e-9;const [a,b]=pair({size,u});assert.equal(a.workReport().representation,'dense');a.step(.02);b.step(.02);assert.deepEqual(a.snapshot(),b.snapshot());assert.equal(a.workReport().lastStep.mode,'dense');
});
test('PAR: same substep budget and atomic failure, acceleration validation and snapshots',()=>{
 const [a,b]=pair({size,u:fill(1),marker:fill(.2)});a.step(.01);b.step(.01);const x=a.snapshot(),work=a.workReport();assert.throws(()=>a.step(1,{maxSubsteps:1}),/budget/);assert.throws(()=>b.step(1,{maxSubsteps:1}),/budget/);assert.deepEqual(a.snapshot(),x);assert.deepEqual(a.workReport(),work);assert.throws(()=>a.setAcceleration([1,NaN,0]),/numeric/);a.step(.01);b.step(.01);compare(a,b);
 const detached=a.snapshot();detached.u.fill(0);assert.notEqual(a.snapshot().u[0],0);
});
test('PAR: validation does not bypass invalid input even after detecting heterogeneity',()=>{
 const u=fill(0);u[2]=1;u[3]=NaN;assert.throws(()=>new HydrosFluidsPreview3D({size,u}),/numeric/);assert.throws(()=>new HydrosFluidsPreview3D({size,marker:fill(2)}),/numeric/);assert.throws(()=>new HydrosFluidsPreview3D({size,solid:fill(1)}),/empty/);assert.throws(()=>new HydrosFluidsPreview3D({size,uniformReduction:'yes'}),/boolean/);
});
test('PAR: local sampling agrees with detached snapshots in all representations',()=>{
 const mask=new Uint8Array(n);mask[9]=1;
 for(const options of [{u:fill(.4)},{u:fill(.4),marker:Float64Array.from({length:n},(_,k)=>k%3/3)},{solid:mask},{u:Float64Array.from({length:n},(_,k)=>Math.sin(k/9)*.1)}]){
  const a=new HydrosFluidsPreview3D({size,...options});a.step(.025);const s=a.snapshot();for(const [x,y,z] of [[0,0,0],[1,1,0],[7,7,7]]){const k=(z*size+y)*size+x;const cell=a.sampleCell(x,y,z);for(const field of ['u','v','w','marker','pressure','solid'])assert.equal(cell[field],s[field][k]);}assert.throws(()=>a.sampleCell(size,0,0),/coordinates/);
 }
});
