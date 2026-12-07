import {test} from 'node:test';
import assert from 'node:assert/strict';
import {PeriodicPressurePlan3D} from '../fluids-fft.js';
import {HydrosFluidsPreview3D} from '../fluids-preview3d.js';
const grid=(size)=>{const n=size**3,coord=k=>[k%size,Math.floor(k/size)%size,Math.floor(k/size**2)],at=([x,y,z])=>((z+size)%size*size+(y+size)%size)*size+(x+size)%size,make=fn=>Float64Array.from({length:n},(_,k)=>fn(...coord(k))),neighbor=(d,sign)=>Int32Array.from({length:n},(_,k)=>{const c=coord(k);c[d]+=sign;return at(c);});return {n,make,prev:[0,1,2].map(d=>neighbor(d,-1)),next:[0,1,2].map(d=>neighbor(d,1))};};
const maxDiff=(a,b)=>a.reduce((m,v,i)=>Math.max(m,Math.abs(v-b[i])),0);
const maxAbs=a=>a.reduce((m,v)=>Math.max(m,Math.abs(v)),0);
test('PRESSURA: SPECTRUM matches discrete Laplacian including the Nyquist mode',()=>{
 for(const size of [4,8,16,32]){const {n,make,prev,next}=grid(size),h=1.7/size,plan=new PeriodicPressurePlan3D(size,h);const exact=make((x,y,z)=>Math.sin(2*Math.PI*x/size)+.4*Math.cos(2*Math.PI*y/size)+.7*((z%2)*2-1));const rhs=exact.map((p,k)=>[0,1,2].reduce((v,d)=>v+(exact[prev[d][k]]-2*p+exact[next[d][k]])/h**2,0));const a=plan.solve(rhs,prev);assert.equal(a.dimensions,3);assert.equal(a.transformedCells,n);assert.ok(maxDiff(a.p,exact)<2e-13);assert.ok(Math.abs(a.meanRhs)<1e-10);}
});
test('PRESSURA: SEPARATIO omits exactly invariant axes in every orientation',()=>{
 const size=16,{make,prev}=grid(size),plan=new PeriodicPressurePlan3D(size,1/size),lambda=plan.lambdaMin;
 for(const mask of [1,2,4,3,5,6]){const exact=make((...xyz)=>xyz.reduce((v,k,d)=>v+((mask>>d)&1?Math.cos(2*Math.PI*k/size):0),0));const rhs=exact.map(x=>-lambda*x),a=plan.solve(rhs,prev),dims=mask.toString(2).replaceAll('0','').length;assert.equal(a.dimensions,dims);assert.equal(a.transformedCells,size**dims);assert.ok(maxDiff(a.p,exact)<1e-13);}
 // One arbitrarily small genuine change must prevent the exact reduction.
 const rhs=make((x)=>Math.cos(2*Math.PI*x/size));rhs[0]+=1e-12;rhs[1]-=1e-12;assert.equal(plan.solve(rhs,prev).dimensions,3);
});
test('PRESSURA: incompatible constant source is exposed, not called divergence-free',()=>{
 const size=8,{make,prev}=grid(size),plan=new PeriodicPressurePlan3D(size,1/size),a=plan.solve(make(()=>1e-3),prev);assert.equal(a.meanRhs,1e-3);assert.equal(a.dimensions,0);assert.equal(maxAbs(a.p),0);
});
test('PRESSURA: full 3D projection annihilates discrete gradients and preserves mean flow',()=>{
 const size=16,{make,next}=grid(size),h=1/size,phi=make((x,y,z)=>.01*Math.sin(2*Math.PI*x/size)+.01*Math.cos(2*Math.PI*y/size)+.01*Math.cos(2*Math.PI*z/size));const [u,v,w]=next.map((a,d)=>phi.map((p,k)=>(phi[a[k]]-p)/h+[.1,-.2,.3][d]));const f=new HydrosFluidsPreview3D({size,u,v,w,pressureSolver:'spectral'}),s=f.snapshot();for(const [i,name] of ['u','v','w'].entries())assert.ok(s[name].every(x=>Math.abs(x-[.1,-.2,.3][i])<1e-13));assert.ok(f.diagnostics().maxDivergence<1e-12);
});
test('PRESSURA: periodic flow matches iterative reference and reports true residual',()=>{
 const size=16,{make}=grid(size),opts={size,u:make((x,y,z)=>.1*Math.sin(y*Math.PI/8)+.03*Math.cos(z*Math.PI/8)),v:make((x,y,z)=>.1*Math.cos(x*Math.PI/8)+.03*Math.sin(z*Math.PI/8)),w:make((x,y,z)=>.1*Math.cos(x*Math.PI/8)+.03*Math.cos(y*Math.PI/8)),marker:make((x,y,z)=>x<size/2?.7:.2)};const f=new HydrosFluidsPreview3D(opts),ref=new HydrosFluidsPreview3D({...opts,pressureSolver:'iterative'}),m=f.diagnostics().markerVolume;
 for(let t=0;t<8;t++){f.step(.01);ref.step(.01);const a=f.snapshot(),b=ref.snapshot(),work=f.workReport().lastStep;assert.ok(work.pressureSpectral>0);assert.ok(work.pressureVelocityMassNormBound<1e-8);assert.ok(work.pressureMaxResidual<1e-10);assert.ok(f.diagnostics().maxDivergence<1e-10);assert.ok(Math.abs(f.diagnostics().markerVolume-m)<1e-12);for(const name of ['u','v','w','marker'])assert.ok(maxDiff(a[name],b[name])<2e-8,name);assert.ok(maxDiff(a.pressure,b.pressure)<2e-3);}
});
test('PRESSURA: invariant z reduces a nonlinear planar flow pressure to 2D',()=>{
 const size=32,{make}=grid(size),f=new HydrosFluidsPreview3D({size,u:make((x,y)=>.1*Math.sin(y*Math.PI/16)),v:make(x=>.1*Math.cos(x*Math.PI/16))});f.step(.01);const w=f.workReport().lastStep;assert.equal(w.pressureSpectral,w.substeps);assert.ok(w.pressureReducedAxes>=w.substeps);assert.ok(w.pressureTransformedCells<=size**2*w.substeps);assert.ok(f.diagnostics().maxDivergence<1e-10);
});
test('PRESSURA: obstacles and unsupported sizes retain the iterative solver',()=>{
 for(const size of [8,13]){const {n,make}=grid(size),solid=new Uint8Array(n);if(size===8)solid[0]=1;const f=new HydrosFluidsPreview3D({size,solid,u:make((x,y,z)=>.04*Math.sin(x+y+z))});f.step(.01);assert.ok(f.workReport().lastStep.pressureIterative>0);assert.equal(f.workReport().lastStep.pressureSpectral,0);assert.ok(f.diagnostics().maxDivergence<1e-5);assert.throws(()=>new HydrosFluidsPreview3D({size,solid,pressureSolver:'spectral'}),/spectral pressure requires/);}
 assert.throws(()=>new HydrosFluidsPreview3D({pressureSolver:'invalid'}),/unknown pressure solver/);
});
test('PRESSURA: a failed step does not publish fields or work metrics',()=>{
 const size=16,{make}=grid(size),f=new HydrosFluidsPreview3D({size,u:make((x,y)=>.4*Math.sin(y)),v:make(x=>.4*Math.sin(x))});f.step(.01);const s=f.snapshot(),w=f.workReport();assert.throws(()=>f.step(1,{maxSubsteps:1}),/budget/);assert.deepEqual(f.snapshot(),s);assert.deepEqual(f.workReport(),w);f.step(.01);assert.ok(f.diagnostics().maxDivergence<1e-10);
});
test('PRESSURA: zero RHS does not allocate spectral workspace; reduced dimensions allocate proportionally',()=>{
 const size=32,{make}=grid(size),opts={size,u:make((x,y)=>y===0?.12:.025)},f=new HydrosFluidsPreview3D(opts),ref=new HydrosFluidsPreview3D({...opts,pressureSolver:'iterative'});f.step(.01);ref.step(.01);assert.equal(f.workReport().ownedTypedArrayBytes,ref.workReport().ownedTypedArrayBytes);assert.equal(f.workReport().lastStep.pressureZeroRhs,1);
 const plan=new PeriodicPressurePlan3D(size,1/size),base=plan.bytes,{prev}=grid(size);assert.equal(base,size*8);const m=plan.checkpoint();plan.solve(make(x=>Math.cos(x*2*Math.PI/size)),prev);assert.equal(plan.bytes,base+3*size*8);plan.solve(make((x,y)=>Math.cos(x*2*Math.PI/size)+Math.cos(y*2*Math.PI/size)),prev);assert.equal(plan.bytes,base+3*(size+size**2)*8);plan.rollback(m);assert.equal(plan.bytes,base);
});
