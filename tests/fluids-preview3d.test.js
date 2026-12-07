import {test} from 'node:test';
import assert from 'node:assert/strict';
import {HydrosFluidsPreview3D,FLUIDS_PREVIEW_3D_STATUS} from '../fluids-preview3d.js';
const size=8,n=size**3,ones=()=>Array(n).fill(1);
test('three-dimensional uniform transport and forcing',()=>{const f=new HydrosFluidsPreview3D({size,u:ones(),v:ones(),w:ones(),acceleration:[0,0,2]});const d=f.step(.01);assert.ok(d.maxDivergence<1e-8);assert.ok(f.snapshot().w.every(x=>Math.abs(x-1.02)<1e-9));});
test('three dimensional non-solenoidal input is projected',()=>{const f=new HydrosFluidsPreview3D({size,u:Array.from({length:n},(_,k)=>Math.sin(k)),v:Array.from({length:n},(_,k)=>Math.cos(k/7)),w:Array.from({length:n},(_,k)=>Math.sin(k/11))});assert.ok(f.diagnostics().maxDivergence<1e-5);assert.ok(f.step(.01).maxDivergence<1e-5);});
test('voxel obstacle blocks all six normal faces',()=>{const solid=Array(n).fill(0);solid[0]=1;const f=new HydrosFluidsPreview3D({size,solid,u:ones(),v:ones(),w:ones()});f.step(.01);const s=f.snapshot();for(const [a,i] of [[s.u,7],[s.v,56],[s.w,448]]){assert.equal(a[0],0);assert.equal(a[i],0);}assert.ok(f.diagnostics().maxDivergence<1e-5);});
test('passive marker volume retained under periodic transport',()=>{const f=new HydrosFluidsPreview3D({size,u:ones(),v:ones(),w:ones(),marker:Array.from({length:n},(_,k)=>k<64?1:0)});const m=f.diagnostics().markerVolume;assert.ok(Math.abs(f.step(.03).markerVolume-m)<1e-12);assert.ok(f.snapshot().marker.some((x,k)=>k>=64&&x>0));});
test('step failure leaves state unchanged; status is honest',()=>{const f=new HydrosFluidsPreview3D({size,u:ones()});const s=f.snapshot();assert.throws(()=>f.step(1,{maxSubsteps:1}),/budget/);assert.deepEqual(f.snapshot(),s);assert.equal(FLUIDS_PREVIEW_3D_STATUS.freeSurface,'passive-marker-only');});
