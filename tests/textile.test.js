import test from 'node:test';
import assert from 'node:assert/strict';
import {relaxTextile} from '../textile.js';
import {loadCapability} from '../plugin.js';

const close=(a,b,tol=1e-10)=>assert.ok(Math.abs(a-b)<tol,a+' vs '+b);
const patch={positions:[0,0,0, 1,0,0, 0,1,0],triangles:[0,1,2],dt:0};

test('TXT-01: isolated ABI, replay and fresh result',async()=>{
  const solve=await loadCapability('textile.relaxTextile');
  assert.equal(solve,relaxTextile);
  const x={positions:new Float32Array(patch.positions),triangles:new Uint16Array(patch.triangles)};
  const original=structuredClone(x);
  const first=solve(x);
  assert.deepEqual(x,original);
  assert.deepEqual(first,solve(x));
  assert.ok(first.positions instanceof Float64Array);
  close(first.positions[1],-9.81/1800);
  close(first.maxStrain,0);
  first.positions[1]=0;
  assert.notDeepEqual(first,solve(x));
});

test('TXT-02: no change under rigid translation and rotation without gravity',()=>{
  const positions=[1,2,3, 1,3,3, 0,2,3];
  const r=relaxTextile({...patch,positions,rest:patch.positions});
  assert.deepEqual([...r.positions],positions);
  close(r.maxStrain,0);
});

test('TXT-03: finite extension corrected and collapsed link recovered',()=>{
  for(const x of [0,1.8]){
    const input={...patch,pins:[0,2],positions:[0,0,0,x,0,0,0,1,0],rest:patch.positions};
    const noGain=relaxTextile({...input,stiffness:0});
    close(noGain.maxStrain,Math.abs(1-x));
    const r=relaxTextile({...input,stiffness:1});
    close(r.maxStrain,0);
    assert.deepEqual([...r.positions],patch.positions);
  }
});

test('TXT-04: symmetric seam, pinned endpoint and incompatible constraints',()=>{
  const input={positions:[0,1,0, 2,1,0],triangles:[],seams:[0,1],dt:0};
  const r=relaxTextile(input);
  close(r.maxGap,0);
  assert.deepEqual([...r.positions],[1,1,0,1,1,0]);
  const pinned=relaxTextile({...input,pins:[0]});
  close(pinned.maxGap,0);
  close(pinned.positions[3],0);
  const blocked=relaxTextile({...input,pins:[0,1],planes:[0,0,1,0,2]});
  close(blocked.maxGap,2);
  close(blocked.maxPenetration,1);
  assert.deepEqual([...blocked.positions],input.positions);
});

test('TXT-05: free fall, pinned edge and local layer clearance',()=>{
  const base={...patch,pins:[1,2],dt:.05,gravity:[0,0,-9.81]};
  const r=relaxTextile(base);
  assert.ok(r.positions[2]<0);
  const held=relaxTextile({...base,planes:[0,0,0,1,.003]});
  assert.ok(held.positions[2]>=.003);
  const isolated=relaxTextile({...base,triangles:[],planes:[0,0,0,1,.003]});
  close(isolated.positions[2],.003);
  close(held.maxPenetration,0);
  assert.deepEqual([...held.positions].slice(3),patch.positions.slice(3));
});

test('TXT-06: explicit residual when two layers prohibit a seam',()=>{
  const r=relaxTextile({positions:[0,0,0,0,0,0],triangles:[],seams:[0,1],
    planes:[0,-1,0,0,-.01,1,1,0,0,.03],dt:0});
  close(r.maxGap,.02);
  close(r.maxPenetration,0);
});

test('TXT-07: shared triangles with redundant faces introduce no extra weighting',()=>{
  const input={...patch,positions:[.2,0,0,1,0,0,0,1,0],rest:patch.positions,iterations:1};
  assert.deepEqual(relaxTextile(input),relaxTextile({...input,triangles:[0,1,2,1,0,2]}));
});

test('TXT-08: reject malformed data and excessive work without committing',()=>{
  for(const invalid of [{positions:[1,2]},{positions:[NaN,0,1]},{positions:[]},
    {triangles:[0,1,0]},{triangles:[-1,1,0]},{triangles:[1,3,0]},
    {rest:[1,2,3]},{seams:[1,0,0]},{planes:[0,0,0,0,0]},{planes:[0,0,0,1,Infinity]},
    {gravity:['1',0,0]},{pins:[.5]},{dt:-1},{iterations:65},{stiffness:2},
    {seamStiffness:NaN},{positions:new Float32Array(65537*3)}]){
    const input={...patch,...invalid},copy=structuredClone(input);
    assert.throws(()=>relaxTextile(input),RangeError);
    assert.deepEqual(input,copy);
  }
});
