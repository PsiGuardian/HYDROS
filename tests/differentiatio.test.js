import test from 'node:test';
import assert from 'node:assert/strict';
import {partitionBox,partitionInteger} from '../differentiatio.js';
test('DIF-06: rational seam closes under floating point roundoff without moving material centre outside tolerance',()=>{
 for(const pos of [0,.25,.5,-.5,123.456,-123.456])for(let d=2;d<=100;d++)for(let n=1;n<d;n++){
  const ratio={numerator:n,denominator:d},axis=n%3,p=[pos,pos,pos],half=[.125,.25,.5],b=partitionBox(p,half,axis,ratio);
  const span=b.leftHalf[axis]+b.rightHalf[axis],sep=b.right[axis]-b.left[axis];
  assert.ok(sep<=span&&span-sep<=1e-10);assert.ok(Math.abs(b.left[axis]*(n/d)+b.right[axis]*(1-n/d)-pos)<=1e-10);
  assert.deepEqual(partitionInteger(d*123456789,ratio),[n*123456789,(d-n)*123456789]);
 }
});
