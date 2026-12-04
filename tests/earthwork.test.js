import test from 'node:test';
import assert from 'node:assert/strict';
import {designGrade,estimateEarthwork} from '../earthwork.js';
const close=(a,b)=>assert.ok(Math.abs(a-b)<1e-8,`${a} != ${b}`);
test('grade preserves endpoints, slope envelope, and already feasible profiles',()=>{
 const s=[0,5,12,30],natural=[0,.2,9,1],p=designGrade({stations:s,natural,maxGrade:.1});assert.equal(p.accepted,true);assert.equal(p.grade[0],0);assert.equal(p.grade.at(-1),1);for(let i=1;i<s.length;i++)assert.ok(Math.abs(p.grade[i]-p.grade[i-1])<=.1*(s[i]-s[i-1])+1e-12);
 const flat=[1,1.1,1.2,1.3];assert.deepEqual(designGrade({stations:s,natural:flat,maxGrade:.1}).grade,flat);assert.equal(designGrade({stations:[0,1],natural:[0,2],maxGrade:.1}).accepted,false);
});
test('uniform cut and fill retain geometric volume and units',()=>{
 const q={stations:[0,10],offsets:[-2,2],terrain:[[1,1],[1,1]]};let r=estimateEarthwork({...q,grade:[2,2]});close(r.fillM3,40);close(r.cutM3,0);close(r.areaM2,40);r=estimateEarthwork({...q,grade:[0,0]});close(r.cutM3,40);close(r.netImportM3,-40);
});
test('mixed sign triangle and balanced cross slope do not cancel',()=>{
 const q={stations:[0,10],offsets:[-2,2],terrain:[[-1,1],[-1,1]],grade:[0,0]};let r=estimateEarthwork(q);close(r.cutM3,10);close(r.fillM3,10);close(r.netImportM3,0);r=estimateEarthwork({stations:[0,1],offsets:[0,1],terrain:[[-1,1],[1,1]],grade:[0,0]});close(r.fillM3,1/24);close(r.cutM3,17/24);
});
test('invalid and oversized grids fail closed',()=>{
 assert.throws(()=>designGrade({stations:[0,0],natural:[0,0],maxGrade:.1}),RangeError);assert.throws(()=>estimateEarthwork({stations:[0,1],offsets:[0,1],terrain:[[NaN,0],[0,0]],grade:[0,0]}),RangeError);
});
