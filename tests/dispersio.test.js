import test from 'node:test';
import assert from 'node:assert/strict';
import {HydrosVelocityMoments as M} from '../dispersio.js';
const near=(a,b,tol=2e-12)=>assert.ok(Math.abs(a-b)<=tol*Math.max(1,Math.abs(a),Math.abs(b)),`${a} != ${b}`);
const compare=(a,b)=>{for(const k of Object.keys(a)){if(Array.isArray(a[k]))a[k].forEach((v,i)=>near(v,b[k][i]));else near(a[k],b[k]);}};
test('DISPERSIO: CODEX example preserves mass, momentum and 52 J',()=>{
 const a=M.fromSamples([0,0,0,2,0,0]),b=M.fromSamples([6,0,0,8,0,0]);const r=a.merge(b).report();
 assert.equal(r.massKg,4);assert.deepEqual(r.momentumKgMps,[16,0,0]);assert.equal(r.resolvedKineticJ,32);assert.equal(r.unresolvedKineticJ,20);assert.equal(r.totalKineticJ,52);
});
test('DISPERSIO: weighted tensor matches direct independent two-pass oracle',()=>{
 const v=Array.from({length:300},(_,i)=>Math.sin(i*1.17)*5),w=Array.from({length:100},(_,i)=>1+i%7);
 const a=M.fromSamples(v,w).report(),mass=w.reduce((x,y)=>x+y),mean=[0,1,2].map(d=>w.reduce((s,x,i)=>s+x*v[3*i+d],0)/mass);
 [[0,0],[1,1],[2,2],[0,1],[0,2],[1,2]].forEach(([i,j],k)=>near(a.dispersionKgM2ps2[k],w.reduce((s,x,l)=>s+x*(v[3*l+i]-mean[i])*(v[3*l+j]-mean[j]),0)));
 near(a.totalKineticJ,w.reduce((s,x,i)=>s+.5*x*(v[3*i]**2+v[3*i+1]**2+v[3*i+2]**2),0));
 const l=M.fromSamples(v.slice(0,120),w.slice(0,40)),m=M.fromSamples(v.slice(120,210),w.slice(40,70)),r=M.fromSamples(v.slice(210),w.slice(70));compare(a,l.merge(m).merge(r).report());compare(a,l.merge(m.merge(r)).report());
});
test('DISPERSIO: opposite motions retain internal kinetic energy at zero mean',()=>{const r=M.fromSamples([3,0,0,-3,0,0],2).report();assert.equal(r.resolvedKineticJ,0);assert.equal(r.unresolvedKineticJ,18);assert.equal(r.totalKineticJ,18);});
test('DISPERSIO: common signed permutations, translation and damping match dense samples',()=>{
 const v=[3,2,1,-1,2,4,0,6,9,7,1,-4],w=[1,3,2,4];const a=M.fromSamples(v,w);
 for(const axes of [[1,2,3],[-2,3,1],[3,-1,-2],[-1,-2,-3]])for(const scale of [0,.5,-2,1]){
  const delta=[4,-2,1],out=v.map((_,k)=>{const a=axes[k%3];return scale*Math.sign(a)*v[k-k%3+Math.abs(a)-1]+delta[k%3];});compare(a.transform({axes,scale,delta}).report(),M.fromSamples(out,w).report());
 }
});
test('DISPERSIO: centred moments retain small dispersion at large common offset',()=>{const r=M.fromSamples([1e12,0,0,1e12+2,0,0]).report();assert.equal(r.unresolvedKineticJ,1);assert.equal(r.rmsDeviationMps,1);});
test('DISPERSIO: detached reports and validation',()=>{const a=M.fromSamples([1,2,3]);a.report().meanVelocityMps[0]=100;assert.equal(a.report().meanVelocityMps[0],1);for(const [v,w] of [[[],1],[[1,2],1],[[1,2,3],0],[[1,2,NaN],1],[[1,2,3],[]],[[1e200,0,0],1]])assert.throws(()=>M.fromSamples(v,w),RangeError);assert.throws(()=>a.merge(a),RangeError);assert.throws(()=>a.transform({axes:[1,1,3]}),RangeError);assert.throws(()=>a.transform({scale:Infinity}),RangeError);assert.throws(()=>a.transform({delta:[1e200,0,0]}),RangeError);});
