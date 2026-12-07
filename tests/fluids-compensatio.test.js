import test from 'node:test';
import assert from 'node:assert/strict';
import {HydrosVelocityMoments as M} from '../dispersio.js';
import {HydrosResidualPopulation as P,createResidualBasisPool as pool,residualShapeKey as key} from '../fluids-residuum.js';
import {HydrosPressureRelaxation as R} from '../fluids-aequilibrium.js';
import {binary64Ticks as encode} from '../residuum.js';
const uniform=m=>M.fromUniform(1,m,[1,0,0]);
const audit=states=>{const out=new Map();for(const m of states)if(m)for(const [b,q] of m.weights()){const k=key(b.moments);out.set(k,(out.get(k)??0n)+q);}return out;};
const config=(n,heterogeneous=false)=>({volumesM3:Array(n).fill(1),states:Array.from({length:n},(_,i)=>heterogeneous?M.fromUniform(1,1,[i%3,0,0]):uniform(1)),interfaces:Array.from({length:n-1},(_,i)=>({a:i,b:i+1,areaM2:1,distanceM:1,mobilityKgPerMPaS:1})),pressureSlopePaM3PerKg:1,residualTransport:true});
test('COMPENSATIO: exact specific tensors identify scaled equivalent populations',()=>{
 const a=M.fromSamples([-1,0,0,1,0,0],1),b=M.fromSamples([-1,0,0,1,0,0],2),c=M.fromSamples([-1,0,0,1,0,0],2.0000000000000004);
 assert.equal(key(a),key(b));assert.equal(key(a),key(c));assert.notEqual(key(a),key(M.fromSamples([-1,0,0,1.000000000000001,0,0],1)));
 const p=pool(),x=P.fromMoments(a,p).merge(P.fromMoments(b,p));assert.equal(x.basisCount,1);assert.equal(x.massTicks,encode(6));assert.equal(x.report().unresolvedKineticJ,3);assert.equal(x.report().massKg,6);
});
test('COMPENSATIO: pool bounded and isolated; distinct shapes remain distinct',()=>{
 const p=pool(1),q=pool(1),a=uniform(1),b=M.fromUniform(1,1,[2,0,0]);assert.equal(p.intern(a),p.intern(uniform(2)));assert.notEqual(p.intern(a),q.intern(a));assert.notEqual(p.intern(b),p.intern(b));assert.equal(p.size(),1);
 const x=P.fromMoments(a,p).merge(P.fromMoments(b,p));assert.equal(x.basisCount,2);
});
test('COMPENSATIO: homogeneous reference and compact modes match exact masses for 256 steps',()=>{
 const cfg=config(128),a=new R(cfg),b=new R({...cfg,compactResidualBases:true});for(const s of [a,b])s.setCell(64,uniform(2));const initial=audit(b.snapshot());
 for(let t=0;t<256;t++){a.step(.125);b.step(.125);assert.deepEqual(a.snapshot().map(m=>m.massTicks),b.snapshot().map(m=>m.massTicks));}
 assert.deepEqual(audit(a.snapshot()),initial);assert.deepEqual(audit(b.snapshot()),initial);assert.ok(b.snapshot().every(m=>m.basisCount===1));assert.equal(b.inspect().internedBases,1);
 for(const m of b.snapshot()){const r=m.report();assert.equal(r.meanVelocityMps[0],1);assert.equal(r.unresolvedKineticJ,0);}
});
test('COMPENSATIO: heterogeneous shapes preserve closed extensive classes and exact masses',()=>{
 const cfg=config(24,true),a=new R(cfg),b=new R({...cfg,compactResidualBases:true});for(const s of [a,b])s.setCell(12,uniform(2));const initial=audit(b.snapshot());
 for(let t=0;t<64;t++){a.step(.125);b.step(.125);assert.deepEqual(a.snapshot().map(m=>m.massTicks),b.snapshot().map(m=>m.massTicks));}
 assert.deepEqual(audit(a.snapshot()),initial);assert.deepEqual(audit(b.snapshot()),initial);assert.ok(b.snapshot().every(m=>m.basisCount<=3));
 // Tick apportionment order can change microscopic class weights per cell.
 for(let i=0;i<24;i++){const x=a.sampleCell(i).moments.report(),y=b.sampleCell(i).moments.report();assert.ok(Math.abs(x.totalKineticJ-y.totalKineticJ)<1e-12);}
});
test('COMPENSATIO: one-basis fast split retains sub-ULP exact debit',()=>{
 const a=P.fromMoments(uniform(1)),q=encode(1e-17),[l,r]=a.split(q);assert.equal(l.massTicks+r.massTicks,a.massTicks);assert.equal(l.massKg,1);assert.equal(r.massTicks,q);assert.equal(l.merge(r).massTicks,a.massTicks);assert.throws(()=>new R({...config(2),residualTransport:false,compactResidualBases:true}),RangeError);
});
