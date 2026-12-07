import test from 'node:test';
import assert from 'node:assert/strict';
import {binary64Ticks as T,packResidualInteger as pack,unpackResidualInteger as unpack,compactResidualTicks as compact,expandResidualTicks as expand} from '../residuum.js';
import {HydrosResidualPopulation as P,createResidualBasisPool} from '../fluids-residuum.js';
import {HydrosVelocityMoments as M} from '../dispersio.js';
import {HydrosPressureRelaxation as R} from '../fluids-aequilibrium.js';
const m=(q,v=0)=>M.fromUniform(1,q,[v,0,0]);
const face=(a,b,g=1)=>({a,b,areaM2:1,distanceM:1,mobilityKgPerMPaS:g});
const cfg=(n=8,carry=false)=>({states:Array.from({length:n},(_,i)=>m(i===Math.floor(n/2)?2:1,i%3)),volumesM3:Array.from({length:n},(_,i)=>carry?[1,3,7][i%3]:1),interfaces:Array.from({length:n-1},(_,i)=>face(i,i+1,carry?.3:1)),pressureSlopePaM3PerKg:carry?.4:1,residualTransport:true,compactResidualBases:true,exactResidualGradients:true,residualCarry:carry});
const view=r=>r.snapshot().map(p=>p?[...p.weights()].map(([b,q])=>[b.moments.report().meanVelocityMps[0],q]):[]);
test('COMPACTIO: signed normalized integers and finite binary64 round trips',()=>{
 let seed=1n;for(let i=0;i<4096;i++){seed=(seed*1664525n+1013904223n)&((1n<<64n)-1n);const q=(seed|1n)<<BigInt(i%6200);assert.equal(unpack(pack(q)),q);assert.equal(unpack(pack(-q)),-q);assert.equal(pack(q)&65535n,BigInt(i%6200));}
 assert.equal(pack(0n),0n);assert.equal(unpack(0n),0n);assert.throws(()=>pack(1n<<65536n),RangeError);
 for(let i=0;i<2098;i++){const x=2**(i-1074),q=T(x);assert.equal(compact(q),x);assert.equal(expand(compact(q)),q);if(i>53){assert.equal(expand(compact(q+1n)),q+1n);assert.equal(typeof compact(q+1n),'bigint');}}
 assert.equal(compact(T(Number.MAX_VALUE)),Number.MAX_VALUE);assert.throws(()=>compact(-1n),RangeError);const q=(1n<<60n|1n)<<100n;assert.ok(compact(q)<0n);assert.equal(expand(compact(q)),q);assert.equal(compact(T(1)+1n),T(1)+1n);assert.throws(()=>compact(2n*T(Number.MAX_VALUE)),RangeError);
});
test('COMPACTIO: promote and demote without losing a single tick',()=>{
 const p=createResidualBasisPool(),a=P.fromMoments(m(1),p,true);assert.equal(a.storageReport().float64,1);const [left,part]=a.split(1n);assert.equal(left.massKg,1);assert.equal(left.massTicks,T(1)-1n);assert.equal(left.storageReport().integers,1);assert.equal(part.storageReport().float64,1);const b=left.merge(part);assert.equal(b.massTicks,T(1));assert.equal(b.storageReport().float64,1);assert.deepEqual([...a.weights()],[...b.weights()]);assert.equal(a.report().massProjectionResidualTicks,'0');
});
test('COMPACTIO: multi-basis order, mixed representations and detached audit',()=>{
 const pool=createResidualBasisPool(),a=P.fromMoments(m(1),pool,true),b=P.fromMoments(m(2,1),pool,false),c=a.merge(b),d=b.merge(a);assert.deepEqual([...c.weights()].map(x=>x[1]),[T(1),T(2)]);assert.deepEqual([...d.weights()].map(x=>x[1]),[T(2),T(1)]);assert.equal(c.storageReport().float64,3);const [l,r]=c.split(T(.25)+1n);assert.deepEqual([...l.merge(r).weights()],[...c.weights()]);const weights=c.weights();weights.clear();assert.equal(c.basisCount,2);assert.equal(c.report().massKg,3);assert.throws(()=>P.fromMoments(m(1),pool,'yes'),RangeError);
});
for(const carry of [false,true])test(`COMPACTIO: exact differential evolution (${carry?'carry':'no carry'})`,()=>{
 const config=cfg(8,carry),a=new R(config),b=new R({...config,compactResidualStorage:true});const steps=carry?512:16384;
 for(let i=0;i<steps;i++){const dt=carry?[.1,.125,.25,.03125][i%4]:.125;assert.deepEqual(a.step(dt),b.step(dt));if(i%64===0){assert.deepEqual(view(a),view(b));assert.deepEqual(a.residualRequests(),b.residualRequests());}}
 assert.deepEqual(view(a),view(b));assert.deepEqual(a.residualRequests(),b.residualRequests());assert.equal(b.snapshot().reduce((s,p)=>s+(p?.massTicks??0n),0n),T(9));
});
test('COMPACTIO: packed signed carry and atomic overflow',()=>{
 const a=new R({...cfg(2,true),states:[m(Number.MIN_VALUE),null],volumesM3:[1,1],interfaces:[face(0,1,.75)],pressureSlopePaM3PerKg:1,compactResidualStorage:true});a.step(1);a.step(1);a.step(1);const [f]=a.residualRequests();assert.equal(f.numerator*4n,-f.denominator);const before=a.snapshot(),pending=a.residualRequests();assert.throws(()=>a.step(2),RangeError);assert.deepEqual(a.snapshot(),before);assert.deepEqual(a.residualRequests(),pending);a.step(1);assert.deepEqual(a.residualRequests(),[]);assert.throws(()=>new R({...cfg(),residualTransport:false,compactResidualStorage:true}),RangeError);
});
test('COMPACTIO: optional noncrossing carry prevents two-cell one-tick oscillation',()=>{
 const config={...cfg(2,true),states:[m(Number.MIN_VALUE),null],volumesM3:[1,1],interfaces:[face(0,1,.75)],pressureSlopePaM3PerKg:1,compactResidualStorage:true,residualCarryNonCrossing:true};
 const a=new R(config);for(let i=0;i<8;i++){assert.equal(a.step(1).carriedTicks,0n);assert.deepEqual(a.snapshot().map(p=>p?.massTicks??0n),[1n,0n]);}const [f]=a.residualRequests();assert.equal(f.numerator,6n*f.denominator);
 const b=new R({...config,maxResidualRequestTicks:1n});b.step(1);const before=b.snapshot(),requests=b.residualRequests();assert.throws(()=>b.step(1),/deferred request budget/);assert.deepEqual(b.snapshot(),before);assert.deepEqual(b.residualRequests(),requests);
 assert.throws(()=>new R({...config,residualCarry:false}),RangeError);assert.throws(()=>new R({...config,maxResidualRequestTicks:0n}),RangeError);
});
test('COMPACTIO: noncrossing extras can still execute without reversing tentative gradient',()=>{
 const a=new R({...cfg(2,true),states:[m(2),m(1)],volumesM3:[1,1],interfaces:[face(0,1,.5)],pressureSlopePaM3PerKg:1,compactResidualStorage:true,residualCarryNonCrossing:true});a.step(Number.MIN_VALUE);assert.equal(a.step(Number.MIN_VALUE).carriedTicks,1n);assert.deepEqual(a.snapshot().map(p=>p.massTicks),[T(2)-1n,T(1)+1n]);
});
test('COMPACTIO: budget refusal leaves simultaneous physical candidates uncommitted',()=>{
 const a=new R({...cfg(4,true),states:[m(Number.MIN_VALUE),null,m(2),m(1)],volumesM3:[1,1,1,1],interfaces:[face(0,1,.75),face(2,3,.75)],pressureSlopePaM3PerKg:1,compactResidualStorage:true,residualCarryNonCrossing:true,maxResidualRequestTicks:1n});
 a.step(1);const before=a.snapshot(),requests=a.residualRequests(),active=a.inspect().activeInterfaces;assert.throws(()=>a.step(1),/deferred request budget/);assert.deepEqual(a.snapshot(),before);assert.deepEqual(a.residualRequests(),requests);assert.equal(a.inspect().activeInterfaces,active);
});
test('COMPACTIO: guarded carry agrees in local and full scans with irregular volumes',()=>{
 const config={...cfg(8,true),compactResidualStorage:true,residualCarryNonCrossing:true};const a=new R(config),b=new R({...config,localReduction:false});
 for(let i=0;i<256;i++){const dt=[.1,.125,.25,.03125][i%4];a.step(dt);b.step(dt);assert.deepEqual(view(a),view(b));assert.deepEqual(a.residualRequests(),b.residualRequests());}assert.equal(a.snapshot().reduce((s,p)=>s+(p?.massTicks??0n),0n),T(9));
});
