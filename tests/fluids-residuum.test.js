import test from 'node:test';
import assert from 'node:assert/strict';
import {binary64Ticks as encode,ticksBinary64 as decode,HydrosResidualSum as S} from '../residuum.js';
import {HydrosResidualPopulation as P} from '../fluids-residuum.js';
import {HydrosVelocityMoments as M} from '../dispersio.js';
import {createMomentFluxPlan as plan} from '../fluids-fluxus.js';
import {HydrosPressureRelaxation as R} from '../fluids-aequilibrium.js';
const mass=(m,v=[1,0,0])=>M.fromUniform(1,m,v);
const audit=states=>{const out=new Map();for(const m of states)if(m)for(const [b,q] of m.weights())out.set(b,(out.get(b)??0n)+q);return out;};
const config=n=>({volumesM3:Array(n).fill(1),states:Array.from({length:n},()=>mass(1)),interfaces:Array.from({length:n-1},(_,i)=>({a:i,b:i+1,areaM2:1,distanceM:1,mobilityKgPerMPaS:1})),pressureSlopePaM3PerKg:1});
test('RESIDUUM: exact binary64 round trips including subnormal and maximum',()=>{
 for(const x of [0,Number.MIN_VALUE,2**-1022,1,-1,1e-17,-1e200,Number.MAX_VALUE,...Array.from({length:2098},(_,i)=>2**(i-1074))])assert.equal(decode(encode(x)),x);
 const q=encode(1),ulp=encode(2**-52);assert.equal(decode(q+ulp/2n),1);assert.equal(decode(q+ulp+ulp/2n),1+2*2**-52);assert.throws(()=>decode(2n*encode(Number.MAX_VALUE)),RangeError);assert.throws(()=>encode(NaN),RangeError);
});
test('RESIDUUM: scalar vector tensor exact signed accumulation and detached views',()=>{
 const small=1e-17,a=new S(Array(10).fill(1));let s=a;for(let i=0;i<1000;i++)s=s.add(Array.from({length:10},(_,k)=>k%2?-small:small));
 assert.equal(s.exactTicks()[0],encode(1)+1000n*encode(small));assert.equal(s.exactTicks()[9],encode(1)-1000n*encode(small));assert.deepEqual(a.exactTicks(),Array(10).fill(encode(1)));const r=s.report();for(let i=0;i<10;i++)assert.equal(encode(r.rounded[i])+BigInt(r.residualTicks[i]),s.exactTicks()[i]);assert.throws(()=>a.add(Array(10).fill(Infinity)),RangeError);
});
test('RESIDUUM: sub-ULP paired transfer retains complete population weights',()=>{
 const a=P.fromMoments(M.fromSamples([3,1,0,-3,1,0],.5)),b=P.fromMoments(mass(1,[-1,0,0])),before=[a,b];const p=plan(2,[{from:0,to:1,rateKgPerS:1e-17}]);
 const r=p.stepResidualSparse(i=>before[i],1),after=[r.updates.get(0),r.updates.get(1)];assert.equal(after[0].massKg,1);assert.equal(after[1].massKg,1);assert.equal(after[0].massTicks,encode(1)-encode(1e-17));assert.equal(after[1].massTicks,encode(1)+encode(1e-17));assert.deepEqual(audit(after),audit(before));assert.equal(after[1].basisCount,2);
});
test('RESIDUUM: multiple donors preserve every immutable distribution and no forwarding',()=>{
 let states=[P.fromMoments(mass(2)),P.fromMoments(M.fromSamples([1,3,5,-2,4,0],1)),P.fromMoments(mass(1,[-1,2,-3]))];const initial=audit(states);
 const p=plan(3,[{from:0,to:1,rateKgPerS:.125},{from:0,to:2,rateKgPerS:.125},{from:1,to:0,rateKgPerS:.125},{from:2,to:0,rateKgPerS:.125}]);
 for(let t=0;t<100;t++){const {updates}=p.stepResidualSparse(i=>states[i],.5);states=states.map((m,i)=>updates.get(i)??m);assert.deepEqual(audit(states),initial);for(const m of states)assert.ok(m.report().unresolvedKineticJ>=0);}
 const q=plan(3,[{from:0,to:1,rateKgPerS:1},{from:1,to:2,rateKgPerS:1}]);assert.throws(()=>q.stepResidualSparse(i=>[P.fromMoments(mass(1)),null,null][i],1),RangeError);
});
test('RESIDUUM: historical refusal at step 18 versus 256 exact-ledger steps',()=>{
 const cfg=config(128),a=new R(cfg),b=new R({...cfg,residualTransport:true});for(const s of [a,b])s.setCell(64,mass(2));
 for(let i=0;i<17;i++)a.step(.125);assert.throws(()=>a.step(.125),/unrepresentable debit/);
 const initial=audit(b.snapshot());for(let i=0;i<256;i++)b.step(.125);assert.deepEqual(audit(b.snapshot()),initial);assert.equal(b.snapshot().reduce((s,m)=>s+m.massTicks,0n),encode(129));assert.ok(b.snapshot().some(m=>m.massTicks!==encode(m.massKg)));
});
test('RESIDUUM: local and full scans retain identical exact weights in each cell',()=>{
 const cfg=config(16),a=new R({...cfg,residualTransport:true}),b=new R({...cfg,residualTransport:true,localReduction:false});for(const s of [a,b])s.setCell(8,mass(2));
 for(let i=0;i<48;i++){a.step(.125);b.step(.125);assert.deepEqual(a.snapshot().map(m=>m.massTicks),b.snapshot().map(m=>m.massTicks));}
 assert.deepEqual(a.snapshot().map(m=>[...m.weights()].map(([k,q])=>q)),b.snapshot().map(m=>[...m.weights()].map(([k,q])=>q)));
 const before=a.snapshot();assert.throws(()=>a.step(2),RangeError);assert.deepEqual(a.snapshot(),before);
});
