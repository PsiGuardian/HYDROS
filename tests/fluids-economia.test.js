import test from 'node:test';
import assert from 'node:assert/strict';
import {binary64Ticks as T,ticksBinary64 as F,compactResidualTicks as C,packResidualInteger as pack,expandResidualTicks as expand} from '../residuum.js';
import {HydrosVelocityMoments as M} from '../dispersio.js';
import {HydrosResidualPopulation as P,createResidualBasisPool} from '../fluids-residuum.js';
import {HydrosPressureRelaxation as R} from '../fluids-aequilibrium.js';
const m=(x,v=0)=>M.fromUniform(1,x,[v,0,0]);
const ref=q=>{const f=F(q);return T(f)===q?f:(q&65535n)!==0n?q:-pack(q);};
test('ECONOMIA: fast mass codec retains canonical storage including projection overflow',()=>{
 let seed=123n;const cases=[0n,1n,2n**53n,2n**69n-1n,2n**69n,2n**69n+1n,T(Number.MAX_VALUE),T(Number.MAX_VALUE)+(1n<<2044n)-1n];
 for(let i=0;i<5000;i++){seed=(seed*1664525n+1013904223n)&((1n<<64n)-1n);cases.push((seed|1n)<<BigInt(i%2033));}
 for(const q of cases){assert.equal(C(q),ref(q));assert.equal(expand(C(q)),q);assert.equal(C(q,F(q)),ref(q));}
 for(const q of [T(Number.MAX_VALUE)+(1n<<2044n),2n*T(Number.MAX_VALUE)])assert.throws(()=>C(q),RangeError);
});
test('ECONOMIA: mixed population merge preserves insertion order, exact class weights and immutable inputs',()=>{
 const pool=createResidualBasisPool();
 for(const compact of [false,true])for(const otherCompact of [false,true]){
  const a=P.fromMoments(m(1,1),pool,compact),b=P.fromMoments(m(2,2),pool,compact),c=P.fromMoments(m(3,3),pool,otherCompact),d=P.fromMoments(m(4,2),pool,otherCompact);
  const x=a.merge(b),y=c.merge(d),before=x.weights(),beforeY=y.weights(),z=x.merge(y),expected=new Map(before);
  for(const [k,q] of beforeY)expected.set(k,(expected.get(k)??0n)+q);
  assert.deepEqual([...z.weights()],[...expected]);assert.deepEqual(x.weights(),before);assert.deepEqual(y.weights(),beforeY);
  for(const q of [1n,T(.25)+1n,T(9),z.massTicks-1n]){const [l,r]=z.split(q);assert.equal(l.massTicks,z.massTicks-q);assert.equal(r.massTicks,q);const merged=l.merge(r);assert.deepEqual(merged.weights(),expected);assert.deepEqual(z.weights(),expected);}
 }
});
test('ECONOMIA: active order cache remains exact across dense, sparse and empty frontiers',()=>{
 const n=10,states=Array.from({length:n},(_,i)=>m(1+i%2,i%3)),interfaces=Array.from({length:n-1},(_,i)=>({a:i,b:i+1,areaM2:1,distanceM:1,mobilityKgPerMPaS:.5}));
 const cfg={states,interfaces,volumesM3:Array(n).fill(1),pressureSlopePaM3PerKg:1,residualTransport:true,exactResidualGradients:true,compactResidualStorage:true,compactResidualBases:true,residualCarry:true};
 const a=new R(cfg),b=new R({...cfg,localReduction:false}),view=r=>r.snapshot().map(p=>p&&[...p.weights()].map(([k,q])=>[k.moments.report().meanVelocityMps,q]));
 for(let t=0;t<200;t++){
  if(t===40||t===120)for(let i=0;i<n;i++)for(const r of [a,b])r.setCell(i,m(1,i%3));
  if(t===60||t===140)for(const r of [a,b])r.setCell(4,m(2,2));
  a.step(.25);b.step(.25);assert.deepEqual(view(a),view(b));assert.deepEqual(a.residualRequests(),b.residualRequests());
 }
});
