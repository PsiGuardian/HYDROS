import test from 'node:test';
import assert from 'node:assert/strict';
import {binary64Ticks as T,compactResidualTicks as compact,residualStorageDyadic as view,residualDyadicNormalize as norm,residualDyadicAdd as add,residualDyadicSubtract as sub,residualDyadicMultiply as mul,residualDyadicCompare as cmp,residualDyadicGradient as grad,prepareResidualRatio as ratio,applyResidualRatio as ref,applyResidualDyadicRatio as apply,compactResidualRequest as pack,expandResidualRequest as unpack,exactResidualFloatSum as sum} from '../residuum.js';
import {HydrosVelocityMoments as M} from '../dispersio.js';
import {HydrosPressureRelaxation as R} from '../fluids-aequilibrium.js';
import {HydrosResidualPopulation as P,createResidualBasisPool} from '../fluids-residuum.js';
const expand=x=>x.mantissa<<x.exponent;
const m=x=>M.fromUniform(1,x,[0,0,0]);
const face=(a,b,g=1)=>({a,b,areaM2:1,distanceM:1,mobilityKgPerMPaS:g});
let seed=1234567n;const rand=()=>seed=(seed*1664525n+1013904223n)&((1n<<64n)-1n);
test('OPERATIO: signed dyadic arithmetic and normalized operands agree with integer oracle',()=>{
 for(let i=0;i<4096;i++){
  const a=(rand()-(1n<<63n))<<BigInt(i%1075),b=(rand()-(1n<<63n))<<BigInt(i%113),x=norm(a),y=norm(b);
  assert.equal(expand(x),a);assert.equal(expand(y),b);if(x.mantissa)assert.equal(x.mantissa&1n,1n);
  assert.equal(expand(add(x,y)),a+b);assert.equal(expand(sub(x,y)),a-b);assert.equal(expand(mul(x,y)),a*b);assert.equal(cmp(x,y),a<b?-1:a>b?1:0);
  assert.equal(expand(grad(x,y,7n,3n)),7n*a-3n*b);
 }
});
test('OPERATIO: compact storage gradients and exact quotient/remainder agree with reference',()=>{
 const inputs=[0n,1n,T(1),T(1)-1n,T(1)+1n,T(Number.MAX_VALUE),(1n<<60n|1n)<<100n,T(Number.MIN_VALUE)];
 for(let i=0;i<3000;i++)inputs.push((rand()|1n)<<BigInt(i%1950));
 for(let i=0;i<inputs.length;i++){
  const a=inputs[i],b=inputs[(i+7)%inputs.length],x=view(compact(a)),y=view(compact(b));
  assert.equal(expand(x),a);assert.equal(expand(y),b);
  const d=grad(x,y,3n,5n),n=d.mantissa<0n?-d.mantissa:d.mantissa;
  for(const r of [ratio(1n,1n<<BigInt(i%2200)),ratio(7n,3n<<BigInt(i%50))])assert.deepEqual(apply({...d,mantissa:n},r),ref(n<<d.exponent,r));
 }
});
test('OPERATIO: exact float sum certifies both accepted and rejected operations',()=>{
 const vals=[0,Number.MIN_VALUE,2**-1022,1,-1,1e-30,-1e-30,2**53,Number.MAX_VALUE,-Number.MAX_VALUE];
 for(const a of vals)for(const b of vals){const s=sum(a,b);if(s!==null)assert.equal(T(s),T(a)+T(b));else if(Number.isFinite(a+b))assert.notEqual(T(a+b),T(a)+T(b));}
 assert.equal(sum(1,1e-30),null);assert.equal(sum(1,-1),0);
});
test('OPERATIO: single basis exact Float64 path and residual fallback preserve storage and weights',()=>{
 const pool=createResidualBasisPool(),a=P.fromMoments(m(2),pool,true),b=P.fromMoments(m(1),pool,true),c=a.merge(b);
 assert.equal(c.storageReport().float64,1);assert.equal(c.massTicks,T(3));const [l,r]=c.split(T(1));assert.equal(l.massTicks,T(2));assert.equal(r.massTicks,T(1));assert.equal(l.storageReport().float64,1);assert.ok(l.massEquals(a));
 const [x,y]=a.split(1n);assert.equal(x.massTicks,T(2)-1n);assert.equal(x.storageReport().integers,1);assert.ok(x.merge(y).massEquals(a));assert.ok(!a.massEquals(x));
});
test('OPERATIO: signed request codec preserves dense and sparse values',()=>{
 for(let i=0;i<4096;i++){const n=(rand()|1n)<<BigInt(i%2200);assert.equal(unpack(pack(n)),n);assert.equal(unpack(pack(-n)),-n);if(i%2200<16)assert.equal(pack(n),n<<1n);}
 assert.equal(unpack(pack(0n)),0n);
});
test('OPERATIO: exact equal-density cells sleep and wake on external replacement',()=>{
 const a=new R({states:[m(1),m(1),m(2),m(4)],volumesM3:[1,1,2,4],interfaces:[face(0,1),face(1,2),face(2,3)],pressureSlopePaM3PerKg:1,residualTransport:true,compactResidualStorage:true,exactResidualGradients:true});
 assert.equal(a.inspect().activeInterfaces,0);assert.equal(a.step(.125).examinedInterfaces,0);a.setCell(2,m(3));assert.equal(a.inspect().activeInterfaces,2);a.step(.125);assert.ok(a.inspect().activeInterfaces>0);
});
test('OPERATIO: guarded extras retain nonincreasing exact quadratic density energy on a cyclic graph',()=>{
 const u=Number.MIN_VALUE,config={states:[m(32*u),m(24*u),m(16*u),m(32*u)],volumesM3:[1,2,4,2],interfaces:[face(0,1,.75),face(1,2,.75),face(2,3,.75),face(3,0,.75),face(0,2,.25)],pressureSlopePaM3PerKg:1,residualTransport:true,compactResidualStorage:true,exactResidualGradients:true,residualCarry:true,residualCarryNonCrossing:true};
 const s=new R(config),energy=()=>s.snapshot().reduce((a,p,i)=>a+(p?.massTicks??0n)**2n*BigInt(4/config.volumesM3[i]),0n);let e=energy();
 for(let i=0;i<512;i++){s.step(.125);const next=energy();assert.ok(next<=e);e=next;assert.equal(s.snapshot().reduce((a,p)=>a+(p?.massTicks??0n),0n),104n);}
});
