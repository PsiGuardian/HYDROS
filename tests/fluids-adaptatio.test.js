import test from 'node:test';
import assert from 'node:assert/strict';
import {HydrosPressureRelaxation as R} from '../fluids-aequilibrium.js';
import {HydrosVelocityMoments as M} from '../dispersio.js';
import {binary64Ticks as T,prepareResidualRatio,applyResidualRatio} from '../residuum.js';
const mass=(m,v=0)=>M.fromUniform(1,m,[v,0,0]);
const face=(a,b,g=1)=>({a,b,areaM2:1,distanceM:1,mobilityKgPerMPaS:g});
const config=(states,volumes=states.map(()=>1),interfaces=states.slice(1).map((_,i)=>face(i,i+1)),slope=1)=>({states:states.map(x=>x===null?null:mass(x)),volumesM3:volumes,interfaces,pressureSlopePaM3PerKg:slope,residualTransport:true,compactResidualBases:true,exactResidualGradients:true});
const weights=r=>r.snapshot().map(m=>m?.massTicks??0n);
const classes=r=>r.snapshot().map(m=>m?[...m.weights()].map(([b,q])=>[b.moments.report().meanVelocityMps[0],q]):[]);
const audit=r=>{const out=new Map();for(const m of r.snapshot())if(m)for(const [b,q] of m.weights())out.set(b,(out.get(b)??0n)+q);return out;};
test('certified quotient agrees with BigInt reference across all paths and boundaries',()=>{
 const paths=new Set();let seed=123456789n;const rand=()=>{seed=(seed*1664525n+1013904223n)&((1n<<64n)-1n);return seed;};
 for(let i=0;i<12000;i++){
  const a=i%3===0?rand()%9007199254740992n:i%3===1?rand()<<BigInt(i%1100):rand(),b=i%2?1n<<BigInt(i%1200):1n+rand()%9007199254740991n,c=i%4?1n:1n+rand()%127n;
  const ratio=prepareResidualRatio(c,b),r=applyResidualRatio(a,ratio);paths.add(r.path);assert.equal(r.quotient,a*c/b);assert.equal(r.remainder*b,(a*c%b)*r.denominator);
 }
 for(const a of [9007199254740991n,9007199254740990n,9007199254740989n])for(const b of [1n,2n,3n,4503599627370496n,9007199254740991n]){const r=applyResidualRatio(a,prepareResidualRatio(1n,b));assert.equal(r.quotient,a/b);assert.equal(r.remainder,a%b);}
 assert.deepEqual([...paths].sort(),['dyadic','float64','integer']);
});
test('adaptive and GRADIENTIA agree exactly for nonunit geometry and changing dt',()=>{
 const cfg=config([1.3,0.7,2.1,1.9],[3,7,2,1],[face(0,1,.3),face(1,2,.7),face(2,3,.2)],.4),a=new R(cfg),b=new R({...cfg,adaptiveResidualArithmetic:false});
 for(let i=0;i<1024;i++){const dt=[.1,.125,.25,.03125][i%4],x=a.step(dt),y=b.step(dt);assert.deepEqual(classes(a),classes(b));for(const k of ['examinedInterfaces','recheckedInterfaces','inexactQuotients','subTickInterfaces','groupedTransfers'])assert.equal(x[k],y[k]);}
});
for(const steps of [4096,16384])test(`long run ${steps}: exact per-cell classes, no loss, reference parity`,()=>{
 const cfg=config(Array.from({length:8},(_,i)=>i===4?2:1));cfg.states=cfg.states.map((m,i)=>mass(m.massKg,i%3));const a=new R(cfg),b=new R({...cfg,adaptiveResidualArithmetic:false,localReduction:false}),initial=audit(a);let processed=0;
 for(let i=0;i<steps;i++){processed+=a.step(.125).groupedTransfers;b.step(.125);if(i%64===0)assert.deepEqual(classes(a),classes(b));}
 assert.deepEqual(classes(a),classes(b));assert.deepEqual(audit(a),initial);assert.ok(processed>0);
});
test('fractional requests survive zero-transfer steps and materialize after two half ticks',()=>{
 const r=new R({...config([2,1],[1,1],[face(0,1,.5)]),residualCarry:true});const before=weights(r);
 const a=r.step(Number.MIN_VALUE);assert.equal(a.groupedTransfers,0);assert.deepEqual(weights(r),before);let [f]=r.residualRequests();assert.equal(f.numerator*2n,f.denominator);
 const b=r.step(Number.MIN_VALUE);assert.equal(b.carriedTicks,1n);assert.deepEqual(weights(r),[before[0]-1n,before[1]+1n]);assert.deepEqual(r.residualRequests(),[]);
});
test('carry keeps fixed-denominator accounting across duration changes and external replacement',()=>{
 const r=new R({...config([2,1],[1,1],[face(0,1,.25)]),residualCarry:true});r.step(Number.MIN_VALUE);r.step(2*Number.MIN_VALUE);let [f]=r.residualRequests();assert.equal(f.numerator*4n,f.denominator*3n);r.setCell(0,mass(1));assert.deepEqual(r.residualRequests(),[]);assert.equal(r.inspect().activeInterfaces,0);
});
test('carry cannot overdraw a shared donor and keeps unfunded request',()=>{
 const r=new R({...config([Number.MIN_VALUE,null,null],[1,1,1],[face(0,1,.5),face(0,2,.5)]),residualCarry:true});r.step(1);const b=r.step(1);assert.equal(b.carriedTicks,1n);assert.deepEqual(weights(r),[0n,1n,0n]);const [f]=r.residualRequests();assert.equal(f.b,2);assert.equal(f.numerator,f.denominator);
 const before=r.snapshot(),pending=r.residualRequests();assert.throws(()=>r.step(2),RangeError);assert.deepEqual(r.snapshot(),before);assert.deepEqual(r.residualRequests(),pending);
});
test('reverse gradient cancels signed sub-tick requests without creating mass',()=>{
 // A 1-tick donor sends one tick at a time between two cells, with one
 // fractional request left after each transfer. Opposite directions cancel.
 const r=new R({...config([Number.MIN_VALUE,null],[1,1],[face(0,1,.75)]),residualCarry:true});r.step(1);r.step(1);assert.deepEqual(weights(r),[0n,1n]);let [f]=r.residualRequests();assert.equal(f.numerator*2n,f.denominator);r.step(1);[f]=r.residualRequests();assert.equal(f.numerator*4n,-f.denominator);assert.deepEqual(weights(r),[0n,1n]);r.step(1);assert.deepEqual(weights(r),[1n,0n]);assert.deepEqual(r.residualRequests(),[]);
});
test('carry accounts for exact signed requests over 512 steps with non-dyadic geometry',()=>{
 const r=new R({...config([1.3,.7],[3,7],[face(0,1,.3)],.4),residualCarry:true});const initial=audit(r),den=T(3)*T(7)*(1n<<2148n);let ledger=0n;
 for(let i=0;i<512;i++){
  const dt=[.1,.125,.25,.03125][i%4],before=weights(r),num=(before[0]*T(7)-before[1]*T(3))*T(.4)*T(.3)*T(dt);
  r.step(dt);const after=weights(r);ledger+=num-(before[0]-after[0])*den;
  const f=r.residualRequests()[0];if(f)assert.equal(f.numerator*den,ledger*f.denominator);else assert.equal(ledger,0n);
 }
 assert.deepEqual(audit(r),initial);
});
test('carry and adaptive flags are validated and do not alter standard mode',()=>{
 const cfg=config([2,1]);assert.throws(()=>new R({...cfg,exactResidualGradients:false,adaptiveResidualArithmetic:true}),RangeError);assert.throws(()=>new R({...cfg,adaptiveResidualArithmetic:false,residualCarry:true}),RangeError);
 const a=new R({...cfg,exactResidualGradients:false});assert.deepEqual(a.residualRequests(),[]);assert.equal(a.step(.125).float64Quotients,undefined);
});
