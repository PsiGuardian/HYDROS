import test from 'node:test';
import assert from 'node:assert/strict';
import {HydrosPressureRelaxation as R} from '../fluids-aequilibrium.js';
import {HydrosVelocityMoments as M} from '../dispersio.js';
import {binary64Ticks as T,residualQuotient} from '../residuum.js';
import {HydrosResidualPopulation as P,stepResidualTransport} from '../fluids-residuum.js';
const mass=(m,v=0)=>M.fromUniform(1,m,[v,0,0]);
const face=(a,b,g=1)=>({a,b,areaM2:1,distanceM:1,mobilityKgPerMPaS:g});
const config=(states,volumes=states.map(()=>1),interfaces=states.slice(1).map((_,i)=>face(i,i+1)),slope=1)=>({states:states.map(x=>x===null?null:mass(x)),volumesM3:volumes,interfaces,pressureSlopePaM3PerKg:slope,residualTransport:true,compactResidualBases:true});
const exact=cfg=>new R({...cfg,exactResidualGradients:true});
const weights=r=>r.snapshot().map(m=>m?.massTicks??0n);
const audit=r=>{const out=new Map();for(const m of r.snapshot())if(m)for(const [b,q] of m.weights())out.set(b,(out.get(b)??0n)+q);return out;};
test('integer quotient identity and signed remainder',()=>{
 for(const a of [-7n,0n,7n,2n**4096n+3n]){const {quotient,remainder,denominator}=residualQuotient(a,3n);assert.equal(quotient*denominator+remainder,a);assert.ok(remainder>-3n&&remainder<3n);}
 assert.throws(()=>residualQuotient(1n,0n),RangeError);
});
test('hidden gradient activates adjacent interface despite equal projected pressures',()=>{
 const cfg=config([1,1,1+2**-52]),a=exact(cfg),b=new R(cfg);
 for(const r of [a,b])r.step(.125);
 assert.equal(a.sampleCell(0).pressurePa,a.sampleCell(1).pressurePa);
 assert.equal(a.inspect().activeInterfaces,2);assert.equal(b.inspect().activeInterfaces,1);
 a.step(.125);b.step(.125);
 assert.equal(weights(a)[0],T(1)+T(2**-58));assert.equal(weights(b)[0],T(1));
 assert.equal(weights(a).reduce((x,y)=>x+y),3n*T(1)+T(2**-52));
});
test('nonunit geometry and non-dyadic quotient: independent integer reference',()=>{
 const cfg=config([1.3,0.7],[3,7],[face(0,1,.3)],.4),r=exact(cfg),dt=.1;
 const num=(T(1.3)*T(7)-T(.7)*T(3))*T(.4)*T(.3)*T(dt),den=T(3)*T(7)*(1n<<2148n),q=num/den;
 const work=r.step(dt);assert.deepEqual(weights(r),[T(1.3)-q,T(.7)+q]);assert.equal(work.inexactQuotients,1);assert.ok(num-q*den<den);
});
test('exact density equilibrium with unequal volumes and signed reverse flow',()=>{
 const r=exact(config([1,3],[2,6]));assert.equal(r.inspect().activeInterfaces,0);assert.equal(r.step(.125).groupedTransfers,0);
 const s=exact(config([1,3],[2,4]));s.step(.25);assert.deepEqual(weights(s),[T(1.0625),T(2.9375)]);
});
test('subtick transfer remains observable without inventing mass or deactivating edge',()=>{
 const r=exact(config([1,1+2**-52]));const before=weights(r);const out=r.step(Number.MIN_VALUE);assert.equal(out.subTickInterfaces,1);assert.equal(out.inexactQuotients,1);assert.equal(out.groupedTransfers,0);assert.deepEqual(weights(r),before);assert.equal(r.inspect().activeInterfaces,1);
});
test('512 steps preserve all initial basis weights and local/full equivalence',()=>{
 const cfg=config(Array.from({length:32},(_,i)=>i===16?2:1));cfg.states=cfg.states.map((m,i)=>mass(m.massKg,i%3));
 const a=exact(cfg),b=exact({...cfg,localReduction:false}),initial=audit(a);let nonzero=0;
 for(let t=0;t<512;t++){const w=a.step(.125);b.step(.125);nonzero+=w.groupedTransfers;assert.deepEqual(weights(a),weights(b));}
 assert.ok(nonzero>0);assert.deepEqual(audit(a),initial);assert.equal(weights(a).reduce((x,y)=>x+y),T(33));
 assert.deepEqual(a.snapshot().map(m=>[...m.weights().values()]),b.snapshot().map(m=>[...m.weights().values()]));
});
test('prequantized transfers reuse atomic donor-first ledger and reject forwarding',()=>{
 const a=P.fromMoments(mass(1)),states=[a,null,null],q=T(.25);
 assert.throws(()=>stepResidualTransport([{from:0,to:1,massTicks:q},{from:1,to:2,massTicks:q}],i=>states[i],1),RangeError);
 const out=stepResidualTransport([{from:0,to:1,massTicks:q}],i=>states[i],1);assert.equal(out.updates.get(0).massTicks,T(.75));assert.equal(out.updates.get(1).massTicks,q);assert.equal(a.massTicks,T(1));
});
test('stability rejection and opt-in validation leave existing state unchanged',()=>{
 const cfg=config([1,2]);assert.throws(()=>new R({...cfg,residualTransport:false,compactResidualBases:false,exactResidualGradients:true}),RangeError);
 const r=exact(cfg),before=r.snapshot();assert.throws(()=>r.step(1.1),RangeError);assert.deepEqual(r.snapshot(),before);assert.equal(new R(cfg).inspect().exactResidualGradients,undefined);
});
test('exact stability check catches Float64 bound rounded upward',()=>{
 const r=exact(config([2,1],[1,1],[face(0,1,.1)]));const before=r.snapshot();assert.equal(r.inspect().maxStepS,10);assert.throws(()=>r.step(10),/exact explicit stability bound/);assert.deepEqual(r.snapshot(),before);
});
