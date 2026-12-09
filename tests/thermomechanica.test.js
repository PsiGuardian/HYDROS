import test from 'node:test';
import assert from 'node:assert/strict';
import {HydrosMaterials} from '../materials.js';
import {evaluateThermalMaterial as material,evaluateThermalClearance as clearance,evaluateAxialThermalFit as fit,solveParallelThermalMounts as parallel,boundThermalMaterial as bounds} from '../thermomechanica.js';
import {exchangeLumpedHeat as exchange} from '../thermal-exchange.js';
import {certifyTranslationalForceWindow as window} from '../anticipatio.js';
import {loadCapability} from '../plugin.js';
const near=(x,y,tol=1e-10)=>assert.ok(Math.abs(x-y)<=tol*Math.max(1,Math.abs(y)),`${x} != ${y}`);
function registry(){
 const r=new HydrosMaterials();
 for(const id of ['A','B'])r.registerSubstance({id,revision:1,properties:{},provenance:{kind:'fixture',source:'synthetic analytic data'}});
 return r;
}
function profile(id='A',alpha=1e-5,E=1e9,limit=1e7){
 return {materialRef:{id,revision:1},axis:0,revision:1,source:'synthetic analytic data',status:'estimated',referenceTemperatureK:300,
  samples:[250,300,400,500].map(temperatureK=>({temperatureK,youngPa:E,expansionPerK:alpha,tensileLimitPa:limit,compressiveLimitPa:limit}))};
}
const m=(id='A',temperatureK=300,referenceLengthM=1,alpha=1e-5,E=1e9,limit=1e7)=>({id,temperatureK,referenceLengthM,profile:profile(id,alpha,E,limit),areaM2:.01});
test('material reference and nominal temperature properties; unknown registry properties not invented',()=>{
 const r=registry(),snap=r.snapshot(),p=profile();p.samples[2].youngPa=8e8;p.samples[2].compressiveLimitPa=6e6;
 const a=material(r,p,350);near(a.youngPa,9e8);near(a.compressiveLimitPa,8e6);near(a.thermalStrain,.0005);
 assert.deepEqual(a.physicalRef,{id:'A',revision:1});assert.deepEqual(r.snapshot(),snap);
});
test('integrate variable thermal expansion over knots in both directions',()=>{
 const p=profile();p.samples.forEach(q=>q.expansionPerK=(q.temperatureK-200)*1e-7);
 const r=registry(),primitive=T=>.5e-7*(T-200)**2;
 for(const T of [250,275,300,350,400,450,500])near(material(r,p,T).thermalStrain,primitive(T)-primitive(300),1e-14);
});
test('no extrapolation, no unreferenced material, no malformed or unsourced properties',()=>{
 const r=registry(),p=profile();for(const t of [249,501,NaN])assert.throws(()=>material(r,p,t),RangeError);
 for(const q of [{...p,source:''},{...p,materialRef:{id:'unknown',revision:1}},{...p,samples:[p.samples[0],p.samples[0]]},{...p,samples:p.samples.map(s=>({...s,youngPa:0}))},{...p,axis:3}])assert.throws(()=>material(r,q,300),RangeError);
});
test('thermal clearance closes with differential expansion and reopens on cooling',()=>{
 const r=registry(),span=m('A',300,1.001,0),insert=m('B',300,1,2e-5);
 const cold=clearance(r,{span,insert}),hot=clearance(r,{span,insert:{...insert,temperatureK:400}});
 near(cold.clearanceM,.001);near(hot.clearanceM,-.001);assert.equal(cold.status,'clearance');assert.equal(hot.status,'interference');
 assert.equal(clearance(r,{span,insert}).clearanceM,cold.clearanceM);
});
test('equal expansion retains sign of free clearance',()=>{
 const r=registry(),q={span:m('A',400,1.001),insert:m('B',400,1)};
 near(clearance(r,q).clearanceM,.001001);
});
test('free stack has no force or stored elastic energy',()=>{
 const a=fit(registry(),{availableSpanM:2.1,members:[m(),m('B')]});
 assert.equal(a.status,'open');assert.equal(a.compressionForceN,0);assert.equal(a.storedElasticJ,0);assert.equal(a.lengthResidualM,0);
});
test('series preload distributes displacement according to compliance',()=>{
 const a=fit(registry(),{availableSpanM:1.999,members:[m(),m('B',300,1,1e-5,2e9)]});
 const f=.001/(1/1e7+1/2e7);
 near(a.compressionForceN,f);near(a.members[0].compressionM,2*a.members[1].compressionM);near(a.storedElasticJ,.5*f*.001);near(a.lengthResidualM,0);
 assert.equal(a.physicalStateCommitted,false);assert.equal(a.status,'compressed-candidate');
});
test('hot expansion changes preload and reduced strength is reported without rupture mutation',()=>{
 const r=registry(),x=m('A',300,1,1e-5,1e9,2e6);x.profile.samples[2].compressiveLimitPa=5e5;
 const input={availableSpanM:1,members:[x]},copy=structuredClone(input);
 const cold=fit(r,input),hot=fit(r,{...input,members:[{...x,temperatureK:400}]});
 assert.equal(cold.status,'touching');near(hot.compressionForceN,1e4);
 assert.equal(hot.status,'outside-declared-elastic-threshold');near(hot.members[0].remainingStressPa,-5e5);assert.deepEqual(input,copy);
});
test('preload independent of stack order and no duplicated ids',()=>{
 const r=registry(),q={availableSpanM:1.999,members:[m(),m('B',300,1,1e-5,2e9)]};
 near(fit(r,q).compressionForceN,fit(r,{...q,members:q.members.slice().reverse()}).compressionForceN);
 assert.throws(()=>fit(r,{...q,members:[m(),m()]}),RangeError);
 assert.throws(()=>fit(r,{...q,availableSpanM:0}),RangeError);
});
test('small strain model refuses large thermal or mechanical deformation',()=>{
 const r=registry();
 assert.throws(()=>clearance(r,{span:m('A',400,1,1e-2),insert:m('B')}),/small-strain/);
 assert.throws(()=>fit(r,{availableSpanM:.9,members:[m()]}),/small-strain/);
});
const heat={temperatureAK:400,temperatureBK:300,capacityAJperK:10,capacityBJperK:30,conductanceWperK:2,durationS:1};
test('two lump heat exchange exact analytical solution and energy ledger',()=>{
 const a=exchange(heat),q=7.5*100*(1-Math.exp(-2/7.5));
 near(a.heatFromAToBJ,q);near(a.temperatureAK,400-q/10);near(a.temperatureBK,300+q/30);near(a.energyResidualJ,0);
});
test('thermal reciprocity, isolated limit and convex bounds',()=>{
 const a=exchange(heat),b=exchange({temperatureAK:300,temperatureBK:400,capacityAJperK:30,capacityBJperK:10,conductanceWperK:2,durationS:1});
 near(a.heatFromAToBJ,-b.heatFromAToBJ);near(a.temperatureAK,b.temperatureBK);
 for(const q of [{...heat,durationS:0},{...heat,conductanceWperK:0}])assert.equal(exchange(q).heatFromAToBJ,0);
 const e=exchange({...heat,durationS:1e6});near(e.temperatureAK,325);near(e.temperatureBK,325);
 assert.throws(()=>exchange({...heat,capacityAJperK:0}),RangeError);
});
test('closed heat exchange satisfies time composition',()=>{
 const a=exchange(heat),b=exchange({...heat,temperatureAK:a.temperatureAK,temperatureBK:a.temperatureBK}),full=exchange({...heat,durationS:2});
 near(b.temperatureAK,full.temperatureAK);near(b.temperatureBK,full.temperatureBK);
});
const wf={massALowerKg:3,massBLowerKg:6,netForceAUpperN:1,netForceBUpperN:1,initialDeformationUpperM:0,relativeSpeedUpperMps:0,deformationCapacityLowerM:1,stepS:.25,maxSteps:100};
test('force based window is exact at equality and reports rational acceleration',()=>{
 const a=window(wf);assert.deepEqual(a.relativeAccelerationUpperRationalMps2,['1','2']);
 assert.equal(a.lastCertifiedStep,7);assert.equal(a.firstUncertifiedStep,8);
});
test('non-dyadic acceleration and strict threshold',()=>{
 const a=window({...wf,netForceBUpperN:0,massALowerKg:3,stepS:1,deformationCapacityLowerM:1.5});
 assert.deepEqual(a.relativeAccelerationUpperRationalMps2,['1','3']);assert.equal(a.lastCertifiedStep,2);
});
test('force window independent rational oracle over 512 integer cases',()=>{
 let seed=1234567;const rand=n=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed%n;};
 for(let i=0;i<512;i++){
  const ma=1+rand(20),mb=1+rand(20),fa=rand(20),fb=rand(20),ex=rand(3),ev=rand(5),lim=rand(10),maxSteps=32;
  // t = k/8; compare multiplied exact integers, strict capacity.
  let expected=null;
  for(let k=0;k<=maxSteps;k++){
   const L=128n*BigInt(ma*mb*(ex-lim))+16n*BigInt(ev*k*ma*mb)+BigInt((fa*mb+fb*ma)*k*k);
   if(L<0n)expected=k;else break;
  }
  const a=window({massALowerKg:ma,massBLowerKg:mb,netForceAUpperN:fa,netForceBUpperN:fb,initialDeformationUpperM:ex,relativeSpeedUpperMps:ev,deformationCapacityLowerM:lim,stepS:.125,maxSteps});
  assert.equal(a.lastCertifiedStep,expected,`case ${i}`);
 }
});
test('force window refuses missing, zero, or negative physical bounds',()=>{
 for(const delta of [{massALowerKg:0},{netForceBUpperN:undefined},{netForceAUpperN:-1},{relativeSpeedUpperMps:-1}])assert.throws(()=>window({...wf,...delta}),RangeError);
 assert.equal(window({...wf,initialDeformationUpperM:1}).status,'initial-bound-failed');
});
test('selective public plugin and root export',async()=>{
 for(const [id,fn] of [['thermomechanica.evaluateThermalMaterial',material],['thermomechanica.evaluateThermalClearance',clearance],['thermomechanica.evaluateAxialThermalFit',fit],['thermos.exchangeLumpedHeat',exchange],['anticipatio.certifyTranslationalForceWindow',window],['thermomechanica.solveParallelThermalMounts',parallel],['thermomechanica.boundThermalMaterial',bounds]]){
  assert.equal(await loadCapability(id),fn);assert.equal((await import('../index.js'))[fn.name],fn);
 }
});

test('parallel mounts take load in order of clearance, then share by stiffness',()=>{
 const r=registry(),mounts=[{id:'one',availableSpanM:1,members:[m()]},{id:'two',availableSpanM:1.001,members:[m('B')]}];
 const a=parallel(r,{mounts,loadN:5000,movingMassKg:10});
 near(a.closureM,.0005);near(a.reactions[0].compressionForceN,5000);assert.equal(a.reactions[1].compressionForceN,0);
 near(a.naturalFrequencyHz,Math.sqrt(1e7/10)/(2*Math.PI));
 const b=parallel(r,{mounts,loadN:15000,movingMassKg:10});
 near(b.closureM,.00125);near(b.reactions[0].compressionForceN,12500);near(b.reactions[1].compressionForceN,2500);
 near(b.naturalFrequencyHz,Math.sqrt(2e7/10)/(2*Math.PI));near(b.forceResidualN,0,1e-7);
});
test('parallel fixtures change engagement with heat; combined reaction equals load',()=>{
 const r=registry(),mounts=[{id:'one',availableSpanM:1,members:[m()]},{id:'two',availableSpanM:1.001,members:[m('B',400,1,1e-5)]}];
 const a=parallel(r,{mounts,loadN:5000,movingMassKg:10});
 near(a.reactions[0].compressionForceN,2500);near(a.reactions[1].compressionForceN,2500);
 assert.equal(a.status,'equilibrium-candidate');
 const u=parallel(r,{mounts,loadN:0,movingMassKg:10});assert.equal(u.status,'unloaded-nonunique');assert.equal(u.naturalFrequencyHz,null);
 const p=parallel(r,{mounts:[{...mounts[0],members:[m('A',300,1,1e-5,1e9,1)]}],loadN:5000,movingMassKg:10});
 assert.equal(p.status,'outside-declared-elastic-threshold');assert.equal(p.naturalFrequencyHz,null);
});
test('parallel mount oracle: independent bisection on monotone force for 128 cases',()=>{
 const r=registry();let seed=17;const rand=()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/2**32;};
 for(let i=0;i<128;i++){
  const gaps=Array.from({length:4},()=>Math.round(rand()*20)*.0001);
  const ks=gaps.map(()=>1e6*(1+Math.floor(rand()*10)));
  const mounts=gaps.map((gap,j)=>({id:String(j),availableSpanM:1+gap,members:[m('A',300,1,1e-5,ks[j]/.01)]}));
  const load=100+rand()*1e4;
  let lo=-.01,hi=.02;
  for(let n=0;n<64;n++){const mid=(lo+hi)/2,F=gaps.reduce((s,g,j)=>s+ks[j]*Math.max(0,mid-g),0);if(F<load)lo=mid;else hi=mid;}
  const a=parallel(r,{mounts,loadN:load});
  assert.equal(a.status,'equilibrium-candidate');near(a.closureM,(lo+hi)/2,1e-12);near(a.totalReactionN,load,1e-9);
 }
});

test('thermal exchange drives actual clearance and load redistribution in one read-only chain',()=>{
 const r=registry(),hot=exchange({temperatureAK:400,temperatureBK:300,capacityAJperK:30,capacityBJperK:10,conductanceWperK:10,durationS:10});
 const cold={id:'two',availableSpanM:1.001,members:[m('B',300,1,1e-5)]};
 const mounts=[{id:'one',availableSpanM:1,members:[m()]},cold],a=parallel(r,{mounts,loadN:5000,movingMassKg:10});
 const b=parallel(r,{mounts:[mounts[0],{...cold,members:[{...cold.members[0],temperatureK:hot.temperatureBK}]}],loadN:5000,movingMassKg:10});
 assert.equal(a.reactions[1].compressionForceN,0);assert.ok(b.reactions[1].compressionForceN>0);
 near(b.totalReactionN,5000);near(hot.energyResidualJ,0);assert.ok(b.naturalFrequencyHz>a.naturalFrequencyHz);
});
test('existing native impulse solver distinguishes gap-induced impact energy from static load',async()=>{
 const {buildCompositeContactResponse,solveCompositeNormalImpact}=await import('../composite-response.js');
 const r=registry(),gap=clearance(r,{span:m('A',300,1.001,0),insert:m('B',300,1,2e-5)}).clearanceM;
 // Analytic test fixture: 1 kg, starts at rest, constant 100 N in a single free DOF until contact.
 const v=Math.sqrt(2*100*gap),handle=buildCompositeContactResponse({massMatrix:[[1]],contacts:[{id:'stop',normal:[1,0,0],heading:[0,1,0],pointColumns:[[1,0,0]]}]});
 const hit=solveCompositeNormalImpact(handle,{generalizedVelocity:[-v],maxNormalImpulseNs:[10]});
 assert.equal(hit.accepted,true);near(hit.impulsesNs[0],v);near(hit.lossJ,100*gap);
 // Dissipated impact energy is not credited to heat or interpreted as peak force.
});

test('temperature interval uses all touched cells and explicit lower resistance envelope',()=>{
 const r=registry(),p=profile();p.envelopeModel='declared-piecewise-affine-bounds';
 p.samples.forEach((s,i)=>{s.bounds=Object.fromEntries(['youngPa','expansionPerK','tensileLimitPa','compressiveLimitPa'].map(k=>[k,{lower:s[k]*(1-.1*i),upper:s[k]*(1+.1*i)}]));});
 const a=bounds(r,p,{temperatureMinK:310,temperatureMaxK:390,compressiveStressUpperPa:8e6,tensileStressUpperPa:8.1e6});
 assert.equal(a.coveredKnots,2);near(a.properties.compressiveLimitPa.lower,8e6);
 assert.equal(a.compression.status,'at-declared-limit');assert.equal(a.tension.status,'not-certified-below-limit');
 const b=bounds(r,p,{temperatureMinK:310,temperatureMaxK:450,compressiveStressUpperPa:6e6});
 assert.equal(b.coveredKnots,3);near(b.properties.compressiveLimitPa.lower,7e6);assert.equal(b.compression.status,'strictly-below-declared-limit');
});
test('nominal material profile cannot be silently promoted to resistance guarantee',()=>{
 const r=registry(),p=profile(),q={temperatureMinK:310,temperatureMaxK:390};
 assert.throws(()=>bounds(r,p,q),/explicit envelope/);
 assert.throws(()=>bounds(r,{...p,envelopeModel:'declared-piecewise-affine-bounds'},q),/declared bounds/);
});
