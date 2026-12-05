import test from 'node:test';
import assert from 'node:assert/strict';
import {planColumnCompaction,planUniformCompaction,createSpatialMatter,stepSpatialMatter,observeSpatialMatter} from '../spatial-matter.js';
import {HydrosMaterials} from '../materials.js';
import {planRollingCompaction} from '../rolling-compaction.js';
import {loadCapability} from '../plugin.js';
const near=(a,b)=>assert.ok(Math.abs(a-b)<1e-10,`${a} != ${b}`);
const law=[{pressurePa:10000,porosity:.4},{pressurePa:100000,porosity:.25}];
const column={areaM2:.025,solidM3:.0015,liquidM3:0,porosity:.4};
const fixture=()=>({motion:{accepted:true,distanceM:1,direction:1,rollingLossJ:400,wheels:Array.from({length:4},()=>({normalN:3000,pressurePa:120000,rollingLossJ:100}))},projections:Array.from({length:4},(_,j)=>({distanceM:1,direction:1,footprintAreaM2:.025,contacts:[{i:0,j,enterDistanceM:0,exitDistanceM:1,peakAreaM2:.025,areaDistanceM3:.025}]})),readColumn:()=>column,soilFractionPPM:500000,compactionPa:20000,law});
test('native column query identical to existing material transaction on dry and wet columns',()=>{
 for(const water of [0,500,1000])for(const budget of [0,100000,100000000]){
  const r=new HydrosMaterials();for(const [id,value] of [['soil',2500],['water',1000]])r.registerSubstance({id,revision:1,properties:{density:{value,status:'estimated',source:'test'}},provenance:{kind:'test',source:'test'}});
  const s=createSpatialMatter({registry:r.snapshot(),materials:['soil','water'].map(id=>({ref:{id,revision:1},latentUJPerG:null})),slots:[{id:'bed',kind:'bed',positionM:[0,0,0],areaM2:.025,capacityM3:.01,porosity:.4,grams:[[3750,0,0],[0,water,0]]}],actors:[{id:'wheel',positionM:[0,0,0],reachM:0,forceN:3000,workUJ:budget}],heatUJ:0,gravityMps2:9.81,handlingUJPerG:0,excavationUJPerG:0,compactionPa:20000});
  const p=planUniformCompaction(s,{id:'x',actor:'wheel',slot:'bed',normalLoadN:3000,availableWorkUJ:budget,law}),q=planColumnCompaction({...column,liquidM3:water/1e6,normalLoadN:3000,availableWorkUJ:budget,compactionPa:20000,law});
  const {command,...out}=p;assert.deepEqual(q,out);if(q.accepted){const next=stepSpatialMatter(s,command);assert.equal(next.receipt.workUJ,q.workUJ);near(observeSpatialMatter(next.state,'bed').heightM,q.volumeAfterM3/column.areaM2);}
 }
});
test('partition conserved, dry soil compacts, saturation and zero work do not write',()=>{
 const x=fixture(),r=planRollingCompaction(x);assert.equal(r.rollingLossUJ,400000000);assert.equal(r.allocatedUJ,200000000);assert.equal(r.changes.length,4);assert.equal(r.reads,4);assert.equal(r.compactionUJ+r.otherLossUJ,r.rollingLossUJ);assert.ok(r.compactionUJ>0&&r.compactionUJ<=r.allocatedUJ);assert.equal(column.porosity,.4);
 const wet=planRollingCompaction({...x,readColumn:()=>({...column,liquidM3:.001})});assert.equal(wet.changes.length,0);assert.equal(wet.atEnvelope,4);const zero=planRollingCompaction({...x,soilFractionPPM:0,readColumn:()=>{throw Error('must not read')}});assert.equal(zero.reads,0);assert.equal(zero.compactionUJ,0);
});
test('repeated contacts reach envelope, then no state changes or added work',()=>{
 const x=fixture(),state=new Map();let changed=0,spent=0;
 for(let k=0;k<10000;k++){const r=planRollingCompaction({...x,readColumn:(i,j)=>({...column,porosity:state.get(j)??column.porosity})});for(const c of r.changes)state.set(c.j,c.porosityAfter);changed+=r.changes.length;spent+=r.compactionUJ;if(k>2){assert.equal(r.changes.length,0);assert.equal(r.compactionUJ,0);assert.equal(r.atEnvelope,4);}}
 assert.equal(state.size,4);assert.equal(changed,4);assert.ok(spent>0);for(const v of state.values())near(v,.25);
});
test('invalid measures, overlap, limits and rejected motion refuse before writes',()=>{
 const x=fixture(),a=structuredClone(x.projections);a[1].contacts[0].j=0;assert.throws(()=>planRollingCompaction({...x,projections:a}),/simultaneous/);assert.throws(()=>planRollingCompaction({...x,maxContacts:3}),/contact budget/);assert.throws(()=>planRollingCompaction({...x,motion:{...x.motion,accepted:false}}),/motion/);a[1].contacts[0].areaDistanceM3=.001;assert.throws(()=>planRollingCompaction({...x,projections:a}),/contact measure/);
});
test('partition preserves integer budget across unequal cell exposure',async()=>{
 const x=fixture(),p=structuredClone(x.projections);p[0].contacts=[{i:0,j:0,enterDistanceM:0,exitDistanceM:.3,peakAreaM2:.025,areaDistanceM3:.0075},{i:1,j:0,enterDistanceM:.3,exitDistanceM:1,peakAreaM2:.025,areaDistanceM3:.0175}];const r=planRollingCompaction({...x,projections:p,compactionPa:100000,readColumn:()=>({...column,solidM3:.01})});assert.equal(r.allocatedUJ,200000000);assert.ok(r.compactionUJ<=r.allocatedUJ);assert.equal(r.rollingLossUJ,r.compactionUJ+r.otherLossUJ);assert.equal(await loadCapability('rolling-compaction.planRollingCompaction'),planRollingCompaction);assert.equal(await loadCapability('spatial-matter.planColumnCompaction'),planColumnCompaction);
});
test('analytic inverse agrees with independent 48-step reference and honors integer budgets',async()=>{
 const {compileColumnCompaction}=await import('../spatial-matter.js');const points=[{pressurePa:10000,porosity:.45},{pressurePa:50000,porosity:.3},{pressurePa:100000,porosity:.2}];const compact=compileColumnCompaction({law:points,compactionPa:20000});
 let seed=1234567;const rnd=()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/2**32;};
 for(let k=0;k<2000;k++){
  const solidM3=.0001+rnd()*.1,porosity=.46+rnd()*.3,liquidM3=solidM3*rnd()*.4,areaM2=.1,normalLoadN=10000,availableWorkUJ=1+Math.floor(rnd()*1e8);
  const input={solidM3,porosity,liquidM3,areaM2,normalLoadN,availableWorkUJ};const q=compact(input);
  const volume=p=>{const matrix=solidM3/(1-p);return matrix+Math.max(0,liquidM3-(matrix-solidM3));};const before=volume(porosity),work=p=>Math.ceil(20000*Math.max(0,before-volume(p))*1e6);
  let lo=Math.max(.2,liquidM3/(solidM3+liquidM3)),hi=porosity;if(work(lo)<=availableWorkUJ)hi=lo;else for(let i=0;i<48;i++){const m=(lo+hi)/2;if(work(m)>availableWorkUJ)lo=m;else hi=m;}
  assert.ok(q.accepted,`case ${k}`);assert.ok(q.workUJ<=availableWorkUJ);assert.ok(Math.abs(q.workUJ-work(hi))<=1);near(q.porosityAfter,hi);
 }
 points[2].porosity=.4;assert.throws(()=>compileColumnCompaction({law:points,compactionPa:20000}),/law/); // prior closure owns its validated copy
 const q=compact({...column,normalLoadN:3000,availableWorkUJ:1e12});assert.ok(q.accepted);near(q.porosityAfter,.2);
});
