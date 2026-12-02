import test from 'node:test';
import assert from 'node:assert/strict';
import {HydrosMaterials,cinematicaPhysicalWorldPort as pw,regeneratioPort as reg,perfusioPort as prf,physicalObservationPortV5 as obs,vascularisPort as vas,organogenesisPort as org,aeternitasPort as aet,perturbatioPort as psi} from '../index.js';
const z=[0,0,0],shape=g=>({kind:'box',halfM:[.05,.05+g*.00005,.05]});
function createPulsatioFixture({workUJ=1000000,headPa=1000}={}){
 const reg=new HydrosMaterials();for(const [id,density] of [['matrix',2000],['water',1000]])reg.registerSubstance({id,revision:1,properties:{density:{value:density,status:'estimated',source:'synthetic'}},provenance:{kind:'test',source:'synthetic'}});
 // Four boxes in a square: every ring edge has face contact;
 // growth along Y is tangential to every transport interface.
 const rows=[['a',[0,.5,0]],['b',[.1,.5,0]],['c',[.1,.5,.1]],['d',[0,.5,.1]]];
 return pw.create({materialModel:'condensed-rigid-v1',vascularPolicy:[{id:'ring',actorId:'agent',constituent:1,compartments:rows.map(([bodyId])=>({bodyId,role:'tissue',referenceG:0,referencePressurePa:0,stiffnessPaPerG:10,minG:25,maxG:200})),edges:[{id:'ab',a:'a',b:'b',conductanceGPerPaS:.1,maxRateGps:100},{id:'bc',a:'b',b:'c',conductanceGPerPaS:.1,maxRateGps:100},{id:'cd',a:'c',b:'d',conductanceGPerPaS:.1,maxRateGps:100},{id:'da',a:'d',b:'a',conductanceGPerPaS:.1,maxRateGps:100}],pump:{edgeId:'ab',headPa,sampleS:.125,contractSamples:2,relaxSamples:2}}],matter:{registry:reg.snapshot(),materials:['matrix','water'].map(id=>({ref:{id,revision:1},latentUJPerG:null})),slots:rows.map(([id,positionM])=>({id,kind:'bulk',positionM,grams:[[2000,0,0],[0,50,0]],porosity:0,areaM2:1,capacityM3:1})),actors:[{id:'agent',positionM:[0,.5,0],reachM:1,forceN:100,gripN:100,gripFriction:0,torqueNm:10,workUJ}],heatUJ:1e9,gravityMps2:0,handlingUJPerG:10,excavationUJPerG:100,compactionPa:100},bodies:rows.map(([id])=>({id,shape:shape(50),velocityMps:z,angularMomentum:z,orientation:[1,0,0,0],friction:0,restitution:0})),supports:[],actorBindings:[{actorId:'agent',bodyId:'a'}],actorSegments:rows.slice(1).map(([bodyId])=>({actorId:'agent',bodyId}))});
}
const cmd=(s,id,kind,p)=>({id,kind,expectedRevision:s.revision,...p});

function setup({local=10000,damage=100,rate=0}={}){
 const cfg=structuredClone(createPulsatioFixture().genesis);
 cfg.perfusioPolicy=[{networkId:'ring',regions:['a','b','c','d'].map(bodyId=>({bodyId,initialWorkUJ:bodyId==='a'?local:0,targetWorkUJ:10000,vitalRateUJPerS:bodyId==='a'?rate:0}))}];
 cfg.regeneratioPolicy=[{networkId:'ring',regions:['a','b','c','d'].map(bodyId=>({bodyId,initialDamage:bodyId==='a'?damage:0,damagePerUnmetUJ:1,damagePerBrokenLink:1000,repairConstituent:0,repairPointsPerG:10,repairUJPerG:20}))}];
 return pw.create(cfg);
}
const tick=(s,i)=>pw.step(s,cmd(s,'tick-'+i,'advance',{durationS:.125,substeps:1,iterations:32,skinM:.001}));
function repair(s,id,g=10){
 const volume=body=>s.matter.slots.find(x=>x.id===body).grams[0][0]/2000000+s.matter.slots.find(x=>x.id===body).grams[1][1]/1000000;
 const shapeFor=v=>({kind:'box',halfM:[.05,v/.02,.05]});
 return cmd(s,id,'repair-tissue',{actor:'agent',networkId:'ring',from:'b',to:'a',constituent:0,grams:g,sourceShape:shapeFor(volume('b')-g/2000000),targetShape:shapeFor(volume('a')+g/2000000)});
}
test('REG: repair incorporates native solid material, pays local reserve exactly once, restores integrity',()=>{
 const s=setup(),c=repair(s,'repair'),before=JSON.stringify(s),a=pw.step(s,c),v=reg.observe(a.state,'ring'),r=a.receipt.result;
 assert.equal(r.pointsRestored,100);assert.equal(r.damageAfter,0);assert.equal(r.repairWorkUJ,200);assert.equal(r.handlingWorkUJ,100);
 assert.equal(v.regions[0].integrityPPM,1000000);assert.equal(prf.observe(a.state,'ring').regions[0].remainingUJ,9800);
 assert.equal(a.state.matter.actors[0].workUJ,s.matter.actors[0].workUJ-300);assert.deepEqual(pw.audit(a.state).constituentG,[8000,200]);
 assert.equal(a.state.matter.slots.find(x=>x.id==='a').grams[0][0],2010);assert.equal(a.state.matter.slots.find(x=>x.id==='b').grams[0][0],1990);
 assert.equal(JSON.stringify(s),before);assert.equal(pw.step(a.state,c).retry,true);assert.deepEqual(pw.restore(pw.checkpoint(a.state)),a.state);
 const x=obs.stepWorld(s,c,{includeContacts:false});assert.equal(x.observation.actors[0].metabolism.vascularNetworks[0].regeneration.regions[0].damage,0);
});
test('REG: invalid geometry, excessive repair and insufficient local reserve refuse atomically',()=>{
 const s=setup(),snap=JSON.stringify(s);
 assert.throws(()=>pw.step(s,repair(s,'too-much',11)),/exceeds damage/);
 assert.throws(()=>pw.step(s,{...repair(s,'bad'),targetShape:shape(50)}),/shape volume mismatch/);
 assert.equal(JSON.stringify(s),snap);
 const poor=setup({local:199});assert.throws(()=>pw.step(poor,repair(poor,'poor')),/local repair reserve/);
 const corrupted=structuredClone(s);corrupted.regeneration[0].regions[0].damage--;assert.throws(()=>pw.audit(corrupted),/integrity balance/);
});
test('REG: unmet vital demand causes damage; subsequent allocation and funded repair recover',()=>{
 let s=setup({local:0,damage:0,rate:800});
 const a=tick(s,0);s=a.state;assert.equal(a.receipt.result.regeneration[0].damageApplied,100);assert.equal(reg.observe(s,'ring').regions[0].damage,100);
 s=pw.step(s,cmd(s,'refill','allocate-regional-work',{actor:'agent',networkId:'ring',bodyId:'a',direction:'allocate',workUJ:10000})).state;
 s=pw.step(s,repair(s,'recover')).state;
 assert.equal(reg.observe(s,'ring').regions[0].damage,0);
 s=tick(s,1).state;assert.equal(reg.observe(s,'ring').regions[0].damage,0);assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});
test('REG: no intrinsic age deterioration under satisfied declared demands, 64 samples',()=>{
 let s=setup({damage:0,rate:800,local:10000});
 for(let i=0;i<64;i++){s=tick(s,i).state;assert.equal(reg.observe(s,'ring').regions[0].damage,0);}
 assert.equal(prf.observe(s,'ring').regions[0].remainingUJ,3600);assert.deepEqual(pw.audit(s).constituentG,[8000,200]);assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});

function differentiationFixture(){
 const cfg=structuredClone(setup().genesis);
 const p=cfg.perfusioPolicy[0].regions.find(x=>x.bodyId==='b');p.initialWorkUJ=10000;p.vitalRateUJPerS=800;
 const d=cfg.regeneratioPolicy[0].regions.find(x=>x.bodyId==='b');d.initialDamage=1000;
 return pw.create(cfg);
}
const difSplit=s=>cmd(s,'dif-split','split-anatomical-body',{actor:'agent',bodyId:'b',newBodyId:'child',seamJointId:'seam',axis:2,partitionRatio:{numerator:2,denominator:5},vascularPartition:{networkId:'ring',seamEdgeId:'seam-flow',childEdgeIds:['bc'],conductanceGPerPaS:.1,maxRateGps:100}});
function withHistory(s){
 s=pw.step(s,cmd(s,'credit','allocate-regional-work',{actor:'agent',networkId:'ring',bodyId:'b',direction:'allocate',workUJ:2000})).state;
 s=pw.step(s,cmd(s,'release','allocate-regional-work',{actor:'agent',networkId:'ring',bodyId:'b',direction:'release',workUJ:500})).state;
 const vol=id=>s.matter.slots.find(x=>x.id===id).grams[0][0]/2000000+s.matter.slots.find(x=>x.id===id).grams[1][1]/1000000;
 const shapeFor=v=>({kind:'box',halfM:[.05,v/.02,.05]});
 return pw.step(s,cmd(s,'prior-repair','repair-tissue',{actor:'agent',networkId:'ring',from:'c',to:'b',constituent:0,grams:10,sourceShape:shapeFor(vol('c')-10/2000000),targetShape:shapeFor(vol('b')+10/2000000)})).state;
}
test('DIF-02/03: native regional reserve and repair history migrate exactly without artificial rejuvenation',()=>{
 const s=withHistory(differentiationFixture()),snap=JSON.stringify(s),a=pw.step(s,difSplit(s)),w=a.receipt.result.vascularMigration;
 const before=prf.observe(s,'ring'),after=prf.observe(a.state,'ring'),old=reg.observe(s,'ring').regions.find(x=>x.bodyId==='b'),children=reg.observe(a.state,'ring').regions.filter(x=>['b','child'].includes(x.bodyId));
 assert.deepEqual(children.map(x=>x.damageCapacity),[400000,600000]);
 assert.deepEqual(children.map(x=>x.damage),[360,540]);assert.ok(children.every(x=>x.integrityPPM===old.integrityPPM));
 assert.deepEqual(children.map(x=>x.repairMaterialG),[4,6]);assert.deepEqual(children.map(x=>x.repairSpentUJ),[80,120]);
 assert.deepEqual(after.regions.filter(x=>['b','child'].includes(x.bodyId)).map(x=>x.remainingUJ),[4520,6780]);
 assert.equal(after.regionalRemainingUJ,before.regionalRemainingUJ);assert.equal(after.actorRemainingUJ,before.actorRemainingUJ);
 assert.ok(w.regionalReserveMigration&&w.regionalIntegrityMigration);assert.equal(JSON.stringify(s),snap);
 assert.deepEqual(pw.audit(a.state).constituentG,pw.audit(s).constituentG);assert.deepEqual(pw.restore(pw.checkpoint(a.state)),a.state);
 const b=pw.step(a.state,cmd(a.state,'dif-fusion','merge-anatomical-bodies',{actor:'agent',bodyId:'b',otherBodyId:'child',seamJointId:'seam'})).state;
 assert.deepEqual(prf.observe(b,'ring'),before);assert.deepEqual(reg.observe(b,'ring'),reg.observe(s,'ring'));
 assert.deepEqual(pw.restore(pw.checkpoint(b)),b);
});
test('DIF-02/03: regional cumulative vital demand remains conservative after subdivision',()=>{
 const a=pw.step(differentiationFixture(),difSplit(differentiationFixture())).state;
 const s=pw.step(a,cmd(a,'dif-tick','advance',{durationS:.125,substeps:1,iterations:32,skinM:.001})).state;
 const p=prf.observe(s,'ring'),children=p.regions.filter(x=>['b','child'].includes(x.bodyId));
 assert.deepEqual(children.map(x=>x.vitalDueUJ),[40,60]);assert.deepEqual(children.map(x=>x.vitalSpentUJ),[40,60]);
 assert.equal(s.matter.actors[0].workUJ,a.matter.actors[0].workUJ-100);
 assert.deepEqual(reg.observe(s,'ring').regions.filter(x=>['b','child'].includes(x.bodyId)).map(x=>x.integrityPPM),[999000,999000]);
 assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});
test('DIF-02/03: a nonintegral historic credit cannot silently round or mint work',()=>{
 const a=differentiationFixture(),s=pw.step(a,cmd(a,'odd-credit','allocate-regional-work',{actor:'agent',networkId:'ring',bodyId:'b',direction:'allocate',workUJ:1})).state,snap=JSON.stringify(s);
 assert.throws(()=>pw.step(s,difSplit(s)),/nonintegral homogeneous partition/);assert.equal(JSON.stringify(s),snap);
});

function structuralFixture(local=10000,broken=true){
 const cfg=structuredClone(setup().genesis);
 cfg.matter.registry.entries=cfg.matter.registry.entries.map(e=>e.id==='matrix'?{...e,properties:{...e.properties,young:{value:2000,lower:2000,upper:2000,status:'estimated',source:'synthetic'},ruptureStress:{value:1000,lower:1000,upper:1000,status:'estimated',source:'synthetic'}}}:e);
 cfg.matter.slots.push({id:'repair-stock',kind:'bulk',positionM:[.1,.5,.05],grams:[[100,0,0],[0,0,0]],porosity:0,areaM2:1,capacityM3:1});
 cfg.perfusioPolicy[0].regions.find(x=>x.bodyId==='b').initialWorkUJ=local;
 let s=pw.create(cfg);const law={dryFactor:.1,peakFactor:.5,wetFactor:.2,peakSaturation:.5};
 s=pw.step(s,cmd(s,'native-bond','bond',{actor:'agent',a:'b',b:'c',linkId:'tissue-link',materialSlot:'repair-stock',areaM2:.002,thicknessM:.001,law})).state;
 if(broken)s=pw.step(s,cmd(s,'broken-bond','detach',{actor:'agent',linkId:'tissue-link'})).state;
 return {s,law};
}
test('DIF-08: financed structural restoration reactivates the actual native material-backed link',()=>{
 const {s,law}=structuralFixture(),snap=JSON.stringify(s),before=pw.audit(s),old=s.links[0],local=prf.observe(s,'ring').regions.find(x=>x.bodyId==='b').remainingUJ;
 const command=cmd(s,'restore-link','restore-structural-link',{actor:'agent',networkId:'ring',bodyId:'b',linkId:'tissue-link',areaM2:.002,thicknessM:.001,law});
 const a=pw.step(s,command),r=a.receipt.result,link=a.state.links[0];
 assert.equal(link.id,old.id);assert.equal(link.broken,false);assert.equal(link.stiffnessNpm,old.stiffnessNpm);assert.equal(link.breakForceN,old.breakForceN);assert.equal(link.materialSlot,old.materialSlot);
 assert.equal(r.mechanicalCapacityRestored,true);assert.equal(r.reconditionedMaterialG,4);assert.equal(r.workUJ,80);assert.equal(r.storedJ,0);
 assert.equal(prf.observe(a.state,'ring').regions.find(x=>x.bodyId==='b').remainingUJ,local-80);
 assert.equal(reg.observe(a.state,'ring').regions.find(x=>x.bodyId==='b').structuralRepairSpentUJ,80);
 assert.equal(pw.audit(a.state).workRemainingUJ,before.workRemainingUJ-80);assert.deepEqual(pw.audit(a.state).constituentG,before.constituentG);assert.equal(JSON.stringify(s),snap);
 assert.ok(pw.step(a.state,command).retry);assert.deepEqual(pw.restore(pw.checkpoint(a.state)),a.state);
 const next=pw.step(a.state,cmd(a.state,'structural-tick','advance',{durationS:.004,substeps:1,iterations:32,skinM:.001})).state;
 assert.equal(next.links[0].broken,false);assert.deepEqual(pw.restore(pw.checkpoint(next)),next);
});
test('DIF-08: underfunded or oversized restoration is atomically refused',()=>{
 const {s,law}=structuralFixture(79),snap=JSON.stringify(s),command=cmd(s,'restore-link','restore-structural-link',{actor:'agent',networkId:'ring',bodyId:'b',linkId:'tissue-link',areaM2:.002,thicknessM:.001,law});
 assert.throws(()=>pw.step(s,command),/local structural repair reserve/);assert.equal(JSON.stringify(s),snap);
 const rich=structuralFixture().s;assert.throws(()=>pw.step(rich,{...command,expectedRevision:rich.revision,areaM2:.004}),/repair cannot exceed prior capacity/);
});

const functionProfile={roles:['tissue','reservoir'],targetWorkUJ:[8000,2000],vitalRateUJPerS:[200,600]};
test('DIF-09: functional specialization changes physical demand and pump head without minting work',()=>{
 const s=differentiationFixture(),c=difSplit(s),snap=JSON.stringify(s),a=pw.step(s,c).state;
 const specialized={...c,vascularPartition:{...c.vascularPartition,differentiation:functionProfile}};
 const b=pw.step(s,specialized).state;
 assert.equal(JSON.stringify(s),snap);
 assert.equal(vas.observe(b,'ring').compartments.find(x=>x.bodyId==='child').role,'reservoir');
 assert.equal(prf.observe(a,'ring').regionalRemainingUJ,prf.observe(b,'ring').regionalRemainingUJ);
 const aa=tick(a,'plain').state,bb=tick(b,'specialized').state,regions=prf.observe(bb,'ring').regions.filter(x=>['b','child'].includes(x.bodyId));
 assert.deepEqual(regions.map(x=>x.vitalDueUJ),[25,75]);assert.deepEqual(regions.map(x=>x.targetWorkUJ),[8000,2000]);
 assert.equal(aa.matter.actors[0].workUJ,bb.matter.actors[0].workUJ);
 assert.ok(vas.plan(bb,'ring').candidates.find(x=>x.edgeId==='ab').headPa>vas.plan(aa,'ring').candidates.find(x=>x.edgeId==='ab').headPa);
 assert.deepEqual(pw.restore(pw.checkpoint(bb)),bb);
 assert.throws(()=>pw.step(s,{...specialized,vascularPartition:{...specialized.vascularPartition,differentiation:{...functionProfile,vitalRateUJPerS:[200,601]}}}),/functional allocation conservation/);
 assert.equal(JSON.stringify(s),snap);
});
test('DIF-10: 32 differentiated divisions and fusions, 64 active vascular samples and conservative regional histories',()=>{
 const cfg=structuredClone(differentiationFixture().genesis);
 cfg.vascularPolicy[0].pump.headPa=1;
 cfg.vascularPolicy[0].compartments.forEach(c=>c.minG=24);
 let s=pw.create(cfg);const initial=s.matter.actors[0].workUJ;
 for(let i=0;i<32;i++){
  const child='child-'+i,seam='seam-'+i,flow='flow-'+i,c=difSplit(s);
  delete c.partitionRatio;
  s=pw.step(s,{...c,id:'split-'+i,newBodyId:child,seamJointId:seam,vascularPartition:{...c.vascularPartition,seamEdgeId:flow,differentiation:functionProfile}}).state;
  for(let j=0;j<2;j++){
   s=tick(s,2*i+j).state;
   assert.equal(vas.plan(s,'ring').selected,null);
   s=pw.step(s,cmd(s,'sample-'+(2*i+j),'circulate-material',{networkId:'ring'})).state;
  }
  s=pw.step(s,cmd(s,'fuse-'+i,'merge-anatomical-bodies',{actor:'agent',bodyId:'b',otherBodyId:child,seamJointId:seam})).state;
  assert.equal(prf.observe(s,'ring').regions.find(x=>x.bodyId==='b').vitalDueUJ,200*(i+1));
  assert.equal(s.matter.actors[0].workUJ,initial-200*(i+1));
  assert.deepEqual(pw.audit(s).constituentG,[8000,200]);
 }
 const v=vas.observe(s,'ring');assert.equal(v.ledger.samples,64);assert.equal(v.ledger.pumpSamples,32);assert.equal(v.ledger.retiredEdgeTransportG.length,32);
 assert.equal(prf.observe(s,'ring').regions.find(x=>x.bodyId==='b').remainingUJ,3600);
 assert.equal(reg.observe(s,'ring').regions.find(x=>x.bodyId==='b').damage,1000);
 assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});

test('ORG-03/09: functional groups are a read-only projection of actual differentiated native compartments',()=>{
 const s=differentiationFixture(),snap=JSON.stringify(s),c=difSplit(s),specialized={...c,vascularPartition:{...c.vascularPartition,differentiation:functionProfile}};
 const old=org.observe(s,'agent'),preview=org.previewPartition(s,specialized);
 assert.equal(preview.committed,false);assert.equal(preview.baseRevision,s.revision);assert.equal(JSON.stringify(s),snap);
 assert.equal(old.functionalGroups[0].classification,'homogeneous-functional-candidate');
 const a=pw.step(s,preview.command),view=org.observe(a.state,'agent'),g=view.functionalGroups[0];
 assert.deepEqual(a.receipt,preview.receipt);assert.deepEqual(view,preview.observation);
 assert.equal(g.classification,'differentiated-functional-candidate');assert.deepEqual(g.roles,['reservoir','tissue']);
 assert.equal(g.liquidG,200);assert.equal(g.regionalRemainingUJ,old.functionalGroups[0].regionalRemainingUJ);
 assert.equal(g.bodyIds.length,5);assert.equal(g.activityEvidence,'no-sample-since-topology-change');
 assert.equal(g.mechanicallyConnected,false);assert.ok(g.mechanicalEdges.some(e=>e.id==='seam'));
 assert.equal(view.partitions[0].partitionId,c.id);assert.equal(view.partitions[0].parentPartitionId,null);
 assert.throws(()=>org.previewPartition(a.state,preview.command),/fresh native partition/);
 const restored=pw.restore(pw.checkpoint(a.state));assert.deepEqual(org.observe(restored,'agent'),view);
 view.functionalGroups[0].regions[0].liquidG=999;assert.notEqual(org.observe(a.state,'agent').functionalGroups[0].regions[0].liquidG,999);
});

test('ORG-08: intact relative attenuation and externally funded spatial field survive native differentiation',()=>{
 const cfg=structuredClone(differentiationFixture().genesis);
 cfg.aeternitasPolicy=[{networkId:'ring',minimumMotorPPM:0,minimumVascularPPM:0,viableIntegrityPPM:900000}];
 cfg.perturbatioPolicy={initialWorkUJ:100000,costUJPerMs:10,maxRadiusM:1,propagationMps:100,maxDurationMs:1000,maxPhaseDelaySamples:2};
 let s=pw.create(cfg);s=pw.step(s,cmd(s,'org-field','emit-psi-pulse',{originM:[.1,.5,0],radiusM:.2,amplitudePPM:1000000,durationMs:1000})).state;
 const old=aet.observe(s,'ring').regions.find(x=>x.bodyId==='b'),ext=psi.observe(s),before=vas.observe(s,'ring'),snap=JSON.stringify(s);
 const a=pw.step(s,difSplit(s)),v=vas.observe(a.state,'ring'),w=a.receipt.result.vascularMigration.physiologicalMigration;
 const children=aet.observe(a.state,'ring').regions.filter(x=>['b','child'].includes(x.bodyId));
 assert.equal(children.length,2);assert.ok(children.every(r=>r.integrityPPM===old.integrityPPM&&r.motorPPM===old.motorPPM&&r.vascularPPM===old.vascularPPM));
 assert.equal(v.ledger.samples,before.ledger.samples);assert.equal(w.clockReset,false);assert.equal(w.fieldReevaluated,true);
 assert.equal(psi.observe(a.state).externalSpentUJ,ext.externalSpentUJ);assert.equal(psi.observe(a.state).externalRemainingUJ,ext.externalRemainingUJ);
 assert.ok(psi.observe(a.state).regions.some(r=>r.bodyId==='child'));assert.equal(JSON.stringify(s),snap);
 assert.deepEqual(pw.restore(pw.checkpoint(a.state)),a.state);
 const b=pw.step(a.state,cmd(a.state,'org-field-fuse','merge-anatomical-bodies',{actor:'agent',bodyId:'b',otherBodyId:'child',seamJointId:'seam'})).state;
 assert.deepEqual(aet.observe(b,'ring'),aet.observe(s,'ring'));assert.deepEqual(psi.observe(b),ext);
 assert.deepEqual(pw.restore(pw.checkpoint(b)),b);
});

test('ORG-06: exact differentiated functional allocation is capped by actual regional deficits and native unallocated work',()=>{
 const s=differentiationFixture(),c=difSplit(s),a=pw.step(s,{...c,vascularPartition:{...c.vascularPartition,differentiation:functionProfile}}).state;
 const snap=JSON.stringify(a),before=prf.observe(a,'ring'),balance=pw.audit(a);
 const command=cmd(a,'functional-allocate','allocate-functional-work',{actor:'agent',networkId:'ring',maxWorkUJ:7});
 const b=pw.step(a,command),r=b.receipt.result,after=prf.observe(b.state,'ring');
 assert.equal(r.allocatedUJ,7);assert.equal(r.workUJ,0);
 assert.deepEqual(r.shares.map(x=>[x.bodyId,x.allocatedUJ]),[['a',0],['b',1],['child',0],['c',3],['d',3]]);
 assert.equal(after.regionalRemainingUJ-before.regionalRemainingUJ,7);
 assert.equal(after.actorUnallocatedUJ,before.actorUnallocatedUJ-7);
 assert.equal(pw.audit(b.state).workRemainingUJ,balance.workRemainingUJ);assert.equal(pw.audit(b.state).workSpentUJ,balance.workSpentUJ);
 assert.equal(JSON.stringify(a),snap);assert.ok(pw.step(b.state,command).retry);
 const filled=pw.step(b.state,cmd(b.state,'functional-fill','allocate-functional-work',{actor:'agent',networkId:'ring',maxWorkUJ:1000000}));
 assert.equal(filled.receipt.result.allocatedUJ,23993);
 assert.ok(prf.observe(filled.state,'ring').regions.every(x=>x.deficitUJ===0));
 const no=pw.step(filled.state,cmd(filled.state,'functional-no-deficit','allocate-functional-work',{actor:'agent',networkId:'ring',maxWorkUJ:1}));
 assert.equal(no.receipt.result.allocatedUJ,0);assert.deepEqual(pw.restore(pw.checkpoint(no.state)),no.state);
});
test('ORG-06: allocation cannot draw reserved work or issue new work',()=>{
 let s=differentiationFixture();
 const reserve=prf.observe(s,'ring').actorUnallocatedUJ;
 s=pw.step(s,cmd(s,'reserve-all','allocate-regional-work',{actor:'agent',networkId:'ring',bodyId:'a',direction:'allocate',workUJ:reserve})).state;
 const before=prf.observe(s,'ring'),r=pw.step(s,cmd(s,'allocation-without-reserve','allocate-functional-work',{actor:'agent',networkId:'ring',maxWorkUJ:1000}));
 assert.equal(r.receipt.result.allocatedUJ,0);assert.equal(r.receipt.result.unallocatedAfterUJ,0);
 assert.deepEqual(prf.observe(r.state,'ring'),before);
 assert.deepEqual(pw.restore(pw.checkpoint(r.state)),r.state);
});

test('ORG-10: differentiated native anatomy sustains 64 funded circulating samples with actual remesh and replay',()=>{
 const cfg=structuredClone(differentiationFixture().genesis);
 for(const r of cfg.perfusioPolicy[0].regions){r.initialWorkUJ=150000;r.targetWorkUJ=200000;}
 let s=pw.create(cfg);const base=pw.audit(s),c=difSplit(s),profile={roles:['tissue','reservoir'],targetWorkUJ:[160000,40000],vitalRateUJPerS:[200,600]};
 s=pw.step(s,{...c,vascularPartition:{...c.vascularPartition,differentiation:profile}}).state;
 let flowSamples=0,transportedG=0,childTransfers=0,handlingWorkUJ=0;
 for(let i=0;i<64;i++){
  s=tick(s,'org-live-'+i).state;const plan=vas.plan(s,'ring'),q=plan.selected;
  const shapeFor=(id,dg)=>{
   const b=s.mechanics.bodies.find(b=>b.id===id),x=s.matter.slots.find(x=>x.id===id),volume=x.grams[0][0]/2000000+(x.grams[1][1]+dg)/1000000;
   return {kind:'box',halfM:[b.shape.halfM[0],volume/(8*b.shape.halfM[0]*b.shape.halfM[2]),b.shape.halfM[2]]};
  };
  const out=pw.step(s,cmd(s,'org-live-flow-'+i,'circulate-material',{networkId:'ring',...(q?{sourceShape:shapeFor(q.from,-q.grams),targetShape:shapeFor(q.to,q.grams)}:{})}));
  if(q){flowSamples++;transportedG+=q.grams;handlingWorkUJ+=out.receipt.result.transfer.workUJ;if(q.from==='child'||q.to==='child')childTransfers++;}
  s=out.state;assert.deepEqual(pw.audit(s).constituentG,base.constituentG);
 }
 const v=vas.observe(s,'ring'),p=prf.observe(s,'ring'),g=org.observe(s,'agent').functionalGroups[0];
 assert.equal(v.ledger.samples,64);assert.ok(flowSamples>=16);assert.ok(transportedG>0&&childTransfers>0);
 assert.equal(v.ledger.transportedG,transportedG);assert.equal(v.ledger.handlingWorkUJ,handlingWorkUJ);
 const vital=p.regions.reduce((n,r)=>n+r.vitalSpentUJ,0);
 assert.equal(vital,6400);assert.equal(base.workRemainingUJ-pw.audit(s).workRemainingUJ,vital+v.ledger.pumpWorkUJ+handlingWorkUJ);
 assert.ok(reg.observe(s,'ring').regions.filter(x=>['b','child'].includes(x.bodyId)).every(r=>r.integrityPPM===999000));
 assert.equal(g.classification,'differentiated-functional-candidate');assert.equal(g.bodyIds.length,5);assert.equal(g.transportedGHistorical,transportedG);
 assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});

test('PHY-02: recursive vascularized secondary divisions conserve pressure, work, integrity and the parent demand clock',()=>{
 const cfg=structuredClone(differentiationFixture().genesis);
 cfg.vascularPolicy[0].compartments.forEach(c=>c.minG=20);
 let s=pw.create(cfg);const original=pw.audit(s),first=difSplit(s);delete first.partitionRatio;
 // Divide along the ring direction; then split the original child again.
 s=pw.step(s,first).state;
 const second={...difSplit(s),id:'phy-subsplit',bodyId:'b',newBodyId:'grandchild',seamJointId:'grandseam',axis:2,vascularPartition:{networkId:'ring',seamEdgeId:'grandflow',childEdgeIds:['seam-flow'],conductanceGPerPaS:.1,maxRateGps:100}};
 // Equal division is exact: 50 g / 2 / 2 is not integral, so choose
 // an original 48 g compartment, with consistent remesh at genesis.
 assert.throws(()=>pw.step(s,{...second,partitionRatio:{numerator:1,denominator:2}}),/nonintegral homogeneous partition/);
 const revised=structuredClone(cfg);const slot=revised.matter.slots.find(x=>x.id==='b');slot.grams[1][1]=48;
 revised.bodies.find(b=>b.id==='b').shape={kind:'box',halfM:[.05,.0524,.05]};
 s=pw.create(revised);const before=pw.audit(s);
 s=pw.step(s,{...first,expectedRevision:s.revision}).state;
 s=pw.step(s,{...second,expectedRevision:s.revision,partitionRatio:{numerator:1,denominator:2}}).state;
 const v=vas.observe(s,'ring'),p=prf.observe(s,'ring'),g=reg.observe(s,'ring');
 assert.equal(v.compartments.length,6);assert.equal(v.compartmentPartitions.length,2);
 assert.deepEqual(v.compartments.filter(x=>['b','grandchild','child'].includes(x.bodyId)).map(x=>x.liquidG),[12,12,24]);
 assert.deepEqual(p.regions.filter(x=>['b','grandchild','child'].includes(x.bodyId)).map(x=>x.remainingUJ),[2500,2500,5000]);
 assert.deepEqual(g.regions.filter(x=>['b','grandchild','child'].includes(x.bodyId)).map(x=>x.damageCapacity),[250000,250000,500000]);
 const advanced=tick(s,'recursive-clock').state;
 assert.deepEqual(prf.observe(advanced,'ring').regions.filter(x=>['b','grandchild','child'].includes(x.bodyId)).map(x=>x.vitalDueUJ),[25,25,50]);
 assert.deepEqual(pw.restore(pw.checkpoint(advanced)),advanced);
 const snap=JSON.stringify(s);assert.throws(()=>pw.step(s,cmd(s,'bad-merge','merge-anatomical-bodies',{actor:'agent',bodyId:'b',otherBodyId:'child',seamJointId:'seam'})),/descendant partitions closed/);assert.equal(JSON.stringify(s),snap);
 s=pw.step(s,cmd(s,'phy-merge-grand','merge-anatomical-bodies',{actor:'agent',bodyId:'b',otherBodyId:'grandchild',seamJointId:'grandseam'})).state;
 s=pw.step(s,cmd(s,'phy-merge-child','merge-anatomical-bodies',{actor:'agent',bodyId:'b',otherBodyId:'child',seamJointId:'seam'})).state;
 assert.deepEqual(pw.audit(s).constituentG,before.constituentG);assert.equal(pw.audit(s).workRemainingUJ,before.workRemainingUJ);
 assert.equal(vas.observe(s,'ring').compartments.length,4);assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});

test('PHY-06/07: bounded autonomous redistribution reserves surplus for subsequent vital demand, not fictitious transport',()=>{
 const cfg=structuredClone(differentiationFixture().genesis);
 cfg.vascularPolicy[0].pump.regulation={targetFillPPM:200000,minConductancePPM:250000,minHeadPPM:250000,rebalanceRateUJPerS:8000};
 const n=cfg.perfusioPolicy[0];
 for(const r of n.regions){r.initialWorkUJ=({a:30000,b:0,c:10000,d:10000})[r.bodyId];r.targetWorkUJ=10000;r.vitalRateUJPerS=r.bodyId==='b'?800:0;}
 let s=pw.create(cfg);const base=pw.audit(s),snapshot=JSON.stringify(s);
 const a=tick(s,'physio-rebalance-0'),v=prf.observe(a.state,'ring'),report=a.receipt.result.physiologicalRebalance[0];
 assert.equal(report.reallocatedUJ,1000);assert.equal(report.physicalTransportG,0);
 assert.equal(v.regions.find(x=>x.bodyId==='a').remainingUJ,29000);
 assert.equal(v.regions.find(x=>x.bodyId==='b').remainingUJ,1000);
 assert.equal(v.regions.find(x=>x.bodyId==='b').unmetVitalUJ,100);
 assert.equal(pw.audit(a.state).workRemainingUJ,base.workRemainingUJ);assert.equal(JSON.stringify(s),snapshot);
 s=tick(a.state,'physio-rebalance-1').state;
 const p=prf.observe(s,'ring');
 assert.equal(p.regions.find(x=>x.bodyId==='b').vitalSpentUJ,100);
 assert.equal(p.regions.find(x=>x.bodyId==='b').unmetVitalUJ,100);
 assert.equal(pw.audit(s).workRemainingUJ,base.workRemainingUJ-100);
 assert.deepEqual(pw.audit(s).constituentG,base.constituentG);
 assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});

test('ADA-06: paid remodel strengthens actual unloaded material-backed link, retaining its original constitutive law',()=>{
 const {s,law}=structuralFixture(10000,false),snap=JSON.stringify(s),before=pw.audit(s),old=s.links[0];
 const c=cmd(s,'ada-remodel','remodel-structural-link',{actor:'agent',networkId:'ring',bodyId:'b',linkId:'tissue-link',areaM2:.004,thicknessM:.001,law});
 const a=pw.step(s,c),r=a.receipt.result;
 assert.equal(r.mechanicalCapacityRemodeled,true);assert.equal(r.workUJ,160);assert.equal(r.reconditionedMaterialG,8);
 assert.equal(a.state.links[0].stiffnessNpm,old.stiffnessNpm*2);assert.equal(a.state.links[0].breakForceN,old.breakForceN*2);
 assert.equal(a.state.links[0].materialSlot,old.materialSlot);assert.equal(a.state.links[0].broken,false);
 assert.equal(pw.audit(a.state).workRemainingUJ,before.workRemainingUJ-160);
 assert.deepEqual(pw.audit(a.state).constituentG,before.constituentG);
 assert.equal(reg.observe(a.state,'ring').regions.find(x=>x.bodyId==='b').structuralRepairSpentUJ,160);
 assert.equal(JSON.stringify(s),snap);assert.ok(pw.step(a.state,c).retry);
 assert.throws(()=>pw.step(s,{...c,law:{...law,dryFactor:.2}}),/original material law/);
 const poor=structuralFixture(159,false).s;assert.throws(()=>pw.step(poor,{...c,expectedRevision:poor.revision}),/local structural repair reserve/);
 assert.deepEqual(pw.restore(pw.checkpoint(a.state)),a.state);
});
