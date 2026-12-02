import test from 'node:test';
import assert from 'node:assert/strict';
import {HydrosMaterials,cinematicaPhysicalWorldPort as pw,vascularisPort as vas,organogenesisPort as org,adaptationProposal,physiologicalAdaptationPort as ada,physicalCompositionPort as composition} from '../index.js';
const z=[0,0,0],shape=g=>({kind:'box',halfM:[.05,.05+g*.00005,.05]});
export function createPulsatioFixture({workUJ=1000000,headPa=1000}={}){
 const reg=new HydrosMaterials();for(const [id,density] of [['matrix',2000],['water',1000]])reg.registerSubstance({id,revision:1,properties:{density:{value:density,status:'estimated',source:'synthetic'}},provenance:{kind:'test',source:'synthetic'}});
 // Four boxes in a square: every ring edge has face contact;
 // growth along Y is tangential to every transport interface.
 const rows=[['a',[0,.5,0]],['b',[.1,.5,0]],['c',[.1,.5,.1]],['d',[0,.5,.1]]];
 return pw.create({materialModel:'condensed-rigid-v1',vascularPolicy:[{id:'ring',actorId:'agent',constituent:1,compartments:rows.map(([bodyId])=>({bodyId,role:'tissue',referenceG:0,referencePressurePa:0,stiffnessPaPerG:10,minG:25,maxG:200})),edges:[{id:'ab',a:'a',b:'b',conductanceGPerPaS:.1,maxRateGps:100},{id:'bc',a:'b',b:'c',conductanceGPerPaS:.1,maxRateGps:100},{id:'cd',a:'c',b:'d',conductanceGPerPaS:.1,maxRateGps:100},{id:'da',a:'d',b:'a',conductanceGPerPaS:.1,maxRateGps:100}],pump:{edgeId:'ab',headPa,sampleS:.125,contractSamples:2,relaxSamples:2}}],matter:{registry:reg.snapshot(),materials:['matrix','water'].map(id=>({ref:{id,revision:1},latentUJPerG:null})),slots:rows.map(([id,positionM])=>({id,kind:'bulk',positionM,grams:[[2000,0,0],[0,50,0]],porosity:0,areaM2:1,capacityM3:1})),actors:[{id:'agent',positionM:[0,.5,0],reachM:1,forceN:100,gripN:100,gripFriction:0,torqueNm:10,workUJ}],heatUJ:1e9,gravityMps2:0,handlingUJPerG:10,excavationUJPerG:100,compactionPa:100},bodies:rows.map(([id])=>({id,shape:shape(50),velocityMps:z,angularMomentum:z,orientation:[1,0,0,0],friction:0,restitution:0})),supports:[],actorBindings:[{actorId:'agent',bodyId:'a'}],actorSegments:rows.slice(1).map(([bodyId])=>({actorId:'agent',bodyId}))});
}
const cmd=(s,id,kind,p)=>({id,kind,expectedRevision:s.revision,...p});
function sample(s,i){
 const a=pw.step(s,cmd(s,'advance-'+i,'advance',{durationS:.125,substeps:1,iterations:32,skinM:.001})).state,p=vas.plan(a,'ring'),v=vas.observe(a,'ring'),q=p.selected,g=id=>v.compartments.find(c=>c.bodyId===id).liquidG;
 return {a,p,c:cmd(a,'pump-'+i,'circulate-material',{networkId:'ring',...(q?{sourceShape:shape(g(q.from)-q.grams),targetShape:shape(g(q.to)+q.grams)}:{})})};
}
test('PUL: first contraction funds uphill transfer, compliance and loss close, retry exact',()=>{
 const s=createPulsatioFixture(),{a,p,c}=sample(s,0),snap=JSON.stringify(a),r=pw.step(a,c),v=vas.observe(r.state,'ring');
 assert.equal(p.phase,'contraction');assert.equal(p.selected.edgeId,'ab');assert.equal(p.selected.grams,12);assert.ok(Math.abs(p.pumpWorkUJ-12000)<=1);
 assert.ok(Math.abs(v.complianceEnergyJ-p.complianceEnergyBeforeJ-.00144)<1e-12);
 assert.ok(Math.abs(v.ledger.pumpWorkUJ/1e6-v.ledger.complianceDeltaJ-v.ledger.hydraulicLossJ)<1e-12);
 assert.equal(a.matter.actors[0].workUJ-r.state.matter.actors[0].workUJ,p.pumpWorkUJ+120);assert.deepEqual(pw.audit(r.state).constituentG,[8000,200]);
 assert.equal(JSON.stringify(a),snap);assert.ok(pw.step(r.state,c).retry);assert.deepEqual(pw.restore(pw.checkpoint(r.state)),r.state);
});
test('PUL: insufficient pump reserve refuses entire material transaction',()=>{
 const s=createPulsatioFixture({workUJ:12119}),{a,c}=sample(s,0),snap=JSON.stringify(a);
 assert.throws(()=>pw.step(a,c),/pump work budget/);assert.equal(JSON.stringify(a),snap);
});
test('PUL: 64 samples in directed ring, funded flow and exact replay',()=>{
 let s=createPulsatioFixture();
 for(let i=0;i<64;i++){const {a,c}=sample(s,i);s=pw.step(a,c).state;assert.deepEqual(pw.audit(s).constituentG,[8000,200]);}
 const v=vas.observe(s,'ring');assert.equal(v.ledger.samples,64);assert.ok(v.ledger.edgeTransportG.every(e=>e.grams>0));assert.equal(v.ledger.pumpSamples,32);
 assert.ok(Math.abs(v.ledger.pumpWorkUJ/1e6-v.ledger.complianceDeltaJ-v.ledger.hydraulicLossJ)<1e-9);assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});

test('DIF-01/04: active directed ring subdivision preserves pump history and phase, inverse fusion archives seam',()=>{
 const cfg=structuredClone(createPulsatioFixture().genesis);cfg.vascularPolicy[0].compartments.forEach(c=>c.minG=24);
 let s=pw.create(cfg);const first=sample(s,0);s=pw.step(first.a,first.c).state;
 const prior=vas.observe(s,'ring'),snap=JSON.stringify(s),command=cmd(s,'active-split','split-anatomical-body',{actor:'agent',bodyId:'b',newBodyId:'child',seamJointId:'seam',axis:2,vascularPartition:{networkId:'ring',seamEdgeId:'seam-flow',childEdgeIds:['bc'],conductanceGPerPaS:.1,maxRateGps:100}});
 const a=pw.step(s,command),v=vas.observe(a.state,'ring'),r=a.receipt.result.vascularMigration;
 assert.equal(v.compartments.length,5);assert.equal(v.edges.length,5);assert.equal(v.edges.find(e=>e.id==='bc').a,'child');
 assert.deepEqual(v.ledger.edgeTransportG.slice(0,4),prior.ledger.edgeTransportG);
 assert.deepEqual(v.ledger.edgeTransportG[4],{edgeId:'seam-flow',grams:0});
 assert.equal(v.ledger.samples,prior.ledger.samples);assert.equal(v.phase,prior.phase);assert.equal(v.ledger.pumpWorkUJ,prior.ledger.pumpWorkUJ);
 assert.equal(r.retainedPumpSamples,prior.ledger.pumpSamples);assert.ok(Math.abs(v.complianceEnergyJ-prior.complianceEnergyJ)<1e-10);
 assert.equal(JSON.stringify(s),snap);assert.deepEqual(pw.audit(a.state).constituentG,pw.audit(s).constituentG);
 assert.deepEqual(pw.restore(pw.checkpoint(a.state)),a.state);
 const b=pw.step(a.state,cmd(a.state,'active-fuse','merge-anatomical-bodies',{actor:'agent',bodyId:'b',otherBodyId:'child',seamJointId:'seam'})),after=vas.observe(b.state,'ring');
 assert.equal(after.compartments.length,4);assert.equal(after.phase,prior.phase);assert.deepEqual(after.ledger.edgeTransportG,prior.ledger.edgeTransportG);
 assert.deepEqual(after.ledger.retiredEdgeTransportG,[{edgeId:'seam-flow',grams:0}]);assert.deepEqual(pw.restore(pw.checkpoint(b.state)),b.state);
});
test('DIF-01/04: post-subdivision active circulation uses effective pressure law and spends native work',()=>{
 const cfg=structuredClone(createPulsatioFixture().genesis);cfg.vascularPolicy[0].compartments.forEach(c=>c.minG=24);
 let s=pw.create(cfg);const first=sample(s,0);s=pw.step(first.a,first.c).state;
 s=pw.step(s,cmd(s,'active-split','split-anatomical-body',{actor:'agent',bodyId:'b',newBodyId:'child',seamJointId:'seam',axis:2,vascularPartition:{networkId:'ring',seamEdgeId:'seam-flow',childEdgeIds:['bc'],conductanceGPerPaS:.1,maxRateGps:100}})).state;
 const a=pw.step(s,cmd(s,'advance-1','advance',{durationS:.125,substeps:1,iterations:32,skinM:.001})).state,plan=vas.plan(a,'ring'),q=plan.selected;
 assert.ok(q);assert.equal(q.from,'child');assert.equal(q.to,'c');
 const shapeFor=(id,dg)=>{const b=a.mechanics.bodies.find(b=>b.id===id),x=a.matter.slots.find(x=>x.id===id),volume=x.grams[0][0]/2000000+(x.grams[1][1]+dg)/1000000;return {kind:'box',halfM:[b.shape.halfM[0],volume/(8*b.shape.halfM[0]*b.shape.halfM[2]),b.shape.halfM[2]]};};
 const r=pw.step(a,cmd(a,'pump-1','circulate-material',{networkId:'ring',sourceShape:shapeFor(q.from,-q.grams),targetShape:shapeFor(q.to,q.grams)})),after=vas.observe(r.state,'ring');
 assert.equal(after.ledger.samples,2);assert.equal(after.phase,'relaxation');assert.equal(after.ledger.edgeTransportG.find(x=>x.edgeId==='bc').grams,q.grams);
 assert.deepEqual(pw.audit(r.state).constituentG,[8000,200]);assert.deepEqual(pw.restore(pw.checkpoint(r.state)),r.state);
});

function passiveAnastomosisFixture(){
 const cfg=structuredClone(createPulsatioFixture().genesis);
 delete cfg.vascularPolicy[0].pump;cfg.vascularPolicy[0].edges.pop();
 for(const x of cfg.matter.slots){const g=x.id==='a'?20:x.id==='d'?80:50;x.grams[1][1]=g;cfg.bodies.find(b=>b.id===x.id).shape=shape(g);}
 return pw.create(cfg);
}
const anastomosis=s=>cmd(s,'org-anastomosis','extend-vascular-network',{actor:'agent',networkId:'ring',edge:{id:'da',a:'d',b:'a',conductanceGPerPaS:.1,maxRateGps:100}});
test('ORG-04: passive anastomosis admits actual face contact and then carries native liquid',()=>{
 const s=passiveAnastomosisFixture(),snapshot=JSON.stringify(s),before=pw.audit(s),prior=vas.observe(s,'ring');
 const c=anastomosis(s),a=pw.step(s,c),v=vas.observe(a.state,'ring');
 assert.equal(v.edges.length,4);assert.equal(v.topologyRevision,1);assert.deepEqual(v.ledger.fractions.slice(0,3),prior.ledger.fractions);
 assert.equal(JSON.stringify(s),snapshot);assert.equal(pw.audit(a.state).workRemainingUJ,before.workRemainingUJ);
 assert.deepEqual(pw.audit(a.state).constituentG,before.constituentG);assert.ok(pw.step(a.state,c).retry);
 const q=sample(a.state,0);assert.equal(q.p.selected.edgeId,'da');assert.equal(q.p.selected.from,'d');assert.equal(q.p.selected.to,'a');assert.ok(q.p.selected.grams>0);
 const b=pw.step(q.a,q.c),g=org.observe(b.state,'agent').functionalGroups[0];
 assert.equal(g.lastSample.edgeId,'da');assert.equal(g.lastSample.transportedG,q.p.selected.grams);assert.equal(g.activityEvidence,'last-sample-transport');
 assert.equal(pw.audit(b.state).workRemainingUJ,before.workRemainingUJ-q.p.selected.grams*10);assert.deepEqual(pw.audit(b.state).constituentG,before.constituentG);
 assert.deepEqual(pw.restore(pw.checkpoint(b.state)),b.state);
});
test('ORG-04: powered ring, diagonal point contact and duplicate edge are refused atomically',()=>{
 const a=createPulsatioFixture(),as=JSON.stringify(a);
 assert.throws(()=>pw.step(a,anastomosis(a)),/passive network authority/);assert.equal(JSON.stringify(a),as);
 const s=passiveAnastomosisFixture(),snap=JSON.stringify(s),c=anastomosis(s);
 assert.throws(()=>pw.step(s,{...c,edge:{...c.edge,a:'a',b:'c'}}),/confirmed face contact/);
 assert.throws(()=>pw.step(s,{...c,edge:{...c.edge,a:'a',b:'b'}}),/new passive edge law/);
 assert.equal(JSON.stringify(s),snap);
});

function multifocusFixture(regional=false){
 const cfg=structuredClone(createPulsatioFixture().genesis);
 cfg.vascularPolicy[0].pump.additionalFoci=[{edgeId:'cd',headPa:1000,phaseOffsetSamples:2}];
 if(regional)cfg.perfusioPolicy=[{networkId:'ring',regions:['a','b','c','d'].map(bodyId=>({bodyId,initialWorkUJ:200000,targetWorkUJ:200000,vitalRateUJPerS:0}))}];
 return pw.create(cfg);
}
test('ORG-05/10: phase-shifted foci share the native pump budget over 64 circulating samples',()=>{
 for(const regional of [false,true]){
  let s=multifocusFixture(regional),before=pw.audit(s),transfers=0;
  for(let i=0;i<64;i++){
   const {a,p,c}=sample(s,i);
   assert.equal(p.pumpFoci[0].phase,i%4<2?'contraction':'relaxation');
   assert.equal(p.pumpFoci[1].phase,i%4<2?'relaxation':'contraction');
   if(p.selected)transfers+=p.selected.grams;
   s=pw.step(a,c).state;
   assert.deepEqual(pw.audit(s).constituentG,before.constituentG);
  }
  const v=vas.observe(s,'ring'),f=v.ledger.focusLedger;
  assert.ok(transfers>0);assert.equal(v.ledger.transportedG,transfers);
  assert.deepEqual(f.map(x=>x.contractionSamples),[32,32]);
  assert.ok(f.every(x=>x.workUJ>0&&x.fundedTransfers>0));
  assert.equal(f.reduce((n,x)=>n+x.workUJ,0),v.ledger.pumpWorkUJ);
  assert.equal(before.workRemainingUJ-pw.audit(s).workRemainingUJ,v.ledger.pumpWorkUJ+v.ledger.handlingWorkUJ);
  assert.deepEqual(org.observe(s,'agent').functionalGroups[0].focusLedger,f);
  assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
 }
});
test('ORG-04/05: opt-in powered graph admits strongly connected branching and rejects one-way disconnected return',()=>{
 const cfg=structuredClone(createPulsatioFixture().genesis),n=cfg.vascularPolicy[0];
 const rows=[['a',[0,.5,0]],['b',[.1,.5,0]],['c',[.2,.5,0]],['d',[0,.5,.1]],['e',[.1,.5,.1]],['f',[.2,.5,.1]]];
 cfg.matter.slots=rows.map(([id,positionM])=>({...structuredClone(cfg.matter.slots[0]),id,positionM}));
 cfg.bodies=rows.map(([id])=>({...structuredClone(cfg.bodies[0]),id}));cfg.actorSegments=rows.slice(1).map(([bodyId])=>({actorId:'agent',bodyId}));
 n.compartments=rows.map(([bodyId])=>({...n.compartments[0],bodyId}));
 n.edges=[['ab','a','b'],['be','b','e'],['ed','e','d'],['da','d','a'],['ef','e','f'],['fc','f','c'],['cb','c','b']].map(([id,a,b])=>({id,a,b,conductanceGPerPaS:.1,maxRateGps:100}));
 n.pump.topologyMode='strongly-connected-v1';
 n.pump.additionalFoci=[{edgeId:'ef',headPa:1000,phaseOffsetSamples:2}];
 let s=pw.create(cfg);assert.equal(vas.observe(s,'ring').edges.length,7);
 for(let i=0;i<16;i++){const {a,c}=sample(s,i);s=pw.step(a,c).state;}
 const v=vas.observe(s,'ring');assert.ok(v.ledger.transportedG>0);assert.ok(v.ledger.focusLedger.every(f=>f.workUJ>0));
 assert.deepEqual(pw.audit(s).constituentG,[12000,300]);assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
 const bad=structuredClone(cfg);bad.vascularPolicy[0].edges=bad.vascularPolicy[0].edges.filter(e=>e.id!=='cb');
 assert.throws(()=>pw.create(bad),/strongly connected directed graph/);
});

function regulatedFixture({multi=false,field=false}={}){
 const cfg=structuredClone(createPulsatioFixture().genesis);
 const n=cfg.vascularPolicy[0];n.pump.regulation={targetFillPPM:200000,minConductancePPM:250000,minHeadPPM:250000};
 if(multi)n.pump.additionalFoci=[{edgeId:'cd',headPa:1000,phaseOffsetSamples:2}];
 if(field)cfg.perturbatioPolicy={initialWorkUJ:100000,costUJPerMs:10,maxRadiusM:1,propagationMps:100,maxDurationMs:1000,maxPhaseDelaySamples:2};
 for(const x of cfg.matter.slots){const g=({a:90,b:30,c:90,d:30})[x.id];x.grams[1][1]=g;cfg.bodies.find(b=>b.id===x.id).shape=shape(g);}
 return pw.create(cfg);
}
test('PHY-03/04/05/07/10: bounded feedback drives native liquid toward pressure targets over 64 samples',()=>{
 for(const multi of [false,true]){
  let s=regulatedFixture({multi}),before=pw.audit(s),start=vas.observe(s,'ring').regulation.totalDeficitG,flow=0;
  for(let i=0;i<64;i++){
   const {a,p,c}=sample(s,i);
   for(const q of p.candidates){
    const from=p.regulation.regions.find(r=>r.bodyId===q.from),to=p.regulation.regions.find(r=>r.bodyId===q.to);
    assert.ok(q.grams<=from.donatableG&&q.grams<=to.deficitG);
    assert.ok(q.regulation.conductancePPM<=1000000&&q.regulation.headPPM<=1000000);
   }
   if(p.selected)flow+=p.selected.grams;
   s=pw.step(a,c).state;
   assert.deepEqual(pw.audit(s).constituentG,before.constituentG);
   assert.ok(vas.observe(s,'ring').compartments.every(r=>r.liquidG>=r.minG));
  }
  const v=vas.observe(s,'ring');
  assert.ok(flow>0&&v.regulation.totalDeficitG<start);
  assert.equal(v.ledger.transportedG,flow);
  assert.equal(before.workRemainingUJ-pw.audit(s).workRemainingUJ,v.ledger.pumpWorkUJ+v.ledger.handlingWorkUJ);
  assert.deepEqual(org.observe(s,'agent').functionalGroups[0].regulation,v.regulation);
  assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
 }
});
test('PHY-09: pressure feedback respects externally funded conductance attenuation',()=>{
 let s=regulatedFixture({field:true});const unperturbed=sample(s,0),base=unperturbed.p.candidates.find(q=>q.edgeId==='ab');
 s=pw.step(s,cmd(s,'physio-pulse','emit-psi-pulse',{originM:[0,.5,0],radiusM:.5,amplitudePPM:1000000,durationMs:1000})).state;
 const {a,p,c}=sample(s,0),q=p.candidates.find(q=>q.edgeId==='ab');
 assert.ok(q.rateGps<=base.rateGps);assert.ok(q.headPa<=base.headPa);
 const out=pw.step(a,c);assert.deepEqual(pw.audit(out.state).constituentG,pw.audit(s).constituentG);
 assert.deepEqual(out.state.perturbations,s.perturbations);assert.deepEqual(pw.restore(pw.checkpoint(out.state)),out.state);
});

test('PHY-08: funded liquid remesh relocates a supported ball-joint anchor by a shared displacement',()=>{
 const cfg=structuredClone(regulatedFixture().genesis);
 for(const [id,g] of [['c',30],['d',90]]){cfg.matter.slots.find(x=>x.id===id).grams[1][1]=g;cfg.bodies.find(x=>x.id===id).shape=shape(g);}
 let s=pw.create(cfg);s=pw.step(s,cmd(s,'physio-joint','attach-joint',{actor:'agent',a:'a',b:'d',jointId:'ad-joint',jointKind:'ball',contactIndex:0,maxGapM:.001,maxForceN:10,maxTorqueNm:1})).state;
 const {a,p,c}=sample(s,0),snap=JSON.stringify(a),before=pw.audit(a);
 assert.equal(p.selected.edgeId,'ab');
 assert.throws(()=>pw.step(a,c),/growth joint anchor leaves material/);assert.equal(JSON.stringify(a),snap);
 const out=pw.step(a,{...c,remodelMode:'common-box-anchor-v1'}),j=out.receipt.result.transfer.jointChanges.find(j=>j.jointId==='ad-joint');
 assert.ok(j.migration&&Math.hypot(...j.migration.worldDisplacementM)>0);
 assert.equal(out.state.mechanics.joints.find(j=>j.id==='ad-joint').maxForceN,10);
 assert.deepEqual(pw.audit(out.state).constituentG,before.constituentG);
 assert.equal(before.workRemainingUJ-pw.audit(out.state).workRemainingUJ,out.receipt.result.transfer.workUJ+p.pumpWorkUJ);
 assert.deepEqual(pw.restore(pw.checkpoint(out.state)),out.state);
});
test('PHY-09/10: native pressure regulation resumes funded circulation after a temporary external field',()=>{
 let s=regulatedFixture({field:true});const before=pw.audit(s),start=vas.observe(s,'ring').regulation.totalDeficitG;
 s=pw.step(s,cmd(s,'long-physio-field','emit-psi-pulse',{originM:[0,.5,0],radiusM:.5,amplitudePPM:1000000,durationMs:1000})).state;
 const ledger=structuredClone(s.perturbations);let affected=0,resumed=0;
 for(let i=0;i<64;i++){
  const {a,p,c}=sample(s,i);
  if(p.perturbation.regions.some(r=>r.exposurePPM>0))affected++;
  else if(p.selected)resumed+=p.selected.grams;
  s=pw.step(a,c).state;
 }
 const v=vas.observe(s,'ring');assert.ok(affected>0&&resumed>0);
 assert.ok(v.perturbation.regions.every(r=>r.exposurePPM===0));
 assert.ok(v.regulation.totalDeficitG<start);assert.deepEqual(s.perturbations,ledger);
 assert.deepEqual(pw.audit(s).constituentG,before.constituentG);
 assert.equal(before.workRemainingUJ-pw.audit(s).workRemainingUJ,v.ledger.pumpWorkUJ+v.ledger.handlingWorkUJ);
 assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});

test('ADA-02/03/04/05/09: persistent evidence permits paid bounded durable calibration, with exact replay',()=>{
 const cfg=structuredClone(regulatedFixture().genesis);
 const n=cfg.vascularPolicy[0];n.pump.regulation.adaptation={windowSamples:4,stepPPM:50000,minTargetPPM:100000,maxTargetPPM:500000,initialConductancePPM:1000,workUJPer1000PPM:2};
 let s=pw.create(cfg);const base=pw.audit(s);
 for(let i=0;i<4;i++){const {a,c}=sample(s,i);s=pw.step(a,c).state;}
 const m=vas.observe(s,'ring').adaptation;
 assert.equal(m.samples,4);assert.equal(m.regions.find(r=>r.bodyId==='b').deficitSamples,4);
 const proposed=adaptationProposal(m,'conductance','ab');assert.equal(proposed.workUJ,100);
 const before=pw.audit(s),snapshot=JSON.stringify(s);
 const c=cmd(s,'adapt-conductance','adapt-physiology',{actor:'agent',networkId:'ring',adaptationKind:'conductance',targetId:'ab'});
 const out=pw.step(s,c),v=vas.observe(out.state,'ring');
 assert.equal(v.adaptation.edges.find(e=>e.edgeId==='ab').conductancePPM,51000);
 assert.equal(before.workRemainingUJ-pw.audit(out.state).workRemainingUJ,100);
 assert.deepEqual(pw.audit(out.state).constituentG,base.constituentG);assert.equal(JSON.stringify(s),snapshot);
 assert.ok(pw.step(out.state,c).retry);
 assert.throws(()=>pw.step(out.state,cmd(out.state,'too-early','adapt-physiology',{actor:'agent',networkId:'ring',adaptationKind:'target',targetId:'b'})),/fresh full evidence window/);
 s=out.state;
 for(let i=4;i<8;i++){const {a,c}=sample(s,i);s=pw.step(a,c).state;}
 const next=vas.observe(s,'ring').adaptation,proposal=adaptationProposal(next,'target','b');
 const b=pw.step(s,cmd(s,'adapt-target','adapt-physiology',{actor:'agent',networkId:'ring',adaptationKind:'target',targetId:'b'}));
 const after=vas.observe(b.state,'ring');assert.equal(after.adaptation.regions.find(r=>r.bodyId==='b').targetFillPPM,150000);
 assert.equal(proposal.workUJ,100);assert.equal(after.adaptation.workUJ,200);
 assert.equal(after.regulation.regions.find(r=>r.bodyId==='b').targetG,51);
 assert.deepEqual(org.observe(b.state,'agent').functionalGroups[0].adaptation,after.adaptation);
 assert.deepEqual(pw.restore(pw.checkpoint(b.state)),b.state);
});

test('ADA-07: recursive multifocus ring partitions preserve focus identities, phase and native expenditure',()=>{
 const cfg=structuredClone(createPulsatioFixture().genesis);
 cfg.vascularPolicy[0].pump.additionalFoci=[{edgeId:'bc',headPa:1000,phaseOffsetSamples:2}];
 cfg.vascularPolicy[0].compartments.forEach(c=>c.minG=20);
 const x=cfg.matter.slots.find(x=>x.id==='b');x.grams[1][1]=48;cfg.bodies.find(b=>b.id==='b').shape=shape(48);
 let s=pw.create(cfg);const original=pw.audit(s),prior=vas.observe(s,'ring');
 const split=(s,id,bodyId,newBodyId,seamJointId,seamEdgeId,edgeId)=>cmd(s,id,'split-anatomical-body',{actor:'agent',bodyId,newBodyId,seamJointId,axis:2,partitionRatio:{numerator:1,denominator:2},vascularPartition:{networkId:'ring',seamEdgeId,childEdgeIds:[edgeId],conductanceGPerPaS:.1,maxRateGps:100}});
 s=pw.step(s,split(s,'ada-split','b','child','seam','seam-flow','bc')).state;
 s=pw.step(s,split(s,'ada-nested','b','grandchild','grandseam','grandflow','seam-flow')).state;
 const v=vas.observe(s,'ring');
 assert.equal(v.compartments.length,6);assert.deepEqual(v.pumpFoci,prior.pumpFoci);
 assert.deepEqual(v.ledger.focusLedger,prior.ledger.focusLedger);
 const a=pw.step(s,cmd(s,'ada-fuse-nested','merge-anatomical-bodies',{actor:'agent',bodyId:'b',otherBodyId:'grandchild',seamJointId:'grandseam'})).state;
 s=pw.step(a,cmd(a,'ada-fuse','merge-anatomical-bodies',{actor:'agent',bodyId:'b',otherBodyId:'child',seamJointId:'seam'})).state;
 const b=vas.observe(s,'ring');assert.deepEqual(b.pumpFoci,prior.pumpFoci);assert.deepEqual(b.ledger.focusLedger,prior.ledger.focusLedger);
 for(let i=0;i<16;i++){const {a,c}=sample(s,i);s=pw.step(a,c).state;}
 const after=vas.observe(s,'ring');assert.ok(after.ledger.transportedG>0);assert.deepEqual(after.ledger.focusLedger.map(f=>f.contractionSamples),[8,8]);
 assert.deepEqual(pw.audit(s).constituentG,original.constituentG);
 assert.equal(original.workRemainingUJ-pw.audit(s).workRemainingUJ,after.ledger.pumpWorkUJ+after.ledger.handlingWorkUJ);
 assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});

test('ADA-08/09/10: repeated witnessed external pulses, conservative recovery calibration and 64 native samples',()=>{
 const cfg=structuredClone(regulatedFixture({field:true}).genesis);
 cfg.vascularPolicy[0].pump.regulation.adaptation={windowSamples:4,stepPPM:100000,minTargetPPM:100000,maxTargetPPM:500000,initialConductancePPM:1000,workUJPer1000PPM:2};
 let s=pw.create(cfg);const base=pw.audit(s),start=vas.observe(s,'ring').regulation.totalDeficitG;
 for(let i=0;i<16;i++){
  if(i===0||i===8)s=pw.step(s,cmd(s,'ada-pulse-'+i,'emit-psi-pulse',{originM:[0,.5,0],radiusM:.5,amplitudePPM:1000000,durationMs:500})).state;
  const {a,c}=sample(s,i);s=pw.step(a,c).state;
  if(i===7)assert.throws(()=>adaptationProposal(ada.observe(s,'ring'),'post-psi-conductance','ab'),/two witnessed external pulses/);
 }
 const memory=ada.observe(s,'ring'),external=structuredClone(s.perturbations),snap=JSON.stringify(s);
 assert.deepEqual(memory.edges.find(e=>e.edgeId==='ab').observedPulseIds,['ada-pulse-0','ada-pulse-8']);
 assert.equal(memory.totalSamples,16);assert.ok(memory.regions.find(r=>r.bodyId==='b').lifetimeExposedSamples>0);
 const command=cmd(s,'ada-post-psi','adapt-physiology',{actor:'agent',networkId:'ring',adaptationKind:'post-psi-conductance',targetId:'ab'});
 const preview=ada.preview(s,command);assert.equal(preview.committed,false);assert.equal(preview.receipt.result.trigger,'post-psi-recovery');assert.equal(JSON.stringify(s),snap);
 const applied=pw.step(s,preview.command);assert.deepEqual(applied.receipt,preview.receipt);assert.equal(applied.receipt.result.workUJ,200);
 s=applied.state;let control=JSON.parse(snap);
 assert.throws(()=>ada.preview(s,command),/fresh adaptive native proposal/);
 for(let i=16;i<64;i++){
  for(const which of ['adapted','control']){
   const state=which==='adapted'?s:control,{a,c}=sample(state,i),next=pw.step(a,c).state;
   assert.deepEqual(pw.audit(next).constituentG,base.constituentG);
   if(which==='adapted')s=next;else control=next;
  }
 }
 const v=vas.observe(s,'ring'),unadapted=vas.observe(control,'ring');
 assert.equal(v.ledger.samples,64);assert.ok(v.ledger.transportedG>unadapted.ledger.transportedG);
 assert.ok(v.regulation.totalDeficitG<start&&v.regulation.totalDeficitG<unadapted.regulation.totalDeficitG);
 assert.equal(v.adaptation.workUJ,200);
 assert.equal(base.workRemainingUJ-pw.audit(s).workRemainingUJ,v.ledger.pumpWorkUJ+v.ledger.handlingWorkUJ+v.adaptation.workUJ);
 assert.deepEqual(s.perturbations,external);assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});

test('EXE-06: native circulation is a composable, materially witnessed and budgeted interaction',()=>{
 const s=createPulsatioFixture(),snap=JSON.stringify(s),{p,c}=sample(s,0),q=p.selected;
 const native={...c,id:'exe-fluid'};delete native.expectedRevision;
 const plan={version:1,id:'exe-circulation',expectedRevision:s.revision,maxDurationS:.125,budgets:[{actorId:'agent',maxWorkUJ:20000}],stages:[
 {command:{id:'exe-fluid-advance',kind:'advance',durationS:.125,substeps:1,iterations:32,skinM:.001}},
 {command:native,witnesses:[{kind:'material-transfer',from:q.from,to:q.to,constituent:1,phase:'liquid',grams:q.grams},{kind:'contact',a:q.from,b:q.to,minPoints:3,maxDepthM:.0001}]}]};
 const out=composition.execute(s,plan),stage=out.receipt.stages[1];
 assert.deepEqual(stage.witnesses[0].measured,{sourceDebitG:12,targetCreditG:12});
 assert.equal(stage.command.expectedRevision,1);assert.equal(stage.receipt.revision,2);
 assert.equal(out.receipt.workUJ,p.pumpWorkUJ+120);assert.deepEqual(pw.audit(out.state).constituentG,pw.audit(s).constituentG);
 const bad=structuredClone(plan);bad.stages[1].witnesses[0].grams++;
 assert.throws(()=>composition.execute(s,bad),/unmet physical witness material-transfer/);
 assert.equal(JSON.stringify(s),snap);assert.deepEqual(pw.restore(pw.checkpoint(out.state)),out.state);
});
