import test from 'node:test';
import assert from 'node:assert/strict';
import {HydrosMaterials,cinematicaPhysicalWorldPort as pw,vascularisPort as vas,organogenesisPort as org} from '../index.js';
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
