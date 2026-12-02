import test from 'node:test';
import assert from 'node:assert/strict';
import {HydrosMaterials,cinematicaPhysicalWorldPort as pw,vascularisPort as vas,perfusioPort as prf,physicalObservationPortV5 as obs} from '../index.js';
const z=[0,0,0],shape=g=>({kind:'box',halfM:[.05,.05+g*.00005,.05]});
function createPulsatioFixture({workUJ=1000000,headPa=1000}={}){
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

function setup({local=100000,rate=0}={}){
 const cfg=structuredClone(createPulsatioFixture().genesis);
 cfg.perfusioPolicy=[{networkId:'ring',regions:['a','b','c','d'].map(bodyId=>({bodyId,initialWorkUJ:bodyId==='a'?local:0,targetWorkUJ:50000,vitalRateUJPerS:rate}))}];
 return pw.create(cfg);
}
test('PRF: local funding, waveform, advected reserve, audit and native replay',()=>{
 const s=setup(),{a,p,c}=sample(s,0),q=p.selected,snap=JSON.stringify(a),r=pw.step(a,c),v=prf.observe(r.state,'ring');
 assert.equal(q.rhythm.amplitude,.5);assert.equal(q.headPa,500);assert.ok(q.grams>0);assert.ok(q.pumpWorkUJ>0);assert.ok(q.transportedWorkUJ>0);
 assert.equal(v.regions[0].remainingUJ,100000-q.pumpWorkUJ-q.transportedWorkUJ);
 assert.equal(v.regions[1].remainingUJ,q.transportedWorkUJ);assert.equal(v.regionalRemainingUJ,100000-q.pumpWorkUJ);
 assert.equal(v.actorRemainingUJ,a.matter.actors[0].workUJ-q.pumpWorkUJ-r.receipt.result.transfer.workUJ);
 assert.equal(r.receipt.result.perfusion.transportedWorkUJ,q.transportedWorkUJ);
 assert.deepEqual(pw.audit(r.state).constituentG,[8000,200]);assert.equal(JSON.stringify(a),snap);assert.deepEqual(pw.restore(pw.checkpoint(r.state)),r.state);
 assert.ok(pw.step(r.state,c).retry);
 const projected=obs.stepWorld(a,c,{includeContacts:false});assert.equal(projected.observation.actors[0].metabolism.vascularNetworks[0].perfusion.regionalRemainingUJ,v.regionalRemainingUJ);
});
test('PRF: unfunded contraction stays blocked, allocation enables recovery, no reserve minted',()=>{
 const s=setup({local:0}),{a,p,c}=sample(s,0);
 assert.equal(p.selected,null);assert.equal(p.regionalFundingLimited,true);
 const idle=pw.step(a,c).state,credit=cmd(idle,'allocate','allocate-regional-work',{actor:'agent',networkId:'ring',bodyId:'a',direction:'allocate',workUJ:50000}),funded=pw.step(idle,credit).state;
 assert.equal(funded.matter.actors[0].workUJ,idle.matter.actors[0].workUJ);
 const next=sample(funded,1);assert.ok(next.p.selected?.pumpWorkUJ>0);
 const b=pw.step(next.a,next.c).state;assert.ok(prf.observe(b,'ring').regions[1].receivedUJ>0);
 assert.throws(()=>pw.step(b,cmd(b,'bad','allocate-regional-work',{actor:'agent',networkId:'ring',bodyId:'a',direction:'allocate',workUJ:1000001})),/unallocated reserve/);
 const corrupted=structuredClone(b);corrupted.perfusion[0].regions[0].remainingUJ++;assert.throws(()=>pw.audit(corrupted),/regional conservation/);
 assert.deepEqual(pw.restore(pw.checkpoint(b)),b);
});
test('PRF: regional vital requests debit the native reserve once and record local deficits',()=>{
 const s=setup({local:1000,rate:16000}),{a}=sample(s,0),v=prf.observe(a,'ring');
 assert.equal(v.regions[0].vitalSpentUJ,1000);assert.equal(v.regions[0].unmetVitalUJ,1000);assert.equal(v.regions[1].unmetVitalUJ,2000);
 assert.equal(a.matter.actors[0].workUJ,s.matter.actors[0].workUJ-1000);
 assert.equal(a.journal.at(-1).receipt.result.regionalVital.length,4);assert.deepEqual(pw.restore(pw.checkpoint(a)),a);
});
test('PRF: ordinary commands cannot consume an allocated regional reserve',()=>{
 const s=setup({local:1000000}),snap=JSON.stringify(s);
 const c=cmd(s,'force','advance',{durationS:.125,substeps:1,iterations:32,skinM:.001,wrenches:[{actor:'agent',forceN:[1,0,0],torqueNm:z}]});
 assert.throws(()=>pw.step(s,c),/regional reserve encroachment/);assert.equal(JSON.stringify(s),snap);
});
test('PRF: reduced 64-sample regional circulation, conserved work and materials',()=>{
 let s=setup({local:500000});
 for(let i=0;i<64;i++){const {a,c}=sample(s,i);s=pw.step(a,c).state;assert.deepEqual(pw.audit(s).constituentG,[8000,200]);}
 const v=prf.observe(s,'ring'),n=vas.observe(s,'ring');
 assert.equal(n.ledger.samples,64);assert.ok(n.ledger.pumpWorkUJ>0);assert.equal(v.regionalRemainingUJ+ n.ledger.pumpWorkUJ,500000);
 assert.ok(v.regions.every(r=>r.receivedUJ>=0&&r.remainingUJ>=0));assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});
