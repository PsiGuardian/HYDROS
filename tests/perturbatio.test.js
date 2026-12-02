import test from 'node:test';
import assert from 'node:assert/strict';
import {HydrosMaterials,cinematicaPhysicalWorldPort as pw,vascularisPort as vas,perturbatioPort as psi} from '../index.js';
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
 cfg.regeneratioPolicy=[{networkId:'ring',regions:['a','b','c','d'].map(bodyId=>({bodyId,initialDamage:bodyId==='a'?damage:0,damagePerUnmetUJ:1,damagePerBrokenLink:1000,repairConstituent:0,repairPointsPerG:50000,repairUJPerG:20}))}];
 cfg.aeternitasPolicy=[{networkId:'ring',minimumMotorPPM:0,minimumVascularPPM:0,viableIntegrityPPM:800000}];
 return pw.create(cfg);
}
const tick=(s,i)=>pw.step(s,cmd(s,'tick-'+i,'advance',{durationS:.125,substeps:1,iterations:32,skinM:.001}));
function repair(s,id,g=10){
 const volume=body=>s.matter.slots.find(x=>x.id===body).grams[0][0]/2000000+s.matter.slots.find(x=>x.id===body).grams[1][1]/1000000;
 const shapeFor=v=>({kind:'box',halfM:[.05,v/.02,.05]});
 return cmd(s,id,'repair-tissue',{actor:'agent',networkId:'ring',from:'b',to:'a',constituent:0,grams:g,sourceShape:shapeFor(volume('b')-g/2000000),targetShape:shapeFor(volume('a')+g/2000000)});
}


function world(){const cfg=structuredClone(setup({damage:0,local:500000}).genesis);cfg.perturbatioPolicy={initialWorkUJ:100000,costUJPerMs:100,maxRadiusM:1,propagationMps:1,maxDurationMs:1000,maxPhaseDelaySamples:2};return pw.create(cfg);}
const pulse=s=>cmd(s,'psi','emit-psi-pulse',{originM:[0,.5,0],radiusM:.2,amplitudePPM:1000000,durationMs:500});
test('PRT: paid spatial pulse, delayed arrival, reversible response and exact replay',()=>{
 const s=world(),snap=JSON.stringify(s),a=pw.step(s,pulse(s)),v=psi.observe(a.state);
 assert.equal(v.externalSpentUJ,50000);assert.equal(v.externalRemainingUJ,50000);
 assert.deepEqual(v.regions.map(r=>r.exposurePPM),[1000000,0,0,0]);
 assert.equal(vas.observe(a.state,'ring').edges[0].effectiveConductanceGPerPaS,0);
 assert.equal(vas.observe(a.state,'ring').perturbation.phaseDelaySamples,2);
 assert.deepEqual(a.state.matter,s.matter);assert.equal(JSON.stringify(s),snap);
 assert.ok(pw.step(a.state,pulse(s)).retry);
 let n=tick(a.state,0).state;const x=psi.observe(n);
 assert.ok(x.regions[1].exposurePPM>0);assert.equal(x.regions[2].exposurePPM,0);
 assert.ok(vas.plan(n,'ring').perturbation.phaseDelaySamples>0);
 for(let i=1;i<6;i++)n=tick(n,i).state;
 assert.ok(psi.observe(n).regions.every(r=>r.exposurePPM===0));
 assert.equal(vas.observe(n,'ring').edges[0].effectiveConductanceGPerPaS,.1);
 assert.deepEqual(pw.audit(n).constituentG,[8000,200]);assert.deepEqual(pw.restore(pw.checkpoint(n)),n);
});
test('PRT: insufficient external budget and malformed pulse are atomic refusals',()=>{
 let s=world();s=pw.step(s,pulse(s)).state;const c={...pulse(s),id:'psi2',durationMs:600},snap=JSON.stringify(s);
 assert.throws(()=>pw.step(s,c),/external work budget/);assert.throws(()=>pw.step(s,{...c,radiusM:2}),/pulse declaration/);
 assert.equal(JSON.stringify(s),snap);
 const corrupt=structuredClone(s);corrupt.perturbations.remainingUJ++;assert.throws(()=>pw.audit(corrupt),/external ledger/);
});

test('VAS: reconfigure resting ring, preserve accounts and perform reverse funded transfer',()=>{
 let s=world();s=pw.step(s,cmd(s,'allocate-b','allocate-regional-work',{actor:'agent',networkId:'ring',bodyId:'b',direction:'allocate',workUJ:100000})).state;
 const rev=(s,id)=>cmd(s,id,'reconfigure-vascular-network',{actor:'agent',networkId:'ring',edges:vas.observe(s,'ring').edges.map(e=>({edgeId:e.id,a:e.b,b:e.a}))});
 const c=rev(s,'reverse'),snap=JSON.stringify(s),r=pw.step(s,c),v=vas.observe(r.state,'ring');
 assert.equal(v.topologyRevision,1);assert.equal(v.edges[0].a,'b');assert.equal(v.edges[0].b,'a');assert.deepEqual(r.state.matter,s.matter);assert.deepEqual(r.state.perfusion,s.perfusion);
 assert.throws(()=>pw.step(s,{...c,edges:c.edges.map((e,i)=>i===0?{...e,b:e.a}:e)}),/edge law/);
 assert.equal(JSON.stringify(s),snap);assert.ok(pw.step(r.state,c).retry);
 const n=tick(r.state,0).state,p=vas.plan(n,'ring'),q=p.selected;assert.equal(q.from,'b');assert.equal(q.to,'a');assert.ok(q.grams>0&&q.pumpWorkUJ>0);
 assert.throws(()=>pw.step(n,rev(n,'late')),/sample boundary/);
 const m=pw.step(n,cmd(n,'flow','circulate-material',{networkId:'ring',sourceShape:shape(50-q.grams),targetShape:shape(50+q.grams)})).state;
 const back=pw.step(m,rev(m,'back')),after=vas.observe(back.state,'ring');
 assert.equal(after.topologyRevision,2);assert.equal(after.ledger.transportedG,q.grams);assert.equal(after.ledger.pumpWorkUJ,q.pumpWorkUJ);
 assert.deepEqual(back.state.matter,m.matter);assert.deepEqual(back.state.perfusion,m.perfusion);assert.deepEqual(pw.restore(pw.checkpoint(back.state)),back.state);
});
