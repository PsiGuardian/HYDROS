import test from 'node:test';
import assert from 'node:assert/strict';
import {HydrosMaterials,cinematicaPhysicalWorldPort as pw,aeternitasPort as aet,vascularisPort as vas,physicalObservationPortV5 as obs} from '../index.js';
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

test('AET: actual native wrench impulse attenuated, nominal validation retained',()=>{
 const s=setup({damage:500000}),snap=JSON.stringify(s),c=cmd(s,'force','advance',{durationS:.125,substeps:1,iterations:32,skinM:.001,wrenches:[{actor:'agent',forceN:[-1,0,0],torqueNm:z}]});
 const r=pw.step(s,c),q=r.receipt.result,imp=q.actuationReceipts.find(x=>x.body==='a'&&Array.isArray(x.impulseNs));
 assert.equal(q.motorAttenuation.wrenches[0].factorPPM,500000);assert.deepEqual(q.motorAttenuation.wrenches[0].appliedForceN,[-.5,0,0]);assert.ok(Math.abs(imp.impulseNs[0]+.0625)<1e-12);
 assert.throws(()=>pw.step(s,{...c,wrenches:[{actor:'agent',forceN:[-101,0,0],torqueNm:z}]}),/nominal wrench capacity/);
 assert.throws(()=>pw.step(s,{...c,equilibrium:{gain:.1,maxLinearMps:.25,maxAngularRadps:2}}),/motor impairment/);
 assert.equal(JSON.stringify(s),snap);assert.deepEqual(pw.restore(pw.checkpoint(r.state)),r.state);
});
test('AET: conservative repair restores response, hydraulic conductance and funded head',()=>{
 const s=setup({damage:500000}),old=aet.observe(s,'ring');
 assert.equal(old.regions[0].motorPPM,500000);assert.equal(old.regions[0].status,'integrity-limited');
 const a=tick(s,0).state,p=vas.plan(a,'ring');assert.equal(p.candidates[0].headPa,250);assert.equal(p.candidates[0].vascularFactorPPM,500000);
 const r=pw.step(s,repair(s,'restore',10)),n=r.state,after=aet.observe(n,'ring');
 assert.equal(after.regions[0].integrityPPM,1000000);assert.equal(after.regions[0].motorPPM,1000000);
 assert.equal(vas.observe(n,'ring').edges[0].effectiveConductanceGPerPaS,.1);
 const next=tick(n,0).state,q=vas.plan(next,'ring');assert.equal(q.candidates[0].headPa,500);
 assert.deepEqual(pw.audit(n).constituentG,[8000,200]);assert.deepEqual(pw.restore(pw.checkpoint(n)),n);
 assert.equal(obs.world(n,{includeContacts:false}).actors[0].metabolism.vascularNetworks[0].aeternitas.regions[0].motorPPM,1000000);
});
test('AET: complete vascular impairment blocks flow, no age term under paid demands',()=>{
 let s=setup({damage:1000000,local:10000,rate:800});
 const a=tick(s,0).state,p=vas.plan(a,'ring');assert.equal(p.candidates[0].grams,0);assert.equal(p.candidates[0].headPa,0);
 for(let i=0;i<64;i++){s=tick(s,i).state;assert.equal(aet.observe(s,'ring').regions[0].integrityPPM,0);}
 assert.deepEqual(pw.audit(s).constituentG,[8000,200]);assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});
test('AET: invalid constitutive response policy refused',()=>{
 const cfg=structuredClone(setup().genesis);cfg.aeternitasPolicy[0].minimumMotorPPM=1000001;assert.throws(()=>pw.create(cfg),/regional response law/);
});

test('AET: native opposing motor activations are attenuated before joint impulses',()=>{
 let s=setup({damage:500000});
 s=pw.step(s,cmd(s,'hinge','attach-joint',{actor:'agent',a:'a',b:'b',jointId:'j',jointKind:'hinge',contactIndex:'centroid',axisWorld:[0,1,0],min:-.3,max:.3,limitTolerance:.001,maxAxisErrorRad:.1,maxGapM:.01,maxForceN:100,maxTorqueNm:10,maxMotorEffort:5})).state;
 const r=pw.step(s,cmd(s,'contract','advance',{durationS:.004,substeps:1,iterations:32,skinM:.001,contractions:[{actor:'agent',jointId:'j',positive:.8,negative:.2,activationCostW:.1}]}));
 const q=r.receipt.result,actual=q.actuationReceipts.find(x=>x.jointId==='j');
 assert.equal(q.motorAttenuation.contractions[0].factorPPM,500000);assert.equal(actual.positiveActivation,.4);assert.equal(actual.negativeActivation,.1);assert.ok(Math.abs(actual.effort-1.5)<1e-12);
 assert.equal(r.state.mechanics.joints[0].maxMotorEffort,5);
 assert.deepEqual(pw.restore(pw.checkpoint(r.state)),r.state);
});
test('AET: two independent regional rings in a common world, 64 samples, funded transfers and replay',()=>{
 const cfg=structuredClone(setup({damage:500000,local:500000}).genesis),prefix=id=>'two-'+id,shift=p=>[p[0],p[1]+1,p[2]];
 const slots=cfg.matter.slots.map(x=>({...structuredClone(x),id:prefix(x.id),positionM:shift(x.positionM)}));
 const actors=cfg.matter.actors.map(x=>({...structuredClone(x),id:prefix(x.id),positionM:shift(x.positionM)}));
 const bodies=cfg.bodies.map(x=>({...structuredClone(x),id:prefix(x.id)}));
 const bindings=cfg.actorBindings.map(x=>({actorId:prefix(x.actorId),bodyId:prefix(x.bodyId)})),segments=cfg.actorSegments.map(x=>({actorId:prefix(x.actorId),bodyId:prefix(x.bodyId)}));
 cfg.matter.slots.push(...slots);cfg.matter.actors.push(...actors);cfg.bodies.push(...bodies);cfg.actorBindings.push(...bindings);cfg.actorSegments.push(...segments);
 const n=structuredClone(cfg.vascularPolicy[0]);n.id='ring2';n.actorId=prefix(n.actorId);n.compartments=n.compartments.map(x=>({...x,bodyId:prefix(x.bodyId)}));n.edges=n.edges.map(x=>({...x,a:prefix(x.a),b:prefix(x.b)}));cfg.vascularPolicy.push(n);
 const p=structuredClone(cfg.perfusioPolicy[0]);p.networkId='ring2';p.regions=p.regions.map(x=>({...x,bodyId:prefix(x.bodyId)}));cfg.perfusioPolicy.push(p);
 const g=structuredClone(cfg.regeneratioPolicy[0]);g.networkId='ring2';g.regions=g.regions.map(x=>({...x,bodyId:prefix(x.bodyId),initialDamage:0}));cfg.regeneratioPolicy.push(g);
 cfg.aeternitasPolicy.push({...cfg.aeternitasPolicy[0],networkId:'ring2'});
 let s=pw.create(cfg);const initial=pw.audit(s),flows=[0,0];
 for(let i=0;i<64;i++){
  s=tick(s,i).state;
  for(const [j,id] of ['ring','ring2'].entries()){
   const p=vas.plan(s,id),q=p.selected,v=vas.observe(s,id),g=id=>v.compartments.find(c=>c.bodyId===id).liquidG;
   s=pw.step(s,cmd(s,'circ-'+j+'-'+i,'circulate-material',{networkId:id,...(q?{sourceShape:shape(g(q.from)-q.grams),targetShape:shape(g(q.to)+q.grams)}:{})})).state;
   flows[j]+=q?.grams??0;
  }
  assert.deepEqual(pw.audit(s).constituentG,[16000,400]);assert.equal(aet.observe(s,'ring').regions[0].motorPPM,500000);assert.equal(aet.observe(s,'ring2').regions[0].motorPPM,1000000);
 }
 assert.ok(flows.every(x=>x>0));assert.equal(s.mechanics.timeS,8);assert.equal(s.revision,192);
 const final=pw.audit(s);assert.equal(final.workRemainingUJ+final.workSpentUJ,initial.workRemainingUJ+initial.workSpentUJ);
 assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});

test('AET: funded repair restores actual native wrench impulse without resetting nominal mechanics',()=>{
 const s=setup({damage:500000}),force=state=>pw.step(state,cmd(state,'force-compare','advance',{durationS:.125,substeps:1,iterations:32,skinM:.001,wrenches:[{actor:'agent',forceN:[-1,0,0],torqueNm:z}]}));
 const before=force(s).receipt.result.actuationReceipts.find(x=>x.body==='a'&&Array.isArray(x.impulseNs));
 const repaired=pw.step(s,repair(s,'restore-force',10)).state,after=force(repaired).receipt.result.actuationReceipts.find(x=>x.body==='a'&&Array.isArray(x.impulseNs));
 assert.ok(Math.abs(before.impulseNs[0]+.0625)<1e-12);assert.ok(Math.abs(after.impulseNs[0]+.125)<1e-12);
 assert.equal(repaired.mechanics.actuators[0].maxForceN,s.mechanics.actuators[0].maxForceN);assert.deepEqual(pw.audit(repaired).constituentG,pw.audit(s).constituentG);
});
