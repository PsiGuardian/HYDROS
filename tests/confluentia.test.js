import test from 'node:test';
import assert from 'node:assert/strict';
import {HydrosMaterials,cinematicaPhysicalWorldPort as pw,physicalObservationPortV5 as obs,observeMechanicalAnatomy} from '../index.js';
import {createNucleusWorkerPool} from '../nucleus-node.js';
const z=[0,0,0],shape={kind:'box',halfM:[.05,.05,.05]};
function fixture(profile,close=false){
 const reg=new HydrosMaterials();reg.registerSubstance({id:'solid',revision:1,properties:{density:{value:2000,status:'estimated',source:'synthetic'}},provenance:{kind:'test',source:'synthetic'}});
 const positions=[['a',[close?-.2:0,.5,0]],['b',[close?-.1:.1,.5,0]],['c',[close ? .1 : 1,.5,0]],['d',close?[.2,.5,0]:[1,.6,0]],['overlap',[0,.5,0]],['stock',[close ? 0 : 2,.5,0]]];
 return pw.create({...(profile?{populationProfile:profile}:{}),matter:{registry:reg.snapshot(),materials:[{ref:{id:'solid',revision:1},latentUJPerG:null}],slots:positions.map(([id,positionM])=>({id,kind:'bulk',positionM,grams:[[2000,0,0]],porosity:0,areaM2:1,capacityM3:1})),actors:[{id:'one',positionM:[close?-.2:0,.5,0],reachM:3,forceN:100,gripN:100,gripFriction:.5,torqueNm:10,workUJ:1e8},{id:'two',positionM:[close ? .1 : 1,.5,0],reachM:3,forceN:100,gripN:100,gripFriction:.5,torqueNm:10,workUJ:1e8},{id:'three',positionM:[close ? 0 : 2,.5,0],reachM:3,forceN:100,gripN:100,gripFriction:.5,torqueNm:10,workUJ:1e8}],heatUJ:1e9,gravityMps2:0,handlingUJPerG:10,excavationUJPerG:100,compactionPa:100},bodies:[],supports:[{id:'floor',positionM:[0,-.1,0],massKg:1,shape:{kind:'box',halfM:[5,.1,5]},orientation:[1,0,0,0],velocityMps:z,angularMomentum:z,friction:.5,restitution:0}],actorBindings:[],actorSegments:[]});
}
const cmd=(s,id,kind,rest)=>({id,kind,expectedRevision:s.revision,...rest});
const admit=(s,actor,a,b)=>pw.step(s,cmd(s,'admit-'+actor,'admit-anatomy',{actor,primaryBodyId:a,segments:[{id:a,shape},{id:b,shape}],joints:[{id:'joint-'+actor,a,b,kind:'ball',contactIndex:'centroid',maxGapM:.01,maxForceN:100,maxTorqueNm:10}]}));
test('CFL: generic connected anatomy admission, conserved material, atomic refusal and replay',()=>{
 const s=fixture(),snap=JSON.stringify(s),a=admit(s,'one','a','b');
 const nativeCommand=JSON.parse(a.state.journal.at(-1).command),observed=obs.stepWorld(s,nativeCommand,{includeContacts:false});
 assert.deepEqual(observed.state,a.state);assert.deepEqual(observed.delta.bodies.map(x=>x.id),['a','b']);assert.ok(observed.delta.bodies.every(x=>x.before===null));assert.equal(observed.observation.actors.find(x=>x.id==='one').mechanicalBodyId,'a');assert.equal(obs.stepWorld(observed.state,nativeCommand,{includeContacts:false}).delta,null);
 assert.equal(JSON.stringify(s),snap);assert.deepEqual(pw.audit(a.state).constituentG,[12000]);
 assert.equal(a.receipt.result.massKg,4);assert.deepEqual(observeMechanicalAnatomy(a.state,'one').bodyIds,['a','b']);
 const b=admit(a.state,'two','c','d');assert.equal(b.state.mechanics.joints.length,2);
 const before=JSON.stringify(b.state);
 assert.throws(()=>pw.step(b.state,cmd(b.state,'bad','admit-anatomy',{actor:'three',primaryBodyId:'stock',segments:[{id:'stock',shape},{id:'overlap',shape}],joints:[]})),/penetration|disconnected/);
 assert.equal(JSON.stringify(b.state),before);assert.deepEqual(pw.restore(pw.checkpoint(b.state)),b.state);
 assert.throws(()=>pw.step(b.state,cmd(b.state,'bad-release','release-anatomy',{actor:'one'})),/detach joints/);
 const d=pw.step(b.state,cmd(b.state,'detach','detach-joint',{actor:'one',jointId:'joint-one'})).state;
 const r=pw.step(d,cmd(d,'release','release-anatomy',{actor:'one'}));assert.deepEqual(r.state.mechanics.bodies,d.mechanics.bodies);assert.deepEqual(pw.audit(r.state).constituentG,[12000]);
 assert.deepEqual(pw.restore(pw.checkpoint(r.state)),r.state);
});
test('CFL: separated resting stock remesh preserves exact mass and material ledger',()=>{
 let s=fixture();s=pw.step(s,cmd(s,'admit-stock','admit-anatomy',{actor:'three',primaryBodyId:'stock',segments:[{id:'stock',shape}],joints:[]})).state;
 s=pw.step(s,cmd(s,'release-stock','release-anatomy',{actor:'three'})).state;
 const radiusM=Math.cbrt(.001*3/(4*Math.PI)),r=pw.step(s,cmd(s,'remesh','remesh-resting-body',{actor:'three',body:'stock',shape:{kind:'sphere',radiusM}}));
 assert.equal(r.state.mechanics.bodies.find(b=>b.id==='stock').massKg,2);assert.equal(r.receipt.result.mechanicalEnergyChangeJ,0);assert.deepEqual(pw.audit(r.state).constituentG,[12000]);
 assert.throws(()=>pw.step(s,cmd(s,'wrong-volume','remesh-resting-body',{actor:'three',body:'stock',shape:{kind:'sphere',radiusM:.2}})),/volume mismatch/);
 assert.deepEqual(pw.restore(pw.checkpoint(r.state)),r.state);
});
test('CFL: journaled native packed execution, same world and replay with installed pool',()=>{
 let s=fixture('scala-v1');s=admit(s,'one','a','b').state;s=admit(s,'two','c','d').state;
 const go=cmd(s,'go','advance',{durationS:.004,substeps:1,iterations:32,skinM:.001,kernel:'nucleus-parallel',equilibrium:{gain:.1,maxLinearMps:.25,maxAngularRadps:2}});
 const pool=createNucleusWorkerPool({workers:2,shared:true,timeoutMs:60000});
 try{const a=pw.step(s,go),b=pw.step(s,{...go,kernel:'nucleus'});
  assert.deepEqual(a.state.mechanics,b.state.mechanics);assert.deepEqual(a.state.matter,b.state.matter);
  assert.equal(a.receipt.result.executionKernel,'nucleus-parallel');assert.deepEqual(pw.restore(pw.checkpoint(a.state)),a.state);
 }finally{pool.close();}
});

test('CFL: two articulated actors share one material object and construction links',()=>{
 let s=fixture(undefined,true);s=admit(s,'one','a','b').state;s=admit(s,'two','c','d').state;
 const op=(id,kind,args)=>{const o=pw.step(s,cmd(s,id,kind,args));s=o.state;return o;};
 op('admit-object','admit-anatomy',{actor:'three',primaryBodyId:'stock',segments:[{id:'stock',shape}],joints:[]});
 op('release-object','release-anatomy',{actor:'three'});
 for(const [actor,hand,group] of [['one','b','g-one'],['two','c','g-two']])op(group,'constrain',{actor,manipulatorBody:hand,body:'stock',group,constraintKind:'grip',contactIndices:[0],preloadN:20,maxForceN:20,maxTorqueNm:2,releaseDistanceM:.02});
 for(const [actor,body,id] of [['one','a','link-one'],['two','d','link-two']])op(id,'attach',{actor,a:body,b:'stock',linkId:id,stiffnessNpm:10,breakForceN:100});
 const o=op('collective','advance',{durationS:.008,substeps:4,iterations:48,skinM:.001,wrenches:[{actor:'one',forceN:[1,0,0],torqueNm:z},{actor:'two',forceN:[1,0,0],torqueNm:z}]});
 assert.equal(s.links.length,2);assert.equal(s.mechanics.grips.filter(g=>g.status==='active').length,2);
 assert.ok(o.receipt.result.actuationReceipts.reduce((n,r)=>n+r.workUJ,0)>0);
 assert.ok(s.mechanics.bodies.find(b=>b.id==='stock').velocityMps[0]>0);
 assert.deepEqual(pw.audit(s).constituentG,[12000]);assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});
test('CFL: new admissions projected through actual MORPHOS and COUPLING pins',{skip:!process.env.HC_MORPHOS_ROOT||!process.env.HC_COUPLING_ROOT},async()=>{
 const {resolve}=await import('node:path'),{pathToFileURL}=await import('node:url'),load=(root,path)=>import(pathToFileURL(resolve(root,path)).href);
 const h=await import('../index.js'),m=await load(process.env.HC_MORPHOS_ROOT,'src/index.js');
 const {connectMechanicalAnatomy}=await load(process.env.HC_COUPLING_ROOT,'adapters/hydros/mechanical-anatomy.mjs');
 const {connectPhysicalObservation}=await load(process.env.HC_COUPLING_ROOT,'adapters/hydros/physical-observation.mjs');
 const {CoupledPhysicalObservationWorld}=await load(process.env.HC_COUPLING_ROOT,'src/physical-observation.mjs');
 const s=fixture(),bridge=connectPhysicalObservation(h,m,{observationVersion:5}),world=new CoupledPhysicalObservationWorld(bridge,{scope:'cfl',state:s}),hc=connectMechanicalAnatomy(h,m);
 const a=admit(s,'one','a','b'),c=JSON.parse(a.state.journal.at(-1).command);
 world.step(c);assert.deepEqual(world.nativeState(),a.state);
 const projected=hc.observe({worldId:'cfl',state:world.nativeState(),actorId:'one',expectedRevision:a.state.revision});
 assert.equal(projected.bodies.length,2);assert.equal(projected.joints.length,1);assert.equal(projected.physicalRevision,a.state.revision);
});

test('ONT-C01: admission preserves material and energy accounts, clock and retry identity',()=>{
 const s=fixture(),before=pw.audit(s),a=admit(s,'one','a','b'),after=pw.audit(a.state);
 for(const k of ['constituentG','workRemainingUJ','workSpentUJ','heatUJ','latentUJ','physicalTimeS'])assert.deepEqual(after[k],before[k],k);
 assert.deepEqual(a.state.matter,s.matter);
 assert.equal(a.state.mechanics.actuators[0].remainingUJ,s.matter.actors[0].workUJ);
 const command=JSON.parse(a.state.journal.at(-1).command);
 const r=pw.step(a.state,command);assert.equal(r.retry,true);assert.deepEqual(r.state,a.state);
 assert.throws(()=>pw.step(a.state,{...command,primaryBodyId:'b'}),/transaction conflict/);
 assert.equal(a.state.mechanics.timeS,s.mechanics.timeS);
});
test('ONT-C01: four-branch mechanical anatomy does not imply a quadruped controller',()=>{
 const cfg=structuredClone(fixture().genesis),points=[['trunk',[0,.5,0]],['limb-a',[.1,.5,0]],['limb-b',[-.1,.5,0]],['limb-c',[0,.5,.1]],['limb-d',[0,.5,-.1]]];
 cfg.matter.slots=points.map(([id,positionM])=>({id,kind:'bulk',positionM,grams:[[2000,0,0]],porosity:0,areaM2:1,capacityM3:1}));
 cfg.matter.actors=cfg.matter.actors.slice(0,1);
 const s=pw.create(cfg),command=cmd(s,'four-branch','admit-anatomy',{actor:'one',primaryBodyId:'trunk',segments:points.map(([id])=>({id,shape})),joints:points.slice(1).map(([id])=>({id:'j-'+id,a:'trunk',b:id,kind:'ball',contactIndex:'centroid',maxGapM:.01,maxForceN:100,maxTorqueNm:10}))});
 const a=pw.step(s,command),anatomy=observeMechanicalAnatomy(a.state,'one');
 assert.equal(anatomy.bodyIds.length,5);assert.equal(anatomy.jointIds.length,4);assert.equal(a.receipt.result.massKg,10);
 assert.equal(a.state.locomotion,undefined);assert.deepEqual(pw.audit(a.state).constituentG,[10000]);
 assert.deepEqual(pw.restore(pw.checkpoint(a.state)),a.state);
});
test('ONT: late native joint refusal leaves no partial anatomy or spent budget',()=>{
 const s=fixture(),before=JSON.stringify(s),a=pw.audit(s);
 const c=cmd(s,'invalid-native-joint','admit-anatomy',{actor:'one',primaryBodyId:'a',segments:[{id:'a',shape},{id:'stock',shape}],joints:[{id:'j',a:'a',b:'stock',kind:'ball',contactIndex:'centroid',maxGapM:.01,maxForceN:100,maxTorqueNm:10}]});
 assert.throws(()=>pw.step(s,c),/confirmed contact required/);
 assert.equal(JSON.stringify(s),before);assert.deepEqual(pw.audit(s),a);
});

const createActorCommand=(s,{reserve=20000000,donor='one',actorId='newborn',anchor='c',anatomy=true}={})=>cmd(s,'create-'+actorId,'create-actor',{newActor:{id:actorId,positionSlotId:anchor,reachM:2,forceN:100,gripN:100,gripFriction:.5,torqueNm:10},funding:{fromActorId:donor,workUJ:reserve},...(anatomy?{anatomy:{primaryBodyId:anchor,segments:[{id:anchor,shape},{id:'d',shape}],joints:[{id:'joint-'+actorId,a:anchor,b:'d',kind:'ball',contactIndex:'centroid',maxGapM:.01,maxForceN:100,maxTorqueNm:10}]}}:{})});
test('ONT-C02: funded creation with anatomy, bound donor and prior spent work',()=>{
 let s=admit(fixture(),'one','a','b').state;
 s=pw.step(s,cmd(s,'handling','matter',{operation:{kind:'transfer',actor:'one',from:'overlap',to:'stock',constituent:0,phase:'solid',grams:100}})).state;
 const before=pw.audit(s),snapshot=JSON.stringify(s),donor=s.matter.actors.find(a=>a.id==='one'),c=createActorCommand(s);
 assert.ok(donor.spentUJ>0);
 const o=pw.step(s,c),n=o.state,a=n.matter.actors.find(a=>a.id==='newborn'),d=n.matter.actors.find(a=>a.id==='one'),r=o.receipt.result;
 assert.equal(JSON.stringify(s),snapshot);
 assert.equal(a.workUJ,20000000);assert.equal(a.initialWorkUJ,20000000);assert.equal(a.spentUJ,0);
 assert.equal(d.workUJ,donor.workUJ-20000000);assert.equal(d.initialWorkUJ,donor.initialWorkUJ-20000000);assert.equal(d.spentUJ,donor.spentUJ);
 assert.equal(n.mechanics.actuators.find(a=>a.body==='a').remainingUJ,d.workUJ);assert.equal(n.mechanics.actuators.find(a=>a.body==='a').initialUJ,d.initialWorkUJ);
 assert.equal(n.mechanics.actuators.find(a=>a.body==='c').remainingUJ,a.workUJ);assert.equal(n.mechanics.actuators.find(a=>a.body==='c').initialUJ,a.initialWorkUJ);
 assert.equal(r.funding.transferredUJ,20000000);assert.equal(r.mechanicallyBound,true);assert.equal(r.anatomy.massKg,4);
 for(const k of ['constituentG','workRemainingUJ','workSpentUJ','heatUJ','latentUJ','physicalTimeS'])assert.deepEqual(pw.audit(n)[k],before[k],k);
 assert.deepEqual(n.matter.slots,s.matter.slots);assert.deepEqual(pw.restore(pw.checkpoint(n)),n);
 const retry=pw.step(n,c);assert.ok(retry.retry);assert.deepEqual(retry.state,n);assert.deepEqual(retry.receipt,o.receipt);
 assert.throws(()=>pw.step(n,{...c,funding:{...c.funding,workUJ:1}}),/transaction conflict/);
});
test('ONT-C02: zero funded unbound identity and conservation under successive transfers',()=>{
 const s=fixture(),before=pw.audit(s),c=createActorCommand(s,{reserve:0,anatomy:false,actorId:'unbound'});
 const a=pw.step(s,c).state;assert.deepEqual(a.mechanics.bodies,s.mechanics.bodies);assert.equal(a.matter.actors.at(-1).workUJ,0);assert.equal(a.actorBindings.length,0);
 const b=pw.step(a,createActorCommand(a,{reserve:10000000,actorId:'recipient',anatomy:false})).state;
 const e=pw.step(b,createActorCommand(b,{reserve:5000000,donor:'recipient',actorId:'third',anatomy:false})).state;
 assert.equal(e.matter.actors.find(a=>a.id==='recipient').workUJ,5000000);assert.equal(e.matter.actors.at(-1).workUJ,5000000);
 for(const k of ['constituentG','workRemainingUJ','workSpentUJ','heatUJ','latentUJ','physicalTimeS'])assert.deepEqual(pw.audit(e)[k],before[k]);
 assert.deepEqual(pw.restore(pw.checkpoint(e)),e);
 const corrupt=structuredClone(e);corrupt.matter.actors.at(-1).workUJ++;corrupt.matter.actors.at(-1).initialWorkUJ++;
 assert.throws(()=>pw.audit(corrupt),/global work allocation/);
});
test('ONT-C02: refusal is atomic for funding, identity, pose, anatomy and revision',()=>{
 const s=admit(fixture(),'one','a','b').state,c=createActorCommand(s),before=JSON.stringify(s);
 for(const [command,pattern] of [
  [{...c,funding:{...c.funding,workUJ:100000001}},/insufficient funding/],
  [{...c,newActor:{...c.newActor,id:'one'}},/actor identity/],
  [{...c,newActor:{...c.newActor,workUJ:99}},/new actor declaration/],
  [{...c,funding:{...c.funding,workUJ:-1}},/funding declaration/],
  [{...c,newActor:{...c.newActor,positionSlotId:'a'}},/unmapped solid anchor/],
  [{...c,anatomy:{...c.anatomy,joints:[{...c.anatomy.joints[0],b:'missing'}]}},/anatomy joint scope/],
  [{...c,expectedRevision:0},/revision conflict/]
 ]){assert.throws(()=>pw.step(s,command),pattern);assert.equal(JSON.stringify(s),before);}
});
test('ONT-C02: native observation exposes new identity, donor allocation and mechanical delta',()=>{
 const s=admit(fixture(),'one','a','b').state,c=createActorCommand(s),o=obs.stepWorld(s,c,{includeContacts:false});
 const donor=o.observation.actors.find(a=>a.id==='one'),recipient=o.observation.actors.find(a=>a.id==='newborn');
 assert.equal(donor.workRemainingUJ,80000000);assert.equal(recipient.workRemainingUJ,20000000);assert.equal(recipient.mechanicalBodyId,'c');
 assert.ok(o.delta.actors.some(a=>a.id==='newborn'&&a.before===null));assert.ok(o.delta.actors.some(a=>a.id==='one'));
 assert.deepEqual(o.delta.bodies.map(x=>x.id),['c','d']);assert.equal(obs.stepWorld(o.state,c,{includeContacts:false}).delta,null);
});
test('ONT-C02: funded lifecycle through pinned MORPHOS/COUPLING adapters',{skip:!process.env.HC_MORPHOS_ROOT||!process.env.HC_COUPLING_ROOT},async()=>{
 const {resolve}=await import('node:path'),{pathToFileURL}=await import('node:url'),load=(root,path)=>import(pathToFileURL(resolve(root,path)).href);
 const h=await import('../index.js'),m=await load(process.env.HC_MORPHOS_ROOT,'src/index.js');
 const {connectMechanicalAnatomy}=await load(process.env.HC_COUPLING_ROOT,'adapters/hydros/mechanical-anatomy.mjs');
 const {connectPhysicalObservation}=await load(process.env.HC_COUPLING_ROOT,'adapters/hydros/physical-observation.mjs');
 const {CoupledPhysicalObservationWorld}=await load(process.env.HC_COUPLING_ROOT,'src/physical-observation.mjs');
 const s=admit(fixture(),'one','a','b').state,c=createActorCommand(s),expected=pw.step(s,c),bridge=connectPhysicalObservation(h,m,{observationVersion:5}),world=new CoupledPhysicalObservationWorld(bridge,{scope:'ont',state:s}),hc=connectMechanicalAnatomy(h,m);
 world.step(c);assert.deepEqual(world.nativeState(),expected.state);
 const a=hc.observe({worldId:'ont',state:world.nativeState(),actorId:'newborn',expectedRevision:expected.state.revision});
 assert.equal(a.bodies.length,2);assert.equal(a.joints.length,1);assert.equal(a.physicalRevision,expected.state.revision);
});

function growthFixture({gravity=0,moving=false,apart=false}={}){
 const cfg=structuredClone(fixture().genesis);
 cfg.matter.gravityMps2=gravity;
 if(apart)cfg.matter.slots.find(x=>x.id==='b').positionM=[.2,.5,0];
 cfg.bodies=['a','b'].map(id=>({id,shape,orientation:[1,0,0,0],velocityMps:moving&&id==='b'?[.01,0,0]:z,angularMomentum:z,friction:.5,restitution:0}));
 cfg.actorBindings=[{actorId:'one',bodyId:'a'}];cfg.actorSegments=[];
 return pw.create(cfg);
}
const grow=(s,grams=500)=>cmd(s,'growth','grow-anatomy',{actor:'one',from:'b',to:'a',constituent:0,grams,sourceShape:{kind:'box',halfM:[.05*(1-grams/2000),.05,.05]},targetShape:{kind:'box',halfM:[.05*(1+grams/2000),.05,.05]}});
test('ONT-C03/C04: contacted solid transfer, exact constituent ledger and native inertias',()=>{
 const s=growthFixture({gravity:10}),snap=JSON.stringify(s),before=pw.audit(s),c=grow(s),o=pw.step(s,c),r=o.receipt.result,n=o.state;
 assert.equal(JSON.stringify(s),snap);assert.deepEqual(pw.audit(n).constituentG,before.constituentG);
 assert.equal(n.matter.slots.find(x=>x.id==='b').grams[0][0],1500);assert.equal(n.matter.slots.find(x=>x.id==='a').grams[0][0],2500);
 assert.equal(n.mechanics.bodies.find(b=>b.id==='b').massKg,1.5);assert.equal(n.mechanics.bodies.find(b=>b.id==='a').massKg,2.5);
 assert.equal(r.workUJ,5000);assert.equal(pw.audit(n).workRemainingUJ,before.workRemainingUJ-r.workUJ);assert.equal(pw.audit(n).workSpentUJ,before.workSpentUJ+r.workUJ);
 assert.equal(n.mechanics.actuators[0].remainingUJ,n.matter.actors[0].workUJ);
 assert.ok(Math.abs(r.mechanicalEnergyChangeJ)<=1e-8);assert.deepEqual(r.momentumDeltaKgMps,z);assert.deepEqual(r.angularMomentumDeltaKgM2ps,z);
 const a=r.changes.find(x=>x.bodyId==='a'),expected=2.5/3*(.0625**2+.05**2);
 assert.ok(Math.abs(a.inertiaAfter.principalKgM2[1]-expected)<1e-12);assert.ok(a.inertiaAfter.principalKgM2[1]>a.inertiaBefore.principalKgM2[1]);
 assert.equal(n.mechanics.timeS,s.mechanics.timeS);assert.deepEqual(pw.restore(pw.checkpoint(n)),n);
 assert.equal(pw.step(n,c).retry,true);assert.throws(()=>pw.step(n,{...c,grams:501}),/transaction conflict/);
 const o2=obs.stepWorld(s,c,{includeContacts:false});assert.deepEqual(o2.state,n);assert.deepEqual(o2.delta.bodies.map(x=>x.id),['a','b']);
});
test('ONT-C03/C04: growth refuses unfunded, disconnected, moving or mismatched transfers atomically',()=>{
 const s=growthFixture(),snap=JSON.stringify(s),c=grow(s);
 for(const [command,pattern] of [[{...c,grams:2000},/positive source/],[{...c,targetShape:shape},/shape volume mismatch/],[{...c,actor:'two'},/ownership/],[{...c,expectedRevision:1},/revision conflict/]]){
  assert.throws(()=>pw.step(s,command),pattern);assert.equal(JSON.stringify(s),snap);
 }
 for(const [state,pattern] of [[growthFixture({moving:true}),/exact rest/],[growthFixture({apart:true}),/confirmed nonpenetrating contact/]]){
  const before=JSON.stringify(state);assert.throws(()=>pw.step(state,grow(state)),pattern);assert.equal(JSON.stringify(state),before);
 }
 const cfg=structuredClone(s.genesis);cfg.matter.actors[0].workUJ=4999;const unfunded=pw.create(cfg);assert.throws(()=>pw.step(unfunded,grow(unfunded)),/work budget/);
});
test('ONT-C04: repeated native migration preserves exact totals and replay',()=>{
 const s=growthFixture(),first=pw.step(s,grow(s)).state;
 const second=pw.step(first,{...grow(first),id:'growth-two',sourceShape:{kind:'box',halfM:[.025,.05,.05]},targetShape:{kind:'box',halfM:[.075,.05,.05]}});
 assert.equal(second.state.mechanics.bodies.find(b=>b.id==='a').massKg,3);
 assert.equal(second.state.mechanics.bodies.find(b=>b.id==='b').massKg,1);
 assert.deepEqual(pw.audit(second.state).constituentG,pw.audit(s).constituentG);
 assert.deepEqual(pw.restore(pw.checkpoint(second.state)),second.state);
});

function articulatedGrowthFixture({grip=false,hinge=false}={}){
 const cfg=structuredClone(growthFixture().genesis);
 cfg.matter.slots.find(x=>x.id==='c').positionM=[0,.5,.1];
 cfg.matter.slots.find(x=>x.id==='stock').positionM=[0,.5,-.1];
 cfg.bodies.push({id:'c',shape,orientation:[1,0,0,0],velocityMps:z,angularMomentum:z,friction:.5,restitution:0});
 cfg.actorSegments=[{actorId:'one',bodyId:'c'}];
 if(grip)cfg.bodies.push({id:'stock',shape,orientation:[1,0,0,0],velocityMps:z,angularMomentum:z,friction:.5,restitution:0});
 let s=pw.create(cfg);
 s=pw.step(s,cmd(s,'growth-joint','attach-joint',{actor:'one',a:'a',b:'c',jointId:'growth-j',jointKind:hinge?'hinge':'ball',contactIndex:'centroid',maxGapM:.01,maxForceN:100,maxTorqueNm:10,...(hinge?{axisWorld:[0,1,0],min:-.3,max:.3,limitTolerance:.001,maxAxisErrorRad:.1,maxMotorEffort:5}:{})})).state;
 if(grip)s=pw.step(s,cmd(s,'growth-grip','constrain',{actor:'one',body:'stock',group:'growth-g',constraintKind:'grip',contactIndices:[0],preloadN:10,maxForceN:10,maxTorqueNm:1,releaseDistanceM:.01})).state;
 return s;
}
test('CRE: quiescent articulated growth retains native anchors, limits and grip',()=>{
 const s=articulatedGrowthFixture({grip:true,hinge:true}),snap=JSON.stringify(s),c={...grow(s),kind:'grow-articulated-anatomy',jointLimits:[{jointId:'growth-j',min:-.2,max:.2,maxMotorEffort:4}]};
 const a=pw.step(s,c),r=a.receipt.result;
 assert.equal(JSON.stringify(s),snap);assert.equal(a.state.mechanics.joints.length,1);assert.equal(a.state.mechanics.grips.length,1);
 assert.equal(a.state.mechanics.grips[0].status,'active');assert.equal(r.gripWitnesses.length,1);
 assert.deepEqual(a.state.mechanics.joints[0].anchorALocalM,s.mechanics.joints[0].anchorALocalM);
 assert.deepEqual(a.state.mechanics.joints[0].anchorBLocalM,s.mechanics.joints[0].anchorBLocalM);
 assert.equal(a.state.mechanics.joints[0].min,-.2);assert.equal(a.state.mechanics.joints[0].maxMotorEffort,4);
 assert.equal(r.changes.find(x=>x.bodyId==='a').massAfterKg,2.5);
 assert.deepEqual(pw.audit(a.state).constituentG,pw.audit(s).constituentG);assert.deepEqual(pw.restore(pw.checkpoint(a.state)),a.state);
 assert.throws(()=>pw.step(s,{...c,jointLimits:[{jointId:'growth-j',min:-.4,max:.2,maxMotorEffort:4}]}),/tighten motor limits/);
 assert.equal(JSON.stringify(s),snap);
});
test('CRE: conservative retirement archives inactive grips and preserves mechanical bodies and accounts',()=>{
 let s=articulatedGrowthFixture({grip:true}),before=JSON.stringify(s),c=cmd(s,'retire','retire-anatomy',{actor:'one',detachJointIds:['growth-j']});
 assert.throws(()=>pw.step(s,c),/release active grips/);assert.equal(JSON.stringify(s),before);
 s=pw.step(s,cmd(s,'release-growth-grip','release-constraint',{actor:'one',group:'growth-g'})).state;
 const a=pw.step(s,cmd(s,'retire','retire-anatomy',{actor:'one',detachJointIds:['growth-j']})),r=a.receipt.result;
 assert.deepEqual(a.state.mechanics.bodies,s.mechanics.bodies);assert.deepEqual(a.state.matter,s.matter);
 assert.equal(a.state.mechanics.joints.length,0);assert.equal(a.state.mechanics.grips.length,0);assert.equal(r.archivedGrips.length,1);assert.equal(r.archivedGrips[0].status,'released');
 assert.equal(a.state.actorBindings.length,0);assert.equal(a.state.mechanics.actuators.length,0);assert.deepEqual(pw.restore(pw.checkpoint(a.state)),a.state);
 assert.equal(pw.step(a.state,cmd(s,'retire','retire-anatomy',{actor:'one',detachJointIds:['growth-j']})).retry,true);
});

test('CRE: isolated representation withdrawal preserves material, time and ledgers',()=>{
 const cfg=structuredClone(fixture().genesis);
 cfg.bodies=[{id:'stock',shape,orientation:[1,0,0,0],velocityMps:z,angularMomentum:z,friction:.5,restitution:0}];
 const s=pw.create(cfg),c=cmd(s,'restitution','restitute-material',{actor:'three',body:'stock'}),a=pw.step(s,c);
 assert.deepEqual(a.state.matter,s.matter);assert.equal(a.state.mechanics.bodies.length,s.mechanics.bodies.length-1);
 assert.ok(!a.state.mappedIds.includes('stock'));assert.equal(a.receipt.result.massKg,2);assert.equal(a.receipt.result.mechanicalEnergyChangeJ,0);
 assert.deepEqual(pw.audit(a.state).constituentG,pw.audit(s).constituentG);assert.deepEqual(pw.restore(pw.checkpoint(a.state)),a.state);
 const o=obs.stepWorld(s,c,{includeContacts:false});assert.ok(o.delta.bodies.some(b=>b.id==='stock'&&b.after===null));assert.equal(obs.stepWorld(o.state,c,{includeContacts:false}).delta,null);
 cfg.matter.gravityMps2=10;const g=pw.create(cfg);assert.throws(()=>pw.step(g,cmd(g,'r','restitute-material',{actor:'three',body:'stock'})),/zero gravity/);
 const touching=growthFixture();assert.throws(()=>pw.step(touching,cmd(touching,'r','restitute-material',{actor:'one',body:'b'})),/separated stock/);
});

test('CRE: conservative anchor migration during growth preserves joint frame and material',()=>{
 const s=articulatedGrowthFixture({hinge:true}),j=s.mechanics.joints[0],snap=JSON.stringify(s),a=j.anchorALocalM.map((x,i)=>x+(i===0?.01:0)),b=j.anchorBLocalM.map((x,i)=>x+(i===0?.01:0));
 const c={...grow(s),kind:'grow-articulated-anatomy',jointAnchors:[{jointId:j.id,anchorALocalM:a,anchorBLocalM:b}]};
 const r=pw.step(s,c),q=r.receipt.result.jointChanges[0];
 assert.deepEqual(r.state.mechanics.joints[0].anchorALocalM,a);assert.deepEqual(r.state.mechanics.joints[0].anchorBLocalM,b);assert.ok(Math.abs(q.migration.worldDisplacementM[0]-.01)<1e-12);
 assert.ok(Math.hypot(...q.anchorAWorldM.map((x,i)=>x-q.anchorBWorldM[i]))<1e-10);
 assert.deepEqual(pw.audit(r.state).constituentG,pw.audit(s).constituentG);assert.equal(r.receipt.result.mechanicalEnergyChangeJ,0);assert.deepEqual(pw.restore(pw.checkpoint(r.state)),r.state);
 assert.throws(()=>pw.step(s,{...c,jointAnchors:[{jointId:j.id,anchorALocalM:a,anchorBLocalM:j.anchorBLocalM}]}),/equal world displacement/);
 assert.equal(JSON.stringify(s),snap);
});
