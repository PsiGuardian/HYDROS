import test from 'node:test';
import assert from 'node:assert/strict';
import {HydrosMaterials,cinematicaPhysicalWorldPort as pw,physicalObservationPortV5 as obs,observeMechanicalAnatomy} from '../index.js';
import {createNucleusWorkerPool} from '../nucleus-node.js';
const z=[0,0,0],shape={kind:'box',halfM:[.05,.05,.05]};
function fixture(profile,close=false){
 const reg=new HydrosMaterials();reg.registerSubstance({id:'solid',revision:1,properties:{density:{value:2000,status:'estimated',source:'synthetic'}},provenance:{kind:'test',source:'synthetic'}});
 const positions=[['a',[0,.5,0]],['b',[.1,.5,0]],['c',[close ? .3 : 1,.5,0]],['d',close?[.4,.5,0]:[1,.6,0]],['overlap',[0,.5,0]],['stock',[close ? .2 : 2,.5,0]]];
 return pw.create({...(profile?{populationProfile:profile}:{}),matter:{registry:reg.snapshot(),materials:[{ref:{id:'solid',revision:1},latentUJPerG:null}],slots:positions.map(([id,positionM])=>({id,kind:'bulk',positionM,grams:[[2000,0,0]],porosity:0,areaM2:1,capacityM3:1})),actors:[{id:'one',positionM:[0,.5,0],reachM:3,forceN:100,gripN:100,gripFriction:.5,torqueNm:10,workUJ:1e8},{id:'two',positionM:[close ? .3 : 1,.5,0],reachM:3,forceN:100,gripN:100,gripFriction:.5,torqueNm:10,workUJ:1e8},{id:'three',positionM:[close ? .2 : 2,.5,0],reachM:3,forceN:100,gripN:100,gripFriction:.5,torqueNm:10,workUJ:1e8}],heatUJ:1e9,gravityMps2:0,handlingUJPerG:10,excavationUJPerG:100,compactionPa:100},bodies:[],supports:[{id:'floor',positionM:[0,-.1,0],massKg:1,shape:{kind:'box',halfM:[5,.1,5]},orientation:[1,0,0,0],velocityMps:z,angularMomentum:z,friction:.5,restitution:0}],actorBindings:[],actorSegments:[]});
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
