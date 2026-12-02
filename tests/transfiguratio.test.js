import test from 'node:test';
import assert from 'node:assert/strict';
import {HydrosMaterials,cinematicaPhysicalWorldPort as pw,physicalObservationPortV5 as obs,vascularisPort as vas,physicalCompositionPort as composition,dynamicCompositionPort as dynamic,physicalExperimentPort as praxis} from '../index.js';
const z=[0,0,0],shape={kind:'box',halfM:[.125,.125,.125]};
function fixture({moving=false,reserved=false}={}){
 const reg=new HydrosMaterials();reg.registerSubstance({id:'matrix',revision:1,properties:{density:{value:2000,status:'estimated',source:'synthetic'}},provenance:{kind:'test',source:'synthetic'}});
 const rows=[['a',[0,.5,0]],['b',[.25,.5,0]],['c',[.5,.5,0]]];
 return pw.create({materialModel:'condensed-rigid-v1',...(reserved?{vascularPolicy:[{id:'ring',actorId:'agent',constituent:0,compartments:['b','c'].map(bodyId=>({bodyId,role:'tissue',referenceG:0,referencePressurePa:0,stiffnessPaPerG:10,minG:0,maxG:200})),edges:[{id:'bc',a:'b',b:'c',conductanceGPerPaS:.1,maxRateGps:100}]}]}:{}),matter:{registry:reg.snapshot(),materials:[{ref:{id:'matrix',revision:1},latentUJPerG:null}],slots:rows.map(([id,positionM])=>({id,kind:'bulk',positionM,grams:[[31250,0,0]],porosity:0,areaM2:1,capacityM3:1})),actors:[{id:'agent',positionM:[0,.5,0],reachM:1,forceN:100,gripN:100,gripFriction:0,torqueNm:10,workUJ:1000000}],heatUJ:1e9,gravityMps2:10,handlingUJPerG:10,excavationUJPerG:100,compactionPa:100},bodies:rows.map(([id])=>({id,shape,velocityMps:moving&&id==='b'?[.01,0,0]:z,angularMomentum:z,orientation:[1,0,0,0],friction:0,restitution:0})),supports:[],actorBindings:[{actorId:'agent',bodyId:'a'}],actorSegments:rows.slice(1).map(([bodyId])=>({actorId:'agent',bodyId}))});
}
const cmd=(s,id,kind,p)=>({id,kind,expectedRevision:s.revision,...p});
function joints(s){for(const [a,b] of [['a','b'],['b','c']])s=pw.step(s,cmd(s,'joint-'+a,'attach-joint',{actor:'agent',a,b,jointId:'joint-'+a,jointKind:'ball',contactIndex:'centroid',maxGapM:.01,maxForceN:100,maxTorqueNm:10})).state;return s;}
const split=(s,i=1,axis=0)=>cmd(s,'split-'+i,'split-anatomical-body',{actor:'agent',bodyId:'b',newBodyId:'child-'+i,seamJointId:'seam-'+i,axis});
const merge=(s,i=1)=>cmd(s,'merge-'+i,'merge-anatomical-bodies',{actor:'agent',bodyId:'b',otherBodyId:'child-'+i,seamJointId:'seam-'+i});
test('TRF: exact split and fusion migrate native anchors and preserve matter, clock and work',()=>{
 const s=joints(fixture()),snap=JSON.stringify(s),a=pw.step(s,split(s)),r=a.receipt.result;
 assert.equal(r.massKg,31.25);assert.equal(r.workUJ,0);assert.equal(a.state.mechanics.bodies.length,4);assert.equal(a.state.mechanics.joints.length,3);
 assert.equal(a.state.mechanics.joints.find(j=>j.id==='joint-b').a,'child-1');assert.equal(a.state.matter.slots.find(x=>x.id==='child-1').grams[0][0],15625);
 assert.deepEqual(pw.audit(a.state).constituentG,pw.audit(s).constituentG);assert.equal(pw.audit(a.state).workRemainingUJ,pw.audit(s).workRemainingUJ);assert.equal(JSON.stringify(s),snap);
 const b=pw.step(a.state,merge(a.state));assert.deepEqual(b.state.mechanics.bodies,s.mechanics.bodies);assert.deepEqual(b.state.mechanics.joints,s.mechanics.joints);assert.deepEqual(b.state.matter.slots,s.matter.slots);
 assert.ok(pw.step(b.state,merge(a.state)).retry);assert.deepEqual(pw.restore(pw.checkpoint(b.state)),b.state);
 const o=obs.stepWorld(s,split(s),{includeContacts:false});assert.ok(o.delta.bodies.some(b=>b.id==='child-1'&&b.before===null));
 const removed=obs.stepWorld(a.state,merge(a.state),{includeContacts:false});assert.ok(removed.delta.bodies.some(b=>b.id==='child-1'&&b.after===null));
});
test('TRF: repeated split/fusion conserves accounts and replay, identity cannot be reused',()=>{
 let s=joints(fixture());const before=pw.audit(s);
 for(let i=1;i<=16;i++){s=pw.step(s,split(s,i,i%3)).state;s=pw.step(s,merge(s,i)).state;assert.deepEqual(pw.audit(s).constituentG,before.constituentG);}
 assert.equal(s.revision,34);assert.throws(()=>pw.step(s,{...split(s),id:'reuse'}),/fresh topology identity/);assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});
test('TRF: moving body, vascular region, primary and raw material topology refuse atomically',()=>{
 for(const s of [fixture({moving:true}),fixture({reserved:true})]){const before=JSON.stringify(s);assert.throws(()=>pw.step(s,split(s)),/resting unreserved secondary/);assert.equal(JSON.stringify(s),before);}
 const s=fixture(),before=JSON.stringify(s);assert.throws(()=>pw.step(s,{...split(s),bodyId:'a'}),/resting unreserved secondary/);
 assert.throws(()=>pw.step(s,cmd(s,'raw','matter',{operation:{kind:'split-bulk',actor:'agent',slot:'b',otherId:'new'}})),/bulk topology requires/);assert.equal(JSON.stringify(s),before);
});

test('TRF: nonzero common translation and mixed solid/liquid stock retain actual momentum and energy',()=>{
 const cfg=structuredClone(fixture().genesis),reg=HydrosMaterials.restore(cfg.matter.registry);
 reg.registerSubstance({id:'water',revision:1,properties:{density:{value:1000,status:'estimated',source:'synthetic'}},provenance:{kind:'test',source:'synthetic'}});
 cfg.matter.registry=reg.snapshot();cfg.matter.materials.push({ref:{id:'water',revision:1},latentUJPerG:null});
 cfg.matter.slots=cfg.matter.slots.map(x=>({...x,grams:x.id==='b'?[[15626,0,0],[0,7812,0]]:[[31250,0,0],[0,0,0]]}));
 cfg.bodies=cfg.bodies.map(b=>({...b,velocityMps:[.25,0,.125]}));
 const s=joints(pw.create(cfg)),a=pw.step(s,split(s)),r=a.receipt.result;
 assert.ok(r.momentumBeforeKgMps[0]>0);assert.ok(Math.hypot(...r.angularMomentumBeforeKgM2ps)>0);
 assert.ok(Math.hypot(...r.momentumDeltaKgMps)<1e-10);assert.ok(Math.hypot(...r.angularMomentumDeltaKgM2ps)<1e-10);assert.ok(Math.abs(r.mechanicalEnergyChangeJ)<1e-10);
 assert.deepEqual(a.state.matter.slots.find(x=>x.id==='child-1').grams,[[7813,0,0],[0,3906,0]]);
 const b=pw.step(a.state,merge(a.state));assert.deepEqual(b.state.mechanics.bodies,s.mechanics.bodies);assert.deepEqual(b.state.matter.slots,s.matter.slots);assert.deepEqual(pw.restore(pw.checkpoint(b.state)),b.state);
});

function vascularFixture(){
 const cfg=structuredClone(fixture().genesis),reg=HydrosMaterials.restore(cfg.matter.registry);
 reg.registerSubstance({id:'water',revision:1,properties:{density:{value:1000,status:'estimated',source:'synthetic'}},provenance:{kind:'test',source:'synthetic'}});
 cfg.matter.registry=reg.snapshot();cfg.matter.materials.push({ref:{id:'water',revision:1},latentUJPerG:null});cfg.matter.gravityMps2=0;
 cfg.matter.slots=cfg.matter.slots.map(x=>({...x,grams:x.id==='b'?[[15626,0,0],[0,7812,0]]:x.id==='c'?[[19250,0,0],[0,6000,0]]:[[31250,0,0],[0,0,0]]}));
 cfg.vascularPolicy=[{id:'blood',actorId:'agent',constituent:1,compartments:['b','c'].map(bodyId=>({bodyId,role:'tissue',referenceG:0,referencePressurePa:0,stiffnessPaPerG:1,minG:0,maxG:20000})),edges:[{id:'bc',a:'b',b:'c',conductanceGPerPaS:.1,maxRateGps:100}]}];
 return joints(pw.create(cfg));
}
const vascularSplit=s=>({...split(s),vascularPartition:{networkId:'blood',seamEdgeId:'seam-flow',childEdgeIds:['bc'],conductanceGPerPaS:.1,maxRateGps:100}});
test('TRF: passive vascular compartment subdivision and fusion preserve pressure, volume storage and native ledgers',()=>{
 const s=vascularFixture(),c=vascularSplit(s),a=pw.step(s,c),r=a.receipt.result.vascularMigration,v=vas.observe(a.state,'blood');
 assert.equal(v.compartments.length,3);assert.equal(v.edges.length,2);assert.equal(v.edges[0].a,'child-1');assert.equal(v.compartments[0].liquidG,3906);assert.equal(v.compartments[1].liquidG,3906);
 assert.equal(r.pressureBeforePa,7812);assert.deepEqual(r.pressureAfterPa,[7812,7812]);assert.ok(Math.abs(r.storageAfterJ-r.storageBeforeJ)<1e-10);
 assert.deepEqual(v.ledger.samples,0);assert.deepEqual(pw.audit(a.state).constituentG,pw.audit(s).constituentG);
 assert.throws(()=>pw.step(s,{...c,vascularPartition:{...c.vascularPartition,childEdgeIds:[]}}),/partition edge confirmed contact/);
 const b=pw.step(a.state,merge(a.state)),after=vas.observe(b.state,'blood');assert.deepEqual(after,vas.observe(s,'blood'));assert.deepEqual(b.state.mechanics.bodies,s.mechanics.bodies);assert.deepEqual(pw.restore(pw.checkpoint(b.state)),b.state);
});
test('TRF: passive subdivided network transports native liquid through new compartment and preserves material',()=>{
 const s=vascularFixture(),a=pw.step(s,vascularSplit(s)).state,n=pw.step(a,cmd(a,'advance','advance',{durationS:.125,substeps:1,iterations:32,skinM:.001})).state,p=vas.plan(n,'blood'),q=p.selected;
 assert.equal(q.from,'child-1');assert.equal(q.to,'c');assert.equal(q.grams,12);
 const shapeFor=(id,change)=>{const b=n.mechanics.bodies.find(b=>b.id===id),x=n.matter.slots.find(x=>x.id===id),volume=x.grams[0][0]/2000000+(x.grams[1][1]+change)/1000000;return {kind:'box',halfM:[b.shape.halfM[0],volume/(8*b.shape.halfM[0]*b.shape.halfM[2]),b.shape.halfM[2]]};};
 const r=pw.step(n,cmd(n,'flow','circulate-material',{networkId:'blood',sourceShape:shapeFor(q.from,-q.grams),targetShape:shapeFor(q.to,q.grams)}));
 assert.equal(vas.observe(r.state,'blood').ledger.transportedG,12);assert.deepEqual(pw.audit(r.state).constituentG,pw.audit(s).constituentG);
 assert.throws(()=>pw.step(r.state,merge(r.state)),/matching adjacent siblings/);assert.deepEqual(pw.restore(pw.checkpoint(r.state)),r.state);
});

test('DIF-06: rational homogeneous 2/5 split and inverse fusion conserve native stock and anchors',()=>{
 const s=joints(fixture()),before=JSON.stringify(s),a=pw.step(s,{...split(s),partitionRatio:{numerator:2,denominator:5}}),r=a.receipt.result;
 assert.equal(a.state.matter.slots.find(x=>x.id==='b').grams[0][0],12500);
 assert.equal(a.state.matter.slots.find(x=>x.id==='child-1').grams[0][0],18750);
 assert.ok(Math.abs(a.state.mechanics.bodies.find(x=>x.id==='b').shape.halfM[0]-.05)<1e-12);
 assert.ok(Math.abs(a.state.mechanics.bodies.find(x=>x.id==='child-1').shape.halfM[0]-.075)<1e-12);
 assert.equal(r.massKg,31.25);assert.equal(r.workUJ,0);assert.equal(JSON.stringify(s),before);
 assert.deepEqual(pw.audit(a.state).constituentG,pw.audit(s).constituentG);
 assert.equal(pw.audit(a.state).workRemainingUJ,pw.audit(s).workRemainingUJ);
 assert.deepEqual(pw.restore(pw.checkpoint(a.state)),a.state);
 const b=pw.step(a.state,merge(a.state));
 assert.deepEqual(pw.audit(b.state).constituentG,pw.audit(s).constituentG);
 assert.ok(Math.abs(b.state.mechanics.bodies.find(x=>x.id==='b').shape.halfM[0]-.125)<1e-12);
 assert.equal(b.state.mechanics.bodies.length,s.mechanics.bodies.length);
 assert.deepEqual(pw.restore(pw.checkpoint(b.state)),b.state);
});
test('DIF-06: fractional gram and unsupported active migration refuse atomically',()=>{
 const s=joints(fixture()),before=JSON.stringify(s);
 for(const partitionRatio of [{numerator:1,denominator:3},{numerator:0,denominator:5},{numerator:5,denominator:5}]){
  assert.throws(()=>pw.step(s,{...split(s),partitionRatio}),/DIFFERENTIATIO/);assert.equal(JSON.stringify(s),before);
 }
 const v=vascularFixture(),snapshot=JSON.stringify(v);
 assert.throws(()=>pw.step(v,{...vascularSplit(v),partitionRatio:{numerator:2,denominator:5}}),/nonintegral homogeneous partition/);
 assert.equal(JSON.stringify(v),snapshot);
});
test('DIF-06: 32 rational splits and inverse fusions retain accounts and deterministic replay',()=>{
 let s=joints(fixture());const before=pw.audit(s);
 for(let i=1;i<=32;i++){
  s=pw.step(s,{...split(s,i,i%3),partitionRatio:{numerator:i%2?2:3,denominator:5}}).state;
  s=pw.step(s,merge(s,i)).state;assert.deepEqual(pw.audit(s).constituentG,before.constituentG);
 }
 assert.equal(pw.audit(s).workRemainingUJ,before.workRemainingUJ);
 assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});

test('DIF-06: rational vascular compartment keeps pressure, stored compliance and native liquid',()=>{
 const cfg=structuredClone(vascularFixture().genesis);
 cfg.matter.slots.find(x=>x.id==='b').grams=[[15000,0,0],[0,8125,0]];
 const s=joints(pw.create(cfg)),a=pw.step(s,{...vascularSplit(s),partitionRatio:{numerator:2,denominator:5}}),v=vas.observe(a.state,'blood'),r=a.receipt.result.vascularMigration;
 assert.deepEqual(v.compartments.slice(0,2).map(c=>c.liquidG),[3250,4875]);
 assert.deepEqual(v.compartments.slice(0,2).map(c=>c.maxG),[8000,12000]);
 assert.ok(r.pressureAfterPa.every(x=>Math.abs(x-r.pressureBeforePa)<1e-8));
 assert.ok(Math.abs(r.storageAfterJ-r.storageBeforeJ)<1e-10);
 assert.deepEqual(pw.audit(a.state).constituentG,pw.audit(s).constituentG);
 const b=pw.step(a.state,merge(a.state));assert.deepEqual(pw.audit(b.state).constituentG,pw.audit(s).constituentG);
 assert.deepEqual(pw.restore(pw.checkpoint(b.state)),b.state);
});

test('DIF-07: homogeneous spinning and translating box splits and fuses with angular, linear and kinetic closure',()=>{
 const cfg=structuredClone(fixture().genesis),b=cfg.bodies.find(x=>x.id==='b');
 b.velocityMps=[.25,.1,.125];b.angularMomentum=[.015,.02,.03];
 const s=pw.create(cfg),snap=JSON.stringify(s),a=pw.step(s,{...split(s),partitionRatio:{numerator:2,denominator:5},rotationMode:'rigid-field-v1'}),r=a.receipt.result;
 assert.equal(r.rotationMode,'rigid-field-v1');assert.ok(Math.hypot(...r.angularMomentumDeltaKgM2ps)<1e-10);assert.ok(Math.hypot(...r.momentumDeltaKgMps)<1e-10);assert.ok(Math.abs(r.mechanicalEnergyChangeJ)<1e-10);
 assert.ok(r.inertiasAfter.every(x=>x.angularRadps.every((w,i)=>Math.abs(w-r.inertiaBefore.angularRadps[i])<1e-12)));
 assert.equal(JSON.stringify(s),snap);assert.deepEqual(pw.audit(a.state).constituentG,pw.audit(s).constituentG);assert.deepEqual(pw.restore(pw.checkpoint(a.state)),a.state);
 const c=pw.step(a.state,merge(a.state)),original=s.mechanics.bodies.find(x=>x.id==='b'),fused=c.state.mechanics.bodies.find(x=>x.id==='b');
 assert.ok(fused.velocityMps.every((x,i)=>Math.abs(x-original.velocityMps[i])<1e-12));assert.ok(fused.angularMomentum.every((x,i)=>Math.abs(x-original.angularMomentum[i])<1e-12));
 assert.ok(Math.abs(c.receipt.result.mechanicalEnergyChangeJ)<1e-10);assert.deepEqual(pw.restore(pw.checkpoint(c.state)),c.state);
});
test('DIF-07: rotating operation refuses external joints and unrecognized motion contract',()=>{
 const s=joints(fixture()),snap=JSON.stringify(s);
 assert.throws(()=>pw.step(s,{...split(s),rotationMode:'rigid-field-v1'}),/rotating partition requires isolated box/);
 assert.throws(()=>pw.step(s,{...split(s),rotationMode:'unknown'}),/rotation mode/);assert.equal(JSON.stringify(s),snap);
});

test('ORG-02: recursive nonvascular partitions close in descendant-first order',()=>{
 let s=joints(fixture());const before=pw.audit(s),initial=structuredClone(s);
 const first={...split(s),partitionRatio:{numerator:2,denominator:5}};
 s=pw.step(s,first).state;
 const second={...split(s,2,0),bodyId:'child-1',partitionRatio:{numerator:2,denominator:5}};
 s=pw.step(s,second).state;
 assert.equal(s.mechanics.bodies.length,5);
 assert.deepEqual(['b','child-1','child-2'].map(id=>s.matter.slots.find(x=>x.id===id).grams[0][0]),[12500,7500,11250]);
 const snap=JSON.stringify(s);
 assert.throws(()=>pw.step(s,merge(s)),/descendant partitions closed/);assert.equal(JSON.stringify(s),snap);
 s=pw.step(s,{...merge(s,2),bodyId:'child-1'}).state;
 s=pw.step(s,merge(s)).state;
 assert.deepEqual(pw.audit(s).constituentG,before.constituentG);
 assert.equal(pw.audit(s).workRemainingUJ,before.workRemainingUJ);
 assert.equal(s.mechanics.bodies.length,initial.mechanics.bodies.length);
 assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});

test('ORG-07: active native simple grip follows the represented surface without a new constraint or budget',()=>{
 const cfg=structuredClone(fixture().genesis);cfg.matter.actors[0].gripFriction=.5;
 let s=pw.create(cfg);s=pw.step(s,cmd(s,'org-grip','constrain',{actor:'agent',manipulatorBody:'b',body:'c',group:'org-hold',constraintKind:'grip',contactIndices:[0],preloadN:10,maxForceN:10,maxTorqueNm:1,releaseDistanceM:.01})).state;
 const old=structuredClone(s.mechanics.grips[0]),snap=JSON.stringify(s),balance=pw.audit(s);
 assert.throws(()=>pw.step(s,split(s)),/resting unreserved secondary/);
 const a=pw.step(s,{...split(s),constraintMigration:'simple-grip-v1'}),g=a.state.mechanics.grips[0],r=a.receipt.result.migratedGrips[0];
 assert.equal(g.id,old.id);assert.equal(g.group,old.group);assert.equal(g.a,'child-1');assert.equal(g.b,'c');assert.equal(g.status,'active');
 for(const k of ['preloadN','maxForceN','maxTorqueNm','friction','releaseDistanceM'])assert.equal(g[k],old[k]);
 assert.deepEqual(r.before,{a:'b',b:'c'});assert.deepEqual(r.after,{a:'child-1',b:'c'});
 assert.equal(JSON.stringify(s),snap);assert.equal(pw.audit(a.state).workRemainingUJ,balance.workRemainingUJ);
 const b=pw.step(a.state,merge(a.state));assert.deepEqual(b.state.mechanics.grips,[old]);assert.deepEqual(pw.audit(b.state).constituentG,balance.constituentG);
 assert.deepEqual(pw.restore(pw.checkpoint(a.state)),a.state);assert.deepEqual(pw.restore(pw.checkpoint(b.state)),b.state);
 const advance=pw.step(a.state,cmd(a.state,'org-grip-tick','advance',{durationS:.004,substeps:1,iterations:32,skinM:.001}));
 assert.equal(advance.state.mechanics.grips[0].status,'active');assert.deepEqual(pw.audit(advance.state).constituentG,balance.constituentG);
});

test('EXE-05: compose native anatomical subdivision and inverse fusion with topology witnesses',()=>{
 const s=joints(fixture()),snap=JSON.stringify(s),first=split(s),last=merge(s);delete first.expectedRevision;delete last.expectedRevision;
 const plan={version:1,id:'exe-anatomy',expectedRevision:s.revision,maxDurationS:0,budgets:[{actorId:'agent',maxWorkUJ:0}],stages:[
 {command:first,witnesses:[{kind:'body-present',bodyId:'child-1'},{kind:'joint-present',jointId:'seam-1'}]},
 {command:last,witnesses:[{kind:'body-absent',bodyId:'child-1'},{kind:'joint-absent',jointId:'seam-1'}]}]};
 const out=composition.execute(s,plan);assert.equal(out.receipt.workUJ,0);assert.equal(out.receipt.physicalDurationS,0);
 assert.deepEqual(out.state.mechanics.bodies,s.mechanics.bodies);assert.deepEqual(pw.audit(out.state).constituentG,pw.audit(s).constituentG);
 const bad=structuredClone(plan);bad.stages[0].witnesses.push({kind:'body-displacement',bodyId:'b',minM:.001});
 assert.throws(()=>composition.execute(s,bad),/unmet physical witness/);assert.equal(JSON.stringify(s),snap);
 assert.deepEqual(pw.restore(pw.checkpoint(out.state)),out.state);
});

test('CMP-08: transformed anatomical segment becomes an actual admissible manipulator',()=>{
 const s=fixture(),snap=JSON.stringify(s),first=split(s);delete first.id;delete first.expectedRevision;
 const plan={version:1,id:'cmp-transform',expectedRevision:s.revision,maxDurationS:0,maxCommands:2,maxTransitions:5,budgets:[{actorId:'agent',maxWorkUJ:0}],entry:'divide',nodes:[
 {id:'divide',kind:'native',command:first,witnesses:[{kind:'body-present',bodyId:'child-1'}],next:'contact'},
 {id:'contact',kind:'branch',condition:{kind:'contact',a:'child-1',b:'c',minPoints:1,maxDepthM:.0001},yes:'grip',no:'fail'},
 {id:'grip',kind:'primitive',primitive:{kind:'contact-grip',actor:'agent',manipulatorBody:'child-1',body:'c',group:'child-hold',points:1,preloadN:10,maxForceN:10,maxTorqueNm:1,releaseDistanceM:.02},next:'done'},
 {id:'done',kind:'finish',conditions:[{kind:'grip-active',group:'child-hold'}]},
 {id:'fail',kind:'finish',conditions:[{kind:'body-present',bodyId:'never'}]}]};
 const out=dynamic.execute(s,plan);assert.ok(out.state.actorSegments.some(x=>x.bodyId==='child-1'&&x.actorId==='agent'));
 assert.equal(out.state.mechanics.grips.find(x=>x.group==='child-hold').a,'child-1');
 assert.equal(out.receipt.workUJ,0);assert.deepEqual(pw.audit(out.state).constituentG,pw.audit(s).constituentG);
 assert.deepEqual(pw.restore(pw.checkpoint(out.state)),out.state);assert.equal(JSON.stringify(s),snap);
});

test('PRX-03: anatomical centroid change after an advance is not credited as directional motion',()=>{
 const cfg=structuredClone(fixture().genesis);cfg.matter.gravityMps2=0;
 const s=pw.create(cfg),snap=JSON.stringify(s),q=split(s);delete q.id;delete q.expectedRevision;
 const program={version:1,maxDurationS:.004,maxCommands:2,maxTransitions:3,budgets:[{actorId:'agent',maxWorkUJ:0}],entry:'tick',nodes:[
 {id:'tick',kind:'native',command:{kind:'advance',durationS:.004,substeps:1,iterations:32,skinM:.001},next:'divide'},
 {id:'divide',kind:'native',command:q,next:'done'},
 {id:'done',kind:'finish',conditions:[]}]};
 const r=praxis.compare([{id:'native',world:s}],{version:1,id:'centroid',maxWorkUJ:0,maxDurationS:.004,objectives:[{kind:'directional-progress',bodyId:'b',directionXYZ:[-1,0,0],minM:.01}],candidates:[{id:'divide',program}]}).results[0];
 assert.equal(r.status,'objective-unmet');assert.equal(r.objectives[0].measured,0);assert.equal(r.objectives[0].evidence.length,1);
 assert.ok(r.final.bodies.find(b=>b.id==='b').positionM[0]<s.mechanics.bodies.find(b=>b.id==='b').positionM[0]-.01);
 assert.equal(JSON.stringify(s),snap);
});
