import test from 'node:test';
import {reconstructionStabilityPort} from '../index.js';
import assert from 'node:assert/strict';
import {diagonalPrismPartition,planarConvexPartition} from '../fabricatio-geometry.js';
import {convexMassProperties} from '../convex-contact.js';
import {HydrosMaterials,physicalWorldPort as p,spatialMatterPort as m,physicalObservationPort,physicalObservationPortV2,convexPhysicalWorldPort,convexContactPort,dynamicPhysicalWorldPort,physicalObservationPortV3,actuatedPhysicalWorldPort,physicalObservationPortV4,cinematicaPhysicalWorldPort,physicalObservationPortV5,physicalCompositionPort as composition,dynamicCompositionPort as dynamic,physicalExperimentPort as praxis,fabricationPort as fabrica} from '../index.js';
const reg=new HydrosMaterials();for(const [id,density] of [['soil',2000],['water',1000],['rock',2000]])reg.registerSubstance({id,revision:1,properties:{density:{value:density,status:'estimated',source:'synthetic'}},provenance:{kind:'test',source:'synthetic'}});
const z=[0,0,0],q=[1,0,0,0],b=id=>({id,velocityMps:z,angularMomentum:z,orientation:q,shape:{kind:'box',halfM:[.05,.05,.05]},friction:.5,restitution:0});
const s=(id,kind,positionM,grams,porosity=0)=>({id,kind,positionM,grams,porosity,areaM2:1,capacityM3:1});
const cfg=g=>({matter:{registry:reg.snapshot(),materials:['soil','water','rock'].map(id=>({ref:{id,revision:1},latentUJPerG:id==='water'?2000000000:null})),slots:[s('soil','bed',[-1,0,0],[[10000,0,0],z,z],.5),s('water','vessel',[-1,0,0],[z,[0,10000,0],z]),s('mix','bulk',[0,0,0],[z,z,z],.3),s('joint','bulk',[0,.1,0],[z,z,z],.3),s('a','bulk',[-.5,.05,0],[z,z,[2000,0,0]]),s('b','bulk',[.5,.05,0],[z,z,[2000,0,0]])],actors:[{id:'agent',positionM:[0,0,0],reachM:2,forceN:1000,gripN:2000,gripFriction:.5,torqueNm:100,workUJ:1e10}],heatUJ:1e13,gravityMps2:g,handlingUJPerG:10,excavationUJPerG:100,compactionPa:100},bodies:[b('a'),b('b')],supports:[{...b('floor'),positionM:[0,-.05,0],massKg:1,shape:{kind:'box',halfM:[2,.05,2]}}]});
function op(s,id,kind,rest){return p.step(s,{id,kind,expectedRevision:s.revision,...rest}).state;}
const stock=(s,id,kind,from,to,constituent,phase,grams)=>op(s,id,'matter',{operation:{kind,actor:'agent',from,to,constituent,phase,grams}});
test('physical world: excavation-to-placement, one mass ledger, replay and atomic refusal',()=>{
 let w=p.create(cfg(9.81));w=stock(w,'e','excavate','soil','mix',0,'solid',1000);w=stock(w,'w','mix','water','mix',1,'liquid',300);w=stock(w,'d','deposit','mix','joint',0,'solid',500);w=stock(w,'d2','deposit','mix','joint',1,'liquid',100);
 w=op(w,'move-a','carry',{actor:'agent',body:'a',path:[[-.5,.05,0],[-.5,.3,0],[0,.3,0],[0,.050001,0]],durationS:2});
 w=op(w,'move-b','carry',{actor:'agent',body:'b',path:[[.5,.05,0],[.5,.4,0],[0,.4,0],[0,.150003,0]],durationS:2});
 for(let i=0;i<20;i++)w=op(w,'step'+i,'advance',{durationS:.005,substeps:1,iterations:32});
 const a=w.mechanics.bodies.find(b=>b.id==='a'),b=w.mechanics.bodies.find(b=>b.id==='b');assert.ok(Math.abs(a.positionM[1]-.05)<.005);assert.ok(Math.abs(b.positionM[1]-.15)<.005);
 assert.deepEqual(p.audit(w).constituentG,[10000,10000,4000]);assert.equal(m.observe(w.matter,'joint').massG,600);
 assert.deepEqual(p.restore(p.checkpoint(w)),w);
 const snap=JSON.stringify(w);assert.throws(()=>stock(w,'bad','transfer','a','mix',2,'solid',1),/remesh/);assert.equal(JSON.stringify(w),snap);
});
test('physical world: axial connection changes velocities under tension and preserves masses',()=>{
 let w=p.create(cfg(0));w=op(w,'attach','attach',{actor:'agent',a:'a',b:'b',linkId:'l',stiffnessNpm:100,breakForceN:100});
 w=op(w,'push','impulse',{actor:'agent',body:'b',impulseNs:[2,0,0],pointM:[.5,.05,0],durationS:1,maxTorqueNm:1});
 w=op(w,'t1','advance',{durationS:.005,substeps:1,iterations:16});w=op(w,'t2','advance',{durationS:.005,substeps:1,iterations:16});
 assert.ok(w.mechanics.bodies.find(b=>b.id==='a').velocityMps[0]>0);assert.deepEqual(p.audit(w).constituentG,[10000,10000,4000]);
});
test('physical world: exact rest skip for separated bodies and wake on impulse',()=>{
 const c=cfg(0);c.supports=[];let w=p.create(c);
 const r=p.step(w,{id:'rest',kind:'advance',expectedRevision:0,durationS:.1,substeps:10,iterations:16});assert.equal(r.receipt.result.mode,'invariant-rest');
 const dense=p.step(w,{id:'rest',kind:'advance',expectedRevision:0,durationS:.1,substeps:10,iterations:16,adaptive:false});assert.deepEqual(r.state.mechanics,dense.state.mechanics);
 w=op(r.state,'push','impulse',{actor:'agent',body:'b',impulseNs:[.1,0,0],pointM:[.5,.05,0],durationS:1,maxTorqueNm:1});const o=p.step(w,{id:'next',kind:'advance',expectedRevision:w.revision,durationS:.01,substeps:1,iterations:16});assert.equal(o.receipt.result.mode,'numeric');
});

test('physical world: homogeneous mixture transfer and deposited material produces bounded axial bond',()=>{
 const c=cfg(0);c.supports=[];c.matter.registry.entries=c.matter.registry.entries.map(e=>e.id==='soil'?{...e,properties:{...e.properties,young:{value:2000,lower:2000,upper:2000,status:'estimated',source:'synthetic'},ruptureStress:{value:1000,lower:1000,upper:1000,status:'estimated',source:'synthetic'}}}:e);
 c.matter.slots.find(x=>x.id==='a').positionM=[0,.05,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,.15-1e-10,0];
 let w=p.create(c);w=stock(w,'e','excavate','soil','mix',0,'solid',1000);w=stock(w,'w','mix','water','mix',1,'liquid',500);
 w=op(w,'mixed','matter',{operation:{kind:'transfer-mixture',actor:'agent',from:'mix',to:'joint',grams:600}});
 assert.deepEqual(w.matter.slots.find(x=>x.id==='joint').grams,[[400,0,0],[0,200,0],[0,0,0]]);
 const out=p.step(w,{id:'bond',kind:'bond',expectedRevision:w.revision,actor:'agent',a:'a',b:'b',linkId:'material-link',materialSlot:'joint',areaM2:.005,thicknessM:.001,law:{dryFactor:.1,peakFactor:.5,wetFactor:.2,peakSaturation:.5}});
 assert.ok(out.receipt.result.breakForceN>0);w=out.state;
 assert.throws(()=>stock(w,'bad','transfer','joint','mix',0,'solid',1),/reserved/);
 assert.deepEqual(p.audit(w).constituentG,[10000,10000,4000]);assert.deepEqual(p.restore(p.checkpoint(w)),w);
 w=op(w,'release-bond','detach',{actor:'agent',linkId:'material-link'});w=stock(w,'remove','transfer','joint','mix',0,'solid',100);assert.deepEqual(p.audit(w).constituentG,[10000,10000,4000]);
});

test('stable gate: checkpoint refuses silently altered state even if ledger balances',()=>{
 const w=p.create(cfg(0));const bad=structuredClone(w);bad.mechanics.bodies.find(b=>b.id==='a').velocityMps=[.1,0,0];assert.throws(()=>p.checkpoint(bad),/differs from replay/);
 const invalid=structuredClone(w);invalid.mechanics.bodies.find(b=>b.id==='a').orientation=[2,0,0,0];assert.throws(()=>p.audit(invalid),/quaternion/);
});

test('observation: native committed delta, material identity, columns and replay-safe retry',()=>{
 const w=p.create(cfg(9.81)),cmd={id:'observed-excavation',kind:'matter',expectedRevision:0,operation:{kind:'excavate',actor:'agent',from:'soil',to:'mix',constituent:0,phase:'solid',grams:1000}};
 const native=p.step(w,cmd),o=physicalObservationPort.stepWorld(w,cmd);assert.deepEqual(o.state,native.state);assert.deepEqual(o.receipt,native.receipt);
 assert.equal(o.observation.revision,1);assert.deepEqual(o.delta.slots.map(x=>x.id),['mix','soil']);assert.equal(o.delta.slots.find(x=>x.id==='soil').before.massG-o.delta.slots.find(x=>x.id==='soil').after.massG,1000);assert.ok(o.delta.slots.find(x=>x.id==='soil').after.heightM<o.delta.slots.find(x=>x.id==='soil').before.heightM);
 assert.deepEqual(o.observation.balances.constituents.map(x=>x.massG),[10000,10000,4000]);assert.equal(o.observation.bodies.find(x=>x.id==='a').materialSlotId,'a');assert.equal(o.observation.contacts.status,'available');assert.equal(o.observation.unavailable.textileTension.status,'unavailable');
 const retry=physicalObservationPort.stepWorld(o.state,cmd);assert.equal(retry.delta,null);assert.ok(retry.retry);
 const snap=JSON.stringify(o.state);o.observation.bodies[0].positionM[0]=99;assert.equal(JSON.stringify(o.state),snap);
});
test('observation: confirmed axial connected component and detach delta',()=>{
 let w=p.create(cfg(0));const a=physicalObservationPort.stepWorld(w,{id:'a1',kind:'attach',expectedRevision:0,actor:'agent',a:'a',b:'b',linkId:'l',stiffnessNpm:10,breakForceN:100});
 assert.deepEqual(a.observation.assemblies[0].bodyIds,['a','b']);assert.equal(a.observation.assemblies[0].rigidAssembly,false);assert.deepEqual(a.observation.links[0].anchorAWorldM,[-.5,.05,0]);
 const d=physicalObservationPort.stepWorld(a.state,{id:'d1',kind:'detach',expectedRevision:1,actor:'agent',linkId:'l'});assert.equal(d.observation.assemblies.length,0);assert.equal(d.delta.links[0].after.broken,true);
});

test('convex physical world: native material binding, impulse, advance, observed geometry, replay',()=>{
 const c=cfg(0);c.supports=[];const vertices=[[-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],[-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]].map(v=>v.map(x=>x*.05+.1)),triangles=[[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[3,7,6],[3,6,2],[0,4,7],[0,7,3],[1,2,6],[1,6,5]];
 c.bodies[0].shape=convexContactPort.createShape(vertices,triangles);const v=convexPhysicalWorldPort,o=physicalObservationPortV2,s=v.create(c);
 assert.equal(s.version,2);assert.equal(s.mechanics.version,4);assert.throws(()=>p.audit(s),/world version/);assert.throws(()=>physicalObservationPort.world(s),/world version/);
 const cmd={id:'push-c',kind:'impulse',expectedRevision:0,actor:'agent',body:'a',impulseNs:[.1,0,0],pointM:[-.5,.05,0],durationS:1,maxTorqueNm:1};
 const a=o.stepWorld(s,cmd);assert.deepEqual(a.state,v.step(s,cmd).state);assert.equal(a.observation.schemaVersion,2);const shape=a.observation.bodies.find(b=>b.id==='a');assert.equal(shape.shape.kind,'convex');assert.ok(shape.shapeCentreOfMassLocalM.every(x=>Math.abs(x-.1)<1e-9));assert.equal(shape.massKg,2);
 const b=o.stepWorld(a.state,{id:'time-c',kind:'advance',expectedRevision:1,durationS:.01,substeps:1,iterations:24});assert.ok(b.delta.bodies.some(x=>x.id==='a'));assert.deepEqual(v.audit(b.state).constituentG,[10000,10000,4000]);assert.deepEqual(v.restore(v.checkpoint(b.state)),b.state);assert.equal(o.stepWorld(a.state,cmd).delta,null);
 const invalid=structuredClone(c);invalid.bodies[0].shape.vertices[0][0]-=.01;assert.throws(()=>v.create(invalid));
});

test('dynamic material world: bound actuator, grip, conserved stocks, funded work, replay and release',()=>{
 const c=cfg(0);c.supports=[];c.matter.slots.find(x=>x.id==='a').positionM=[0,.1,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,0,0];c.matter.actors[0].positionM=[0,.1,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];
 const v=dynamicPhysicalWorldPort,o=physicalObservationPortV3;let s=v.create(c);const cmd={id:'g1',kind:'grasp',expectedRevision:0,actor:'agent',body:'b',gripId:'grip',contactIndex:0,preloadN:1000,releaseDistanceM:.02};
 const a=o.stepWorld(s,cmd);assert.deepEqual(a.state,v.step(s,cmd).state);assert.equal(a.delta.grips[0].after.status,'active');assert.equal(a.observation.actors[0].mechanicalBodyId,'a');assert.deepEqual(a.observation.actors[0].activeGripIds,['grip']);assert.equal(o.stepWorld(a.state,cmd).delta,null);s=a.state;
 const b=o.stepWorld(s,{id:'power',kind:'actuate',expectedRevision:1,actor:'agent',impulseNs:[0,1,0],effortIntervalS:1});assert.equal(b.receipt.result.workUJ,250000);assert.equal(b.state.matter.actors[0].workUJ,c.matter.actors[0].workUJ-250000);
 const d=o.stepWorld(b.state,{id:'t',kind:'advance',expectedRevision:2,durationS:.005,substeps:1,iterations:48});assert.ok(d.state.mechanics.bodies.find(x=>x.id==='b').velocityMps[1]>0);assert.deepEqual(d.state.matter.actors[0].positionM,d.state.mechanics.bodies.find(x=>x.id==='a').positionM);assert.deepEqual(v.audit(d.state).constituentG,[10000,10000,4000]);assert.ok(d.receipt.result.gripReports.length>0);assert.deepEqual(v.restore(v.checkpoint(d.state)),d.state);
 assert.throws(()=>v.step(d.state,{id:'bad',kind:'carry',expectedRevision:3,actor:'agent',body:'b'}),/prescribed carry disabled/);
 const e=o.stepWorld(d.state,{id:'release',kind:'release-grip',expectedRevision:3,actor:'agent',gripId:'grip'});assert.equal(e.delta.grips[0].after.status,'released');assert.deepEqual(e.observation.actors[0].activeGripIds,[]);
});

test('actuated material world: shared native budget, multipoint constraints and replay',()=>{
 const c=cfg(0);c.supports=[];c.matter.slots.find(x=>x.id==='a').positionM=[0,.1,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,0,0];c.matter.actors[0].positionM=[0,.1,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];
 const v=actuatedPhysicalWorldPort,o=physicalObservationPortV4,s=v.create(c);
 const a=o.stepWorld(s,{id:'g4',kind:'constrain',expectedRevision:0,actor:'agent',body:'b',group:'g',constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02});
 assert.equal(a.observation.schemaVersion,4);assert.equal(a.delta.grips.length,4);assert.equal(a.observation.actors[0].activeGripIds.length,4);
 const cmd={id:'go4',kind:'advance',expectedRevision:1,durationS:.01,substeps:4,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[0,10,0],torqueNm:[0,.01,0]}]};
 const b=o.stepWorld(a.state,cmd),paid=b.receipt.result.actuationReceipts.reduce((n,x)=>n+x.workUJ,0);assert.ok(paid>0);assert.equal(b.state.matter.actors[0].workUJ,c.matter.actors[0].workUJ-paid);assert.equal(b.state.mechanics.actuators[0].remainingUJ,b.state.matter.actors[0].workUJ);assert.ok(b.state.mechanics.bodies.find(x=>x.id==='b').velocityMps[1]>0);assert.deepEqual(v.audit(b.state).constituentG,[10000,10000,4000]);assert.deepEqual(v.restore(v.checkpoint(b.state)),b.state);assert.equal(o.stepWorld(b.state,cmd).delta,null);
 const d=o.stepWorld(b.state,{id:'end4',kind:'release-constraint',expectedRevision:2,actor:'agent',group:'g'});assert.ok(d.observation.grips.every(g=>g.status==='released'));
 const invalid=structuredClone(d.state);invalid.mechanics.actuators[0].remainingUJ+=1;assert.throws(()=>v.audit(invalid),/ledger/);
});

test('CIN-02/07: native actor motor and activation debit, observation and replay',()=>{
 const c=cfg(0);c.supports=[];c.matter.slots.find(x=>x.id==='a').positionM=[0,.1,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,0,0];c.matter.actors[0].positionM=[0,.1,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];
 const v=cinematicaPhysicalWorldPort,o=physicalObservationPortV5,s=v.create(c);
 const a=o.stepWorld(s,{id:'j5',kind:'attach-joint',expectedRevision:0,actor:'agent',a:'a',b:'b',jointId:'j',jointKind:'hinge',contactIndex:0,axisWorld:[0,1,0],min:-.2,max:.2,limitTolerance:.005,maxAxisErrorRad:.1,maxGapM:.01,maxForceN:100,maxTorqueNm:10,maxMotorEffort:1});
 assert.equal(a.observation.schemaVersion,5);assert.equal(a.delta.joints[0].after.id,'j');
 const cmd={id:'cin5',kind:'advance',expectedRevision:1,durationS:.01,substeps:4,iterations:48,skinM:.001,contractions:[{actor:'agent',jointId:'j',positive:.5,negative:.5,activationCostW:2}]};
 const b=o.stepWorld(a.state,cmd);assert.equal(b.state.matter.actors[0].workUJ,c.matter.actors[0].workUJ-20000);assert.equal(b.state.mechanics.joints[0].remainingUJ,0);assert.deepEqual(v.audit(b.state).constituentG,[10000,10000,4000]);assert.deepEqual(v.restore(v.checkpoint(b.state)),b.state);assert.equal(o.stepWorld(b.state,cmd).delta,null);assert.throws(()=>v.step(a.state,{...cmd,id:'bad',contractions:[{...cmd.contractions[0],actor:'unknown'}]}),/binding/);
 const d=o.stepWorld(b.state,{id:'detach5',kind:'detach-joint',expectedRevision:2,actor:'agent',jointId:'j'});assert.equal(d.delta.joints[0].after,null);
});

test('CIN-04/07: one actor, two distinct material-backed hands and closed grip loop',()=>{
 const c=cfg(0);c.supports=[];const a=c.matter.slots.find(x=>x.id==='a'),b0=c.matter.slots.find(x=>x.id==='b');a.positionM=[0,0,0];b0.positionM=[.1,0,0];for(const [id,pos] of [['c',[.1,.1,0]],['d',[0,.1,0]]]){c.matter.slots.push({...structuredClone(a),id,positionM:pos});c.bodies.push(b(id));}
 c.matter.actors[0].positionM=[0,0,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];c.actorSegments=[{actorId:'agent',bodyId:'b'},{actorId:'agent',bodyId:'d'}];
 const v=cinematicaPhysicalWorldPort,o=physicalObservationPortV5;let s=v.create(c);
 for(const [jointId,a,b] of [['ab','a','b'],['ad','a','d']])s=o.stepWorld(s,{id:jointId,kind:'attach-joint',expectedRevision:s.revision,actor:'agent',a,b,jointId,jointKind:'ball',contactIndex:0,maxGapM:.01,maxForceN:100,maxTorqueNm:10}).state;
 for(const [group,manipulatorBody] of [['bc','b'],['dc','d']])s=o.stepWorld(s,{id:group,kind:'constrain',expectedRevision:s.revision,actor:'agent',manipulatorBody,body:'c',group,constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02}).state;
 const observed=o.world(s);assert.deepEqual(observed.actors[0].segmentBodyIds,['b','d']);assert.equal(observed.actors[0].activeGripIds.length,8);
 const r=o.stepWorld(s,{id:'move',kind:'advance',expectedRevision:s.revision,durationS:.005,substeps:4,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[-10,0,0],torqueNm:z}]});assert.ok(r.state.mechanics.bodies.find(x=>x.id==='c').velocityMps[0]<0);assert.deepEqual(v.audit(r.state).constituentG,[10000,10000,8000]);assert.deepEqual(v.restore(v.checkpoint(r.state)),r.state);
 const rel=o.stepWorld(r.state,{id:'release-hand',kind:'release-constraint',expectedRevision:r.state.revision,actor:'agent',group:'bc'});assert.equal(rel.observation.actors[0].activeGripIds.length,4);
 const bad=structuredClone(c);bad.actorSegments.push({actorId:'agent',bodyId:'a'});assert.throws(()=>v.create(bad),/duplicate actor segment/);
});

test('EXE-01/02/03: compose native grip, funded displacement and release with actual witnesses and rollback',()=>{
 const c=cfg(0);c.supports=[];c.matter.slots.find(x=>x.id==='a').positionM=[0,.1,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,0,0];c.matter.actors[0].positionM=[0,.1,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s);
 const plan={version:1,id:'compose',expectedRevision:s.revision,maxDurationS:.01,budgets:[{actorId:'agent',maxWorkUJ:100000}],stages:[
  {command:{id:'compose-grip',kind:'constrain',actor:'agent',body:'b',group:'g',constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02},witnesses:[{kind:'contact',a:'a',b:'b',minPoints:3,maxDepthM:.0001},{kind:'grip-active',group:'g'}]},
  {command:{id:'compose-motion',kind:'advance',durationS:.01,substeps:4,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[0,10,0],torqueNm:[0,.01,0]}]},witnesses:[{kind:'grip-active',group:'g'},{kind:'body-displacement',bodyId:'b',directionXYZ:[0,1,0],minM:1e-8}]},
  {command:{id:'compose-release',kind:'release-constraint',actor:'agent',group:'g'},witnesses:[{kind:'grip-released',group:'g'}]}
 ]};
 const preview=composition.preview(s,plan);assert.equal(preview.committed,false);assert.equal(JSON.stringify(s),snap);
 const out=composition.execute(s,plan);assert.deepEqual(out.receipt,preview.receipt);assert.equal(out.state.revision,3);assert.ok(out.receipt.workUJ>0);
 assert.equal(v.audit(s).workRemainingUJ-v.audit(out.state).workRemainingUJ,out.receipt.workUJ);
 assert.deepEqual(v.audit(out.state).constituentG,v.audit(s).constituentG);
 assert.deepEqual(v.restore(v.checkpoint(out.state)),out.state);
 assert.throws(()=>composition.execute(s,{...plan,budgets:[{actorId:'agent',maxWorkUJ:0}]}),/stage 1.*actor work budget exceeded/);
 const impossible=structuredClone(plan);impossible.stages[1].witnesses[1].minM=1;
 assert.throws(()=>composition.execute(s,impossible),/stage 1.*unmet physical witness/);
 assert.throws(()=>composition.execute(s,{...plan,maxDurationS:.001}),/duration budget/);
 assert.throws(()=>composition.execute(out.state,plan),/stale revision/);
 assert.equal(JSON.stringify(s),snap);
});

test('EXE-07: extract, mix, deposit and install funded material-backed construction in one native composition',()=>{
 const c=cfg(0);c.supports=[];c.matter.registry.entries=c.matter.registry.entries.map(e=>e.id==='soil'?{...e,properties:{...e.properties,young:{value:2000,lower:2000,upper:2000,status:'estimated',source:'synthetic'},ruptureStress:{value:1000,lower:1000,upper:1000,status:'estimated',source:'synthetic'}}}:e);
 c.matter.slots.find(x=>x.id==='a').positionM=[0,.05,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,.15-1e-10,0];c.matter.actors[0].positionM=[0,.05,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s);
 const transfer=(id,kind,from,to,constituent,phase,grams)=>({command:{id,kind:'matter',operation:{kind,actor:'agent',from,to,constituent,phase,grams}},witnesses:[{kind:'material-transfer',from,to,constituent,phase,grams}]});
 const plan={version:1,id:'exe-construction',expectedRevision:0,maxDurationS:.004,budgets:[{actorId:'agent',maxWorkUJ:200000}],stages:[
 transfer('exe-earth','excavate','soil','mix',0,'solid',1000),
 transfer('exe-water','mix','water','mix',1,'liquid',500),
 {command:{id:'exe-deposit',kind:'matter',operation:{kind:'transfer-mixture',actor:'agent',from:'mix',to:'joint',grams:600}},witnesses:[{kind:'material-transfer',from:'mix',to:'joint',constituent:0,phase:'solid',grams:400},{kind:'material-transfer',from:'mix',to:'joint',constituent:1,phase:'liquid',grams:200}]},
 {command:{id:'exe-bond',kind:'funded-bond',actor:'agent',a:'a',b:'b',linkId:'material-link',materialSlot:'joint',areaM2:.005,thicknessM:.001,law:{dryFactor:.1,peakFactor:.5,wetFactor:.2,peakSaturation:.5}},witnesses:[{kind:'material-bound-link',linkId:'material-link',materialSlot:'joint',minG:600}]},
 {command:{id:'exe-built-tick',kind:'advance',durationS:.004,substeps:16,iterations:32,skinM:.001},witnesses:[{kind:'link-active',linkId:'material-link'}]}]};
 const out=composition.execute(s,plan),r=out.receipt.stages[3].receipt.result;
 assert.equal(r.boundG,600);assert.equal(r.workUJ,6000);assert.equal(out.receipt.workUJ,127000);
 assert.ok(out.state.links[0].breakForceN>0);assert.deepEqual(v.audit(out.state).constituentG,v.audit(s).constituentG);
 assert.equal(JSON.stringify(s),snap);assert.deepEqual(v.restore(v.checkpoint(out.state)),out.state);
 assert.throws(()=>composition.execute(s,{...plan,budgets:[{actorId:'agent',maxWorkUJ:126999}]}),/actor work budget exceeded/);
 const coarse=structuredClone(plan);coarse.stages[4].command.substeps=1;assert.throws(()=>composition.execute(s,coarse),/aggregate link step guard/);assert.equal(JSON.stringify(s),snap);
 const free=structuredClone(plan);free.stages[3].command.kind='bond';assert.throws(()=>composition.execute(s,free),/stage declaration/);
 const unauthorized=structuredClone(plan);unauthorized.budgets=[];assert.throws(()=>composition.execute(s,unauthorized),/declared material handling actor/);
});

test('CMP-02/03/04/05/08: actual contact selects native grip and repeated feedback corrects the held load',()=>{
 const c=cfg(0);c.supports=[];c.matter.slots.find(x=>x.id==='a').positionM=[0,.1,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,0,0];c.matter.actors[0].positionM=[0,.1,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s);
 const goal={kind:'body-at',bodyId:'b',positionM:[0,.0001,0],toleranceM:.00005};
 const plan={version:1,id:'cmp-grip',expectedRevision:0,maxDurationS:.1,maxCommands:16,maxTransitions:40,budgets:[{actorId:'agent',maxWorkUJ:100000}],entry:'contact',nodes:[
  {id:'contact',kind:'branch',condition:{kind:'contact',a:'a',b:'b',minPoints:3,maxDepthM:.0001},yes:'grip',no:'fail'},
  {id:'grip',kind:'primitive',primitive:{kind:'contact-grip',actor:'agent',manipulatorBody:'a',body:'b',group:'cmp-hold',points:4,preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02},witnesses:[{kind:'grip-active',group:'cmp-hold'}],next:'check'},
  {id:'check',kind:'branch',condition:goal,yes:'release',no:'correct'},
  {id:'correct',kind:'primitive',primitive:{kind:'correct-position',actor:'agent',bodyId:'b',positionM:goal.positionM,kpNPerM:100000,kdNsPerM:0,maxForceN:10,durationS:.005,substeps:4,iterations:48,skinM:.001},witnesses:[{kind:'grip-active',group:'cmp-hold'}],next:'check'},
  {id:'release',kind:'native',command:{kind:'release-constraint',actor:'agent',group:'cmp-hold'},next:'done'},
  {id:'done',kind:'finish',conditions:[goal,{kind:'grip-released',group:'cmp-hold'}]},
  {id:'fail',kind:'finish',conditions:[{kind:'body-present',bodyId:'never'}]}
 ]};
 const preview=dynamic.preview(s,plan),out=dynamic.execute(s,plan);
 assert.deepEqual(out.receipt,preview.receipt);assert.equal(preview.committed,false);
 const corrections=out.receipt.stages.filter(x=>x.nodeId==='correct');assert.ok(corrections.length>=2);
 assert.ok(corrections[0].command.wrenches[0].forceN[1]>corrections.at(-1).command.wrenches[0].forceN[1]);
 assert.ok(out.receipt.workUJ>0);assert.equal(v.audit(s).workRemainingUJ-v.audit(out.state).workRemainingUJ,out.receipt.workUJ);
 assert.deepEqual(v.audit(out.state).constituentG,v.audit(s).constituentG);assert.deepEqual(v.restore(v.checkpoint(out.state)),out.state);
 assert.throws(()=>dynamic.execute(s,{...plan,maxCommands:1}),/native command limit/);
 assert.throws(()=>dynamic.execute(s,{...plan,maxTransitions:1}),/transition limit/);
 assert.throws(()=>dynamic.execute(s,{...plan,budgets:[{actorId:'agent',maxWorkUJ:0}]}),/actor work budget exceeded/);
 const missing=structuredClone(plan);missing.nodes[0].condition.b='absent';assert.throws(()=>dynamic.execute(s,missing),/finish condition unmet/);
 const bad=structuredClone(plan);bad.nodes[1].primitive.manipulatorBody='b';assert.throws(()=>dynamic.execute(s,bad),/actual owned manipulator/);
 assert.equal(JSON.stringify(s),snap);
});

test('CMP-06/08: simultaneous multi-segment grip under common native actuation and conditional release',()=>{
 const c=cfg(0);c.supports=[];const a=c.matter.slots.find(x=>x.id==='a'),b0=c.matter.slots.find(x=>x.id==='b');a.positionM=[0,0,0];b0.positionM=[.1,0,0];for(const [id,pos] of [['c',[.1,.1,0]],['d',[0,.1,0]]]){c.matter.slots.push({...structuredClone(a),id,positionM:pos});c.bodies.push(b(id));}
 c.matter.actors[0].positionM=[0,0,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];c.actorSegments=[{actorId:'agent',bodyId:'b'},{actorId:'agent',bodyId:'d'}];
 const v=cinematicaPhysicalWorldPort;let s=v.create(c);
 for(const [jointId,a,b] of [['ab','a','b'],['ad','a','d']])s=v.step(s,{id:jointId,kind:'attach-joint',expectedRevision:s.revision,actor:'agent',a,b,jointId,jointKind:'ball',contactIndex:0,maxGapM:.01,maxForceN:100,maxTorqueNm:10}).state;
 const snap=JSON.stringify(s),grip=(id,hand,next)=>({id,kind:'primitive',primitive:{kind:'contact-grip',actor:'agent',manipulatorBody:hand,body:'c',group:id,points:4,preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02},next});
 const plan={version:1,id:'cmp-two-hands',expectedRevision:s.revision,maxDurationS:.005,maxCommands:5,maxTransitions:8,budgets:[{actorId:'agent',maxWorkUJ:100000}],entry:'bc',nodes:[
 grip('bc','b','dc'),grip('dc','d','move'),
 {id:'move',kind:'native',command:{kind:'advance',durationS:.005,substeps:4,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[-10,0,0],torqueNm:z}]},witnesses:[{kind:'grip-active',group:'bc'},{kind:'grip-active',group:'dc'}],next:'release'},
 {id:'release',kind:'native',command:{kind:'release-constraint',actor:'agent',group:'bc'},next:'done'},
 {id:'done',kind:'finish',conditions:[{kind:'grip-released',group:'bc'},{kind:'grip-active',group:'dc'}]}]};
 const out=dynamic.execute(s,plan);assert.ok(out.state.mechanics.bodies.find(x=>x.id==='c').velocityMps[0]<0);assert.ok(out.receipt.workUJ>0);
 assert.equal(out.state.mechanics.grips.filter(g=>g.status==='active').length,4);
 assert.deepEqual(v.audit(out.state).constituentG,[10000,10000,8000]);assert.deepEqual(v.restore(v.checkpoint(out.state)),out.state);
 const bad=structuredClone(plan);bad.nodes[1].primitive.manipulatorBody='c';assert.throws(()=>dynamic.execute(s,bad),/actual owned manipulator/);
 assert.equal(JSON.stringify(s),snap);
});

test('CMP-07/10: conditionally install two material-backed bonds and maintain the funded assembly over 32 native samples',()=>{
 const c=cfg(0);c.supports=[];c.matter.registry.entries=c.matter.registry.entries.map(e=>e.id==='soil'?{...e,properties:{...e.properties,young:{value:2000,lower:2000,upper:2000,status:'estimated',source:'synthetic'},ruptureStress:{value:1000,lower:1000,upper:1000,status:'estimated',source:'synthetic'}}}:e);
 c.matter.slots.find(x=>x.id==='a').positionM=[0,.05,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,.15-1e-10,0];
 c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='a')),id:'c',positionM:[.1-1e-10,.05,0]});
 c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='joint')),id:'joint2',positionM:[.05,.05,0]});c.bodies.push(b('c'));c.matter.actors[0].positionM=[0,.05,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s),before=v.audit(s);
 const transfer=(id,kind,from,to,constituent,phase,grams,next)=>({id,kind:'native',command:{kind:'matter',operation:{kind,actor:'agent',from,to,constituent,phase,grams}},witnesses:[{kind:'material-transfer',from,to,constituent,phase,grams}],next});
 const deposit=(id,to,next)=>({id,kind:'native',command:{kind:'matter',operation:{kind:'transfer-mixture',actor:'agent',from:'mix',to,grams:600}},witnesses:[{kind:'material-transfer',from:'mix',to,constituent:0,phase:'solid',grams:400},{kind:'material-transfer',from:'mix',to,constituent:1,phase:'liquid',grams:200}],next});
 const bond=(id,target,materialSlot,next)=>({id,kind:'native',command:{kind:'funded-bond',actor:'agent',a:'a',b:target,linkId:id,materialSlot,areaM2:.005,thicknessM:.001,law:{dryFactor:.1,peakFactor:.5,wetFactor:.2,peakSaturation:.5}},witnesses:[{kind:'material-bound-link',linkId:id,materialSlot,minG:600}],next});
 const nodes=[transfer('earth','excavate','soil','mix',0,'solid',1000,'water'),transfer('water','mix','water','mix',1,'liquid',500,'stock1'),
 {id:'stock1',kind:'branch',condition:{kind:'stock-at-least',slotId:'mix',constituent:0,phase:'solid',grams:400},yes:'deposit1',no:'fail'},deposit('deposit1','joint','contact1'),
 {id:'contact1',kind:'branch',condition:{kind:'contact',a:'a',b:'b',minPoints:3,maxDepthM:.0001},yes:'link1',no:'fail'},bond('link1','b','joint','stock2'),
 {id:'stock2',kind:'branch',condition:{kind:'stock-at-least',slotId:'mix',constituent:1,phase:'liquid',grams:200},yes:'deposit2',no:'fail'},deposit('deposit2','joint2','contact2'),
 {id:'contact2',kind:'branch',condition:{kind:'contact',a:'a',b:'c',minPoints:3,maxDepthM:.0001},yes:'link2',no:'fail'},bond('link2','c','joint2','tick0'),
 ...Array.from({length:32},(_,i)=>({id:'tick'+i,kind:'native',command:{kind:'advance',durationS:.004,substeps:16,iterations:32,skinM:.001,wrenches:[{actor:'agent',forceN:[.1,0,0],torqueNm:z}]},witnesses:[{kind:'link-active',linkId:'link1'},{kind:'link-active',linkId:'link2'}],next:i===31?'done':'tick'+(i+1)})),
 {id:'done',kind:'finish',conditions:[{kind:'material-bound-link',linkId:'link1',materialSlot:'joint',minG:600},{kind:'material-bound-link',linkId:'link2',materialSlot:'joint2',minG:600}]},
 {id:'fail',kind:'finish',conditions:[{kind:'body-present',bodyId:'never'}]}];
 const plan={version:1,id:'cmp-build',expectedRevision:0,maxDurationS:.128,maxCommands:38,maxTransitions:64,budgets:[{actorId:'agent',maxWorkUJ:200000}],entry:'earth',nodes};
 const out=dynamic.execute(s,plan),r=out.receipt;
 assert.equal(r.stages.length,38);assert.equal(r.stages.filter(x=>x.receipt.kind==='advance').length,32);assert.ok(Math.abs(r.physicalDurationS-.128)<1e-12);
 assert.equal(r.stages.filter(x=>x.receipt.kind==='funded-bond').reduce((n,x)=>n+x.receipt.result.workUJ,0),12000);
 assert.ok(r.workUJ>139000);assert.equal(before.workRemainingUJ-v.audit(out.state).workRemainingUJ,r.workUJ);
 assert.ok(out.state.links.every(l=>!l.broken));assert.ok(out.state.mechanics.bodies.find(b=>b.id==='a').positionM[0]>s.mechanics.bodies.find(b=>b.id==='a').positionM[0]);
 assert.deepEqual(v.audit(out.state).constituentG,before.constituentG);assert.deepEqual(v.restore(v.checkpoint(out.state)),out.state);
 const adaptive=structuredClone(plan);adaptive.id='cmp-build-auto';
 for(const n of adaptive.nodes.filter(n=>n.id.startsWith('tick'))){const {kind,substeps,...args}=n.command;n.kind='primitive';delete n.command;n.primitive={kind:'stable-advance',...args,minSubsteps:16,maxSubsteps:128};}
 const auto=dynamic.execute(s,adaptive);
 assert.deepEqual(auto.state.mechanics.bodies,out.state.mechanics.bodies);assert.equal(auto.receipt.workUJ,r.workUJ);
 assert.ok(auto.receipt.stages.filter(x=>x.command.kind==='advance').every(x=>x.command.substeps>=16));
 const coarse=structuredClone(adaptive);coarse.nodes.find(n=>n.id==='tick0').primitive.minSubsteps=1;coarse.nodes.find(n=>n.id==='tick0').primitive.maxSubsteps=1;
 assert.throws(()=>dynamic.execute(s,coarse),/stable advance exceeds declared substeps/);
 const bad=structuredClone(plan);bad.nodes.find(n=>n.id==='stock2').condition.grams=1000;
 assert.throws(()=>dynamic.execute(s,bad),/finish condition unmet/);assert.equal(JSON.stringify(s),snap);
});

test('PRX-02/03/04/05/06/09: isolated common objective comparison, finite validity and revision-bound reuse',()=>{
 const fixture=(massG=2000)=>{const c=cfg(0);c.supports=[];c.matter.slots.find(x=>x.id==='a').positionM=[0,.1,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,0,0];c.matter.slots.find(x=>x.id==='b').grams[2][0]=massG;c.matter.actors[0].positionM=[0,.1,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];return cinematicaPhysicalWorldPort.create(c);};
 const s=fixture(),v=cinematicaPhysicalWorldPort,snap=JSON.stringify(s);
 const program=force=>({version:1,maxDurationS:.01,maxCommands:3,maxTransitions:4,budgets:[{actorId:'agent',maxWorkUJ:100000}],entry:'grip',nodes:[
 {id:'grip',kind:'primitive',primitive:{kind:'contact-grip',actor:'agent',manipulatorBody:'a',body:'b',group:'prx-hold',points:4,preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02},next:'move'},
 {id:'move',kind:'native',command:{kind:'advance',durationS:.01,substeps:4,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[0,force,0],torqueNm:z}]},witnesses:[{kind:'grip-active',group:'prx-hold'}],next:'release'},
 {id:'release',kind:'native',command:{kind:'release-constraint',actor:'agent',group:'prx-hold'},next:'done'},
 {id:'done',kind:'finish',conditions:[]}]});
 const campaign={version:1,id:'load',maxWorkUJ:100000,maxDurationS:.01,objectives:[{kind:'directional-progress',bodyId:'b',directionXYZ:[0,1,0],minM:1e-8},{kind:'grip-released',group:'prx-hold'}],candidates:[{id:'idle',program:program(0)},{id:'low',program:program(5)},{id:'high',program:program(10)}]};
 const otherCfg=structuredClone(s.genesis);otherCfg.matter.slots.find(x=>x.id==='b').positionM=[0,-.2,0];const separated=v.create(otherCfg);
 const report=praxis.compare([{id:'contact',world:s},{id:'separated',world:separated}],campaign);
 assert.equal(report.committed,false);assert.deepEqual(report.results.filter(r=>r.contextId==='contact').map(r=>r.status),['objective-unmet','effective','effective']);
 assert.ok(report.results.filter(r=>r.contextId==='separated').every(r=>r.status==='refused'&&r.workUJ===null));
 assert.deepEqual(report.pareto,[]);assert.deepEqual(report.candidates[1].qualifiedContextIds,['contact']);
 const single=praxis.compare([{id:'contact',world:s}],campaign);
 assert.deepEqual(single.pareto,['low']);assert.deepEqual(praxis.compare([{id:'contact',world:s}],campaign),single);
 const reuse=praxis.prepareReuse(s,campaign,'low');assert.equal(reuse.committed,false);assert.equal(reuse.expectedRevision,s.revision);
 const applied=dynamic.execute(s,reuse.program);assert.deepEqual(v.restore(reuse.prepared.checkpoint),applied.state);
 assert.throws(()=>praxis.prepareReuse(separated,campaign,'low'),/current context not qualified/);
 assert.equal(JSON.stringify(s),snap);assert.equal(v.audit(s).workRemainingUJ,1e10);
});

test('PRX-07/10: native material variation changes necessary substeps and qualifies reusable funded construction',()=>{
 const make=young=>{
  const c=cfg(0);c.supports=[];c.matter.registry.entries=c.matter.registry.entries.map(e=>e.id==='soil'?{...e,properties:{...e.properties,young:{value:young,lower:young,upper:young,status:'estimated',source:'synthetic'},ruptureStress:{value:1000,lower:1000,upper:1000,status:'estimated',source:'synthetic'}}}:e);
  c.matter.slots.find(x=>x.id==='a').positionM=[0,.05,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,.15-1e-10,0];c.matter.actors[0].positionM=[0,.05,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];
  return cinematicaPhysicalWorldPort.create(c);
 };
 const a=make(2000),b=make(8000),snap=JSON.stringify([a,b]);
 const program=adaptive=>({version:1,maxDurationS:.128,maxCommands:36,maxTransitions:37,budgets:[{actorId:'agent',maxWorkUJ:200000}],entry:'earth',nodes:[
 {id:'earth',kind:'native',command:{kind:'matter',operation:{kind:'excavate',actor:'agent',from:'soil',to:'mix',constituent:0,phase:'solid',grams:1000}},next:'water'},
 {id:'water',kind:'native',command:{kind:'matter',operation:{kind:'mix',actor:'agent',from:'water',to:'mix',constituent:1,phase:'liquid',grams:500}},next:'deposit'},
 {id:'deposit',kind:'native',command:{kind:'matter',operation:{kind:'transfer-mixture',actor:'agent',from:'mix',to:'joint',grams:600}},next:'bond'},
 {id:'bond',kind:'native',command:{kind:'funded-bond',actor:'agent',a:'a',b:'b',linkId:'prx-link',materialSlot:'joint',areaM2:.005,thicknessM:.001,law:{dryFactor:.1,peakFactor:.5,wetFactor:.2,peakSaturation:.5}},next:'tick0'},
 ...Array.from({length:32},(_,i)=>({id:'tick'+i,...(adaptive?{kind:'primitive',primitive:{kind:'stable-advance',durationS:.004,minSubsteps:1,maxSubsteps:128,iterations:32,skinM:.001,wrenches:[{actor:'agent',forceN:[.1,0,0],torqueNm:z}]}}:{kind:'native',command:{kind:'advance',durationS:.004,substeps:1,iterations:32,skinM:.001,wrenches:[{actor:'agent',forceN:[.1,0,0],torqueNm:z}]}}),witnesses:[{kind:'link-active',linkId:'prx-link'}],next:i===31?'done':'tick'+(i+1)})),
 {id:'done',kind:'finish',conditions:[]}]});
 const campaign={version:1,id:'material',maxWorkUJ:200000,maxDurationS:.128,objectives:[{kind:'material-bound-link',linkId:'prx-link',materialSlot:'joint',minG:600},{kind:'directional-progress',bodyId:'a',directionXYZ:[1,0,0],minM:1e-8}],candidates:[{id:'fixed-step',program:program(false)},{id:'adaptive',program:program(true)}]};
 const report=praxis.compare([{id:'soft',world:a},{id:'stiff',world:b}],campaign);
 const effective=report.results.filter(r=>r.candidateId==='adaptive');
 assert.ok(effective.every(r=>r.status==='effective'&&r.commands===36&&r.workUJ>=127000));
 assert.ok(report.results.filter(r=>r.candidateId==='fixed-step').every(r=>r.status==='refused'&&/aggregate link step guard/.test(r.reason)));
 const steps=r=>r.receipt.stages.find(s=>s.command.kind==='advance').command.substeps;
 assert.ok(steps(effective[1])>steps(effective[0]));assert.deepEqual(report.pareto,['adaptive']);
 assert.equal(JSON.stringify([a,b]),snap);
});
test('PRX-08: two independent actors jointly move one material load with separately reconciled native budgets',()=>{
 const c=cfg(0);c.supports=[];const a=c.matter.slots.find(x=>x.id==='a'),load=c.matter.slots.find(x=>x.id==='b');a.positionM=[0,.1,0];load.positionM=[0,0,0];
 c.matter.slots.push({...structuredClone(a),id:'c',positionM:[0,-.1,0]});c.bodies.push(b('c'));
 c.matter.actors[0].positionM=a.positionM;c.matter.actors.push({...structuredClone(c.matter.actors[0]),id:'partner',positionM:[0,-.1,0]});
 c.actorBindings=[{actorId:'agent',bodyId:'a'},{actorId:'partner',bodyId:'c'}];
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s);
 const grip=(id,actor,hand,next)=>({id,kind:'primitive',primitive:{kind:'contact-grip',actor,manipulatorBody:hand,body:'b',group:id,points:4,preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02},next});
 const program={version:1,maxDurationS:.005,maxCommands:3,maxTransitions:4,budgets:[{actorId:'agent',maxWorkUJ:100000},{actorId:'partner',maxWorkUJ:100000}],entry:'first',nodes:[
 grip('first','agent','a','second'),grip('second','partner','c','move'),
 {id:'move',kind:'native',command:{kind:'advance',durationS:.005,substeps:4,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[10,0,0],torqueNm:z},{actor:'partner',forceN:[10,0,0],torqueNm:z}]},witnesses:[{kind:'grip-active',group:'first'},{kind:'grip-active',group:'second'}],next:'done'},
 {id:'done',kind:'finish',conditions:[]}]};
 const campaign={version:1,id:'cooperative',maxWorkUJ:200000,maxDurationS:.005,objectives:[{kind:'directional-progress',bodyId:'b',directionXYZ:[1,0,0],minM:1e-8},{kind:'grip-active',group:'first'},{kind:'grip-active',group:'second'}],candidates:[{id:'together',program}]};
 const r=praxis.compare([{id:'native',world:s}],campaign).results[0];
 assert.equal(r.status,'effective');assert.ok(r.receipt.debits.every(d=>d.spentUJ>0));
 assert.equal(r.workUJ,r.receipt.debits.reduce((n,d)=>n+d.spentUJ,0));
 const poor=structuredClone(campaign);poor.candidates[0].program.budgets[1].maxWorkUJ=0;
 assert.equal(praxis.compare([{id:'native',world:s}],poor).results[0].status,'refused');
 assert.equal(JSON.stringify(s),snap);
});

test('FAB-01/02/03: materialize existing stock and recursively cut with a held physical tool and exact native debit',()=>{
 const c=cfg(0);c.supports=[];c.matter.slots.find(x=>x.id==='a').positionM=[0,.2,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,.1,0];c.matter.actors[0].positionM=[0,.2,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];
 c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='b')),id:'blank',positionM:[0,0,0]});
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s),base=v.audit(s);
 const step=(s,id,kind,args)=>v.step(s,{id,kind,expectedRevision:s.revision,...args});
 const m=step(s,'fab-stock','materialize-solid-stock',{actor:'agent',slotId:'blank',shape:{kind:'box',halfM:[.05,.05,.05]}});
 assert.equal(m.receipt.result.workUJ,20000);
 const g=step(m.state,'fab-grip','constrain',{actor:'agent',body:'b',group:'fab-tool',constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02});
 const cut=(s,id,bodyId,newBodyId,axis,ratio)=>step(s,id,'cut-solid-body',{actor:'agent',bodyId,newBodyId,axis,partitionRatio:ratio,toolBodyId:'b',gripGroup:'fab-tool'});
 const first=cut(g.state,'fab-cut','blank','piece',0,{numerator:1,denominator:2});
 const second=cut(first.state,'fab-cut-again','piece','tip',2,{numerator:1,denominator:2});
 const out=second.state;
 assert.deepEqual(['blank','piece','tip'].map(id=>out.matter.slots.find(x=>x.id===id).grams[2][0]),[1000,500,500]);
 assert.deepEqual(['blank','piece','tip'].map(id=>out.mechanics.bodies.find(x=>x.id===id).massKg),[1,.5,.5]);
 assert.equal(first.receipt.result.workUJ,20000);assert.equal(second.receipt.result.workUJ,10000);
 assert.deepEqual(v.audit(out).constituentG,base.constituentG);assert.equal(base.workRemainingUJ-v.audit(out).workRemainingUJ,50000);
 assert.equal(JSON.stringify(s),snap);assert.deepEqual(v.restore(v.checkpoint(out)),out);
 assert.throws(()=>cut(m.state,'no-grip','blank','refused',0,{numerator:1,denominator:2}),/active owned tool grip/);
 assert.throws(()=>cut(g.state,'fraction','blank','refused',0,{numerator:1,denominator:3}),/nonintegral homogeneous partition/);
 const retry=v.step(out,JSON.parse(out.journal.at(-1).command));assert.ok(retry.retry);assert.deepEqual(retry.state,out);
});

test('FAB-04/05: funded grasp and two passive joints assemble an existing material connector and move the connected pieces',()=>{
 const c=cfg(0);c.supports=[];const a=c.matter.slots.find(x=>x.id==='a'),b0=c.matter.slots.find(x=>x.id==='b');a.positionM=[0,.1,0];b0.positionM=[0,0,0];
 for(const [id,pos] of [['c',[.1,0,0]],['d',[-.1,0,0]]]){c.matter.slots.push({...structuredClone(b0),id,positionM:pos});c.bodies.push(b(id));}
 c.matter.actors[0].positionM=a.positionM;c.actorBindings=[{actorId:'agent',bodyId:'a'}];
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s);
 const joint=(id,target)=>({command:{id,kind:'funded-attach-joint',actor:'agent',connectorBodyId:'b',gripGroup:'connector-grip',a:'b',b:target,jointId:id,jointKind:'ball',contactIndex:'centroid',maxGapM:.01,maxForceN:100,maxTorqueNm:10,maxMotorEffort:0},witnesses:[{kind:'joint-present',jointId:id}]});
 const plan={version:1,id:'fab-joints',expectedRevision:0,maxDurationS:.005,budgets:[{actorId:'agent',maxWorkUJ:200000}],stages:[
 {command:{id:'fab-hold-connector',kind:'funded-constrain',actor:'agent',body:'b',group:'connector-grip',constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02},witnesses:[{kind:'grip-active',group:'connector-grip'}]},
 joint('fab-bc','c'),joint('fab-bd','d'),
 {command:{id:'fab-move-connector',kind:'advance',durationS:.005,substeps:4,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[0,10,0],torqueNm:z}]},witnesses:[{kind:'grip-active',group:'connector-grip'},{kind:'joint-present',jointId:'fab-bc'},{kind:'joint-present',jointId:'fab-bd'}]},
 {command:{id:'fab-release-connector',kind:'release-constraint',actor:'agent',group:'connector-grip'},witnesses:[{kind:'grip-released',group:'connector-grip'}]}]};
 const out=composition.execute(s,plan),r=out.receipt;
 assert.deepEqual(r.stages.slice(0,3).map(x=>x.receipt.result.workUJ),[20000,20000,20000]);
 assert.ok(r.workUJ>60000);assert.equal(v.audit(s).workRemainingUJ-v.audit(out.state).workRemainingUJ,r.workUJ);
 assert.ok(out.state.mechanics.bodies.find(x=>x.id==='c').velocityMps[1]>0);assert.ok(out.state.mechanics.bodies.find(x=>x.id==='d').velocityMps[1]>0);
 const view=fabrica.observe(out.state),assembled=view.assemblies.find(x=>x.bodyIds.includes('b'));
 assert.deepEqual(assembled.bodyIds,['b','c','d']);assert.equal(assembled.nativeStockMassG,6000);
 assert.equal(view.slots.find(x=>x.slotId==='b').heldBy.length,0);
 assert.equal(view.balances.totalG,28000);
 assert.deepEqual(v.audit(out.state).constituentG,[10000,10000,8000]);assert.deepEqual(v.restore(v.checkpoint(out.state)),out.state);
 const bad=structuredClone(plan);bad.stages[1].command.gripGroup='absent';assert.throws(()=>composition.execute(s,bad),/held connector required/);
 assert.throws(()=>composition.execute(s,{...plan,budgets:[{actorId:'agent',maxWorkUJ:59999}]}),/actor work budget exceeded/);
 assert.equal(JSON.stringify(s),snap);
});

test('FAB-06: diagonal box cutting yields native triangular prisms with exact material binding',()=>{
 for(const [axes,sign] of [[[0,1],1],[[0,2],-1],[[1,0],-1],[[1,2],1],[[2,0],1],[[2,1],-1]]){
  const half=[.04,.05,.06],p=[.2,.3,.4],d=diagonalPrismPartition(p,half,axes,sign);
  const props=d.fragments.map(f=>convexMassProperties(f.shape.vertices,f.shape.triangles));
  assert.ok(props.every(m=>Math.abs(m.volumeM3-.00048)<1e-14));
  assert.ok(d.fragments[0].positionM.every((x,i)=>Math.abs((x+d.fragments[1].positionM[i])/2-p[i])<1e-14));
 }
 const c=cfg(0);c.supports=[];c.matter.slots.find(x=>x.id==='a').positionM=[0,.2,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,.1,0];c.matter.actors[0].positionM=[0,.2,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];
 c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='b')),id:'blank',positionM:[0,0,0]});
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s);
 const plan={version:1,id:'fab-diagonal',expectedRevision:0,maxDurationS:0,budgets:[{actorId:'agent',maxWorkUJ:60000}],stages:[
 {command:{id:'fab-diagonal-stock',kind:'materialize-solid-stock',actor:'agent',slotId:'blank',shape:{kind:'box',halfM:[.05,.05,.05]}}},
 {command:{id:'fab-diagonal-hold',kind:'funded-constrain',actor:'agent',body:'b',group:'fab-diagonal-tool',constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02}},
 {command:{id:'fab-diagonal-cut',kind:'cut-solid-body',actor:'agent',bodyId:'blank',newBodyId:'wedge',cutMode:'diagonal-prism-v1',diagonalAxes:[0,2],diagonalSign:1,partitionRatio:{numerator:1,denominator:2},toolBodyId:'b',gripGroup:'fab-diagonal-tool'},witnesses:[{kind:'body-present',bodyId:'wedge'}]}]};
 const out=composition.execute(s,plan),r=out.receipt.stages[2].receipt.result;
 assert.equal(r.fragments.length,2);assert.ok(r.fragments.every(f=>f.shape.kind==='convex'&&f.massKg===1));
 assert.equal(out.receipt.workUJ,60000);
 const prepared=fabrica.prepare(s,plan),view=prepared.observation,initial=fabrica.observe(s);
 assert.equal(prepared.committed,false);assert.equal(prepared.expectedRevision,0);
 assert.deepEqual(v.restore(prepared.checkpoint),out.state);
 assert.equal(view.balances.totalG,initial.balances.totalG);assert.equal(view.balances.mappedG-initial.balances.mappedG,2000);
 assert.equal(initial.balances.unmappedG-view.balances.unmappedG,2000);
 assert.equal(view.slots.find(x=>x.slotId==='wedge').massG,1000);assert.equal(view.slots.find(x=>x.slotId==='blank').body.id,'blank');
 assert.equal(view.slots.find(x=>x.slotId==='b').heldBy.length,4);assert.equal(view.slots.find(x=>x.slotId==='b').anatomicalOwnerActorId,null);
 assert.equal(view.cuts.length,1);assert.equal(view.cuts[0].newBodyId,'wedge');
 assert.ok(prepared.delta.some(x=>x.slotId==='wedge'&&x.before===null));
 assert.deepEqual(v.audit(out.state).constituentG,v.audit(s).constituentG);assert.deepEqual(v.restore(v.checkpoint(out.state)),out.state);
 const bad=structuredClone(plan);bad.stages[2].command.partitionRatio={numerator:1,denominator:3};
 assert.throws(()=>composition.execute(s,bad),/cut geometry mode/);assert.equal(JSON.stringify(s),snap);
});

test('ART-02/03: general plane clipping preserves volume and parallel-axis inertia, including recursive convex cuts',()=>{
 const box={kind:'box',halfM:[.05,.05,.05]},r={numerator:3,denominator:5};
 const d=planarConvexPartition([0,0,0],box,[1,0,0],.01,r);
 assert.ok(Math.abs(d.cutAreaM2-.01)<1e-12);assert.ok(d.inertiaResidualPerKgM2<1e-12);
 const e=planarConvexPartition(d.fragments[0].positionM,d.fragments[0].shape,[0,0,1],0,{numerator:1,denominator:2});
 assert.ok(e.fragments.every(f=>Math.abs(f.volumeM3-.0003)<1e-12));
 const oblique=planarConvexPartition([0,0,0],box,[1,2,3],0,{numerator:1,denominator:2});
 assert.ok(oblique.inertiaResidualPerKgM2<1e-12);
 assert.throws(()=>planarConvexPartition([0,0,0],box,[1,0,0],.01,{numerator:1,denominator:2}),/volume does not match/);
 const c=cfg(0);c.supports=[];c.matter.slots.find(x=>x.id==='a').positionM=[0,.2,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,.1,0];c.matter.actors[0].positionM=[0,.2,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];
 c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='b')),id:'blank',positionM:[0,0,0]});
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s);
 const plan={version:1,id:'art-plane',expectedRevision:0,maxDurationS:0,budgets:[{actorId:'agent',maxWorkUJ:60000}],stages:[
 {command:{id:'art-stock',kind:'materialize-solid-stock',actor:'agent',slotId:'blank',shape:box}},
 {command:{id:'art-hold',kind:'funded-constrain',actor:'agent',body:'b',group:'art-tool',constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02}},
 {command:{id:'art-cut',kind:'cut-solid-body',actor:'agent',bodyId:'blank',newBodyId:'piece',cutMode:'convex-plane-v1',normalXYZ:[1,0,0],offsetM:.01,partitionRatio:r,toolBodyId:'b',gripGroup:'art-tool'}}]};
 const out=composition.execute(s,plan),q=out.receipt.stages[2].receipt.result;
 assert.deepEqual(q.fragments.map(x=>x.massKg),[1.2,.8]);assert.ok(q.inertiaResidualKgM2<1e-12);assert.equal(out.receipt.workUJ,60000);
 assert.deepEqual(v.audit(out.state).constituentG,v.audit(s).constituentG);assert.deepEqual(v.restore(v.checkpoint(out.state)),out.state);assert.equal(JSON.stringify(s),snap);
});

test('ART-04/05/06: native contact and material envelope controls an explicitly funded reduced cut',()=>{
 const make=(toolStrength=2000,properties=true)=>{
  const c=cfg(0);c.supports=[];
  if(properties)c.matter.registry.entries=c.matter.registry.entries.map(e=>['soil','rock'].includes(e.id)?{...e,properties:{...e.properties,young:{value:100000,lower:100000,upper:100000,status:'estimated',source:'synthetic'},ruptureStress:{value:e.id==='soil'?1000:toolStrength,lower:e.id==='soil'?1000:toolStrength,upper:e.id==='soil'?1000:toolStrength,status:'estimated',source:'synthetic'}}}:e);
  c.matter.slots.find(x=>x.id==='a').positionM=[0,.2,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,.1,0];c.matter.actors[0].positionM=[0,.2,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];
  c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='b')),id:'blank',positionM:[0,0,0],grams:[[2000,0,0],z,z]});
  const v=cinematicaPhysicalWorldPort;let s=v.create(c);
  s=v.step(s,{id:'art-env-stock',kind:'materialize-solid-stock',expectedRevision:0,actor:'agent',slotId:'blank',shape:{kind:'box',halfM:[.05,.05,.05]}}).state;
  s=v.step(s,{id:'art-env-hold',kind:'funded-constrain',expectedRevision:1,actor:'agent',body:'b',group:'art-env-tool',constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02}).state;
  return s;
 };
 const s=make(),v=cinematicaPhysicalWorldPort,snap=JSON.stringify(s);
 const q={actorId:'agent',toolBodyId:'b',bodyId:'blank',gripGroup:'art-env-tool',cutAreaM2:.01,processZoneM:.001};
 const envelope=fabrica.observeTool(s,q);assert.ok(envelope.admissible);assert.ok(Math.abs(envelope.tractionForceN-10)<1e-10);assert.ok(Math.abs(envelope.toolForceLimitN-20)<1e-10);
 const cmd={id:'art-env-cut',kind:'cut-solid-body',expectedRevision:s.revision,actor:'agent',bodyId:'blank',newBodyId:'piece',cutMode:'convex-plane-v1',normalXYZ:[1,0,0],offsetM:0,partitionRatio:{numerator:1,denominator:2},toolBodyId:'b',gripGroup:'art-env-tool',constitutiveMode:'uniaxial-elastic-envelope-v1',processZoneM:.001};
 const out=v.step(s,cmd),r=out.receipt.result;
 assert.ok(r.constitutive.admissible&&r.constitutive.workUJ>=50&&r.constitutive.workUJ<=51);
 assert.equal(r.workUJ,20000+r.constitutive.workUJ);assert.equal(v.audit(s).workRemainingUJ-v.audit(out.state).workRemainingUJ,r.workUJ);
 assert.deepEqual(v.audit(out.state).constituentG,v.audit(s).constituentG);assert.deepEqual(v.restore(v.checkpoint(out.state)),out.state);
 const weak=make(500),ws=JSON.stringify(weak);assert.equal(fabrica.observeTool(weak,q).admissible,false);
 assert.throws(()=>v.step(weak,cmd),/constitutive tool or actuator envelope exceeded/);assert.equal(JSON.stringify(weak),ws);
 assert.throws(()=>v.step(make(2000,false),cmd),/missing or unsupported uniaxial constitutive data/);
 assert.equal(JSON.stringify(s),snap);
});

test('ART-08/09/10: material-capped passive articulated composite tool and revision-bound dynamic preparation',()=>{
 const c=cfg(0);c.supports=[];
 c.matter.registry.entries=c.matter.registry.entries.map(e=>e.id==='rock'?{...e,properties:{...e.properties,young:{value:100000,lower:100000,upper:100000,status:'estimated',source:'synthetic'},ruptureStress:{value:10000,lower:10000,upper:10000,status:'estimated',source:'synthetic'}}}:e);
 const a=c.matter.slots.find(x=>x.id==='a'),b0=c.matter.slots.find(x=>x.id==='b');a.positionM=[0,.1,0];b0.positionM=[0,0,0];
 for(const [id,pos] of [['c',[.1,0,0]],['d',[-.1,0,0]]]){c.matter.slots.push({...structuredClone(b0),id,positionM:pos});c.bodies.push(b(id));}
 c.matter.actors[0].positionM=a.positionM;c.actorBindings=[{actorId:'agent',bodyId:'a'}];
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s);
 const cap=fabrica.observeConnector(s,'b','c');assert.ok(Math.abs(cap.forceCeilingN-100)<1e-9);assert.ok(cap.torqueCeilingNm>7);
 const joint=(id,target,next)=>({id,kind:'native',command:{kind:'funded-attach-joint',actor:'agent',connectorBodyId:'b',gripGroup:'art-composite',a:'b',b:target,jointId:id,jointKind:'ball',contactIndex:'centroid',maxGapM:.01,maxForceN:90,maxTorqueNm:5,maxMotorEffort:0,constitutiveMode:'uniform-traction-ceiling-v1'},witnesses:[{kind:'joint-present',jointId:id}],next});
 const program={version:1,id:'art-composite-program',expectedRevision:0,maxDurationS:.08,maxCommands:20,maxTransitions:24,budgets:[{actorId:'agent',maxWorkUJ:200000}],entry:'hold',nodes:[
 {id:'hold',kind:'native',command:{kind:'funded-constrain',actor:'agent',body:'b',group:'art-composite',constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02},next:'bc'},
 joint('bc','c','bd'),joint('bd','d','tick0'),
 ...Array.from({length:16},(_,i)=>({id:'tick'+i,kind:'native',command:{kind:'advance',durationS:.005,substeps:4,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[0,1,0],torqueNm:z}]},witnesses:[{kind:'grip-active',group:'art-composite'},{kind:'joint-present',jointId:'bc'},{kind:'joint-present',jointId:'bd'}],next:i===15?'release':'tick'+(i+1)})),
 {id:'release',kind:'native',command:{kind:'release-constraint',actor:'agent',group:'art-composite'},next:'done'},
 {id:'done',kind:'finish',conditions:[{kind:'joint-present',jointId:'bc'},{kind:'joint-present',jointId:'bd'},{kind:'grip-released',group:'art-composite'}]}]};
 const prepared=fabrica.prepareDynamic(s,program),out=v.restore(prepared.checkpoint);
 assert.equal(prepared.committed,false);assert.equal(prepared.frames.length,20);
 assert.equal(prepared.receipt.stages.filter(x=>x.command.kind==='advance').length,16);
 assert.ok(prepared.receipt.workUJ>60000);assert.equal(v.audit(s).workRemainingUJ-v.audit(out).workRemainingUJ,prepared.receipt.workUJ);
 assert.ok(out.mechanics.bodies.find(b=>b.id==='c').positionM[1]>0&&out.mechanics.bodies.find(b=>b.id==='d').positionM[1]>0);
 assert.deepEqual(prepared.observation.assemblies.find(x=>x.bodyIds.includes('b')).bodyIds,['b','c','d']);
 assert.equal(prepared.observation.assemblies.find(x=>x.bodyIds.includes('b')).nativeStockMassG,6000);
 assert.ok(prepared.frames.every((f,i)=>f.previous.revision+1===f.observation.revision&&(!i||f.previous.revision===prepared.frames[i-1].observation.revision)));
 assert.deepEqual(v.audit(out).constituentG,v.audit(s).constituentG);assert.equal(JSON.stringify(s),snap);
 const bad=structuredClone(program);bad.nodes.find(n=>n.id==='bc').command.maxForceN=101;
 assert.throws(()=>fabrica.prepareDynamic(s,bad),/connector constitutive ceiling exceeded/);assert.equal(JSON.stringify(s),snap);
});

test('INS-02/03/04/05/06/08: actual joint loads accumulate reduced fatigue and release a passive connector without losing material',()=>{
 const make=life=>{
  const c=cfg(0);c.supports=[];c.matter.registry.entries=c.matter.registry.entries.map(e=>e.id==='rock'?{...e,properties:{...e.properties,young:{value:100000,lower:100000,upper:100000,status:'estimated',source:'synthetic'},ruptureStress:{value:10000,lower:10000,upper:10000,status:'estimated',source:'synthetic'}}}:e);
  const a=c.matter.slots.find(x=>x.id==='a'),b0=c.matter.slots.find(x=>x.id==='b');a.positionM=[0,.1,0];b0.positionM=[0,0,0];c.matter.slots.push({...structuredClone(b0),id:'c',positionM:[.1,0,0]});c.bodies.push(b('c'));c.matter.actors[0].positionM=a.positionM;c.actorBindings=[{actorId:'agent',bodyId:'a'}];
  const v=cinematicaPhysicalWorldPort;let s=v.create(c);
  s=v.step(s,{id:'ins-hold',kind:'funded-constrain',expectedRevision:0,actor:'agent',body:'b',group:'ins-grip',constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02}).state;
  s=v.step(s,{id:'ins-join',kind:'funded-attach-joint',expectedRevision:1,actor:'agent',connectorBodyId:'b',gripGroup:'ins-grip',a:'b',b:'c',jointId:'ins-joint',jointKind:'ball',contactIndex:'centroid',maxGapM:.01,maxForceN:90,maxTorqueNm:5,maxMotorEffort:0,constitutiveMode:'uniform-traction-ceiling-v1',fatigue:{referenceLifeS:life,exponent:1}}).state;
  return s;
 };
 const v=cinematicaPhysicalWorldPort,s=make(1),snap=JSON.stringify(s),base=v.audit(s);
 const tick=(s,i,force=10)=>v.step(s,{id:'ins-tick-'+i,kind:'advance',expectedRevision:s.revision,durationS:.005,substeps:4,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[0,force,0],torqueNm:z}]});
 let world=s,previous=0;
 for(let i=0;i<16;i++){
  const out=tick(world,i),r=out.receipt.result.instrumentLoads[0];
  assert.equal(r.damageBefore,previous);assert.equal(r.samples,4);
  assert.ok(r.damageAfter>=previous&&r.damageAfter<1);
  const native=out.receipt.result.gripReports.flatMap(x=>x.constraints.flatMap(c=>c.joints)).filter(x=>x.id==='ins-joint');
  assert.deepEqual(r.stresses.map(x=>x.peakForceN),native.map(x=>x.peakForceN));
  assert.deepEqual(r.stresses.map(x=>x.impulseOnBNs),native.map(x=>x.impulseOnBNs));
  previous=r.damageAfter;world=out.state;
 }
 assert.ok(previous>0);const h=fabrica.observeInstruments(world)[0];assert.equal(h.samples,64);assert.equal(h.damage,previous);assert.equal(h.status,'active');
 assert.deepEqual(v.audit(world).constituentG,base.constituentG);assert.deepEqual(v.restore(v.checkpoint(world)),world);
 const saved=JSON.stringify(world),cmd={id:'ins-maintain',kind:'service-instrument-joint',expectedRevision:world.revision,actor:'agent',jointId:'ins-joint',gripGroup:'ins-grip',mode:'derate'};
 const derated=v.step(world,cmd),d=derated.receipt.result;
 assert.equal(d.damage,previous);assert.equal(d.after.maxForceN,90*(1-previous));assert.equal(d.after.maxTorqueNm,5*(1-previous));assert.equal(d.workUJ,20000);
 assert.deepEqual(derated.state.mechanics.bodies,world.mechanics.bodies);assert.equal(fabrica.observeInstruments(derated.state)[0].damage,previous);
 assert.throws(()=>v.step(derated.state,{...cmd,id:'ins-repeat-service',expectedRevision:derated.state.revision}),/no new maintenance derating/);
 const maintained=tick(derated.state,16).state;assert.ok(fabrica.observeInstruments(maintained)[0].damage>=previous);
 const plan={version:1,id:'ins-dismantle-plan',expectedRevision:maintained.revision,maxDurationS:0,budgets:[{actorId:'agent',maxWorkUJ:20000}],stages:[{command:{id:'ins-dismantle',kind:'service-instrument-joint',actor:'agent',jointId:'ins-joint',gripGroup:'ins-grip',mode:'dismantle'},witnesses:[{kind:'joint-absent',jointId:'ins-joint'},{kind:'grip-active',group:'ins-grip'}]}]};
 const removed=composition.execute(maintained,plan);assert.equal(removed.receipt.workUJ,20000);
 const end=fabrica.observeInstruments(removed.state)[0];assert.equal(end.status,'maintenance-dismantled');assert.equal(end.maintenance.length,2);assert.ok(end.damage>=previous);
 assert.deepEqual(removed.state.mechanics.bodies,maintained.mechanics.bodies);
 assert.deepEqual(v.audit(removed.state).constituentG,base.constituentG);assert.equal(v.audit(maintained).workRemainingUJ-v.audit(removed.state).workRemainingUJ,20000);
 assert.deepEqual(v.restore(v.checkpoint(removed.state)),removed.state);assert.equal(JSON.stringify(world),saved);
 for(const kind of ['attach-joint','funded-attach-joint']){
  const prior=JSON.parse(s.journal.find(j=>j.receipt.result.jointId==='ins-joint').command);
  const retry={...prior,id:'ins-fresh-id-'+kind,kind,jointId:'fresh-'+kind,a:prior.b,b:prior.a,expectedRevision:removed.state.revision};
  if(kind==='attach-joint'){delete retry.constitutiveMode;delete retry.fatigue;delete retry.connectorBodyId;delete retry.gripGroup;}
  assert.throws(()=>v.step(removed.state,retry),/damaged material connection requires genuine replacement/);
 }
 assert.throws(()=>v.step(world,{...cmd,gripGroup:'missing'}),/held connector required/);assert.equal(JSON.stringify(world),saved);
 const fragile=make(1e-6),failed=tick(fragile,0);
 assert.equal(failed.receipt.result.instrumentLoads[0].failed,true);assert.ok(!failed.state.mechanics.joints.some(j=>j.id==='ins-joint'));
 assert.equal(fabrica.observeInstruments(failed.state)[0].status,'fatigue-released');
 assert.deepEqual(v.audit(failed.state).constituentG,v.audit(fragile).constituentG);
 assert.deepEqual(v.restore(v.checkpoint(failed.state)),failed.state);
 const program={version:1,maxDurationS:.08,maxCommands:16,maxTransitions:17,budgets:[{actorId:'agent',maxWorkUJ:200000}],entry:'tick0',nodes:[
 ...Array.from({length:16},(_,i)=>({id:'tick'+i,kind:'native',command:{kind:'advance',durationS:.005,substeps:4,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[0,10,0],torqueNm:z}]},next:i===15?'done':'tick'+(i+1)})),
 {id:'done',kind:'finish',conditions:[]}]};
 const campaign={version:1,id:'instrument-fatigue',maxWorkUJ:200000,maxDurationS:.08,objectives:[{kind:'instrument-damage-at-most',jointId:'ins-joint',maxDamage:.1}],candidates:[{id:'motion',program}]};
 const experiment=praxis.compare([{id:'durable',world:s},{id:'fragile',world:fragile}],campaign);
 assert.equal(experiment.results[0].status,'effective');assert.equal(experiment.results[1].status,'objective-unmet');
 assert.equal(experiment.results[1].objectives[0].measured.status,'fatigue-released');
 assert.deepEqual(experiment.candidates[0].qualifiedContextIds,['durable']);assert.deepEqual(experiment.pareto,[]);
 assert.equal(experiment.committed,false);assert.equal(JSON.stringify(s),snap);
 assert.equal(fabrica.observeInstruments(fragile)[0].damage,0);

});

test('INS-02/04: native tool-to-workpiece impulses and geometric patch observations without inferred peak pressure',()=>{
 const c=cfg(0);c.supports=[];c.matter.slots.find(x=>x.id==='a').positionM=[0,.2,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,.1,0];c.matter.actors[0].positionM=[0,.2,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='b')),id:'blank',positionM:[0,0,0]});c.bodies.push(b('blank'));
 const v=cinematicaPhysicalWorldPort,s=v.create(c);
 const hold=v.step(s,{id:'ins-contact-hold',kind:'funded-constrain',expectedRevision:0,actor:'agent',body:'b',group:'ins-contact',constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02}).state;
 const command={id:'ins-contact-tick',kind:'advance',expectedRevision:hold.revision,durationS:.005,substeps:4,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[0,-10,0],torqueNm:z}],toolLoadPairs:[{toolBodyId:'b',workpieceBodyId:'blank'}]};
 const out=v.step(hold,command),loads=out.receipt.result.toolContactLoads;
 assert.equal(loads.length,4);assert.ok(loads.some(x=>x.impulseMagnitudeSumNs>0));
 assert.ok(Math.abs(loads[0].geometryBefore.faceAreaM2-.01)<1e-10);
 for(const x of loads){
  assert.ok(x.impulseOnToolNs.every((n,i)=>n===-x.impulseOnWorkpieceNs[i]));
  assert.equal(x.averageMagnitudeForceN,x.impulseMagnitudeSumNs/x.durationS);
  if(x.geometryBefore.faceAreaM2!==null)assert.equal(x.initialPatchTractionProxyPa,x.averageMagnitudeForceN/x.geometryBefore.faceAreaM2);
 }
 const plain={...command};delete plain.toolLoadPairs;assert.deepEqual(v.step(hold,plain).state.mechanics,out.state.mechanics);
 assert.deepEqual(v.audit(out.state).constituentG,v.audit(hold).constituentG);assert.deepEqual(v.restore(v.checkpoint(out.state)),out.state);
});

test('ATT-02/03/04: native friction impulse and local surface bins are observational and replayable',()=>{
 const c=cfg(0);c.supports=[];c.matter.slots.find(x=>x.id==='a').positionM=[0,.2,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,.1,0];c.matter.actors[0].positionM=[0,.2,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='b')),id:'blank',positionM:[0,0,0]});c.bodies.push(b('blank'));
 const v=cinematicaPhysicalWorldPort,s=v.create(c);
 const hold=v.step(s,{id:'att-hold',kind:'funded-constrain',expectedRevision:0,actor:'agent',body:'b',group:'att-tool',constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02}).state;
 const command={id:'att-friction',kind:'advance',expectedRevision:hold.revision,durationS:.01,substeps:4,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[20,-10,0],torqueNm:z}],toolLoadPairs:[{toolBodyId:'b',workpieceBodyId:'blank'}],observeToolFriction:true};
 const out=v.step(hold,command),rows=out.receipt.result.toolFriction;
 assert.ok(rows.length>0&&rows.some(x=>x.tangentialImpulseMagnitudeNs>0&&x.slipRowSumM>0));
 assert.ok(rows.some(x=>x.positiveWorkProxyJ>0));
 assert.ok(rows.every(x=>x.axis===1&&x.sign===-1&&x.loadedRows>0&&x.normalImpulseNs>0&&x.positiveWorkProxyJ>=0&&x.negativeWorkProxyJ>=0));
 assert.ok(rows.every(x=>x.anchorMinM.every((v,i)=>v<=x.anchorMaxM[i])));
 const plain={...command};delete plain.observeToolFriction;const control=v.step(hold,plain);
 assert.deepEqual(out.state.mechanics,control.state.mechanics);assert.deepEqual(v.audit(out.state),v.audit(control.state));
 assert.deepEqual(v.restore(v.checkpoint(out.state)),out.state);
});

test('ATT-05/07/08/09: measured face wear sheds a real solid fragment from a moving held tool, with no duplicated dose',()=>{
 const c=cfg(0);c.supports=[];c.matter.slots.find(x=>x.id==='a').positionM=[0,.2,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,.1,0];c.matter.actors[0].positionM=[0,.2,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='b')),id:'blank',positionM:[0,0,0]});c.bodies.push({...b('blank'),velocityMps:[.2,0,0]});
 const v=cinematicaPhysicalWorldPort,s=v.create(c);
 const hold=v.step(s,{id:'att-wear-hold',kind:'funded-constrain',expectedRevision:0,actor:'agent',body:'b',group:'att-wear-tool',constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02}).state;
 const registered=v.step(hold,{id:'att-wear-policy',kind:'register-tool-wear',expectedRevision:1,actor:'agent',bodyId:'b',axis:1,sign:-1,specificProxyUJPerG:1,damageDepthM:.001}).state;
 const wear={id:'att-wear-shed',kind:'abrade-solid-body',actor:'agent',bodyId:'b',newBodyId:'chip',maxGrams:50};
 assert.throws(()=>v.step(registered,{...wear,expectedRevision:registered.revision}),/unspent observed wear dose/);
 const sample=v.step(registered,{id:'att-wear-tick',kind:'advance',expectedRevision:registered.revision,durationS:.01,substeps:4,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[20,-10,0],torqueNm:z}],toolLoadPairs:[{toolBodyId:'b',workpieceBodyId:'blank'}],observeToolFriction:true}).state;
 const history=fabrica.observeWear(sample)[0],snap=JSON.stringify(sample);
 assert.ok(history.eligibleG>=50,JSON.stringify({history,friction:sample.journal.at(-1).receipt.result.toolFriction}));
 assert.ok(Math.hypot(...sample.mechanics.bodies.find(x=>x.id==='b').velocityMps)>0);
 assert.throws(()=>v.step(sample,{...wear,maxGrams:1,expectedRevision:sample.revision}),/fragment below native minimum half extent/);
 const out=v.step(sample,{...wear,expectedRevision:sample.revision}),r=out.receipt.result;
 assert.equal(r.removedG,50);assert.equal(r.workUJ,500);
 const priorRegions=fabrica.observeDamageRegions(sample).find(x=>x.bodyId==='b');assert.ok(priorRegions.localizedEnvelopeAvailable&&priorRegions.regionCount>0);
 const regions=fabrica.observeDamageRegions(out.state),retained=regions.find(x=>x.bodyId==='b'),chip=regions.find(x=>x.bodyId==='chip');assert.equal(retained.regionCount,0);assert.equal(chip.regionCount,priorRegions.regionCount);assert.ok(Math.abs(chip.regionVolumeSumM3-priorRegions.regionVolumeSumM3)<1e-12);assert.ok(retained.localizedEnvelopeAvailable&&chip.localizedEnvelopeAvailable);assert.ok(Math.hypot(...r.momentumDeltaKgMps)<1e-9&&Math.hypot(...r.angularMomentumDeltaKgM2ps)<1e-9);
 assert.ok(Math.abs(r.mechanicalEnergyChangeJ)<1e-8);
 assert.deepEqual(['b','chip'].map(id=>out.state.matter.slots.find(x=>x.id===id).grams[2][0]),[1950,50]);
 assert.ok(out.state.mechanics.grips.filter(g=>g.group==='att-wear-tool').every(g=>g.status==='active'));
 const h=fabrica.observeWear(out.state)[0];assert.equal(h.epoch,1);assert.equal(h.availableProxyUJ,0); const provenance=fabrica.observeLineage(out.state);for(const id of ['b','chip']){const p=provenance.live.find(x=>x.bodyId===id);assert.ok(p.complete&&!p.admissibleSpare&&p.damageSources.some(x=>x.startsWith('wear:')));}assert.deepEqual(provenance.live.find(x=>x.bodyId==='chip').rootGrams,{b:50});assert.equal(h.creditedProxyUJ,h.consumedProxyUJ+h.archivedProxyUJ);
 assert.throws(()=>v.step(out.state,{...wear,id:'att-wear-repeat',newBodyId:'chip2',expectedRevision:out.state.revision}),/unspent observed wear dose/);
 assert.deepEqual(v.audit(out.state).constituentG,v.audit(sample).constituentG);assert.equal(v.audit(sample).workRemainingUJ-v.audit(out.state).workRemainingUJ,500);
 assert.deepEqual(v.restore(v.checkpoint(out.state)),out.state);assert.equal(JSON.stringify(sample),snap);
 const harder=v.step(hold,{id:'att-wear-resistant-policy',kind:'register-tool-wear',expectedRevision:1,actor:'agent',bodyId:'b',axis:1,sign:-1,specificProxyUJPerG:1000000000}).state;
 const program={version:1,maxDurationS:.01,maxCommands:2,maxTransitions:4,budgets:[{actorId:'agent',maxWorkUJ:200000}],entry:'slide',nodes:[
 {id:'slide',kind:'native',command:{kind:'advance',durationS:.01,substeps:4,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[20,-10,0],torqueNm:z}],toolLoadPairs:[{toolBodyId:'b',workpieceBodyId:'blank'}],observeToolFriction:true},next:'eligible'},
 {id:'eligible',kind:'branch',condition:{kind:'surface-wear-eligible',bodyId:'b',minG:50},yes:'shed',no:'done'},
 {id:'shed',kind:'native',command:{kind:'abrade-solid-body',actor:'agent',bodyId:'b',newBodyId:'chip',maxGrams:50},next:'done'},
 {id:'done',kind:'finish',conditions:[]}]};
 const result=praxis.compare([{id:'wearable',world:registered},{id:'resistant',world:harder}],{version:1,id:'att-wear',maxWorkUJ:200000,maxDurationS:.01,objectives:[{kind:'surface-wear-removed-at-most',bodyId:'b',maxG:0}],candidates:[{id:'slide',program}]});
 assert.deepEqual(result.results.map(r=>r.status),['objective-unmet','effective']);assert.equal(result.committed,false);
 assert.equal(fabrica.observeWear(registered)[0].removedG,0);assert.equal(fabrica.observeWear(harder)[0].removedG,0);
});

test('ATT-10: composite instrument transmits measured loads through two passive joints to a workpiece under funded actuation',()=>{
 const c=cfg(0);c.supports=[];c.matter.registry.entries=c.matter.registry.entries.map(e=>e.id==='rock'?{...e,properties:{...e.properties,young:{value:100000,lower:100000,upper:100000,status:'estimated',source:'synthetic'},ruptureStress:{value:10000,lower:10000,upper:10000,status:'estimated',source:'synthetic'}}}:e);
 const a=c.matter.slots.find(x=>x.id==='a'),b0=c.matter.slots.find(x=>x.id==='b');a.positionM=[0,.3,0];b0.positionM=[0,.2,0];
 for(const [id,pos] of [['c',[0,.1,0]],['d',[.1,.2,0]],['blank',[0,0,0]]]){c.matter.slots.push({...structuredClone(b0),id,positionM:pos});c.bodies.push(b(id));}
 c.matter.actors[0].positionM=a.positionM;c.actorBindings=[{actorId:'agent',bodyId:'a'}];
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s);
 // Two joints share the held material connector. Both paths are measured;
 // the axial chain to the distal workpiece runs via bc.
 const joint=(id,target,next)=>({id,kind:'native',command:{kind:'funded-attach-joint',actor:'agent',connectorBodyId:'b',gripGroup:'att-composite',a:'b',b:target,jointId:id,jointKind:'ball',contactIndex:'centroid',maxGapM:.01,maxForceN:90,maxTorqueNm:5,maxMotorEffort:0,constitutiveMode:'uniform-traction-ceiling-v1',fatigue:{referenceLifeS:10,exponent:1}},next});
 const path={kind:'instrument-load-path',gripGroup:'att-composite',jointIds:['bc'],toolBodyId:'c',workpieceBodyId:'blank',minGripForceN:1e-8,minJointForceN:1e-8,minContactImpulseNs:1e-10};
 const program={version:1,id:'att-composite-program',expectedRevision:0,maxDurationS:.08,maxCommands:35,maxTransitions:36,budgets:[{actorId:'agent',maxWorkUJ:200000}],entry:'hold',nodes:[
 {id:'hold',kind:'native',command:{kind:'funded-constrain',actor:'agent',body:'b',group:'att-composite',constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02},next:'bc'},joint('bc','c','bd'),joint('bd','d','tick0'),
 ...Array.from({length:32},(_,i)=>({id:'tick'+i,kind:'native',command:{kind:'advance',durationS:.0025,substeps:2,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[.2,-2,0],torqueNm:z}],toolLoadPairs:[{toolBodyId:'c',workpieceBodyId:'blank'}],observeToolFriction:true},witnesses:[{kind:'grip-active',group:'att-composite'},{kind:'joint-present',jointId:'bc'},{kind:'joint-present',jointId:'bd'},...(i===0?[path]:[])],next:i===31?'done':'tick'+(i+1)})),
 {id:'done',kind:'finish',conditions:[{kind:'instrument-damage-at-most',jointId:'bc',maxDamage:.1},{kind:'instrument-damage-at-most',jointId:'bd',maxDamage:.1}]}]};
 const prepared=fabrica.prepareDynamic(s,program),out=v.restore(prepared.checkpoint),ticks=prepared.receipt.stages.filter(x=>x.command.kind==='advance');
 assert.equal(ticks.length,32);assert.equal(prepared.frames.length,35);assert.ok(ticks[0].witnesses.at(-1).passed);
 assert.ok(ticks.some(t=>t.receipt.result.instrumentLoads.find(r=>r.jointId==='bd').peakForceN>0));
 assert.ok(ticks.some(t=>t.receipt.result.toolContactLoads.some(r=>r.impulseMagnitudeSumNs>0)));
 assert.ok(fabrica.observeInstruments(out).every(r=>r.samples===64&&r.status==='active'&&r.damage>0));
 const selective=v.step(out,{id:'res-selective-dismantle',kind:'service-instrument-joint',expectedRevision:out.revision,actor:'agent',jointId:'bc',gripGroup:'att-composite',mode:'dismantle'});
 assert.equal(selective.receipt.result.workUJ,20000);assert.deepEqual(selective.state.mechanics.joints,out.mechanics.joints.filter(j=>j.id!=='bc'));assert.deepEqual(selective.state.mechanics.bodies,out.mechanics.bodies);
 assert.deepEqual(fabrica.observeInstruments(selective.state).find(j=>j.jointId==='bd'),fabrica.observeInstruments(out).find(j=>j.jointId==='bd'));
 assert.deepEqual(v.audit(selective.state).constituentG,v.audit(out).constituentG);assert.deepEqual(v.restore(v.checkpoint(selective.state)),selective.state);
 assert.deepEqual(v.audit(out).constituentG,v.audit(s).constituentG);assert.equal(v.audit(s).workRemainingUJ-v.audit(out).workRemainingUJ,prepared.receipt.workUJ);
 assert.equal(JSON.stringify(s),snap);assert.equal(prepared.committed,false);
 const bad=structuredClone(program);bad.nodes.find(n=>n.id==='tick0').witnesses.at(-1).jointIds=['bd'];
 assert.throws(()=>fabrica.prepareDynamic(s,bad),/unmet physical witness instrument-load-path/);assert.equal(JSON.stringify(s),snap);
});

test('ATT-07: abrasion eligibility respects native shape resolution and dose quantization',async()=>{const {wearFragmentBounds}=await import('../attritio.js');const r=wearFragmentBounds(2000,.05);assert.ok(r.minG>=40&&r.minG<=41);assert.equal(r.maxG,100);assert.ok(wearFragmentBounds(2000,.001).maxG<wearFragmentBounds(2000,.001).minG);});

test('ATTRITIO consolidation: recursive native convex cutting and subsequent instrumented dynamics retain every stock',()=>{
 const c=cfg(0);c.supports=[];c.matter.slots.find(x=>x.id==='a').positionM=[0,.2,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,.1,0];c.matter.actors[0].positionM=[0,.2,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];
 c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='b')),id:'blank',positionM:[0,0,0]});
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s);
 const cut=(id,newBodyId,normalXYZ,offsetM,partitionRatio)=>({command:{id,kind:'cut-solid-body',actor:'agent',bodyId:'blank',newBodyId,cutMode:'convex-plane-v1',normalXYZ,offsetM,partitionRatio,toolBodyId:'b',gripGroup:'att-recut-tool'},witnesses:[{kind:'body-present',bodyId:newBodyId}]});
 const plan={version:1,id:'att-recut',expectedRevision:0,maxDurationS:.002,budgets:[{actorId:'agent',maxWorkUJ:100000}],stages:[
 {command:{id:'att-recut-stock',kind:'materialize-solid-stock',actor:'agent',slotId:'blank',shape:{kind:'box',halfM:[.05,.05,.05]}}},
 {command:{id:'att-recut-hold',kind:'funded-constrain',actor:'agent',body:'b',group:'att-recut-tool',constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02}},
 cut('att-recut-first','piece',[1,0,0],.01,{numerator:3,denominator:5}),
 cut('att-recut-second','tip',[0,0,1],0,{numerator:1,denominator:2}),
 {command:{id:'att-recut-dynamics',kind:'advance',durationS:.002,substeps:2,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[0,-1,0],torqueNm:z}],toolLoadPairs:['blank','piece','tip'].map(workpieceBodyId=>({toolBodyId:'b',workpieceBodyId})),observeToolFriction:true},witnesses:[{kind:'grip-active',group:'att-recut-tool'}]}]};
 const prepared=fabrica.prepare(s,plan),out=v.restore(prepared.checkpoint),r=prepared.receipt;
 assert.deepEqual(['blank','piece','tip'].map(id=>out.matter.slots.find(x=>x.id===id).grams[2][0]),[600,800,600]);
 assert.deepEqual(['blank','piece','tip'].map(id=>out.mechanics.bodies.find(x=>x.id===id).massKg),[.6,.8,.6]);
 assert.ok(r.stages.slice(2,4).every(x=>x.receipt.result.inertiaResidualKgM2<1e-12));
 assert.ok(r.stages[4].receipt.result.toolContactLoads.some(x=>x.impulseMagnitudeSumNs>0));
 assert.ok(r.workUJ>=72000);assert.equal(v.audit(s).workRemainingUJ-v.audit(out).workRemainingUJ,r.workUJ);
 assert.deepEqual(v.audit(out).constituentG,v.audit(s).constituentG);assert.equal(prepared.observation.cuts.length,2);
 assert.equal(JSON.stringify(s),snap);assert.equal(prepared.committed,false);
});

test('RES-02/04/07: funded sibling recovery conserves stock and retires the absorbed fragment identity',()=>{
 const c=cfg(0);c.supports=[];c.matter.slots.find(x=>x.id==='a').positionM=[0,.2,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,.1,0];c.matter.actors[0].positionM=[0,.2,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='b')),id:'blank',positionM:[0,0,0]});
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s);
 const plan={version:1,id:'res-recover',expectedRevision:0,maxDurationS:0,budgets:[{actorId:'agent',maxWorkUJ:80000}],stages:[
 {command:{id:'res-stock',kind:'materialize-solid-stock',actor:'agent',slotId:'blank',shape:{kind:'box',halfM:[.05,.05,.05]}}},
 {command:{id:'res-hold',kind:'funded-constrain',actor:'agent',body:'b',group:'res-tool',constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02}},
 {command:{id:'res-cut',kind:'cut-solid-body',actor:'agent',bodyId:'blank',newBodyId:'piece',axis:0,partitionRatio:{numerator:1,denominator:2},toolBodyId:'b',gripGroup:'res-tool'}},
 {command:{id:'res-merge',kind:'recombine-solid-fragments',actor:'agent',bodyId:'blank',otherBodyId:'piece',axis:0},witnesses:[{kind:'body-absent',bodyId:'piece'}]}]};
 const out=composition.execute(s,plan),h=fabrica.observeMaintenance(out.state),r=out.receipt.stages[3].receipt.result;
 assert.equal(r.massG,2000);assert.equal(r.workUJ,20000);assert.equal(out.receipt.workUJ,80000);
 assert.deepEqual(out.state.mechanics.bodies.find(x=>x.id==='blank').shape,{kind:'box',halfM:[.05,.05,.05]});
 assert.ok(h.find(x=>x.bodyId==='piece').retired);assert.ok(!out.state.matter.slots.some(x=>x.id==='piece'));
 const lineage=fabrica.observeLineage(out.state),lot=lineage.live.find(x=>x.bodyId==='blank');assert.deepEqual(lot.rootGrams,{blank:2000});assert.ok(lot.admissibleSpare);assert.ok(lineage.edges.every(e=>Number(e.from.split('@').at(-1))<Number(e.to.split('@').at(-1))));
 assert.ok(lineage.nodes.some(n=>n.bodyId==='piece'&&n.kind==='retired'));
 const program={version:1,id:'ren-recover-dynamic',expectedRevision:0,maxDurationS:0,maxCommands:4,maxTransitions:5,budgets:plan.budgets,entry:'s0',nodes:[...plan.stages.map((stage,i)=>{const {id,...command}=stage.command;return {id:'s'+i,kind:'native',command,witnesses:stage.witnesses??[],next:i===3?'done':'s'+(i+1)};}),{id:'done',kind:'finish',conditions:[]}]};
 const prepared=fabrica.prepareMaintenance(s,program);assert.equal(prepared.committed,false);assert.equal(prepared.maintenance.baseRevision,0);assert.equal(prepared.maintenance.finalRevision,4);assert.deepEqual(prepared.maintenance.live.find(x=>x.bodyId==='blank').rootGrams,{blank:2000});assert.ok(prepared.maintenance.addedEdges.every(e=>prepared.maintenance.addedNodes.some(n=>n.id===e.to)));assert.deepEqual(v.restore(prepared.checkpoint).mechanics,out.state.mechanics);
 assert.deepEqual(v.audit(out.state).constituentG,v.audit(s).constituentG);assert.deepEqual(v.restore(v.checkpoint(out.state)),out.state);
 const cut={...plan.stages[2].command,id:'res-reuse-id',expectedRevision:out.state.revision};assert.throws(()=>v.step(out.state,cut),/fresh cut fragment identity/);
 const bad=structuredClone(plan);bad.stages[3].command.axis=2;assert.throws(()=>composition.execute(s,bad),/matching physical seam/);assert.equal(JSON.stringify(s),snap);
});
test('RES-06: paid separated reconditioning retains the material identity and exact volume',()=>{
 const c=cfg(0);c.supports=[];c.actorBindings=[{actorId:'agent',bodyId:'a'}];c.matter.actors[0].positionM=c.matter.slots.find(x=>x.id==='a').positionM;const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s);
 const cmd={id:'res-recondition',kind:'recondition-solid-body',expectedRevision:0,actor:'agent',body:'b',shape:{kind:'box',halfM:[.1,.025,.05]}};
 const out=v.step(s,cmd);assert.equal(out.receipt.result.workUJ,20000);assert.equal(out.receipt.result.bodyId,'b');
 assert.deepEqual(v.audit(out.state).constituentG,v.audit(s).constituentG);assert.equal(v.audit(s).workRemainingUJ-v.audit(out.state).workRemainingUJ,20000);
 assert.equal(fabrica.observeMaintenance(out.state).find(x=>x.bodyId==='b').events[0].kind,'recondition-solid-body');
 const registered=v.step(s,{id:'res-policy',kind:'register-tool-wear',expectedRevision:0,actor:'agent',bodyId:'b',axis:0,sign:1,specificProxyUJPerG:10}).state;
 const reshaped=v.step(registered,{...cmd,expectedRevision:1}).state;
 const restored=v.step(reshaped,{...cmd,id:'res-original-shape',expectedRevision:2,shape:{kind:'box',halfM:[.05,.05,.05]}}).state;
 const wear=fabrica.observeWear(restored)[0];assert.equal(wear.status,'geometry-changed');assert.equal(wear.eligibleG,0);assert.equal(wear.invalidatedRevision,2);
 assert.deepEqual(v.restore(v.checkpoint(restored)),restored);
 assert.deepEqual(v.restore(v.checkpoint(out.state)),out.state);assert.equal(JSON.stringify(s),snap);
});

test('RES-03/05/08/09/10: physically held spare replaces damaged retired connector in a native maintenance composition',()=>{
 const c=cfg(0);c.supports=[];c.matter.registry.entries=c.matter.registry.entries.map(e=>e.id==='rock'?{...e,properties:{...e.properties,young:{value:100000,lower:100000,upper:100000,status:'estimated',source:'synthetic'},ruptureStress:{value:10000,lower:10000,upper:10000,status:'estimated',source:'synthetic'}}}:e);
 const a=c.matter.slots.find(x=>x.id==='a'),b0=c.matter.slots.find(x=>x.id==='b');a.positionM=[0,.2,0];b0.positionM=[0,.1,0];
 for(const [id,pos] of [['c',[0,0,0]],['spare',[0,-.1,0]],['hand',[.1,-.1,0]]]){c.matter.slots.push({...structuredClone(b0),id,positionM:pos});c.bodies.push(b(id));}
 c.matter.actors[0].positionM=a.positionM;c.actorBindings=[{actorId:'agent',bodyId:'a'}];c.actorSegments=[{actorId:'agent',bodyId:'hand'}];
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s);
 const step=(s,command)=>v.step(s,{...command,expectedRevision:s.revision}).state;
 const grip=(id,manipulatorBody,body)=>({id,kind:'funded-constrain',actor:'agent',manipulatorBody,body,group:id,constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02});
 let world=step(s,grip('res-old-grip','a','b'));world=step(world,grip('res-spare-grip','hand','spare'));
 const joint={id:'res-old-install',kind:'funded-attach-joint',actor:'agent',connectorBodyId:'b',gripGroup:'res-old-grip',a:'b',b:'c',jointId:'res-old',jointKind:'ball',contactIndex:'centroid',maxGapM:.01,maxForceN:90,maxTorqueNm:5,maxMotorEffort:0,constitutiveMode:'uniform-traction-ceiling-v1',fatigue:{referenceLifeS:1,exponent:1}};
 world=step(world,joint);
 world=step(world,{id:'res-load',kind:'advance',durationS:.0025,substeps:2,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[0,-10,0],torqueNm:z}]});
 const old=fabrica.observeInstruments(world)[0];assert.ok(old.damage>0&&old.damage<1);
 const retire={kind:'service-instrument-joint',actor:'agent',jointId:'res-old',gripGroup:'res-old-grip',mode:'dismantle'};
 const {id,...rest}=joint,replace={...rest,a:'spare',b:'c',connectorBodyId:'spare',gripGroup:'res-spare-grip',jointId:'res-new',replacesJointId:'res-old'};
 const make=renew=>({version:1,maxDurationS:.0025,maxCommands:3,maxTransitions:4,budgets:[{actorId:'agent',maxWorkUJ:100000}],entry:'retire',nodes:[
 {id:'retire',kind:'native',command:retire,next:renew?'replace':'done'},
 {id:'replace',kind:'native',command:replace,next:'load'},
 {id:'load',kind:'native',command:{kind:'advance',durationS:.0025,substeps:2,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[0,-1,0],torqueNm:z}]},next:'done'},
 {id:'done',kind:'finish',conditions:[]}]});
 const saved=JSON.stringify(world),campaign={version:1,id:'res-maintenance',maxWorkUJ:100000,maxDurationS:.0025,objectives:[{kind:'joint-absent',jointId:'res-old'},{kind:'instrument-damage-at-most',jointId:'res-new',maxDamage:.1}],candidates:[{id:'dismantle',program:make(false)},{id:'replace',program:make(true)}]};
 // joint-absent is a state predicate but not a PRAXIS goal; use tracked active replacement alone.
 campaign.objectives.shift();
 const report=praxis.compare([{id:'native',world}],campaign);
 assert.deepEqual(report.results.map(x=>x.status),['objective-unmet','effective'],JSON.stringify(report.results.map(x=>({status:x.status,reason:x.reason}))));
 const result=praxis.prepareReuse(world,campaign,'replace'),out=v.restore(result.prepared.checkpoint),history=fabrica.observeInstruments(out);
 assert.equal(history[0].damage,old.damage);assert.equal(history[0].status,'maintenance-dismantled');assert.equal(history[1].replacement.oldDamage,old.damage);
 assert.ok(out.mechanics.joints.some(x=>x.id==='res-new')&&!out.mechanics.joints.some(x=>x.id==='res-old'));
 assert.ok(out.mechanics.bodies.some(x=>x.id==='b')&&out.mechanics.bodies.some(x=>x.id==='spare'));
 assert.equal(result.prepared.receipt.stages[1].receipt.result.workUJ,20000);
 assert.deepEqual(v.audit(out).constituentG,v.audit(world).constituentG);assert.equal(JSON.stringify(world),saved);assert.equal(JSON.stringify(s),snap);
 const provenance=fabrica.observeMaintenance(out);assert.ok(provenance.find(x=>x.bodyId==='b').damageSources.includes('joint:res-old'));
 assert.ok(provenance.find(x=>x.bodyId==='spare').events.some(x=>x.kind==='connector-replacement-installed'));
});

test('REN-06/07/08/09/10: native manufactured spare restores a connection without losing original stock lineage',()=>{
 const c=cfg(0);c.supports=[];c.matter.registry.entries=c.matter.registry.entries.map(e=>e.id==='rock'?{...e,properties:{...e.properties,young:{value:100000,lower:100000,upper:100000,status:'estimated',source:'synthetic'},ruptureStress:{value:10000,lower:10000,upper:10000,status:'estimated',source:'synthetic'}}}:e);
 const a=c.matter.slots.find(x=>x.id==='a'),b0=c.matter.slots.find(x=>x.id==='b');a.positionM=[0,.2,0];b0.positionM=[0,.1,0];
 for(const [id,pos] of [['c',[0,0,0]],['spare-blank',[0,-.1,-.05]],['hand',[.1,-.1,0]],['cutter',[0,-.2,-.05]],['lower-hand',[0,-.3,-.05]]]){const large=['spare-blank','cutter'].includes(id);c.matter.slots.push({...structuredClone(b0),id,positionM:pos,...(large?{grams:[z,z,[4000,0,0]]}:{})});c.bodies.push({...b(id),...(large?{shape:{kind:'box',halfM:[.05,.05,.1]}}:{})});}
 c.matter.actors[0].positionM=a.positionM;c.actorBindings=[{actorId:'agent',bodyId:'a'}];c.actorSegments=[{actorId:'agent',bodyId:'hand'},{actorId:'agent',bodyId:'lower-hand'}];
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s);
 const step=(s,command)=>v.step(s,{...command,expectedRevision:s.revision}).state;
 const grip=(id,manipulatorBody,body)=>({id,kind:'funded-constrain',actor:'agent',manipulatorBody,body,group:id,constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02});
 let world=step(s,grip('ren-cutter','lower-hand','cutter'));
 world=step(world,{id:'ren-cut-spare',kind:'cut-solid-body',actor:'agent',bodyId:'spare-blank',newBodyId:'spare',axis:2,partitionRatio:{numerator:1,denominator:2},toolBodyId:'cutter',gripGroup:'ren-cutter'});
 const lot=fabrica.observeLineage(world).live.find(x=>x.bodyId==='spare');assert.deepEqual(lot.rootGrams,{'spare-blank':2000});assert.ok(lot.admissibleSpare);
 world=step(world,{id:'ren-release-cutter',kind:'release-constraint',actor:'agent',group:'ren-cutter'});
 world=step(world,grip('res-old-grip','a','b'));world=step(world,grip('res-spare-grip','hand','spare'));
 const joint={id:'res-old-install',kind:'funded-attach-joint',actor:'agent',connectorBodyId:'b',gripGroup:'res-old-grip',a:'b',b:'c',jointId:'res-old',jointKind:'ball',contactIndex:'centroid',maxGapM:.01,maxForceN:90,maxTorqueNm:5,maxMotorEffort:0,constitutiveMode:'uniform-traction-ceiling-v1',fatigue:{referenceLifeS:1,exponent:1}};
 world=step(world,joint);
 world=step(world,{id:'res-load',kind:'advance',durationS:.0025,substeps:2,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[0,-10,0],torqueNm:z}]});
 const old=fabrica.observeInstruments(world)[0];assert.ok(old.damage>0&&old.damage<1);
 const retire={kind:'service-instrument-joint',actor:'agent',jointId:'res-old',gripGroup:'res-old-grip',mode:'dismantle'};
 const {id,...rest}=joint,replace={...rest,a:'spare',b:'c',connectorBodyId:'spare',gripGroup:'res-spare-grip',jointId:'res-new',replacesJointId:'res-old',replacementMode:'lineage-v1'};
 const make=renew=>({version:1,maxDurationS:.0025,maxCommands:3,maxTransitions:4,budgets:[{actorId:'agent',maxWorkUJ:100000}],entry:'retire',nodes:[
 {id:'retire',kind:'native',command:retire,next:renew?'replace':'done'},
 {id:'replace',kind:'native',command:replace,next:'load'},
 {id:'load',kind:'native',command:{kind:'advance',durationS:.0025,substeps:2,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[0,-1,0],torqueNm:z}]},next:'done'},
 {id:'done',kind:'finish',conditions:[]}]});
 const saved=JSON.stringify(world),campaign={version:1,id:'res-maintenance',maxWorkUJ:100000,maxDurationS:.0025,objectives:[{kind:'joint-absent',jointId:'res-old'},{kind:'instrument-damage-at-most',jointId:'res-new',maxDamage:.1}],candidates:[{id:'dismantle',program:make(false)},{id:'replace',program:make(true)}]};
 // joint-absent is a state predicate but not a PRAXIS goal; use tracked active replacement alone.
 campaign.objectives.shift();
 const report=praxis.compare([{id:'native',world}],campaign);
 assert.deepEqual(report.results.map(x=>x.status),['objective-unmet','effective'],JSON.stringify(report.results.map(x=>({status:x.status,reason:x.reason}))));
 const result=praxis.prepareReuse(world,campaign,'replace'),out=v.restore(result.prepared.checkpoint),history=fabrica.observeInstruments(out);
 assert.equal(history[0].damage,old.damage);assert.equal(history[0].status,'maintenance-dismantled');assert.equal(history[1].replacement.oldDamage,old.damage);assert.deepEqual(history[1].replacement.spareOriginGrams,{'spare-blank':2000});
 assert.ok(out.mechanics.joints.some(x=>x.id==='res-new')&&!out.mechanics.joints.some(x=>x.id==='res-old'));
 assert.ok(out.mechanics.bodies.some(x=>x.id==='b')&&out.mechanics.bodies.some(x=>x.id==='spare'));
 assert.equal(result.prepared.receipt.stages[1].receipt.result.workUJ,20000);
 assert.deepEqual(v.audit(out).constituentG,v.audit(world).constituentG);assert.equal(JSON.stringify(world),saved);assert.equal(JSON.stringify(s),snap);
 const line=fabrica.observeLineage(out);assert.deepEqual(line.live.find(x=>x.bodyId==='spare').rootGrams,{'spare-blank':2000});assert.ok(!line.live.find(x=>x.bodyId==='spare').admissibleSpare);assert.ok(line.live.find(x=>x.bodyId==='b').damageSources.includes('joint:res-old'));
 const legacy=structuredClone(campaign);delete legacy.candidates[1].program.nodes.find(n=>n.id==='replace').command.replacementMode;assert.equal(praxis.compare([{id:'native',world}],legacy).results[1].status,'refused');
 const provenance=fabrica.observeMaintenance(out);assert.ok(provenance.find(x=>x.bodyId==='b').damageSources.includes('joint:res-old'));
 assert.ok(provenance.find(x=>x.bodyId==='spare').events.some(x=>x.kind==='connector-replacement-installed'));
});

test('REC-02: exact native constituent transfers preserve provenance and refuse ambiguous partial withdrawals',()=>{
 const c=cfg(0);c.supports=[];c.actorBindings=[{actorId:'agent',bodyId:'a'}];c.matter.actors[0].positionM=c.matter.slots.find(x=>x.id==='a').positionM;
 const source=c.matter.slots.find(x=>x.id==='soil');c.matter.slots.push({...structuredClone(source),id:'soil2',grams:[[1000,0,0],z,z]});
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s);
 const move=(s,id,kind,from,to,constituent,phase,grams)=>v.step(s,{id,kind:'matter',expectedRevision:s.revision,operation:{kind,actor:'agent',from,to,constituent,phase,grams}}).state;
 let w=move(s,'rec-ex','excavate','soil','mix',0,'solid',1000);
 w=move(w,'rec-water','mix','water','mix',1,'liquid',300);
 w=move(w,'rec-deposit','deposit','mix','joint',0,'solid',500);
 const p=fabrica.observeLineage(w),lot=id=>p.live.find(x=>x.bodyId===id);
 assert.ok(lot('mix').complete&&lot('joint').complete);assert.deepEqual(lot('mix').rootGrams,{soil:500,water:300});assert.deepEqual(lot('joint').rootGrams,{soil:500});
 assert.deepEqual(lot('mix').rootConstituents.water,[z,[0,300,0],z]);
 w=move(w,'rec-other','excavate','soil2','mix',0,'solid',500);
 const mixed=fabrica.observeLineage(w).live.find(x=>x.bodyId==='mix');assert.ok(mixed.complete);
 const ambiguous=move(w,'rec-ambiguous','deposit','mix','joint',0,'solid',100);
 assert.ok(!fabrica.observeLineage(ambiguous).live.find(x=>x.bodyId==='joint').complete);
 const full=move(w,'rec-full','deposit','mix','joint',0,'solid',1000);
 assert.deepEqual(fabrica.observeLineage(full).live.find(x=>x.bodyId==='joint').rootGrams,{soil:1000,soil2:500});
 assert.deepEqual(v.audit(full).constituentG,v.audit(s).constituentG);assert.deepEqual(v.restore(v.checkpoint(full)),full);assert.equal(JSON.stringify(s),snap);
});

test('REC-03/04/05/08/09/10: alternating recovered connectors retain inherited damage and reduced limits',()=>{
 const c=cfg(0);c.supports=[];c.matter.registry.entries=c.matter.registry.entries.map(e=>e.id==='rock'?{...e,properties:{...e.properties,young:{value:100000,lower:100000,upper:100000,status:'estimated',source:'synthetic'},ruptureStress:{value:10000,lower:10000,upper:10000,status:'estimated',source:'synthetic'}}}:e);
 const a=c.matter.slots.find(x=>x.id==='a'),b0=c.matter.slots.find(x=>x.id==='b');a.positionM=[0,.2,0];b0.positionM=[0,.1,0];
 for(const [id,pos] of [['c',[0,0,0]],['spare',[0,-.1,0]],['hand',[.1,-.1,0]]]){c.matter.slots.push({...structuredClone(b0),id,positionM:pos});c.bodies.push(b(id));}
 c.matter.actors[0].positionM=a.positionM;c.actorBindings=[{actorId:'agent',bodyId:'a'}];c.actorSegments=[{actorId:'agent',bodyId:'hand'}];
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s);
 const step=(s,command)=>v.step(s,{...command,expectedRevision:s.revision}).state;
 const grip=(id,manipulatorBody,body)=>({id,kind:'funded-constrain',actor:'agent',manipulatorBody,body,group:id,constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02});
 let world=step(s,grip('res-old-grip','a','b'));world=step(world,grip('res-spare-grip','hand','spare'));
 const joint={id:'res-old-install',kind:'funded-attach-joint',actor:'agent',connectorBodyId:'b',gripGroup:'res-old-grip',a:'b',b:'c',jointId:'res-old',jointKind:'ball',contactIndex:'centroid',maxGapM:.01,maxForceN:90,maxTorqueNm:5,maxMotorEffort:0,constitutiveMode:'uniform-traction-ceiling-v1',fatigue:{referenceLifeS:1,exponent:1}};
 world=step(world,joint);
 world=step(world,{id:'res-load',kind:'advance',durationS:.0025,substeps:2,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[0,-10,0],torqueNm:z}]});
 const old=fabrica.observeInstruments(world)[0];assert.ok(old.damage>0&&old.damage<1);
 const retire={kind:'service-instrument-joint',actor:'agent',jointId:'res-old',gripGroup:'res-old-grip',mode:'dismantle'};
 const {id,...rest}=joint,replace={...rest,a:'spare',b:'c',connectorBodyId:'spare',gripGroup:'res-spare-grip',jointId:'res-new',replacesJointId:'res-old'};
 const make=renew=>({version:1,maxDurationS:.0025,maxCommands:3,maxTransitions:4,budgets:[{actorId:'agent',maxWorkUJ:100000}],entry:'retire',nodes:[
 {id:'retire',kind:'native',command:retire,next:renew?'replace':'done'},
 {id:'replace',kind:'native',command:replace,next:'load'},
 {id:'load',kind:'native',command:{kind:'advance',durationS:.0025,substeps:2,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[0,-1,0],torqueNm:z}]},next:'done'},
 {id:'done',kind:'finish',conditions:[]}]});
 const saved=JSON.stringify(world),campaign={version:1,id:'res-maintenance',maxWorkUJ:100000,maxDurationS:.0025,objectives:[{kind:'joint-absent',jointId:'res-old'},{kind:'instrument-damage-at-most',jointId:'res-new',maxDamage:.1}],candidates:[{id:'dismantle',program:make(false)},{id:'replace',program:make(true)}]};
 // joint-absent is a state predicate but not a PRAXIS goal; use tracked active replacement alone.
 campaign.objectives.shift();
 const report=praxis.compare([{id:'native',world}],campaign);
 assert.deepEqual(report.results.map(x=>x.status),['objective-unmet','effective'],JSON.stringify(report.results.map(x=>({status:x.status,reason:x.reason}))));
 const result=praxis.prepareReuse(world,campaign,'replace'),out=v.restore(result.prepared.checkpoint),history=fabrica.observeInstruments(out);
 assert.equal(history[0].damage,old.damage);assert.equal(history[0].status,'maintenance-dismantled');assert.equal(history[1].replacement.oldDamage,old.damage);
 assert.ok(out.mechanics.joints.some(x=>x.id==='res-new')&&!out.mechanics.joints.some(x=>x.id==='res-old'));
 assert.ok(out.mechanics.bodies.some(x=>x.id==='b')&&out.mechanics.bodies.some(x=>x.id==='spare'));
 assert.equal(result.prepared.receipt.stages[1].receipt.result.workUJ,20000);
 assert.deepEqual(v.audit(out).constituentG,v.audit(world).constituentG);assert.equal(JSON.stringify(world),saved);assert.equal(JSON.stringify(s),snap);
 const provenance=fabrica.observeMaintenance(out);assert.ok(provenance.find(x=>x.bodyId==='b').damageSources.includes('joint:res-old'));
 assert.ok(provenance.find(x=>x.bodyId==='spare').events.some(x=>x.kind==='connector-replacement-installed'));
 assert.ok(history[1].damage>0);
 const dismantled=step(out,{id:'rec-retire-second',kind:'service-instrument-joint',actor:'agent',jointId:'res-new',gripGroup:'res-spare-grip',mode:'dismantle'});
 const residual=fabrica.observeResidual(dismantled,['b','c']);assert.ok(residual.admissible&&residual.initialDamage>=old.damage&&residual.capacityScale<1);
 const reused={...joint,id:'rec-reused-install',jointId:'rec-reused',replacesJointId:'res-new',replacementMode:'recycle-v1',maxForceN:10,maxTorqueNm:.5};
 const bad={...reused,maxForceN:100};assert.throws(()=>step(dismantled,bad),/residual connector capacity exceeded|connector constitutive ceiling exceeded/);
 const revived=step(dismantled,reused),h=fabrica.observeInstruments(revived).at(-1);assert.equal(h.damage,residual.initialDamage);assert.equal(h.initialDamage,residual.initialDamage);assert.ok(h.residual.capacityScale<1);
 const loaded=step(revived,{id:'rec-load-again',kind:'advance',durationS:.0025,substeps:2,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[0,-1,0],torqueNm:z}]});
 assert.ok(fabrica.observeInstruments(loaded).at(-1).damage>=h.damage);assert.deepEqual(v.audit(loaded).constituentG,v.audit(s).constituentG);assert.deepEqual(v.restore(v.checkpoint(loaded)),loaded);
 const retireAgain={kind:'service-instrument-joint',actor:'agent',jointId:'rec-reused',gripGroup:'res-old-grip',mode:'dismantle'};
 const next={...replace,jointId:'rec-fourth',replacesJointId:'rec-reused',replacementMode:'recycle-v1',maxForceN:10,maxTorqueNm:.5};
 const afterRetire=step(loaded,{id:'rec-probe-retire',...retireAgain});
 const q=fabrica.observeResidual(afterRetire,['b']);
 assert.ok(q.admissible&&q.contributions.some(x=>x.jointId==='res-new'));
 const expected=fabrica.observeResidual(afterRetire,['spare','c']);assert.ok(expected.initialDamage>=h.initialDamage);
 const program=renew=>({version:1,maxDurationS:.0025,maxCommands:3,maxTransitions:4,budgets:[{actorId:'agent',maxWorkUJ:100000}],entry:'retire',nodes:[
 {id:'retire',kind:'native',command:retireAgain,next:renew?'replace':'done'},
 {id:'replace',kind:'native',command:next,next:'load'},
 {id:'load',kind:'native',command:{kind:'advance',durationS:.0025,substeps:2,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[0,-1,0],torqueNm:z}]},next:'done'},
 {id:'done',kind:'finish',conditions:[]}]});
 const cycle={version:1,id:'rec-repeat-cycle',maxWorkUJ:100000,maxDurationS:.0025,objectives:[{kind:'instrument-damage-at-most',jointId:'rec-fourth',maxDamage:.99}],candidates:[{id:'retire',program:program(false)},{id:'reuse',program:program(true)}]};
 const savedLoaded=JSON.stringify(loaded),comparison=praxis.compare([{id:'used',world:loaded}],cycle);
 assert.deepEqual(comparison.results.map(x=>x.status),['objective-unmet','effective'],JSON.stringify(comparison.results.map(x=>({status:x.status,reason:x.reason}))));
 const final=v.restore(praxis.prepareReuse(loaded,cycle,'reuse').prepared.checkpoint),end=fabrica.observeInstruments(final).at(-1);
 assert.equal(end.initialDamage,expected.initialDamage);assert.ok(end.damage>=h.damage);
 assert.deepEqual(v.audit(final).constituentG,v.audit(s).constituentG);assert.deepEqual(v.restore(v.checkpoint(final)),final);assert.equal(JSON.stringify(loaded),savedLoaded);
});


test('REC-06/07/08: instrumented incorporation of two original stocks preserves mass and provenance without inventing post-cut origin shares',()=>{
 const c=cfg(0);c.supports=[];c.matter.slots.find(x=>x.id==='a').positionM=[0,.2,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,.1,0];c.matter.actors[0].positionM=[0,.2,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];
 for(const [id,pos] of [['target',[-.05,0,0]],['donor',[.05,0,0]]])c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='b')),id,positionM:pos});
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s);
 const plan={version:1,id:'rec-incorporation',expectedRevision:0,maxDurationS:0,budgets:[{actorId:'agent',maxWorkUJ:100000}],stages:[
 ...['target','donor'].map(slotId=>({command:{id:'rec-admit-'+slotId,kind:'materialize-solid-stock',actor:'agent',slotId,shape:{kind:'box',halfM:[.05,.05,.05]}}})),
 {command:{id:'rec-inc-hold',kind:'funded-constrain',actor:'agent',body:'b',group:'rec-inc-tool',constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02}},
 {command:{id:'rec-inc-merge',kind:'recombine-solid-fragments',actor:'agent',bodyId:'target',otherBodyId:'donor',axis:0,mode:'material-incorporation-v1',toolBodyId:'b',gripGroup:'rec-inc-tool'},witnesses:[{kind:'body-absent',bodyId:'donor'}]}]};
 const out=composition.execute(s,plan),rr=out.receipt.stages[3].receipt.result;
 assert.equal(rr.massG,4000);assert.equal(rr.workUJ,40000);assert.equal(out.receipt.workUJ,100000);
 assert.ok(rr.incorporation&&rr.incorporation.origins.length===2);
 assert.deepEqual(fabrica.observeLineage(out.state).live.find(x=>x.bodyId==='target').rootGrams,{target:2000,donor:2000});
 assert.deepEqual(v.audit(out.state).constituentG,v.audit(s).constituentG);assert.equal(v.audit(s).workRemainingUJ-v.audit(out.state).workRemainingUJ,100000);
 assert.deepEqual(v.restore(v.checkpoint(out.state)),out.state);
 const cut=v.step(out.state,{id:'rec-inc-recut',kind:'cut-solid-body',expectedRevision:out.state.revision,actor:'agent',bodyId:'target',newBodyId:'rec-fragment',axis:0,partitionRatio:{numerator:1,denominator:2},toolBodyId:'b',gripGroup:'rec-inc-tool'});
 const lineage=fabrica.observeLineage(cut.state);assert.ok(lineage.live.filter(x=>['target','rec-fragment'].includes(x.bodyId)).every(x=>!x.complete));
 assert.deepEqual(v.audit(cut.state).constituentG,v.audit(s).constituentG);assert.deepEqual(v.restore(v.checkpoint(cut.state)),cut.state);
 const bad=structuredClone(plan);bad.stages[3].command.gripGroup='missing';assert.throws(()=>composition.execute(s,bad),/incorporation requires held resting tool/);
 assert.equal(JSON.stringify(s),snap);
});

test('REP-04/05/07/09: funded excision transfers the modeled affected layer and qualifies PRAXIS without strength reset',()=>{
 const c=cfg(0);c.supports=[];c.matter.registry.entries=c.matter.registry.entries.map(e=>e.id==='rock'?{...e,properties:{...e.properties,young:{value:100000,lower:100000,upper:100000,status:'estimated',source:'synthetic'},ruptureStress:{value:10000,lower:10000,upper:10000,status:'estimated',source:'synthetic'}}}:e);c.matter.slots.find(x=>x.id==='a').positionM=[0,.2,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,.1,0];c.matter.actors[0].positionM=[0,.2,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='b')),id:'blank',positionM:[0,0,0]});c.bodies.push({...b('blank'),velocityMps:[.2,0,0]});
 const v=cinematicaPhysicalWorldPort,s=v.create(c);
 const hold=v.step(s,{id:'att-wear-hold',kind:'funded-constrain',expectedRevision:0,actor:'agent',body:'b',group:'att-wear-tool',constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02}).state;
 const registered=v.step(hold,{id:'att-wear-policy',kind:'register-tool-wear',expectedRevision:1,actor:'agent',bodyId:'b',axis:1,sign:-1,specificProxyUJPerG:1,damageDepthM:.001}).state;
 const wear={id:'att-wear-shed',kind:'abrade-solid-body',actor:'agent',bodyId:'b',newBodyId:'chip',maxGrams:50,repairMode:'surface-excision-v1'};
 assert.throws(()=>v.step(registered,{...wear,expectedRevision:registered.revision}),/unspent observed wear dose/);
 const sample=v.step(registered,{id:'att-wear-tick',kind:'advance',expectedRevision:registered.revision,durationS:.01,substeps:4,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[20,-10,0],torqueNm:z}],toolLoadPairs:[{toolBodyId:'b',workpieceBodyId:'blank'}],observeToolFriction:true}).state;
 const history=fabrica.observeWear(sample)[0],snap=JSON.stringify(sample);
 assert.ok(history.eligibleG>=50,JSON.stringify({history,friction:sample.journal.at(-1).receipt.result.toolFriction}));
 assert.ok(Math.hypot(...sample.mechanics.bodies.find(x=>x.id==='b').velocityMps)>0);
 assert.throws(()=>v.step(sample,{...wear,maxGrams:1,expectedRevision:sample.revision}),/fragment below native minimum half extent/);
 const out=v.step(sample,{...wear,expectedRevision:sample.revision}),r=out.receipt.result;
 assert.equal(r.removedG,50);assert.ok(r.excision.additionalWorkUJ>=12500&&r.excision.additionalWorkUJ<=12501);assert.equal(r.workUJ,500+r.excision.additionalWorkUJ);
 const priorRegions=fabrica.observeDamageRegions(sample).find(x=>x.bodyId==='b');assert.ok(priorRegions.localizedEnvelopeAvailable&&priorRegions.regionCount>0);
 const regions=fabrica.observeDamageRegions(out.state),retained=regions.find(x=>x.bodyId==='b'),chip=regions.find(x=>x.bodyId==='chip');assert.equal(retained.regionCount,0);assert.equal(chip.regionCount,priorRegions.regionCount);assert.ok(Math.abs(chip.regionVolumeSumM3-priorRegions.regionVolumeSumM3)<1e-12);assert.ok(retained.localizedEnvelopeAvailable&&chip.localizedEnvelopeAvailable);assert.ok(Math.hypot(...r.momentumDeltaKgMps)<1e-9&&Math.hypot(...r.angularMomentumDeltaKgM2ps)<1e-9);
 assert.ok(Math.abs(r.mechanicalEnergyChangeJ)<1e-8);
 assert.deepEqual(['b','chip'].map(id=>out.state.matter.slots.find(x=>x.id===id).grams[2][0]),[1950,50]);
 assert.ok(out.state.mechanics.grips.filter(g=>g.group==='att-wear-tool').every(g=>g.status==='active'));
 const h=fabrica.observeWear(out.state)[0];assert.equal(h.epoch,1);assert.equal(h.availableProxyUJ,0); const provenance=fabrica.observeLineage(out.state);for(const id of ['b','chip']){const p=provenance.live.find(x=>x.bodyId===id);assert.ok(p.complete&&!p.admissibleSpare&&p.damageSources.some(x=>x.startsWith('wear:')));}assert.deepEqual(provenance.live.find(x=>x.bodyId==='chip').rootGrams,{b:50});assert.equal(h.creditedProxyUJ,h.consumedProxyUJ+h.archivedProxyUJ);
 assert.throws(()=>v.step(out.state,{...wear,id:'att-wear-repeat',newBodyId:'chip2',expectedRevision:out.state.revision}),/unspent observed wear dose/);
 assert.deepEqual(v.audit(out.state).constituentG,v.audit(sample).constituentG);assert.equal(v.audit(sample).workRemainingUJ-v.audit(out.state).workRemainingUJ,r.workUJ);
 assert.deepEqual(v.restore(v.checkpoint(out.state)),out.state);assert.equal(JSON.stringify(sample),snap);

 const program=repair=>({version:1,maxDurationS:0,maxCommands:1,maxTransitions:2,budgets:[{actorId:'agent',maxWorkUJ:20000}],entry:'op',nodes:[{id:'op',kind:'native',command:{kind:'abrade-solid-body',actor:'agent',bodyId:'b',newBodyId:'chip',maxGrams:50,...(repair?{repairMode:'surface-excision-v1'}:{})},next:'done'},{id:'done',kind:'finish',conditions:[]}]});
 const campaign={version:1,id:'rep-excision',maxWorkUJ:20000,maxDurationS:0,objectives:[{kind:'surface-excision-qualified',bodyId:'b'}],candidates:[{id:'ordinary',program:program(false)},{id:'qualified',program:program(true)}]};
 const result=praxis.compare([{id:'native',world:sample}],campaign);assert.deepEqual(result.results.map(r=>r.status),['objective-unmet','effective']);assert.equal(result.committed,false);
 assert.deepEqual(v.restore(praxis.prepareReuse(sample,campaign,'qualified').prepared.checkpoint).mechanics,out.state.mechanics);
 const prepared=fabrica.prepareMaintenance(sample,{...program(true),id:'rep-maintenance-delta',expectedRevision:sample.revision});
 assert.equal(prepared.committed,false);
 const removed=prepared.maintenance.damageRegionDelta.find(x=>x.bodyId==='chip');
 assert.equal(removed.before,null);assert.ok(removed.after.modeledCoveredVolumeM3>0);
 const retainedDelta=prepared.maintenance.damageRegionDelta.find(x=>x.bodyId==='b');
 assert.ok(retainedDelta.before.modeledCoveredVolumeM3>0);assert.equal(retainedDelta.after.modeledCoveredVolumeM3,0);
 assert.ok(fabrica.observeSurfaceExcision(out.state,'b').qualified);

 assert.ok(!fabrica.observeLineage(out.state).live.find(x=>x.bodyId==='b').admissibleSpare);
});

test('REP-02/03/04: overlapping surface regions have bounded union coverage and migrate through box split and merge',async()=>{
 const {modeledRegionUnionVolume,surfaceDamageRegions}=await import('../reparatio.js');
 const A={minM:[0,0,0],maxM:[2,1,1]},B={minM:[1,0,0],maxM:[3,1,1]};
 assert.equal(modeledRegionUnionVolume([A,A,B]),3);
 const history=[],entry=(kind,result)=>history.push({command:'{}',receipt:{revision:history.length+1,kind,result}});
 const shape={kind:'box',halfM:[.05,.05,.05]};
 entry('register-tool-wear',{bodyId:'target',axis:1,sign:-1,damageDepthM:.001});
 entry('advance',{toolFriction:[0,1].map(outerSubstep=>({toolBodyId:'target',axis:1,sign:-1,outerSubstep,positiveWorkProxyJ:.1,toolShape:shape,anchorMinM:[-.01,-.05,-.01],anchorMaxM:[.01,-.05,.01]}))});
 const observe=(bodies)=>surfaceDamageRegions({journal:history,mechanics:{bodies}}),initial=observe([{id:'target',shape}])[0];
 assert.ok(Math.abs(initial.modeledCoveredVolumeM3-.00001)<1e-12);assert.ok(Math.abs(initial.regionVolumeSumM3-2*initial.modeledCoveredVolumeM3)<1e-12);
 const parts=[{halfM:[.025,.05,.05],centre:[-.025,0,0]},{halfM:[.025,.05,.05],centre:[.025,0,0]}];
 entry('cut-solid-body',{bodyId:'target',newBodyId:'child',regionPartition:parts});
 const divided=observe(parts.map((p,i)=>({id:i?'child':'target',shape:{kind:'box',halfM:p.halfM}})));
 assert.ok(Math.abs(divided.reduce((n,x)=>n+x.modeledCoveredVolumeM3,0)-initial.modeledCoveredVolumeM3)<1e-12);
 entry('recombine-solid-fragments',{bodyId:'target',otherBodyId:'child',regionMerge:parts.map(p=>p.centre)});
 const reunited=observe([{id:'target',shape}]).find(x=>x.bodyId==='target');
 assert.ok(Math.abs(reunited.modeledCoveredVolumeM3-initial.modeledCoveredVolumeM3)<1e-12);
 entry('recondition-solid-body',{bodyId:'target'});
 const unresolved=observe([{id:'target',shape}]).find(x=>x.bodyId==='target');
 assert.equal(unresolved.localizedEnvelopeAvailable,false);assert.equal(unresolved.uncoveredWithinModelM3,null);
});

test('INT-02/03/07: native material interface measurements and finite tensile proof without modifying dynamics',()=>{
 const c=cfg(0);c.supports=[];c.matter.registry.entries=c.matter.registry.entries.map(e=>e.id==='soil'?{...e,properties:{...e.properties,young:{value:2000,lower:2000,upper:2000,status:'estimated',source:'synthetic'},ruptureStress:{value:1000,lower:1000,upper:1000,status:'estimated',source:'synthetic'}}}:e);
 c.matter.slots.find(x=>x.id==='a').positionM=[0,0,0];c.matter.slots.find(x=>x.id==='b').positionM=[.1-1e-10,0,0];c.matter.slots.find(x=>x.id==='joint').positionM=[.05,0,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];
 const v=cinematicaPhysicalWorldPort,s=v.create(c);
 const step=(s,command)=>v.step(s,{...command,expectedRevision:s.revision}).state;
 let world=step(s,{id:'int-earth',kind:'matter',operation:{kind:'excavate',actor:'agent',from:'soil',to:'mix',constituent:0,phase:'solid',grams:1000}});
 world=step(world,{id:'int-water',kind:'matter',operation:{kind:'mix',actor:'agent',from:'water',to:'mix',constituent:1,phase:'liquid',grams:500}});
 world=step(world,{id:'int-deposit',kind:'matter',operation:{kind:'transfer-mixture',actor:'agent',from:'mix',to:'joint',grams:600}});
 world=step(world,{id:'int-bond',kind:'funded-bond',actor:'agent',a:'a',b:'b',linkId:'int-link',materialSlot:'joint',areaM2:.005,thicknessM:.001,law:{dryFactor:.1,peakFactor:.5,wetFactor:.2,peakSaturation:.5}});
 const info=fabrica.observeInterfaces(world)[0];assert.equal(info.materialG,600);assert.equal(info.areaM2,.005);assert.equal(info.axialForceN,0);
 const command={id:'int-pull',kind:'advance',expectedRevision:world.revision,durationS:.004,substeps:16,iterations:32,skinM:.001,wrenches:[{actor:'agent',forceN:[-.1,0,0],torqueNm:z}],observeInterfaceLinks:['int-link']};
 const out=v.step(world,command),loads=out.receipt.result.interfaceLoads;
 assert.equal(loads.length,32);assert.ok(loads.some(x=>x.phase==='kick'&&x.trialForceN>0&&x.transmittedForceN>0));
 assert.ok(loads.every(x=>x.forceOnAN.every((v,i)=>v===-x.forceOnBN[i])&&x.impulseOnANs.every((v,i)=>v===-x.impulseOnBNs[i])));
 const plain={...command};delete plain.observeInterfaceLinks;assert.deepEqual(v.step(world,plain).state.mechanics,out.state.mechanics);
 const proof=fabrica.observeInterfaceProof(out.state,'int-link');assert.ok(proof.active&&proof.peakTensionN>0&&proof.samples===16);
 const hold={kind:'interface-proof-hold',linkId:'int-link',mode:'tension',minForceN:1e-8,minDurationS:.0005};
 assert.ok(fabrica.observeInterfaceHold(out.state,hold).qualified);assert.ok(!fabrica.observeInterfaceHold(out.state,{...hold,minDurationS:.004}).qualified);
 assert.ok(!fabrica.observeInterfaceHold(v.step(world,plain).state,hold).qualified);
 const program=observe=>({version:1,maxDurationS:.004,maxCommands:1,maxTransitions:2,budgets:[{actorId:'agent',maxWorkUJ:100000}],entry:'pull',nodes:[{id:'pull',kind:'native',command:{kind:'advance',durationS:.004,substeps:16,iterations:32,skinM:.001,wrenches:command.wrenches,...(observe?{observeInterfaceLinks:['int-link']}:{})},next:'done'},{id:'done',kind:'finish',conditions:[]}]});
 const campaign={version:1,id:'int-proof',maxWorkUJ:100000,maxDurationS:.004,objectives:[{kind:'interface-proof-load',linkId:'int-link',minTensionN:proof.peakTensionN/2,minDurationS:.0039},hold],candidates:[{id:'unobserved',program:program(false)},{id:'measured',program:program(true)}]};
 assert.deepEqual(praxis.compare([{id:'native',world}],campaign).results.map(r=>r.status),['objective-unmet','effective']);
 assert.deepEqual(v.audit(out.state).constituentG,v.audit(s).constituentG);assert.deepEqual(v.restore(v.checkpoint(out.state)),out.state);
});

test('INT-04/05/06/08/09/10: reconstruct dismantled material interface with independent deposit and finite native tensile trials',()=>{
 const c=cfg(0);c.supports=[];c.matter.registry.entries=c.matter.registry.entries.map(e=>e.id==='soil'?{...e,properties:{...e.properties,young:{value:2000,lower:2000,upper:2000,status:'estimated',source:'synthetic'},ruptureStress:{value:1000,lower:1000,upper:1000,status:'estimated',source:'synthetic'}}}:e);
 c.matter.slots.find(x=>x.id==='a').positionM=[0,.2,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,.1,0];c.matter.actors[0].positionM=[0,.2,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];
 c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='b')),id:'left',positionM:[0,0,0]},{...structuredClone(c.matter.slots.find(x=>x.id==='b')),id:'right',positionM:[.1-1e-10,0,0]});
 c.bodies.push(b('left'),b('right'));
 c.matter.slots.find(x=>x.id==='joint').positionM=[.05,0,0];c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='joint')),id:'repair-deposit'});
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s);
 const step=(s,command)=>v.step(s,{...command,expectedRevision:s.revision}).state;
 let w=step(s,{id:'int2-earth',kind:'matter',operation:{kind:'excavate',actor:'agent',from:'soil',to:'mix',constituent:0,phase:'solid',grams:1000}});
 w=step(w,{id:'int2-water',kind:'matter',operation:{kind:'mix',actor:'agent',from:'water',to:'mix',constituent:1,phase:'liquid',grams:500}});
 for(const to of ['joint','repair-deposit'])w=step(w,{id:'int2-stock-'+to,kind:'matter',operation:{kind:'transfer-mixture',actor:'agent',from:'mix',to,grams:600}});
 const bond={kind:'funded-bond',actor:'agent',a:'left',b:'right',linkId:'old-interface',materialSlot:'joint',areaM2:.005,thicknessM:.001,law:{dryFactor:.1,peakFactor:.5,wetFactor:.2,peakSaturation:.5}};
 w=step(w,{id:'int2-install',...bond});w=step(w,{id:'int2-retire',kind:'detach',actor:'agent',linkId:'old-interface'});
 w=step(w,{id:'int2-hold',kind:'funded-constrain',actor:'agent',body:'b',group:'int2-grip',constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02});
 // Hold the left endpoint directly using the actor's second owned manipulator
 // is unnecessary here: the held intermediate body presses it through contact.
 const rebuild={...bond,linkId:'new-interface',materialSlot:'repair-deposit',repairMode:'interface-rebuild-v1',replacesLinkId:'old-interface'};
 assert.throws(()=>step(w,{id:'int2-reused-deposit',...rebuild,materialSlot:'joint'}),/fresh independent repair deposit/);
 const installed=v.step(w,{id:'int2-rebuild',...rebuild,expectedRevision:w.revision}),r=installed.receipt.result;
 assert.equal(r.repair.replacesLinkId,'old-interface');assert.deepEqual(r.repair.depositOriginGrams,{soil:400,water:200});assert.equal(r.workUJ,6000+r.repair.additionalWorkUJ);
 const after=fabrica.observeInterfaces(installed.state);assert.equal(after.length,2);assert.equal(after[0].active,false);assert.equal(after[1].active,true);assert.equal(after[0].materialG,600);assert.equal(after[1].materialG,600);
 assert.deepEqual(v.audit(installed.state).constituentG,v.audit(s).constituentG);
 // Directly use the existing native axial interface as a measured compressive
 // load path: the actuator pushes the held intermediate into the left body.
 let world=installed.state;
 for(let i=0;i<16;i++)world=step(world,{id:'int2-load-'+i,kind:'advance',durationS:.004,substeps:16,iterations:32,skinM:.001,wrenches:[{actor:'agent',forceN:[.2,-1,0],torqueNm:z}],observeInterfaceLinks:['new-interface']});
 const proof=fabrica.observeInterfaceProof(world,'new-interface');assert.ok(proof.active&&proof.samples===256);assert.ok(proof.peakTensionN>0||proof.peakCompressionN>0);
 const hold={kind:'interface-proof-hold',linkId:'new-interface',mode:'magnitude',minForceN:1e-8,minDurationS:.0005};assert.ok(fabrica.observeInterfaceHold(world,hold).qualified);
 const {id:unused,...repairCommand}=rebuild;
 const program=repair=>({version:1,maxDurationS:.064,maxCommands:17,maxTransitions:18,budgets:[{actorId:'agent',maxWorkUJ:100000}],entry:repair?'rebuild':'tick0',nodes:[...(repair?[{id:'rebuild',kind:'native',command:repairCommand,next:'tick0'}]:[]),...Array.from({length:16},(_,i)=>({id:'tick'+i,kind:'native',command:{kind:'advance',durationS:.004,substeps:16,iterations:32,skinM:.001,wrenches:[{actor:'agent',forceN:[.2,-1,0],torqueNm:z}],...(repair?{observeInterfaceLinks:['new-interface']}:{})},next:i===15?'done':'tick'+(i+1)})),{id:'done',kind:'finish',conditions:[]}]});
 const campaign={version:1,id:'int-repair-choice',maxWorkUJ:100000,maxDurationS:.064,objectives:[hold],candidates:[{id:'dismantled',program:program(false)},{id:'rebuilt',program:program(true)}]};
 assert.deepEqual(praxis.compare([{id:'native',world:w}],campaign).results.map(r=>r.status),['objective-unmet','effective']);
 const prepared=fabrica.prepareMaintenance(w,{...program(true),id:'int-maintenance-interfaces',expectedRevision:w.revision});assert.equal(prepared.committed,false);assert.ok(prepared.maintenance.interfaceDelta.some(x=>x.linkId==='new-interface'&&x.before===null&&x.after.active));assert.deepEqual(v.restore(prepared.checkpoint).mechanics,world.mechanics);
 assert.deepEqual(v.audit(world).constituentG,v.audit(s).constituentG);assert.deepEqual(v.restore(v.checkpoint(world)),world);assert.equal(JSON.stringify(s),snap);
});

test('COH-02/03/04/05/06/07: distributed cohesive point law conserves internal wrench and redistributes after local failure',async()=>{
 const {createCohesivePatches,evaluateCohesive,cohesiveEnergy}=await import('../cohaerentia.js');
 const a={id:'a',positionM:[0,0,0],orientation:[1,0,0,0],shape:{kind:'box',halfM:[.05,.05,.05]}},b={...a,id:'b',positionM:[.1,0,0]};
 const points=[[-.05,-.05],[.05,-.05],[.05,.05],[-.05,.05]].map(([y,z])=>({pointM:[.05,y,z],depthM:0}));
 const link={id:'coh',a:'a',b:'b',stiffnessNpm:1000,breakForceN:10,broken:false};link.cohesive=createCohesivePatches(a,b,points,[.05,0,0],[1,0,0],.01,link);
 assert.equal(link.cohesive.patches.length,4);assert.equal(cohesiveEnergy(link,a,b),0);
 const moved={...b,positionM:[.101,.002,0]},r=evaluateCohesive(link,a,moved);
 assert.ok(Math.abs(r.forceOnAN[0]-1)<1e-10&&Math.abs(r.forceOnAN[1]-2)<1e-10);
 const bend={...b,positionM:[.1,.05*Math.sin(.36),0],orientation:[Math.cos(.18),0,0,Math.sin(.18)]},f=evaluateCohesive(link,a,bend);
 assert.ok(f.samples.some(p=>p.failed)&&f.samples.some(p=>!p.broken));assert.ok(f.fractureLossJ>0&&!f.link.broken);
 const next=evaluateCohesive(f.link,a,bend);assert.equal(next.fractureLossJ,0);assert.ok(next.samples.filter(p=>p.broken).every(p=>p.forceOnAN.every(x=>x===0)));
 const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],orb=cross(moved.positionM,r.forceOnBN);
 assert.ok(r.torqueOnANm.every((x,i)=>Math.abs(x+r.torqueOnBNm[i]+orb[i])<1e-12));
});

test('COH-03/04/05/08/09/10: funded distributed reconstruction carries observed shear and moments under native dynamics',()=>{
 const c=cfg(0);c.supports=[];c.matter.registry.entries=c.matter.registry.entries.map(e=>e.id==='soil'?{...e,properties:{...e.properties,young:{value:2000,lower:2000,upper:2000,status:'estimated',source:'synthetic'},ruptureStress:{value:1000,lower:1000,upper:1000,status:'estimated',source:'synthetic'}}}:e);
 c.matter.slots.find(x=>x.id==='a').positionM=[0,.2,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,.1,0];c.matter.actors[0].positionM=[0,.2,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];
 c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='b')),id:'left',positionM:[0,0,0]},{...structuredClone(c.matter.slots.find(x=>x.id==='b')),id:'right',positionM:[.1-1e-10,0,0]});
 c.bodies.push(b('left'),b('right'));
 c.matter.slots.find(x=>x.id==='joint').positionM=[.05,0,0];c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='joint')),id:'repair-deposit'},{...structuredClone(c.matter.slots.find(x=>x.id==='joint')),id:'patch-deposit'});
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s);
 const step=(s,command)=>v.step(s,{...command,expectedRevision:s.revision}).state;
 let w=step(s,{id:'int2-earth',kind:'matter',operation:{kind:'excavate',actor:'agent',from:'soil',to:'mix',constituent:0,phase:'solid',grams:1000}});
 w=step(w,{id:'int2-water',kind:'matter',operation:{kind:'mix',actor:'agent',from:'water',to:'mix',constituent:1,phase:'liquid',grams:500}});
 for(const to of ['joint','repair-deposit'])w=step(w,{id:'int2-stock-'+to,kind:'matter',operation:{kind:'transfer-mixture',actor:'agent',from:'mix',to,grams:600}});
 const bond={kind:'funded-bond',actor:'agent',a:'left',b:'right',linkId:'old-interface',materialSlot:'joint',areaM2:.005,thicknessM:.001,law:{dryFactor:.1,peakFactor:.5,wetFactor:.2,peakSaturation:.5}};
 w=step(w,{id:'int2-install',...bond});w=step(w,{id:'int2-retire',kind:'detach',actor:'agent',linkId:'old-interface'});
 w=step(w,{id:'int2-hold',kind:'funded-constrain',actor:'agent',body:'b',group:'int2-grip',constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02});
 // Hold the left endpoint directly using the actor's second owned manipulator
 // is unnecessary here: the held intermediate body presses it through contact.
 const rebuild={...bond,linkId:'new-interface',materialSlot:'repair-deposit',repairMode:'interface-rebuild-v1',replacesLinkId:'old-interface',interfaceMode:'isotropic-point-cohesion-v1'};
 assert.throws(()=>step(w,{id:'int2-reused-deposit',...rebuild,materialSlot:'joint'}),/unused cohesive deposit required/);
 const installed=v.step(w,{id:'int2-rebuild',...rebuild,expectedRevision:w.revision}),r=installed.receipt.result;
 assert.equal(r.repair.replacesLinkId,'old-interface');assert.deepEqual(r.repair.depositOriginGrams,{soil:400,water:200});assert.equal(r.workUJ,6000+r.repair.additionalWorkUJ);
 const after=fabrica.observeInterfaces(installed.state);assert.equal(after.length,2);assert.equal(after[0].active,false);assert.equal(after[1].active,true);assert.equal(after[0].materialG,600);assert.equal(after[1].materialG,600);assert.equal(after[1].cohesive.patches.length,4);
 assert.deepEqual(v.audit(installed.state).constituentG,v.audit(s).constituentG);
 const patchStock=step(installed.state,{id:'coh-stock',kind:'matter',operation:{kind:'transfer-mixture',actor:'agent',from:'mix',to:'patch-deposit',grams:300}});
 const selective=step(patchStock,{id:'coh-selective',kind:'service-cohesive-patches',actor:'agent',linkId:'new-interface',patchIds:[0]});
 const prior=selective.links.find(l=>l.id==='new-interface');assert.ok(!prior.broken&&prior.cohesive.patches[0].broken&&prior.cohesive.patches.slice(1).every(p=>!p.broken));
 const patch={...rebuild,repairMode:'cohesive-patch-rebuild-v1',replacesLinkId:'new-interface',patchIds:[0],linkId:'local-patch',materialSlot:'patch-deposit',areaM2:prior.cohesive.patches[0].areaM2};
 const repaired=step(selective,{id:'coh-local-rebuild',...patch}),newPatch=repaired.links.find(l=>l.id==='local-patch');
 assert.equal(newPatch.cohesive.patches.length,1);assert.equal(newPatch.cohesive.patches[0].sourcePatchId,0);assert.deepEqual(repaired.links.find(l=>l.id==='new-interface'),prior);
 assert.deepEqual(v.audit(repaired).constituentG,v.audit(s).constituentG);assert.deepEqual(v.restore(v.checkpoint(repaired)),repaired);
 const tested=step(repaired,{id:'coh-local-proof',kind:'advance',durationS:.004,substeps:16,iterations:32,skinM:.001,wrenches:[{actor:'agent',forceN:[.2,-1,0],torqueNm:z}],observeInterfaceLinks:['new-interface','local-patch']});
 assert.ok(tested.links.filter(l=>['new-interface','local-patch'].includes(l.id)).every(l=>!l.broken));assert.ok(tested.journal.at(-1).receipt.result.cohesiveLoads.some(x=>x.linkId==='local-patch'&&x.patches.some(p=>p.shearForceN>0)));
 assert.deepEqual(v.audit(tested).constituentG,v.audit(s).constituentG);assert.deepEqual(v.restore(v.checkpoint(tested)),tested);
 // Directly use the existing native axial interface as a measured compressive
 // load path: the actuator pushes the held intermediate into the left body.
 let world=installed.state;
 for(let i=0;i<16;i++)world=step(world,{id:'int2-load-'+i,kind:'advance',durationS:.004,substeps:16,iterations:32,skinM:.001,wrenches:[{actor:'agent',forceN:[.2,-1,0],torqueNm:z}],observeInterfaceLinks:['new-interface']});
 const hold={kind:'cohesive-proof-load',linkId:'new-interface',minActiveFraction:1,minShearN:1e-9,minMomentNm:1e-10,minDurationS:.063};const proof=fabrica.observeCohesiveProof(world,hold);assert.ok(proof.qualified&&proof.samples===256,JSON.stringify(proof));assert.equal(fabrica.observeInterfaceProof(world,'new-interface'),null);
 const samples=world.journal.flatMap(j=>j.receipt.result.cohesiveLoads??[]);assert.ok(samples.every(x=>x.forceOnAN.every((v,i)=>v===-x.forceOnBN[i])));assert.equal(samples.length,512);
 const {id:unused,...repairCommand}=rebuild;
 const program=repair=>({version:1,maxDurationS:.064,maxCommands:17,maxTransitions:18,budgets:[{actorId:'agent',maxWorkUJ:100000}],entry:repair?'rebuild':'tick0',nodes:[...(repair?[{id:'rebuild',kind:'native',command:repairCommand,next:'tick0'}]:[]),...Array.from({length:16},(_,i)=>({id:'tick'+i,kind:'native',command:{kind:'advance',durationS:.004,substeps:16,iterations:32,skinM:.001,wrenches:[{actor:'agent',forceN:[.2,-1,0],torqueNm:z}],...(repair?{observeInterfaceLinks:['new-interface']}:{})},next:i===15?'done':'tick'+(i+1)})),{id:'done',kind:'finish',conditions:[]}]});
 const campaign={version:1,id:'int-repair-choice',maxWorkUJ:100000,maxDurationS:.064,objectives:[hold],candidates:[{id:'dismantled',program:program(false)},{id:'rebuilt',program:program(true)}]};
 assert.deepEqual(praxis.compare([{id:'native',world:w}],campaign).results.map(r=>r.status),['objective-unmet','effective']);
 const prepared=fabrica.prepareMaintenance(w,{...program(true),id:'int-maintenance-interfaces',expectedRevision:w.revision});assert.equal(prepared.committed,false);assert.ok(prepared.maintenance.interfaceDelta.some(x=>x.linkId==='new-interface'&&x.before===null&&x.after.active));assert.deepEqual(v.restore(prepared.checkpoint).mechanics,world.mechanics);
 assert.deepEqual(v.audit(world).constituentG,v.audit(s).constituentG);assert.deepEqual(v.restore(v.checkpoint(world)),world);assert.equal(JSON.stringify(s),snap);
});


test('TEN-02/03: mixed cohesive law dissipates stored energy monotonically and conserves total internal wrench',async()=>{
 const {createCohesivePatches,evaluateCohesive,cohesiveEnergy}=await import('../cohaerentia.js');
 const a={id:'a',positionM:[0,0,0],orientation:[1,0,0,0],shape:{kind:'box',halfM:[.05,.05,.05]}},b={...a,id:'b',positionM:[.1,0,0]};
 const points=[[-.05,-.05],[.05,-.05],[.05,.05],[-.05,.05]].map(([y,z])=>({pointM:[.05,y,z],depthM:0}));
 const link={id:'ten',a:'a',b:'b',stiffnessNpm:1000,breakForceN:10,broken:false};
 link.cohesive=createCohesivePatches(a,b,points,[.05,0,0],[1,0,0],.01,link,{tangentialStiffnessRatio:.5,tangentialStrengthRatio:.5,damageOnset:.4});
 const slide={...b,positionM:[.1,.002,0]},r=evaluateCohesive(link,a,slide);
 assert.ok(Math.abs(r.forceOnAN[1]-1)<1e-10);assert.ok(r.samples.every(p=>p.damageAfter===0));
 const combined={...b,positionM:[.104,.004,0]},before=cohesiveEnergy(link,a,combined),d=evaluateCohesive(link,a,combined);
 assert.ok(d.samples.every(p=>p.damageAfter>0&&p.damageAfter<1));assert.ok(d.fractureLossJ>0);
 assert.ok(Math.abs(before-d.storedJ-d.fractureLossJ)<1e-12);
 const again=evaluateCohesive(d.link,a,combined);assert.equal(again.fractureLossJ,0);
 const unloaded=evaluateCohesive(d.link,a,b);assert.equal(unloaded.storedJ,0);assert.deepEqual(unloaded.link,d.link);
 const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],orb=cross(combined.positionM,d.forceOnBN);
 assert.ok(d.torqueOnANm.every((x,i)=>Math.abs(x+d.torqueOnBNm[i]+orb[i])<1e-12));
 const rupture=evaluateCohesive(d.link,a,{...b,positionM:[.12,.01,0]});assert.ok(rupture.link.broken&&rupture.samples.every(p=>p.damageAfter===1));
 assert.equal(evaluateCohesive(rupture.link,a,combined).fractureLossJ,0);
});

test('TEN-04/05/08: native mixed interface progressively softens and ruptures locally under funded off-axis actuation',()=>{
 const c=cfg(0);c.supports=[];c.matter.registry.entries=c.matter.registry.entries.map(e=>e.id==='soil'?{...e,properties:{...e.properties,young:{value:2000,lower:2000,upper:2000,status:'estimated',source:'synthetic'},ruptureStress:{value:1000,lower:1000,upper:1000,status:'estimated',source:'synthetic'}}}:e);
 c.matter.slots.find(x=>x.id==='a').positionM=[0,.1,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,0,0];c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='b')),id:'right',positionM:[.1-1e-10,0,0]});c.bodies.push(b('right'));
 c.matter.actors[0].positionM=[0,.1,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];c.matter.slots.find(x=>x.id==='joint').positionM=[.05,0,0];c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='joint')),id:'ten-recovered'});
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s),step=(s,command)=>v.step(s,{...command,expectedRevision:s.revision}).state;
 let w=step(s,{id:'ten-earth',kind:'matter',operation:{kind:'excavate',actor:'agent',from:'soil',to:'mix',constituent:0,phase:'solid',grams:1000}});
 w=step(w,{id:'ten-water',kind:'matter',operation:{kind:'mix',actor:'agent',from:'water',to:'mix',constituent:1,phase:'liquid',grams:500}});
 w=step(w,{id:'ten-stock',kind:'matter',operation:{kind:'transfer-mixture',actor:'agent',from:'mix',to:'joint',grams:600}});
 w=step(w,{id:'ten-hold',kind:'funded-constrain',actor:'agent',body:'b',group:'ten-grip',constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02});
 const install={id:'ten-install',kind:'funded-bond',actor:'agent',a:'b',b:'right',linkId:'ten-link',materialSlot:'joint',areaM2:.005,thicknessM:.001,law:{dryFactor:.1,peakFactor:.5,wetFactor:.2,peakSaturation:.5},interfaceMode:'mixed-point-cohesion-v1',depositAllocation:'equal-area-grams-v1',cohesiveLaw:{tangentialStiffnessRatio:.5,tangentialStrengthRatio:.5,damageOnset:.2}};
 w=step(w,install);const initial=JSON.stringify(w);let world=w,partial=false,softened=false,dissipation=0;
 const advance={kind:'advance',durationS:.00025,substeps:1,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[-1,0,0],torqueNm:[0,0,1]}],observeInterfaceLinks:['ten-link']};
 const hold={kind:'cohesive-mixed-hold',linkId:'ten-link',normalMode:'magnitude',minNormalN:1e-7,minShearN:1e-7,minMomentNm:1e-9,minDurationS:.00025,minActiveFraction:.25,maxDamage:1};
 const program=loaded=>({version:1,maxDurationS:.004,maxCommands:16,maxTransitions:17,budgets:[{actorId:'agent',maxWorkUJ:100000}],entry:'tick0',nodes:[...Array.from({length:16},(_,i)=>({id:'tick'+i,kind:'native',command:{...advance,wrenches:loaded?advance.wrenches:[]},next:i===15?'done':'tick'+(i+1)})),{id:'done',kind:'finish',conditions:[]}]});
 const campaign={version:1,id:'ten-combined-proof',maxWorkUJ:100000,maxDurationS:.004,objectives:[hold],candidates:[{id:'idle',program:program(false)},{id:'off-axis',program:program(true)}]};
 const comparison=praxis.compare([{id:'native',world:w}],campaign);assert.deepEqual(comparison.results.map(r=>r.status),['objective-unmet','effective'],JSON.stringify(comparison.results.map(r=>({status:r.status,reason:r.reason,objectives:r.objectives}))));
 assert.ok(fabrica.observeMixedCohesiveHold(v.restore(praxis.prepareReuse(w,campaign,'off-axis').prepared.checkpoint),hold).qualified);
 for(let i=0;i<160;i++){
  const out=v.step(world,{...advance,id:'ten-load-'+i,expectedRevision:world.revision}),loads=out.receipt.result.cohesiveLoads;
  world=out.state;dissipation+=out.receipt.result.fractureLossJ;
  softened||=loads.some(x=>x.patches.some(p=>p.damageAfter>0&&p.damageAfter<1));
  partial=loads.some(x=>x.patches.some(p=>p.failed)&&x.patches.some(p=>!p.broken));
  if(partial||world.links[0].broken)break;
 }
 const damage=fabrica.observeCohesiveDamage(world,'ten-link');
 assert.ok(softened&&partial&&dissipation>0,JSON.stringify(damage));
 assert.ok(damage.patches.some(p=>p.observedFailureRevision!==null)&&damage.patches.some(p=>!p.broken));
 assert.ok(Math.abs(damage.observedDissipationJ-dissipation)<1e-10);
 const after=v.step(world,{...advance,id:'ten-redistribute',expectedRevision:world.revision});
 const remaining=after.receipt.result.cohesiveLoads[0];assert.ok(remaining.patches.filter(p=>damage.patches[p.patchId].broken).every(p=>p.forceOnAN.every(x=>x===0)&&p.damageDissipationJ===0));
 assert.ok(remaining.patches.some(p=>!p.broken&&p.trialForceN>0));
 const failed=damage.patches.find(p=>p.broken),cmd={id:'ten-recover',kind:'recover-cohesive-deposit',actor:'agent',linkId:'ten-link',patchId:failed.patchId,to:'ten-recovered'};
 const recovered=v.step(world,{...cmd,expectedRevision:world.revision});assert.equal(recovered.receipt.result.grams,150);assert.equal(recovered.receipt.result.workUJ,1500);
 assert.deepEqual(recovered.state.mechanics.bodies,world.mechanics.bodies);assert.deepEqual(recovered.state.mechanics.grips,world.mechanics.grips);assert.equal(recovered.state.mechanics.timeS,world.mechanics.timeS);assert.deepEqual(recovered.state.matter.slots.find(x=>x.id==='ten-recovered').grams,[[100,0,0],[0,50,0],z]);
 assert.equal(fabrica.observeInterfaces(recovered.state)[0].materialG,450);assert.deepEqual(recovered.state.links[0].cohesive.patches,world.links[0].cohesive.patches);
 const lot=fabrica.observeLineage(recovered.state).live.find(x=>x.bodyId==='ten-recovered');assert.ok(lot.complete&&!lot.admissibleSpare);assert.deepEqual(lot.rootGrams,{soil:100,water:50});
 assert.throws(()=>v.step(recovered.state,{...cmd,id:'ten-recover-twice',expectedRevision:recovered.state.revision}),/unrecovered dynamically damaged allocated patch required/);
 assert.deepEqual(v.audit(recovered.state).constituentG,v.audit(s).constituentG);assert.deepEqual(v.restore(v.checkpoint(recovered.state)),recovered.state);
 assert.deepEqual(v.audit(after.state).constituentG,v.audit(s).constituentG);assert.deepEqual(v.restore(v.checkpoint(after.state)),after.state);
 assert.equal(JSON.stringify(w),initial);assert.equal(JSON.stringify(s),snap);
});

test('RSL-02/03: repeated subcritical exposures accumulate fatigue once per physical duration and retain regional dissipation',async()=>{
 const {createCohesivePatches,evaluateCohesive,cohesiveEnergy}=await import('../cohaerentia.js');
 const a={id:'a',positionM:[0,0,0],orientation:[1,0,0,0],shape:{kind:'box',halfM:[.05,.05,.05]}},b={...a,id:'b',positionM:[.1,0,0]},points=[[-.05,-.05],[.05,-.05],[.05,.05],[-.05,.05]].map(([y,z])=>({pointM:[.05,y,z],depthM:0}));
 let l={id:'rsl',a:'a',b:'b',stiffnessNpm:1000,breakForceN:10,broken:false};
 l.cohesive=createCohesivePatches(a,b,points,[.05,0,0],[1,0,0],.01,l,{tangentialStiffnessRatio:.5,tangentialStrengthRatio:.5,damageOnset:.8,fatigue:{referenceLifeS:.1,exponent:1,enduranceUtilization:.1}});
 let loss=0;
 for(let i=0;i<10;i++){
  const moved={...b,positionM:[.105,0,0]},before=cohesiveEnergy(l,a,moved),kick=evaluateCohesive(l,a,moved);
  assert.deepEqual(kick.link,l);assert.equal(kick.fractureLossJ,0);
  const post=evaluateCohesive(kick.link,a,moved,.01);loss+=post.fractureLossJ;
  assert.ok(Math.abs(before-post.storedJ-post.fractureLossJ)<1e-12);l=post.link;
  const unloaded=evaluateCohesive(l,a,b,.01);assert.equal(unloaded.fractureLossJ,0);l=unloaded.link;
 }
 assert.ok(l.cohesive.patches.every(p=>Math.abs(p.damage-4/9)<1e-12&&p.fatigueState.overloadDamage===0&&p.fatigueState.samples===20&&Math.abs(p.fatigueState.loadedDurationS-.1)<1e-12));
 assert.ok(Math.abs(l.cohesive.patches.reduce((n,p)=>n+p.fatigueState.dissipatedJ,0)-loss)<1e-12);
 assert.ok(!l.broken&&loss>0);
});

test('RSL-02/03/08/09: native alternating loads accumulate persistent exposure independently of instrumentation and PRAXIS compares fatigue budgets',()=>{
 const c=cfg(0);c.supports=[];c.matter.registry.entries=c.matter.registry.entries.map(e=>e.id==='soil'?{...e,properties:{...e.properties,young:{value:2000,lower:2000,upper:2000,status:'estimated',source:'synthetic'},ruptureStress:{value:1000,lower:1000,upper:1000,status:'estimated',source:'synthetic'}}}:e);
 c.matter.slots.find(x=>x.id==='a').positionM=[0,.1,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,0,0];c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='b')),id:'right',positionM:[.1-1e-10,0,0]});c.bodies.push(b('right'));
 c.matter.actors[0].positionM=[0,.1,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];c.matter.slots.find(x=>x.id==='joint').positionM=[.05,0,0];c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='joint')),id:'ten-recovered'});
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s),step=(s,command)=>v.step(s,{...command,expectedRevision:s.revision}).state;
 let w=step(s,{id:'ten-earth',kind:'matter',operation:{kind:'excavate',actor:'agent',from:'soil',to:'mix',constituent:0,phase:'solid',grams:1000}});
 w=step(w,{id:'ten-water',kind:'matter',operation:{kind:'mix',actor:'agent',from:'water',to:'mix',constituent:1,phase:'liquid',grams:500}});
 w=step(w,{id:'ten-stock',kind:'matter',operation:{kind:'transfer-mixture',actor:'agent',from:'mix',to:'joint',grams:600}});
 w=step(w,{id:'ten-hold',kind:'funded-constrain',actor:'agent',body:'b',group:'ten-grip',constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02});
 const install={id:'ten-install',kind:'funded-bond',actor:'agent',a:'b',b:'right',linkId:'ten-link',materialSlot:'joint',areaM2:.005,thicknessM:.001,law:{dryFactor:.1,peakFactor:.5,wetFactor:.2,peakSaturation:.5},interfaceMode:'mixed-point-cohesion-v1',depositAllocation:'equal-area-grams-v1',cohesiveLaw:{tangentialStiffnessRatio:.5,tangentialStrengthRatio:.5,damageOnset:.95,fatigue:{referenceLifeS:.01,exponent:1,enduranceUtilization:0}}};
 w=step(w,install);const initial=JSON.stringify(w);
 const advance={kind:'advance',durationS:.00025,substeps:1,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[-1,0,0],torqueNm:[0,0,1]}],observeInterfaceLinks:['ten-link']};

 const budget={kind:'cohesive-fatigue-budget',linkId:'ten-link',maxExposureDamage:0,maxDissipatedJ:0,minActiveFraction:1};
 const program=loaded=>({version:1,maxDurationS:.004,maxCommands:16,maxTransitions:17,budgets:[{actorId:'agent',maxWorkUJ:100000}],entry:'tick0',nodes:[...Array.from({length:16},(_,i)=>({id:'tick'+i,kind:'native',command:{...advance,wrenches:loaded?[{actor:'agent',forceN:[i%2?.1:-.1,0,0],torqueNm:[0,0,i%2?.1:-.1]}]:[]},next:i===15?'done':'tick'+(i+1)})),{id:'done',kind:'finish',conditions:[]}]});
 const campaign={version:1,id:'rsl-exposure',maxWorkUJ:100000,maxDurationS:.004,objectives:[budget],candidates:[{id:'idle',program:program(false)},{id:'cycled',program:program(true)}]};
 // Even an initially touching resting grip may create numerical residual loads.
 // Compare exact native exposure and choose a threshold between measured trials
 // only in the test, not in the production admission logic.
 const run=pr=>dynamic.prepareMotus(w,{...pr,id:'rsl-trial',expectedRevision:w.revision});
 const active=run(program(true)),idle=run(program(false)),state=v.restore(active.checkpoint),rest=v.restore(idle.checkpoint);
 const exposure=fabrica.observeFatigueBudget(state,'ten-link'),quiet=fabrica.observeFatigueBudget(rest,'ten-link');
 assert.ok(exposure.active&&exposure.maxExposureDamage>quiet.maxExposureDamage&&exposure.dissipatedJ>0,JSON.stringify({exposure,quiet}));
 assert.ok(exposure.patches.every(p=>p.samples===16&&p.overloadDamage===0));
 const loss=active.receipt.stages.reduce((n,x)=>n+(x.receipt.result.fractureLossJ??0),0);assert.ok(Math.abs(loss-exposure.dissipatedJ)<1e-12);
 const silent=program(true);for(const n of silent.nodes)if(n.command)delete n.command.observeInterfaceLinks;
 const without=v.restore(run(silent).checkpoint);assert.deepEqual(without.links,state.links);assert.deepEqual(without.mechanics,state.mechanics);
 assert.deepEqual(fabrica.observeFatigueBudget(without,'ten-link'),exposure);
 campaign.objectives[0]={...budget,maxExposureDamage:(quiet.maxExposureDamage+exposure.maxExposureDamage)/2,maxDissipatedJ:1e9};
 const comparison=praxis.compare([{id:'native',world:w}],campaign);assert.deepEqual(comparison.results.map(x=>x.status),['effective','objective-unmet']);
 assert.deepEqual(v.audit(state).constituentG,v.audit(s).constituentG);assert.deepEqual(v.restore(v.checkpoint(state)),state);
 assert.equal(JSON.stringify(w),initial);assert.equal(JSON.stringify(s),snap);
});

function rslRecoveryFixture(){
 const c=cfg(0);c.supports=[];c.matter.registry.entries=c.matter.registry.entries.map(e=>e.id==='soil'?{...e,properties:{...e.properties,young:{value:2000,lower:2000,upper:2000,status:'estimated',source:'synthetic'},ruptureStress:{value:1000,lower:1000,upper:1000,status:'estimated',source:'synthetic'}}}:e);
 c.matter.slots.find(x=>x.id==='a').positionM=[0,.1,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,0,0];c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='b')),id:'right',positionM:[.1-1e-10,0,0]});c.bodies.push(b('right'));
 c.matter.actors[0].positionM=[0,.1,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];c.matter.slots.find(x=>x.id==='joint').positionM=[.05,0,0];c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='joint')),id:'ten-recovered',porosity:0},{...structuredClone(c.matter.slots.find(x=>x.id==='joint')),id:'rsl-bin',positionM:[.05,0,.2],porosity:0});
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s),step=(s,command)=>v.step(s,{...command,expectedRevision:s.revision}).state;
 let w=step(s,{id:'ten-earth',kind:'matter',operation:{kind:'excavate',actor:'agent',from:'soil',to:'mix',constituent:0,phase:'solid',grams:1000}});
 // Dry solid deposit: no liquid is introduced.
 w=step(w,{id:'ten-stock',kind:'matter',operation:{kind:'transfer-mixture',actor:'agent',from:'mix',to:'joint',grams:600}});
 w=step(w,{id:'ten-hold',kind:'funded-constrain',actor:'agent',body:'b',group:'ten-grip',constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02});
 const install={id:'ten-install',kind:'funded-bond',actor:'agent',a:'b',b:'right',linkId:'ten-link',materialSlot:'joint',areaM2:.005,thicknessM:.001,law:{dryFactor:.5,peakFactor:.5,wetFactor:.2,peakSaturation:.5},interfaceMode:'mixed-point-cohesion-v1',depositAllocation:'equal-area-grams-v1',cohesiveLaw:{tangentialStiffnessRatio:.5,tangentialStrengthRatio:.5,damageOnset:.2}};
 w=step(w,install);const initial=JSON.stringify(w);let world=w,partial=false,softened=false,dissipation=0;
 const advance={kind:'advance',durationS:.00025,substeps:1,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[-1,0,0],torqueNm:[0,0,1]}],observeInterfaceLinks:['ten-link']};

 const aligned=fabrica.observeCohesiveAlignment(w,'ten-link');assert.ok(aligned.maxGapM<1e-12&&aligned.contactPoints>=3&&aligned.maxSpeedMps===0);
 for(let i=0;i<160;i++){
  const out=v.step(world,{...advance,id:'ten-load-'+i,expectedRevision:world.revision}),loads=out.receipt.result.cohesiveLoads;
  world=out.state;dissipation+=out.receipt.result.fractureLossJ;
  softened||=loads.some(x=>x.patches.some(p=>p.damageAfter>0&&p.damageAfter<1));
  partial=loads.some(x=>x.patches.some(p=>p.failed)&&x.patches.some(p=>!p.broken));
  if(partial||world.links[0].broken)break;
 }
 const damage=fabrica.observeCohesiveDamage(world,'ten-link');
 assert.ok(softened&&partial&&dissipation>0,JSON.stringify(damage));
 assert.ok(damage.patches.some(p=>p.observedFailureRevision!==null)&&damage.patches.some(p=>!p.broken));
 assert.ok(Math.abs(damage.observedDissipationJ-dissipation)<1e-10);
 const after=v.step(world,{...advance,id:'ten-redistribute',expectedRevision:world.revision});
 const remaining=after.receipt.result.cohesiveLoads[0];assert.ok(remaining.patches.filter(p=>damage.patches[p.patchId].broken).every(p=>p.forceOnAN.every(x=>x===0)&&p.damageDissipationJ===0));
 assert.ok(remaining.patches.some(p=>!p.broken&&p.trialForceN>0));
 const failed=damage.patches.find(p=>p.broken),cmd={id:'ten-recover',kind:'recover-cohesive-deposit',actor:'agent',linkId:'ten-link',patchId:failed.patchId,to:'ten-recovered'};
 const recovered=v.step(world,{...cmd,expectedRevision:world.revision});assert.equal(recovered.receipt.result.grams,150);assert.equal(recovered.receipt.result.workUJ,1500);
 assert.deepEqual(recovered.state.mechanics.bodies,world.mechanics.bodies);assert.deepEqual(recovered.state.mechanics.grips,world.mechanics.grips);assert.equal(recovered.state.mechanics.timeS,world.mechanics.timeS);assert.deepEqual(recovered.state.matter.slots.find(x=>x.id==='ten-recovered').grams,[[150,0,0],z,z]);
 assert.equal(fabrica.observeInterfaces(recovered.state)[0].materialG,450);assert.deepEqual(recovered.state.links[0].cohesive.patches,world.links[0].cohesive.patches);
 const lot=fabrica.observeLineage(recovered.state).live.find(x=>x.bodyId==='ten-recovered');assert.ok(lot.complete&&!lot.admissibleSpare);assert.deepEqual(lot.rootGrams,{soil:150});
 assert.throws(()=>v.step(recovered.state,{...cmd,id:'ten-recover-twice',expectedRevision:recovered.state.revision}),/unrecovered dynamically damaged allocated patch required/);
 const alignment=fabrica.observeCohesiveAlignment(recovered.state,'ten-link');assert.ok(alignment.maxGapM>aligned.maxGapM);
 const goal={kind:'cohesive-alignment',linkId:'ten-link',maxGapM:alignment.maxGapM*.95,maxSpeedMps:100,maxAngularMomentumKgM2ps:1e9,minContactPoints:0,maxDepthM:.1};
 return {v,s,snap,step,w,initial,world,after,failed,recovered,alignment,goal};
}

test('RSL-04/05: dry ruptured deposit recovery, funded stock transport and exact-volume mechanical representation',()=>{
 const {v,s,snap,step,w,initial,world,after,failed,recovered,alignment,goal}=rslRecoveryFixture();
 const correction={kind:'correct-interface-alignment',actor:'agent',bodyId:'b',linkId:'ten-link',kpNPerM:2000,kdNsPerM:30,kpNmPerRad:10,kdNmsPerRad:.2,maxForceN:10,maxTorqueNm:2,durationS:.0005,substeps:2,iterations:48,skinM:.001,dominantWeight:.35,brakingHorizonS:.008};
 const plan={version:1,id:'rsl-align',expectedRevision:recovered.state.revision,maxDurationS:.032,maxCommands:64,maxTransitions:129,budgets:[{actorId:'agent',maxWorkUJ:1000000}],entry:'move',nodes:[{id:'move',kind:'primitive',primitive:correction,next:'check'},{id:'check',kind:'branch',condition:goal,yes:'done',no:'move'},{id:'done',kind:'finish',conditions:[goal]}]};
 let candidate;
 try{candidate=dynamic.prepareMotus(recovered.state,plan);}catch(e){
  if(e.diagnostic){
   const rows=e.diagnostic.branches.map(x=>{const m=x.observed.measured;return {revision:x.revision,passed:x.observed.passed,gapM:m?.maxGapM,speedMps:m?.maxRelativeAnchorSpeedMps,angleRad:m?.normalMisalignmentRad,areaM2:m?.projectedContactAreaM2,depthM:m?.maxDepthM,patches:m?.gaps.map(p=>({id:p.patchId,gap:p.gapM,rate:p.gapRateMps}))};});
   console.error('AEQ trajectory '+JSON.stringify({initialGapM:alignment.maxGapM,goalGapM:goal.maxGapM,rows,commands:e.diagnostic.stages.map(x=>x.command.wrenches),debits:e.diagnostic.debits}));
  }
  throw e;
 }
 const realigned=v.restore(candidate.checkpoint),endAlignment=fabrica.observeCohesiveAlignment(realigned,'ten-link');
 assert.ok(endAlignment.maxGapM<=goal.maxGapM&&candidate.receipt.physicalDurationS>0&&candidate.receipt.workUJ>0);
 assert.ok(candidate.receipt.stages.every(x=>x.command.kind==='advance'&&Math.hypot(...x.command.wrenches[0].forceN)<=10+1e-10&&Math.hypot(...x.command.wrenches[0].torqueNm)<=2+1e-10));
 assert.ok(realigned.links[0].cohesive.patches[failed.patchId].broken);assert.deepEqual(v.audit(realigned).constituentG,v.audit(s).constituentG);
 assert.deepEqual(v.restore(v.checkpoint(realigned)),realigned);
 const moved=step(recovered.state,{id:'rsl-transport',kind:'matter',operation:{kind:'transfer-mixture',actor:'agent',from:'ten-recovered',to:'rsl-bin',grams:150}});
 const volume=.15/2000,radiusM=Math.cbrt(volume*3/(4*Math.PI));
 const fragment=v.step(moved,{id:'rsl-represent',kind:'materialize-solid-stock',expectedRevision:moved.revision,actor:'agent',slotId:'rsl-bin',shape:{kind:'sphere',radiusM}});
 assert.ok(Math.abs(fragment.receipt.result.volumeM3-volume)<1e-12);assert.equal(fragment.receipt.result.massKg,.15);assert.equal(fragment.receipt.result.workUJ,1500);
 assert.equal(fragment.receipt.result.mechanicalPotentialIntroducedJ,0);assert.equal(fragment.state.mechanics.timeS,moved.mechanics.timeS);
 assert.deepEqual(fragment.state.mechanics.bodies.find(b=>b.id==='rsl-bin').positionM,[.05,0,.2]);assert.equal(fragment.state.mechanics.bodies.find(b=>b.id==='rsl-bin').massKg,.15);
 const provenance=fabrica.observeLineage(fragment.state).live.find(x=>x.bodyId==='rsl-bin');assert.deepEqual(provenance.rootGrams,{soil:150});assert.ok(provenance.complete&&!provenance.admissibleSpare&&provenance.damageSources.some(x=>x.startsWith('cohesive-rupture:')));
 assert.deepEqual(v.audit(fragment.state).constituentG,v.audit(s).constituentG);assert.deepEqual(v.restore(v.checkpoint(fragment.state)),fragment.state);
 assert.deepEqual(v.audit(recovered.state).constituentG,v.audit(s).constituentG);assert.deepEqual(v.restore(v.checkpoint(recovered.state)),recovered.state);
 assert.deepEqual(v.audit(after.state).constituentG,v.audit(s).constituentG);assert.deepEqual(v.restore(v.checkpoint(after.state)),after.state);
 assert.equal(JSON.stringify(w),initial);assert.equal(JSON.stringify(s),snap);
});

// FUNDAMENTA: ANGLE/ENERGIE/SYMETRIE/TEMPS — same-state, detached native probes.
test('RELATIO-01: interface response, directional nonlinearity and held-out predictions',()=>{
 const {v,recovered,alignment}=rslRecoveryFixture(),state=recovered.state,before=JSON.stringify(state),h=.0005;
 const scale=[10,10,10,2,2,2],zero=Array(6).fill(0),observe=s=>fabrica.observeCohesiveAlignment(s,'ten-link');
 const probe=(u,id)=>{
  assert.ok(Math.hypot(...u.slice(0,3))<=10&&Math.hypot(...u.slice(3))<=2);
  const r=v.step(state,{id:'relatio-probe-'+id,kind:'advance',expectedRevision:state.revision,durationS:h,substeps:2,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:u.slice(0,3),torqueNm:u.slice(3)}]}),o=observe(r.state);
  assert.deepEqual(v.audit(r.state).constituentG,v.audit(state).constituentG);
  return {u,y:o.gaps.flatMap(p=>[p.gapRateMps,...p.relativeVelocityMps]),gaps:o.gaps.map(p=>p.gapM),contact:o.contactPoints,broken:o.gaps.map(p=>p.broken),grips:r.state.mechanics.grips.map(g=>g.status)};
 };
 const baseline=probe(zero,'zero'),trials=[.001,.01,.1,1].map(eps=>{
  const pairs=scale.map((cap,i)=>{const a=zero.slice(),b=zero.slice();a[i]=eps*cap;b[i]=-a[i];return [probe(a,eps+'-p-'+i),probe(b,eps+'-m-'+i)];});
  const j=baseline.y.map((_,k)=>pairs.map(([a,b],i)=>(a.y[k]-b.y[k])/(2*eps*scale[i]*h)));
  const slopes=baseline.y.map((_,k)=>pairs.map(([a,b],i)=>[(a.y[k]-baseline.y[k])/(eps*scale[i]*h),(baseline.y[k]-b.y[k])/(eps*scale[i]*h)]));
  return {eps,j,slopes,pairs};
 });
 // The first row for patch 1 is its signed gap rate; forces are near-linear,
 // but the measured Z-torque slopes change with the perturbation amplitude.
 assert.ok(trials.every(t=>t.j.flat().every(Number.isFinite)));
 assert.ok(trials[0].j[4][0]<0&&trials[0].j[4][1]>0&&trials[0].j[4][5]>0);
 assert.ok(Math.abs(trials[0].j[4][0]-trials[2].j[4][0])<1e-4);
 assert.ok(Math.abs(trials[0].j[4][5]-trials[2].j[4][5])>.1);
 const commands=[[.05,-.03,0,0,0,-.004],[.5,-.4,.03,.004,-.006,-.03],[5,-4,0,0,0,-.1],[8,-4,0,0,0,.1],[0,0,0,0,.02,0]];
 const validation=commands.map((u,i)=>{
  const actual=probe(u,'held-'+i),predicted=alignment.gaps.map((_,k)=>baseline.y[k*4]+h*trials[0].j[k*4].reduce((a,b,j)=>a+b*u[j],0));
  const errorMps=Math.max(...predicted.map((x,k)=>Math.abs(x-actual.y[k*4])));return {u,actual:actual.y.filter((_,k)=>k%4===0),predicted,errorMps};
 });
 assert.ok(validation[0].errorMps<1e-8);assert.ok(validation.every(x=>Number.isFinite(x.errorMps)));
 assert.equal(JSON.stringify(state),before);
 console.log('RELATIO response '+JSON.stringify({initialGapM:alignment.maxGapM,baseline,trials,validation}));
});

// FUNDAMENTA: PERTE/SYMETRIE/ENERGIE/TEMPS — geometric closure is not repair.
test('RELATIO-02: zero-wrench damage and bounded finite-horizon counterexample',()=>{
 const {v,recovered,goal}=rslRecoveryFixture(),state=recovered.state,before=JSON.stringify(state),start=state.matter.actors[0].spentUJ;
 const trajectory=(name,sequence)=>{
  let s=state;const rows=[];
  for(let k=0;k<64;k++){
   const u=sequence[Math.floor(k*sequence.length/64)];assert.ok(Math.hypot(...u.slice(0,3))<=10&&Math.hypot(...u.slice(3))<=2);
   const r=v.step(s,{id:'relatio-'+name+'-'+k,kind:'advance',expectedRevision:s.revision,durationS:.0005,substeps:2,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:u.slice(0,3),torqueNm:u.slice(3)}],observeInterfaceLinks:s.links.find(l=>l.id==='ten-link').broken?[]:['ten-link']});s=r.state;
   const o=fabrica.observeCohesiveAlignment(s,'ten-link'),workUJ=s.matter.actors[0].spentUJ-start;
   assert.ok(workUJ>=0&&workUJ<=1000000);rows.push({gapM:o.maxGapM,broken:o.gaps.map(p=>p.broken),workUJ,fractureLossJ:r.receipt.result.fractureLossJ,grips:s.mechanics.grips.map(g=>g.status)});
  }
  assert.ok(Math.abs(s.mechanics.timeS-state.mechanics.timeS-.032)<1e-12);assert.deepEqual(v.audit(s).constituentG,v.audit(state).constituentG);assert.deepEqual(v.restore(v.checkpoint(s)),s);
  return {name,sequence,rows};
 };
 const force=[9.999999999*Math.cos(-.55),9.999999999*Math.sin(-.55),0],w=t=>[...force,0,0,t];
 const zero=trajectory('zero',[[0,0,0,0,0,0]]),best=trajectory('four',[w(-.1),w(-.1),w(0),w(.1)]);
 assert.equal(zero.rows.findIndex(r=>r.broken.filter(Boolean).length>1),1);assert.equal(zero.rows.findIndex(r=>r.broken.every(Boolean)),3);
 assert.ok(best.rows.at(-1).gapM<zero.rows.at(-1).gapM);assert.ok(best.rows.at(-1).gapM>goal.maxGapM);
 assert.ok(best.rows.at(-1).broken.every(Boolean));assert.equal(JSON.stringify(state),before);
 console.log('RELATIO damage '+JSON.stringify({goal,zero,best}));
});

// FUNDAMENTA: ANGLE/ENERGIE/SYMETRIE/PERTE/TEMPS — finite damage-aware search.
test('RELATIO-03: early damage under constant and state-dependent admissible commands',()=>{
 const {v,recovered,goal}=rslRecoveryFixture(),state=recovered.state,before=JSON.stringify(state),start=state.matter.actors[0].spentUJ,h=.0005;
 const cmds=[Array(6).fill(0)];for(let i=0;i<8;i++){const a=i*Math.PI/4;for(const t of [-2,0,2])cmds.push([9.999999999*Math.cos(a),9.999999999*Math.sin(a),0,0,0,t]);}
 for(const t of [-2,2])cmds.push([0,0,0,0,0,t]);
 const observe=s=>{const a=fabrica.observeCohesiveAlignment(s,'ten-link'),d=fabrica.observeCohesiveDamage(s,'ten-link');return {gapM:a.maxGapM,rateMps:a.gaps[1].gapRateMps,broken:d.patches.filter(p=>p.broken).length,damage:d.patches.map(p=>p.damage),workUJ:s.matter.actors[0].spentUJ-start};};
 const advance=(s,u,id)=>{assert.ok(Math.hypot(...u.slice(0,3))<=10&&Math.hypot(...u.slice(3))<=2);const next=v.step(s,{id:'relatio-early-'+id,kind:'advance',expectedRevision:s.revision,durationS:h,substeps:2,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:u.slice(0,3),torqueNm:u.slice(3)}]}).state;
  const row=observe(next);assert.ok(row.workUJ>=0&&row.workUJ<=1000000);return {next,row};};
 const initial=observe(state),trials=cmds.map((u,i)=>{let s=state;const rows=[];for(let k=0;k<4;k++){const r=advance(s,u,i+'-'+k);s=r.next;rows.push(r.row);}assert.deepEqual(v.audit(s).constituentG,v.audit(state).constituentG);return {u,rows};});
 const score=r=>[r.broken,r.damage.reduce((a,b)=>a+b,0),r.gapM,r.workUJ];
 const compare=(a,b)=>{const x=score(a.row),y=score(b.row);for(let i=0;i<x.length;i++)if(x[i]!==y[i])return x[i]-y[i];return a.i-b.i;};
 let s=state;const adaptive=[];for(let k=0;k<4;k++){const options=cmds.map((u,i)=>({...advance(s,u,'adapt-'+k+'-'+i),i})).sort(compare),best=options[0];s=best.next;adaptive.push({u:cmds[best.i],...best.row});}
 assert.equal(initial.broken,1);assert.equal(trials.length,27);
 assert.ok(trials.every(t=>t.rows.map(r=>r.broken).join(',')==='1,3,3,4'));
 assert.deepEqual(adaptive.map(r=>r.broken),[1,3,3,4]);
 assert.ok(trials.every(t=>t.rows.every(r=>r.gapM>goal.maxGapM)));assert.ok(adaptive.every(r=>r.gapM>goal.maxGapM));
 assert.deepEqual(v.audit(s).constituentG,v.audit(state).constituentG);assert.deepEqual(v.restore(v.checkpoint(s)),s);assert.equal(JSON.stringify(state),before);
 console.log('RELATIO early '+JSON.stringify({initial,trials,adaptive,goal}));
});

test('STB-01: CONTACTUS observations and replay-bound rejection on native damaged interface',()=>{
 const c=cfg(0);c.supports=[];c.matter.registry.entries=c.matter.registry.entries.map(e=>e.id==='soil'?{...e,properties:{...e.properties,young:{value:2000,lower:2000,upper:2000,status:'estimated',source:'synthetic'},ruptureStress:{value:1000,lower:1000,upper:1000,status:'estimated',source:'synthetic'}}}:e);
 c.matter.slots.find(x=>x.id==='a').positionM=[0,.1,0];c.matter.slots.find(x=>x.id==='b').positionM=[0,0,0];c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='b')),id:'right',positionM:[.1-1e-10,0,0]});c.bodies.push(b('right'));
 c.matter.actors[0].positionM=[0,.1,0];c.actorBindings=[{actorId:'agent',bodyId:'a'}];c.matter.slots.find(x=>x.id==='joint').positionM=[.05,0,0];c.matter.slots.push({...structuredClone(c.matter.slots.find(x=>x.id==='joint')),id:'ten-recovered',porosity:0},{...structuredClone(c.matter.slots.find(x=>x.id==='joint')),id:'rsl-bin',positionM:[.05,0,.2],porosity:0});
 const v=cinematicaPhysicalWorldPort,s=v.create(c),snap=JSON.stringify(s),step=(s,command)=>v.step(s,{...command,expectedRevision:s.revision}).state;
 let w=step(s,{id:'ten-earth',kind:'matter',operation:{kind:'excavate',actor:'agent',from:'soil',to:'mix',constituent:0,phase:'solid',grams:1000}});
 // Dry solid deposit: no liquid is introduced.
 w=step(w,{id:'ten-stock',kind:'matter',operation:{kind:'transfer-mixture',actor:'agent',from:'mix',to:'joint',grams:600}});
 w=step(w,{id:'ten-hold',kind:'funded-constrain',actor:'agent',body:'b',group:'ten-grip',constraintKind:'grip',contactIndices:[0,1,2,3],preloadN:100,maxForceN:100,maxTorqueNm:10,releaseDistanceM:.02});
 const install={id:'ten-install',kind:'funded-bond',actor:'agent',a:'b',b:'right',linkId:'ten-link',materialSlot:'joint',areaM2:.005,thicknessM:.001,law:{dryFactor:.5,peakFactor:.5,wetFactor:.2,peakSaturation:.5},interfaceMode:'mixed-point-cohesion-v1',depositAllocation:'equal-area-grams-v1',cohesiveLaw:{tangentialStiffnessRatio:.5,tangentialStrengthRatio:.5,damageOnset:.2}};
 w=step(w,install);const initial=JSON.stringify(w);let world=w,partial=false,softened=false,dissipation=0;
 const advance={kind:'advance',durationS:.00025,substeps:1,iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:[-1,0,0],torqueNm:[0,0,1]}],observeInterfaceLinks:['ten-link']};

 const aligned=fabrica.observeCohesiveAlignment(w,'ten-link');assert.ok(aligned.maxGapM<1e-12&&aligned.contactPoints>=3&&aligned.maxSpeedMps===0);
 for(let i=0;i<160;i++){
  const out=v.step(world,{...advance,id:'ten-load-'+i,expectedRevision:world.revision}),loads=out.receipt.result.cohesiveLoads;
  world=out.state;dissipation+=out.receipt.result.fractureLossJ;
  softened||=loads.some(x=>x.patches.some(p=>p.damageAfter>0&&p.damageAfter<1));
  partial=loads.some(x=>x.patches.some(p=>p.failed)&&x.patches.some(p=>!p.broken));
  if(partial||world.links[0].broken)break;
 }
 const damage=fabrica.observeCohesiveDamage(world,'ten-link');
 assert.ok(softened&&partial&&dissipation>0,JSON.stringify(damage));
 assert.ok(damage.patches.some(p=>p.observedFailureRevision!==null)&&damage.patches.some(p=>!p.broken));
 assert.ok(Math.abs(damage.observedDissipationJ-dissipation)<1e-10);

 const policy={linkId:'ten-link',actorId:'agent',maxGapM:1e-12,maxRelativeAnchorSpeedMps:1e-12,maxNormalMisalignmentRad:1e-6,minProjectedContactAreaM2:1e-6,maxDepthM:.001,maxResidualStoredJ:1};
 const before=JSON.stringify(world);
 const atRest=reconstructionStabilityPort.observeContact(w,policy);
 assert.equal(atRest.checks.damaged,false);assert.equal(atRest.instantaneousCandidate,false);
 assert.ok(atRest.observation.gaps.every(p=>p.relativeSpeedMps===0));
 const damaged=reconstructionStabilityPort.observeContact(world,policy);
 assert.equal(damaged.checks.damaged,true);assert.equal(damaged.checks.gap,false);assert.equal(damaged.instantaneousCandidate,false);
 assert.ok(damaged.observation.gaps.every(p=>Number.isFinite(p.relativeSpeedMps)));
 const temporal={fromRevision:w.revision,minDurationS:.00025,maxSampleIntervalS:.00025,minSamples:1,contact:policy};
 const witness=reconstructionStabilityPort.observeStability(world,temporal);
 assert.equal(witness.qualified,false);assert.equal(witness.durationS,0);assert.equal(witness.revision,world.revision);
 assert.equal(witness.trace.length,world.revision-w.revision);
 assert.deepEqual(reconstructionStabilityPort.observeStability(v.restore(v.checkpoint(world)),temporal),witness);
 assert.equal(JSON.stringify(world),before);
 assert.throws(()=>reconstructionStabilityPort.observeStability(world,{...temporal,maxSampleIntervalS:0}),/temporal policy/);
});

// FUNDAMENTA: ANGLE/ENERGIE/SYMETRIE/PERTE/TEMPS — prevention is not repair.
test('ANTICIPATIO-01: native loading chronology, finite prevention and post-command hold',()=>{
 const {v,w,recovered,goal}=rslRecoveryFixture(),before=JSON.stringify(w),recoveryBefore=JSON.stringify(recovered.state),h=.0005;
 const zero=[0,0,0,0,0,0],load=[-1,0,0,0,0,1],correct=[8,-6,0,0,0,0];
 const observe=s=>{const a=fabrica.observeCohesiveAlignment(s,'ten-link'),d=fabrica.observeCohesiveDamage(s,'ten-link');return {gap:a.maxGapM,damage:Math.max(...d.patches.map(p=>p.damage)),broken:d.patches.filter(p=>p.broken).length,activeAreaM2:d.activeAreaM2};};
 const advance=(s,u,id,dt=h)=>{assert.ok(Math.hypot(...u.slice(0,3))<=10&&Math.hypot(...u.slice(3))<=2);return v.step(s,{id,kind:'advance',expectedRevision:s.revision,durationS:dt,substeps:Math.round(dt/.00025),iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:u.slice(0,3),torqueNm:u.slice(3)}]}).state;};
 const states=[w],loading=[observe(w)];for(let i=0;i<92;i++){const next=advance(states.at(-1),load,'anti-qual-load-'+i,.00025);states.push(next);loading.push(observe(next));}
 assert.equal(loading.findIndex(o=>o.broken>0),92);assert.equal(loading[40].damage,0);assert.ok(loading[50].damage>0);assert.equal(loading[92].broken,1);assert.equal(loading[92].gap,goal.maxGapM/.95);
 // The mixed-mode threshold reduces to a sphere only for this equal-ratio fixture.
 const l=w.links.find(l=>l.id==='ten-link');assert.equal(l.cohesive.law.tangentialStiffnessRatio,l.cohesive.law.tangentialStrengthRatio);assert.ok(l.cohesive.patches.every(p=>Math.abs(p.breakForceN/p.stiffnessNpm-.0005)<1e-14));
 const forecast=idx=>{const a=fabrica.observeCohesiveAlignment(states[idx],'ten-link');const times=a.gaps.filter(p=>!p.broken).map(p=>{const d=p.pointBM.map((x,i)=>x-p.pointAM[i]),v=p.relativeVelocityMps,A=v.reduce((n,x)=>n+x*x,0),B=d.reduce((n,x,i)=>n+x*v[i],0),C=d.reduce((n,x)=>n+x*x,0)-.0005**2;return A===0?Infinity:(-B+Math.sqrt(B*B-A*C))/A;});return Math.min(...times);};
 const forecasts=[40,60,80,91].map(i=>({i,predictedS:forecast(i),actualS:(92-i)*.00025}));assert.ok(forecasts.every(x=>Number.isFinite(x.predictedS)&&x.predictedS>0));
 const run=(initial,u,id)=>{let s=initial,fail=null,rows=[],debit=initial.matter.actors[0].spentUJ;for(let i=0;i<64;i++){s=advance(s,u,id+'-'+i);const o=observe(s);rows.push(o);assert.ok(s.matter.actors[0].spentUJ-debit>=0&&s.matter.actors[0].spentUJ-debit<=1000000);if(o.broken>observe(initial).broken){fail=i+1;break;}}assert.deepEqual(v.audit(s).constituentG,v.audit(initial).constituentG);assert.deepEqual(v.restore(v.checkpoint(s)),s);return {s,fail,end:rows.at(-1),steps:rows.length,workUJ:s.matter.actors[0].spentUJ-debit};};
 const stopped=run(states[4],zero,'anti-qual-stop-early'),lateStop=run(states[40],zero,'anti-qual-stop-late'),early=run(states[50],correct,'anti-qual-prevent-early'),last=run(states[70],correct,'anti-qual-prevent-last'),late=run(states[71],correct,'anti-qual-prevent-late');
 assert.equal(stopped.fail,null);assert.equal(stopped.end.damage,0);assert.equal(lateStop.fail,45);
 assert.equal(early.fail,null);assert.equal(last.fail,null);assert.ok(last.end.damage>.98);assert.equal(late.fail,19);
 const hold=run(last.s,zero,'anti-qual-hold');assert.equal(hold.fail,8);assert.equal(hold.end.broken,4);
 const original=run(recovered.state,correct,'anti-qual-original');assert.notEqual(original.fail,null);assert.equal(JSON.stringify(w),before);assert.equal(JSON.stringify(recovered.state),recoveryBefore);
 const report=({s,...r})=>r;console.log('ANTICIPATIO '+JSON.stringify({forecasts,stopped:report(stopped),lateStop:report(lateStop),early:report(early),last:report(last),late:report(late),hold:report(hold),original:report(original)}));
});

// FUNDAMENTA: ANGLE/ENERGIE/SYMETRIE/PERTE/TEMPS — finite survival after release.
test('STABILIS-01: two-phase preventive braking and 128 ms unforced hold',()=>{
 const {v,w}=rslRecoveryFixture(),before=JSON.stringify(w),zero=[0,0,0,0,0,0],load=[-1,0,0,0,0,1],push=[8,-6,0,0,0,0],brake=[-4,3,0,0,0,0];
 const observe=s=>{const a=fabrica.observeCohesiveAlignment(s,'ten-link'),d=fabrica.observeCohesiveDamage(s,'ten-link');return {gapM:a.maxGapM,speedMps:a.maxRelativeAnchorSpeedMps,damage:Math.max(...d.patches.map(p=>p.damage)),broken:d.patches.filter(p=>p.broken).length,activeAreaM2:d.activeAreaM2,grips:s.mechanics.grips.filter(g=>g.status==='active').length};};
 const advance=(s,u,id,dt=.0005)=>{assert.ok(Math.hypot(...u.slice(0,3))<=10&&Math.hypot(...u.slice(3))<=2);return v.step(s,{id,kind:'advance',expectedRevision:s.revision,durationS:dt,substeps:Math.round(dt/.00025),iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:u.slice(0,3),torqueNm:u.slice(3)}]});};
 let initial=w;for(let i=0;i<50;i++)initial=advance(initial,load,'stabilis-load-'+i,.00025).state;
 const start=observe(initial),initialBefore=JSON.stringify(initial),initialDebit=initial.matter.actors[0].spentUJ;assert.equal(start.broken,0);assert.ok(start.damage>0);
 const run=(name,second,holdSteps)=>{let s=initial,peakGapM=0,holdPeakGapM=0,firstBreak=null;const ledger={energyChangeJ:0,fractureLossJ:0,splitResidualJ:0,externalChangeJ:0,projectionChangeJ:0,impulseChangeJ:0,freeDriftJ:0};
  const step=(u,i)=>{const r=advance(s,u,'stabilis-'+name+'-'+i);s=r.state;for(const k of Object.keys(ledger)){assert.ok(Number.isFinite(r.receipt.result[k]));ledger[k]+=r.receipt.result[k];}assert.ok(s.matter.actors[0].spentUJ-initialDebit>=0&&s.matter.actors[0].spentUJ-initialDebit<=1000000);return observe(s);};
  for(let i=0;i<64;i++){const o=step(i<32?push:second,i);assert.equal(o.broken,0);assert.equal(o.grips,4);peakGapM=Math.max(peakGapM,o.gapM);}
  const terminal=observe(s),controlDebit=s.matter.actors[0].spentUJ-initialDebit;holdPeakGapM=terminal.gapM;let completedHoldSteps=0;
  for(let i=0;i<holdSteps;i++){const o=step(zero,64+i);completedHoldSteps++;holdPeakGapM=Math.max(holdPeakGapM,o.gapM);if(o.broken){firstBreak=i+1;break;}assert.equal(o.grips,4);}
  const final=observe(s);assert.deepEqual(v.audit(s).constituentG,v.audit(initial).constituentG);assert.deepEqual(v.restore(v.checkpoint(s)),s);
  return {terminal,final,peakGapM,holdPeakGapM,completedHoldSteps,firstBreak,controlDebit,holdDebit:s.matter.actors[0].spentUJ-initialDebit-controlDebit,ledger};
 };
 const constant=run('constant',push,64),twoPhase=run('two-phase',brake,256);
 assert.equal(constant.firstBreak,20);assert.equal(twoPhase.firstBreak,null);assert.equal(twoPhase.completedHoldSteps,256);
 assert.equal(twoPhase.final.broken,0);assert.equal(twoPhase.final.damage,twoPhase.terminal.damage);assert.equal(twoPhase.final.activeAreaM2,start.activeAreaM2);assert.equal(twoPhase.final.grips,4);
 assert.ok(twoPhase.terminal.speedMps<.0002&&constant.terminal.speedMps>.02);assert.ok(twoPhase.holdPeakGapM<.00015);assert.equal(twoPhase.holdDebit,0);assert.ok(twoPhase.controlDebit<constant.controlDebit);
 assert.equal(JSON.stringify(initial),initialBefore);assert.equal(JSON.stringify(w),before);
 console.log('STABILIS '+JSON.stringify({start,constant,twoPhase}));
});

import {observeCollectiveRigidMotion} from '../rigid-contact.js';
test('CONCORDANTIA-01: native STABILIS decomposition',()=>{
 const {v,w,recovered}=rslRecoveryFixture();
 const observe=s=>{const r=observeCollectiveRigidMotion(s.mechanics.bodies.filter(b=>!b.fixed));const a=fabrica.observeCohesiveAlignment(s,'ten-link');const d=fabrica.observeCohesiveDamage(s,'ten-link');assert.ok(Math.abs(r.energyResidualJ)<1e-12);assert.ok(Math.hypot(...r.residualAngularMomentumKgM2ps)<1e-12);return {translationJ:r.collectiveTranslationJ,rotationJ:r.collectiveRotationJ,relativeJ:r.relativeKineticJ,totalJ:r.totalKineticJ,omega:r.angularRadps,maxSpeedMps:a.maxRelativeAnchorSpeedMps,gapM:a.maxGapM,damage:Math.max(...d.patches.map(p=>p.damage)),broken:d.patches.filter(p=>p.broken).length};};
 const adv=(s,u,id,dt=.0005)=>v.step(s,{id,kind:'advance',expectedRevision:s.revision,durationS:dt,substeps:Math.round(dt/.00025),iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:u.slice(0,3),torqueNm:u.slice(3)}]}).state;
 let start=w;for(let i=0;i<50;i++)start=adv(start,[-1,0,0,0,0,1],'dc-load-'+i,.00025);
 const run=(name,brake,hold)=>{let s=start;for(let i=0;i<64;i++)s=adv(s,i<32||!brake?[8,-6,0,0,0,0]:[-4,3,0,0,0,0],name+'-ctrl-'+i);const terminal=observe(s);let n=0;for(;n<hold;n++){s=adv(s,[0,0,0,0,0,0],name+'-hold-'+n);if(observe(s).broken){n++;break;}}assert.deepEqual(v.audit(s).constituentG,v.audit(start).constituentG);return {terminal,final:observe(s),holdSteps:n};};
 const constant=run('dc-constant',false,256),two=run('dc-two',true,256);assert.equal(constant.holdSteps,20);assert.equal(two.holdSteps,256);assert.equal(two.final.broken,0);assert.ok(two.terminal.relativeJ<constant.terminal.relativeJ);console.log('DECOMPOSITION '+JSON.stringify({start:observe(start),recovered:observe(recovered.state),constant,two}));
});

import {observeConstraintCompatibleMotion,articulatedJointFrame} from '../rigid-contact.js';
test('COMPATIBILITAS-01: native grip and cohesive gap-rate diagnostic',()=>{
 const {v,w,recovered}=rslRecoveryFixture(),axes=[[1,0,0],[0,1,0],[0,0,1]];
 const observe=s=>{
  const before=JSON.stringify(s),bs=s.mechanics.bodies,ids=new Map(bs.map(b=>[b.id,b])),link=s.links.find(l=>l.id==='ten-link');
  const gripRows=s.mechanics.grips.filter(g=>g.status==='active').flatMap(g=>{
   const f=articulatedJointFrame(ids.get(g.a),ids.get(g.b),{anchorALocalM:g.anchorALocalM,anchorBLocalM:g.anchorBLocalM});
   return axes.map(direction=>({kind:'point',a:g.a,b:g.b,pointM:f.pointM,direction}));
  });
  const gaps=fabrica.observeCohesiveAlignment(s,link.id).gaps.filter(p=>!p.broken&&p.gapM>1e-12);
  const gapRows=gaps.map(p=>({kind:'point',a:link.a,b:link.b,pointM:p.pointAM.map((x,i)=>(x+p.pointBM[i])/2),direction:p.pointBM.map((x,i)=>(x-p.pointAM[i])/p.gapM)}));
  const grip=observeConstraintCompatibleMotion(bs,gripRows),combined=observeConstraintCompatibleMotion(bs,[...gripRows,...gapRows]);
  gaps.forEach((p,i)=>assert.ok(Math.abs(combined.rates[gripRows.length+i].before-p.gapRateMps)<1e-10));
  assert.ok(combined.incompatibleKineticJ+1e-12>=grip.incompatibleKineticJ);assert.equal(JSON.stringify(s),before);
  return {gripRank:grip.rank,combinedRank:combined.rank,dof:combined.accessibleDof,gripJ:grip.incompatibleKineticJ,combinedJ:combined.incompatibleKineticJ,compatibleJ:combined.compatibleKineticJ,residualJ:combined.energyResidualJ,maxResidual:combined.maxNormalizedResidual,gapRates:gaps.map(p=>p.gapRateMps),impulses:combined.bodies.map(b=>({id:b.id,linearImpulseNs:b.linearImpulseNs,angularImpulseKgM2ps:b.angularImpulseKgM2ps}))};
 };
 const adv=(s,u,id,dt=.0005)=>v.step(s,{id,kind:'advance',expectedRevision:s.revision,durationS:dt,substeps:Math.round(dt/.00025),iterations:48,skinM:.001,wrenches:[{actor:'agent',forceN:u.slice(0,3),torqueNm:u.slice(3)}]}).state;
 let start=w;for(let i=0;i<50;i++)start=adv(start,[-1,0,0,0,0,1],'compat-load-'+i,.00025);
 const run=(name,brake)=>{let s=start;for(let i=0;i<64;i++)s=adv(s,i<32||!brake?[8,-6,0,0,0,0]:[-4,3,0,0,0,0],name+'-'+i);assert.deepEqual(v.audit(s).constituentG,v.audit(start).constituentG);return observe(s);};
 const initial=observe(start),damaged=observe(recovered.state),constant=run('compat-constant',false),twoPhase=run('compat-two',true);
 assert.equal(initial.gripRank,6);assert.ok(damaged.combinedJ>0);assert.ok(twoPhase.combinedJ<constant.combinedJ);console.log('COMPATIBILITAS '+JSON.stringify({initial,damaged,constant,twoPhase}));
});
