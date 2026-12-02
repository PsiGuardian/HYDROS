import test from 'node:test';
import assert from 'node:assert/strict';
import {HydrosMaterials,cinematicaPhysicalWorldPort as pw,physicalObservationPortV5 as obs,observeMechanicalAnatomy,physicalCompositionPort as composition,dynamicCompositionPort as dynamic} from '../index.js';
import {createArticulatioFixture} from '../examples/articulatio-fixture.js';
import {prepareWorldLocomotion,advanceNavigationFrame} from '../world-locomotion.js';
const z=[0,0,0];
function fixture(withObject=false,admission=false,growthStock=false,condensed=false){
 const f=createArticulatioFixture({aequilibrium:{stanceYawScale:.25}}),m=f.event.mechanics,reg=new HydrosMaterials(),mobile=m.bodies.filter(b=>!b.fixed);
 // Exact density for each integral-gram material segment.
 for(const b of mobile){const volume=8*b.shape.halfM.reduce((a,x)=>a*x,1);reg.registerSubstance({id:b.id,revision:1,properties:{density:{value:b.massKg/volume,status:'estimated',source:'synthetic'}},provenance:{kind:'test',source:'synthetic'}});}
 if(withObject){reg.registerSubstance({id:'object',revision:1,properties:{density:{value:2000,status:'estimated',source:'synthetic'}},provenance:{kind:'test',source:'synthetic'}});}
 const materials=mobile.map(b=>({ref:{id:b.id,revision:1},latentUJPerG:null}));
 const slots=mobile.map((b,i)=>({id:b.id,kind:'bulk',positionM:b.positionM,grams:mobile.map((_,j)=>i===j?[b.massKg*1000,0,0]:z),porosity:0,areaM2:1,capacityM3:1}));
 if(withObject){materials.push({ref:{id:'object',revision:1},latentUJPerG:null});for(const s of slots)s.grams.push(z);slots.push({id:'object',kind:'bulk',positionM:[.3,.875,0],grams:mobile.map(()=>z).concat([[2000,0,0]]),porosity:0,areaM2:1,capacityM3:1});}
 if(growthStock){const pi=mobile.findIndex(b=>b.id==='pelvis');slots.push({id:'growth-stock',kind:'bulk',positionM:[.3,.875,0],grams:materials.map((_,j)=>j===pi?[200,0,0]:[0,0,0]),porosity:0,areaM2:1,capacityM3:1});}
 const cfg={...(condensed?{materialModel:'condensed-rigid-v1'}:{}),matter:{registry:reg.snapshot(),materials,slots,actors:[{id:'agent',positionM:mobile.find(b=>b.id==='pelvis').positionM,reachM:2,forceN:400,gripN:200,gripFriction:1,torqueNm:100,workUJ:5e10}],heatUJ:1e13,gravityMps2:10,handlingUJPerG:10,excavationUJPerG:100,compactionPa:100},bodies:withObject?[...mobile,{id:'object',shape:{kind:'box',halfM:[.05,.05,.05]},velocityMps:z,angularMomentum:z,orientation:[1,0,0,0],friction:1,restitution:0}]:mobile,supports:m.bodies.filter(b=>b.fixed),actorBindings:[{actorId:'agent',bodyId:'pelvis'}],actorSegments:mobile.filter(b=>b.id!=='pelvis').map(b=>({actorId:'agent',bodyId:b.id}))};
 if(growthStock)cfg.bodies.push({id:'growth-stock',shape:{kind:'box',halfM:[.05,.125,.1875]},velocityMps:z,angularMomentum:z,orientation:[1,0,0,0],friction:1,restitution:0});
 if(admission){cfg.bodies=cfg.bodies.filter(b=>!mobile.some(m=>m.id===b.id));cfg.actorBindings=[];cfg.actorSegments=[];}
 let s=pw.create(cfg);const command=(id,kind,rest)=>{s=pw.step(s,{id,kind,expectedRevision:s.revision,...rest}).state;};
 if(admission){command('admit-biped','admit-anatomy',{actor:'agent',primaryBodyId:'pelvis',segments:mobile.map(b=>({id:b.id,shape:b.shape,orientation:b.orientation,friction:b.friction,restitution:b.restitution})),joints:m.joints.map(j=>({id:j.id,a:j.a,b:j.b,kind:j.kind,contactIndex:'centroid',axisWorld:j.axisALocal,min:j.min,max:j.max,limitTolerance:j.limitTolerance,maxAxisErrorRad:j.maxAxisErrorRad,maxGapM:j.maxGapM,maxForceN:j.maxForceN,maxTorqueNm:j.maxTorqueNm,maxMotorEffort:j.maxMotorEffort})),controller:{profile:f.event.profile,config:f.config}});return {s,profile:f.event.profile,config:f.config};}
 for(const j of m.joints)command(j.id,'attach-joint',{actor:'agent',a:j.a,b:j.b,jointId:j.id,jointKind:j.kind,contactIndex:'centroid',axisWorld:j.axisALocal,min:j.min,max:j.max,limitTolerance:j.limitTolerance,maxAxisErrorRad:j.maxAxisErrorRad,maxGapM:j.maxGapM,maxForceN:j.maxForceN,maxTorqueNm:j.maxTorqueNm,maxMotorEffort:j.maxMotorEffort});
 return {s,profile:f.event.profile,config:f.config};
}
test('HC: one physical world and journaled bilateral controller, no duplicate mechanics',()=>{
 const {s,profile,config}=fixture(),before=JSON.stringify(s),a=pw.step(s,{id:'bind',kind:'bind-locomotion',expectedRevision:s.revision,actor:'agent',profile,config});
 assert.equal(JSON.stringify(s),before);assert.equal(observeMechanicalAnatomy(a.state,'agent').bodyIds.length,9);
 assert.ok(!('mechanics' in a.state.locomotion[0].controller.event));
 const cmd={id:'go',kind:'advance',expectedRevision:a.state.revision,durationS:profile.sampleS,substeps:profile.actuationSteps,iterations:profile.iterations,skinM:profile.skinM,equilibrium:{gain:.1,maxLinearMps:.25,maxAngularRadps:2}};
 const b=pw.step(a.state,cmd);assert.equal(b.state.locomotion[0].controller.event.tick,1);assert.equal(b.receipt.result.locomotion.length,1);assert.ok(Math.hypot(...b.receipt.result.locomotion[0].momentumResidualKgMps)<1e-7);
 assert.deepEqual(pw.restore(pw.checkpoint(b.state)),b.state);assert.ok(pw.step(b.state,cmd).retry);
 const c=pw.step(b.state,{id:'unbind',kind:'unbind-locomotion',expectedRevision:b.state.revision,actor:'agent'});assert.equal(c.state.locomotion.length,0);assert.deepEqual(c.state.mechanics.bodies,b.state.mechanics.bodies);
});

test('HC: gait, native grasp and construction link advance together in a material world',()=>{
 let {s,profile,config}=fixture(true);
 const op=(id,kind,args)=>{const o=pw.step(s,{id,kind,expectedRevision:s.revision,...args});s=o.state;return o;};
 op('bind-gait','bind-locomotion',{actor:'agent',profile,config});
 op('grip-object','constrain',{actor:'agent',body:'object',group:'carry',constraintKind:'grip',contactIndices:[0],preloadN:20,maxForceN:20,maxTorqueNm:5,releaseDistanceM:.02});
 op('link-object','attach',{actor:'agent',a:'pelvis',b:'object',linkId:'assembly',stiffnessNpm:10,breakForceN:100});
 const o=op('walk-with-object','advance',{durationS:profile.sampleS,substeps:profile.actuationSteps,iterations:profile.iterations,skinM:profile.skinM,equilibrium:{gain:.1,maxLinearMps:.25,maxAngularRadps:2}});
 assert.equal(s.locomotion[0].controller.event.tick,1);assert.equal(s.links.length,1);assert.ok(s.mechanics.grips.length>0);
 assert.ok(Math.hypot(...o.receipt.result.locomotion[0].momentumResidualKgMps)<1e-7);
 assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
 const snap=JSON.stringify(s);assert.throws(()=>pw.step(s,{id:'bad-track',kind:'detach-joint',expectedRevision:s.revision,actor:'agent',jointId:profile.legs[0].advance.jointId}));assert.equal(JSON.stringify(s),snap);
});

test('CFL: atomic nine-body admission with controller and material object in the same journal',()=>{
 let {s,profile}=fixture(true,true);
 assert.equal(s.revision,1);assert.equal(s.locomotion.length,1);assert.equal(s.mechanics.joints.length,8);
 assert.equal(obs.world(s,{includeContacts:false}).actors[0].locomotion.tick,0);
 const op=(id,kind,args)=>{const cmd={id,kind,expectedRevision:s.revision,...args},r=pw.step(s,cmd);s=r.state;return r;};
 op('admitted-grip','constrain',{actor:'agent',body:'object',group:'carry',constraintKind:'grip',contactIndices:[0],preloadN:20,maxForceN:20,maxTorqueNm:5,releaseDistanceM:.02});
 const mass=pw.audit(s).constituentG,initialWork=s.matter.actors[0].workUJ;
 for(let i=0;i<4;i++){const r=op('admitted-gait-'+i,'advance',{durationS:profile.sampleS,substeps:profile.actuationSteps,iterations:profile.iterations,skinM:profile.skinM,equilibrium:{gain:.1,maxLinearMps:.25,maxAngularRadps:2}});
  assert.equal(s.locomotion[0].controller.event.tick,i+1);assert.ok(Math.hypot(...r.receipt.result.locomotion[0].momentumResidualKgMps)<1e-7);
 }
 assert.equal(obs.world(s,{includeContacts:false}).actors[0].locomotion.tick,4);assert.deepEqual(pw.audit(s).constituentG,mass);assert.ok(s.matter.actors[0].workUJ<initialWork);
 assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});

test('HM: journaled directional intent updates native targets without resetting controller or mechanics',()=>{
 let {s,profile,config}=fixture();
 const op=(id,kind,args)=>{const cmd={id,kind,expectedRevision:s.revision,...args},r=pw.step(s,cmd);s=r.state;return r;};
 op('hm-bind','bind-locomotion',{actor:'agent',profile,config});
 const controller=structuredClone(s.locomotion[0].controller),mechanics=structuredClone(s.mechanics);
 const a=op('hm-move','set-locomotion-intent',{actor:'agent',intent:{kind:'move',directionXYZ:[1,0,.1]}});
 assert.deepEqual(s.mechanics,mechanics);assert.deepEqual(s.locomotion[0].controller,controller);
 assert.equal(a.receipt.result.intentId,'hm-move');assert.equal(a.receipt.result.controllerReset,false);
 const options={durationS:profile.sampleS,substeps:profile.actuationSteps,iterations:profile.iterations,skinM:profile.skinM,equilibrium:{gain:.1,maxLinearMps:.25,maxAngularRadps:2}};
 const first=prepareWorldLocomotion(s,options).groups[0].plan.t;
 op('hm-turn','set-locomotion-intent',{actor:'agent',intent:{kind:'move',directionXYZ:[1,0,-.1]}});
 const second=prepareWorldLocomotion(s,options).groups[0].plan.t;
 assert.notDeepEqual(first,second);assert.deepEqual(s.locomotion[0].controller,controller);
 const r=op('hm-go','advance',options).receipt.result.locomotion[0];
 assert.equal(r.intentId,'hm-turn');assert.equal(r.progress.intentId,'hm-turn');assert.ok(Number.isFinite(r.progress.progressM));assert.ok(r.progress.locomotorWorkUJ<=r.workUJ);
 assert.equal(r.progress.individualContactDissipationJ,null);assert.equal(s.locomotion[0].controller.event.tick,1);
 const snap=JSON.stringify(s),cmd={id:'hm-bad',kind:'set-locomotion-intent',expectedRevision:s.revision,actor:'agent',intent:{kind:'move',directionXYZ:[0,1,0]}};
 assert.throws(()=>pw.step(s,cmd),/horizontal direction/);assert.equal(JSON.stringify(s),snap);
 const previous=structuredClone(s.locomotion[0].controller);
 const limited=op('hm-back','set-locomotion-intent',{actor:'agent',intent:{kind:'move',directionXYZ:[-1,0,0]}});
 assert.equal(limited.receipt.result.limited,true);assert.deepEqual(s.locomotion[0].controller,previous);
 assert.equal(obs.world(s,{includeContacts:false}).actors[0].locomotion.intention.intentId,'hm-back');
 assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});
test('HM: stop at support boundary uses native sustentation and keeps the cycle clock',()=>{
 let {s,profile,config}=fixture(true);
 const op=(id,kind,args)=>{const cmd={id,kind,expectedRevision:s.revision,...args},r=pw.step(s,cmd);s=r.state;return r;};
 op('hm-bind-stop','bind-locomotion',{actor:'agent',profile,config});
 op('hm-grip','constrain',{actor:'agent',body:'object',group:'carry',constraintKind:'grip',contactIndices:[0],preloadN:20,maxForceN:20,maxTorqueNm:5,releaseDistanceM:.02});
 op('hm-link','attach',{actor:'agent',a:'pelvis',b:'object',linkId:'assembly',stiffnessNpm:10,breakForceN:100});
 op('hm-stop','set-locomotion-intent',{actor:'agent',intent:{kind:'stop'}});
 const options={durationS:profile.sampleS,substeps:profile.actuationSteps,iterations:profile.iterations,skinM:profile.skinM,equilibrium:{gain:.1,maxLinearMps:.25,maxAngularRadps:2}};
 const before=structuredClone(s.locomotion[0].controller.event),plan=prepareWorldLocomotion(s,options).groups[0].plan;
 assert.ok(plan.t.slice(0,4).filter((_,i)=>i%2===1).every(t=>t.target===profile.extensionM));
 const a=op('hm-stop-tick','advance',options),r=a.receipt.result.locomotion[0];
 assert.equal(s.locomotion[0].controller.event.tick,before.tick+1);assert.equal(s.locomotion[0].controller.event.completedSteps,before.completedSteps);assert.equal(s.locomotion[0].controller.event.phase,before.phase);
 assert.equal(r.intentId,'hm-stop');assert.ok(['braking','holding'].includes(r.progress.status));assert.equal(s.links.length,1);assert.ok(s.mechanics.grips.length>0);
 const held=structuredClone(s.locomotion[0].controller);
 op('hm-resume','set-locomotion-intent',{actor:'agent',intent:{kind:'move',directionXYZ:[1,0,0]}});
 assert.deepEqual(s.locomotion[0].controller,held);assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});

test('NAV: mobile target, measured speed feedback and atomic direction changes',()=>{
 let {s,profile,config}=fixture();
 const op=(id,kind,args)=>{const cmd={id,kind,expectedRevision:s.revision,...args},r=pw.step(s,cmd);s=r.state;return r;};
 op('nav-bind','bind-locomotion',{actor:'agent',profile,config});
 const controller=structuredClone(s.locomotion[0].controller),mechanics=structuredClone(s.mechanics);
 op('nav-reverse','set-locomotion-intent',{actor:'agent',intent:{kind:'move',directionXYZ:[-1,0,0],frameMode:'mobile',speedMps:.1}});
 assert.deepEqual(s.mechanics,mechanics);assert.deepEqual(s.locomotion[0].controller,controller);
 assert.equal(s.locomotion[0].intention.version,2);assert.equal(s.locomotion[0].frame.rebases,0);
 const opts={durationS:profile.sampleS,substeps:profile.actuationSteps,iterations:profile.iterations,skinM:profile.skinM,equilibrium:{gain:.1,maxLinearMps:.25,maxAngularRadps:2}};
 const plan=prepareWorldLocomotion(s,opts).groups[0].plan;
 assert.ok(plan.p.strideM>profile.strideM&&plan.p.strideM-profile.strideM<=.0020000001);
 const r=op('nav-advance','advance',opts).receipt.result.locomotion[0];assert.equal(r.intentId,'nav-reverse');assert.equal(r.progress.requestedSpeedMps,.1);assert.ok(Number.isFinite(r.progress.worldHeadingRad));
 assert.equal(obs.world(s,{includeContacts:false}).actors[0].locomotion.frame.rebases,0);
 assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});
test('NAV: frame changes require completed supported steps, preserve cross-track offset and wrap',()=>{
 const f={version:1,headingRad:3.1,originM:[0,0,0],turnRad:0,rebases:0},i={kind:'move',requestedHeadingRad:-3},d={headingRad:.15,centreOfMassM:[1,1,1],lateralOffsetM:.08};
 assert.deepEqual(advanceNavigationFrame(f,i,d,false,true),f);assert.deepEqual(advanceNavigationFrame(f,i,d,true,false),f);
 const n=advanceNavigationFrame(f,i,d,true,true);assert.ok(n.headingRad<0);assert.equal(n.rebases,1);assert.ok(Math.abs(n.turnRad-.1)<1e-12);
 const normal=[-Math.sin(n.headingRad),0,Math.cos(n.headingRad)],offset=d.centreOfMassM.reduce((a,x,k)=>a+(x-n.originM[k])*normal[k],0);
 assert.ok(Math.abs(offset-.08)<1e-12);assert.deepEqual(advanceNavigationFrame(f,i,{...d,headingRad:-.15},true,true),f);
});

test('CRE: nine-body controller survives resting growth without a phase or intention reset',()=>{
 let {s,profile,config}=fixture(false,false,true);
 const op=(id,kind,args)=>{const cmd={id,kind,expectedRevision:s.revision,...args},r=pw.step(s,cmd);s=r.state;return r;};
 op('cre-bind','bind-locomotion',{actor:'agent',profile,config});
 op('cre-intent','set-locomotion-intent',{actor:'agent',intent:{kind:'move',directionXYZ:[1,0,.1],frameMode:'mobile',speedMps:.1}});
 const before=structuredClone(s.locomotion[0]),mass=pw.audit(s).constituentG,initial=s.mechanics.timeS;
 const i=s.matter.materials.findIndex(m=>m.ref.id==='pelvis');
 const a=op('cre-grow','grow-articulated-anatomy',{actor:'agent',from:'growth-stock',to:'pelvis',constituent:i,grams:100,sourceShape:{kind:'box',halfM:[.025,.125,.1875]},targetShape:{kind:'box',halfM:[.2625,.125,.375]}});
 const after=s.locomotion[0],r=a.receipt.result;
 assert.equal(r.controllerMigration.controllerReset,false);assert.equal(r.controllerMigration.observationsInvalidated,true);
 assert.equal(after.controller.event.tick,before.controller.event.tick);assert.equal(after.controller.event.phase,before.controller.event.phase);assert.equal(after.controller.event.completedSteps,before.controller.event.completedSteps);
 assert.deepEqual(after.intention,before.intention);assert.deepEqual(after.frame,before.frame);
 assert.equal(s.mechanics.timeS,initial);assert.equal(s.mechanics.joints.length,8);assert.deepEqual(pw.audit(s).constituentG,mass);assert.equal(s.mechanics.bodies.find(b=>b.id==='pelvis').massKg,2.1);
 assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
 const next=op('cre-next','advance',{durationS:profile.sampleS,substeps:profile.actuationSteps,iterations:profile.iterations,skinM:profile.skinM,equilibrium:{gain:.1,maxLinearMps:.25,maxAngularRadps:2}});
 assert.equal(s.locomotion[0].controller.event.tick,before.controller.event.tick+1);assert.equal(next.receipt.result.locomotion[0].intentId,'cre-intent');
});

test('DIF-05: active gait topology at a support boundary migrates native motor anchors without resetting controller',()=>{
 let {s,profile,config}=fixture(false,false,false,true);
 const op=(id,kind,args)=>{const r=pw.step(s,{id,kind,expectedRevision:s.revision,...args});s=r.state;return r;};
 op('dif-bind','bind-locomotion',{actor:'agent',profile,config});
 op('dif-intent','set-locomotion-intent',{actor:'agent',intent:{kind:'move',directionXYZ:[1,0,0]}});
 const before=structuredClone(s.locomotion[0]),snap=JSON.stringify(s),mass=pw.audit(s).constituentG,work=s.matter.actors[0].workUJ;
 const a=op('dif-controller-split','split-anatomical-body',{actor:'agent',bodyId:'upper0',newBodyId:'upper-child',seamJointId:'upper-seam',axis:1});
 assert.equal(a.receipt.result.controllerMigration.controllerReset,false);
 assert.equal(s.locomotion[0].controller.event.tick,before.controller.event.tick);
 assert.equal(s.locomotion[0].controller.event.phase,before.controller.event.phase);
 assert.deepEqual(s.locomotion[0].intention,before.intention);
 assert.equal(s.mechanics.joints.find(x=>x.id==='hip0').b,'upper-child');
 assert.equal(s.mechanics.joints.find(x=>x.id==='turn0').a,'upper0');
 assert.equal(s.matter.actors[0].workUJ,work);assert.deepEqual(pw.audit(s).constituentG,mass);
 assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
 const splitState=s;
 const b=op('dif-controller-fuse','merge-anatomical-bodies',{actor:'agent',bodyId:'upper0',otherBodyId:'upper-child',seamJointId:'upper-seam'});
 assert.equal(b.receipt.result.controllerMigration.controllerReset,false);assert.deepEqual(s.locomotion[0].intention,before.intention);
 assert.equal(s.mechanics.joints.find(x=>x.id==='hip0').b,'upper0');assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
 const moved=pw.step(splitState,{id:'dif-controller-advance',kind:'advance',expectedRevision:splitState.revision,durationS:profile.sampleS,substeps:profile.actuationSteps,iterations:profile.iterations,skinM:profile.skinM,equilibrium:{gain:.1,maxLinearMps:.25,maxAngularRadps:2}});
 assert.equal(moved.state.locomotion[0].controller.event.tick,1);assert.equal(moved.receipt.result.locomotion[0].intentId,'dif-intent');
 assert.deepEqual(pw.audit(moved.state).constituentG,mass);assert.deepEqual(pw.restore(pw.checkpoint(moved.state)),moved.state);
 const initial=JSON.parse(snap);
 assert.throws(()=>pw.step(initial,{id:'dif-foot',kind:'split-anatomical-body',expectedRevision:initial.revision,actor:'agent',bodyId:'foot0',newBodyId:'foot-child',seamJointId:'foot-seam',axis:0}),/locomotor contact or heading body/);
 assert.equal(JSON.stringify(initial),snap);
});

test('EXE-04: compose native locomotor intent, shared-world gait samples and stop without controller reset',()=>{
 const {s,profile,config}=fixture();
 const advance={kind:'advance',durationS:profile.sampleS,substeps:profile.actuationSteps,iterations:profile.iterations,skinM:profile.skinM,equilibrium:{gain:.1,maxLinearMps:.25,maxAngularRadps:2}};
 const start=pw.step(s,{id:'exe-gait-bind',kind:'bind-locomotion',expectedRevision:s.revision,actor:'agent',profile,config}).state;
 const plan={version:1,id:'exe-gait',expectedRevision:start.revision,maxDurationS:profile.sampleS*2,budgets:[{actorId:'agent',maxWorkUJ:start.matter.actors[0].workUJ}],stages:[
 {command:{id:'exe-move',kind:'set-locomotion-intent',actor:'agent',intent:{kind:'move',directionXYZ:[1,0,0]}}},
 {command:{...advance,id:'exe-tick-1'},witnesses:[{kind:'locomotion-sample',actorId:'agent',intentId:'exe-move'}]},{command:{...advance,id:'exe-tick-2'},witnesses:[{kind:'locomotion-sample',actorId:'agent',intentId:'exe-move'}]},
 {command:{id:'exe-stop',kind:'set-locomotion-intent',actor:'agent',intent:{kind:'stop'}}}]};
 const out=composition.execute(start,plan);assert.equal(out.state.locomotion[0].controller.event.tick,2);
 assert.equal(out.receipt.stages[1].receipt.result.locomotion[0].intentId,'exe-move');
 assert.equal(out.receipt.stages[2].receipt.result.locomotion[0].intentId,'exe-move');
 assert.equal(out.state.locomotion[0].intention.kind,'stop');
 const bad=structuredClone(plan);bad.stages[3].witnesses=[{kind:'locomotion-held',actorId:'agent',intentId:'exe-stop'}];
 assert.throws(()=>composition.execute(start,bad),/unmet physical witness locomotion-held/);
 assert.equal(out.receipt.workUJ,pw.audit(start).workRemainingUJ-pw.audit(out.state).workRemainingUJ);
 assert.deepEqual(pw.restore(pw.checkpoint(out.state)),out.state);
});

test('CMP-09: detached MOTUS frames retain the native revision, intent and actual debit without biological clock synthesis',()=>{
 const {s,profile,config}=fixture();
 const start=pw.step(s,{id:'cmp-gait-bind',kind:'bind-locomotion',expectedRevision:s.revision,actor:'agent',profile,config}).state;
 const snap=JSON.stringify(start),advance={kind:'advance',durationS:profile.sampleS,substeps:profile.actuationSteps,iterations:profile.iterations,skinM:profile.skinM,equilibrium:{gain:.1,maxLinearMps:.25,maxAngularRadps:2}};
 const plan={version:1,id:'cmp-motus',expectedRevision:start.revision,maxDurationS:profile.sampleS*2,maxCommands:3,maxTransitions:4,budgets:[{actorId:'agent',maxWorkUJ:start.matter.actors[0].workUJ}],entry:'intent',nodes:[
 {id:'intent',kind:'native',command:{kind:'set-locomotion-intent',actor:'agent',intent:{kind:'move',directionXYZ:[1,0,0]}},next:'one'},
 {id:'one',kind:'native',command:advance,witnesses:[{kind:'locomotion-sample',actorId:'agent',intentId:'cmp-motus:0'}],next:'two'},
 {id:'two',kind:'native',command:advance,witnesses:[{kind:'locomotion-sample',actorId:'agent',intentId:'cmp-motus:0'}],next:'done'},
 {id:'done',kind:'finish',conditions:[]}]};
 const candidate=dynamic.prepareMotus(start,plan),direct=dynamic.execute(start,plan);
 assert.equal(candidate.committed,false);assert.equal(JSON.stringify(start),snap);
 assert.deepEqual(candidate.receipt,direct.receipt);assert.deepEqual(pw.restore(candidate.checkpoint),direct.state);
 assert.equal(candidate.frames.length,3);
 let debit=0;for(let i=0;i<3;i++){const f=candidate.frames[i];assert.equal(f.previous.revision+1,f.observation.revision);assert.equal(f.command.expectedRevision,f.previous.revision);assert.equal(f.receipt.revision,f.observation.revision);if(i)assert.deepEqual(candidate.frames[i-1].observation,f.previous);debit+=f.previous.actors[0].workRemainingUJ-f.observation.actors[0].workRemainingUJ;}
 assert.equal(debit,candidate.receipt.workUJ);assert.equal(candidate.frames[2].receipt.result.locomotion[0].intentId,'cmp-motus:0');
 assert.equal(candidate.frames[2].observation.actors[0].locomotion.tick,2);
});
