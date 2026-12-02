import test from 'node:test';
import assert from 'node:assert/strict';
import {HydrosMaterials,cinematicaPhysicalWorldPort as pw,physicalObservationPortV5 as obs,observeMechanicalAnatomy} from '../index.js';
import {createArticulatioFixture} from '../examples/articulatio-fixture.js';
const z=[0,0,0];
function fixture(withObject=false,admission=false){
 const f=createArticulatioFixture({aequilibrium:{stanceYawScale:.25}}),m=f.event.mechanics,reg=new HydrosMaterials(),mobile=m.bodies.filter(b=>!b.fixed);
 // Exact density for each integral-gram material segment.
 for(const b of mobile){const volume=8*b.shape.halfM.reduce((a,x)=>a*x,1);reg.registerSubstance({id:b.id,revision:1,properties:{density:{value:b.massKg/volume,status:'estimated',source:'synthetic'}},provenance:{kind:'test',source:'synthetic'}});}
 if(withObject){reg.registerSubstance({id:'object',revision:1,properties:{density:{value:2000,status:'estimated',source:'synthetic'}},provenance:{kind:'test',source:'synthetic'}});}
 const materials=mobile.map(b=>({ref:{id:b.id,revision:1},latentUJPerG:null}));
 const slots=mobile.map((b,i)=>({id:b.id,kind:'bulk',positionM:b.positionM,grams:mobile.map((_,j)=>i===j?[b.massKg*1000,0,0]:z),porosity:0,areaM2:1,capacityM3:1}));
 if(withObject){materials.push({ref:{id:'object',revision:1},latentUJPerG:null});for(const s of slots)s.grams.push(z);slots.push({id:'object',kind:'bulk',positionM:[.3,.875,0],grams:mobile.map(()=>z).concat([[2000,0,0]]),porosity:0,areaM2:1,capacityM3:1});}
 const cfg={matter:{registry:reg.snapshot(),materials,slots,actors:[{id:'agent',positionM:mobile.find(b=>b.id==='pelvis').positionM,reachM:2,forceN:400,gripN:200,gripFriction:1,torqueNm:100,workUJ:5e10}],heatUJ:1e13,gravityMps2:10,handlingUJPerG:10,excavationUJPerG:100,compactionPa:100},bodies:withObject?[...mobile,{id:'object',shape:{kind:'box',halfM:[.05,.05,.05]},velocityMps:z,angularMomentum:z,orientation:[1,0,0,0],friction:1,restitution:0}]:mobile,supports:m.bodies.filter(b=>b.fixed),actorBindings:[{actorId:'agent',bodyId:'pelvis'}],actorSegments:mobile.filter(b=>b.id!=='pelvis').map(b=>({actorId:'agent',bodyId:b.id}))};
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
