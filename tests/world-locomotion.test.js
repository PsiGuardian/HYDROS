import test from 'node:test';
import assert from 'node:assert/strict';
import {HydrosMaterials,cinematicaPhysicalWorldPort as pw,observeMechanicalAnatomy} from '../index.js';
import {createArticulatioFixture} from '../examples/articulatio-fixture.js';
const z=[0,0,0];
function fixture(){
 const f=createArticulatioFixture({aequilibrium:{stanceYawScale:.25}}),m=f.event.mechanics,reg=new HydrosMaterials(),mobile=m.bodies.filter(b=>!b.fixed);
 // Exact density for each integral-gram material segment.
 for(const b of mobile){const volume=8*b.shape.halfM.reduce((a,x)=>a*x,1);reg.registerSubstance({id:b.id,revision:1,properties:{density:{value:b.massKg/volume,status:'estimated',source:'synthetic'}},provenance:{kind:'test',source:'synthetic'}});}
 const materials=mobile.map(b=>({ref:{id:b.id,revision:1},latentUJPerG:null}));
 const slots=mobile.map((b,i)=>({id:b.id,kind:'bulk',positionM:b.positionM,grams:mobile.map((_,j)=>i===j?[b.massKg*1000,0,0]:z),porosity:0,areaM2:1,capacityM3:1}));
 const cfg={matter:{registry:reg.snapshot(),materials,slots,actors:[{id:'agent',positionM:mobile.find(b=>b.id==='pelvis').positionM,reachM:2,forceN:400,gripN:200,gripFriction:1,torqueNm:100,workUJ:5e10}],heatUJ:1e13,gravityMps2:10,handlingUJPerG:10,excavationUJPerG:100,compactionPa:100},bodies:mobile,supports:m.bodies.filter(b=>b.fixed),actorBindings:[{actorId:'agent',bodyId:'pelvis'}],actorSegments:mobile.filter(b=>b.id!=='pelvis').map(b=>({actorId:'agent',bodyId:b.id}))};
 let s=pw.create(cfg);const command=(id,kind,rest)=>{s=pw.step(s,{id,kind,expectedRevision:s.revision,...rest}).state;};
 for(const j of m.joints)command(j.id,'attach-joint',{actor:'agent',a:j.a,b:j.b,jointId:j.id,jointKind:j.kind,contactIndex:0,axisWorld:j.axisALocal,min:j.min,max:j.max,limitTolerance:j.limitTolerance,maxAxisErrorRad:j.maxAxisErrorRad,maxGapM:j.maxGapM,maxForceN:j.maxForceN,maxTorqueNm:j.maxTorqueNm,maxMotorEffort:j.maxMotorEffort});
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
