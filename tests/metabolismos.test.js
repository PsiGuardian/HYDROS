import test from 'node:test';
import assert from 'node:assert/strict';
import {HydrosMaterials,cinematicaPhysicalWorldPort as pw,physicalObservationPortV5 as obs,observeBodyConstituents} from '../index.js';
const z=[0,0,0],box=x=>({kind:'box',halfM:[x,.05,.05]});
function fixture({policy=true,gravity=0}={}){
 const reg=new HydrosMaterials();for(const [id,density] of [['matrix',2000],['water',1000]])reg.registerSubstance({id,revision:1,properties:{density:{value:density,status:'estimated',source:'synthetic'}},provenance:{kind:'test',source:'synthetic'}});
 const rows=[['body',[0,.5,0],[[2000,0,0],[0,0,0]]],['reservoir',[.1,.5,0],[[1000,0,0],[0,500,0]]],['segment',[0,.5,.1],[[2000,0,0],[0,0,0]]]];
 const cfg={materialModel:'condensed-rigid-v1',...(policy?{metabolicPolicy:[{actorId:'agent',vitalRateUJPerS:1000000}]}:{}),matter:{registry:reg.snapshot(),materials:['matrix','water'].map(id=>({ref:{id,revision:1},latentUJPerG:null})),slots:rows.map(([id,positionM,grams])=>({id,kind:'bulk',positionM,grams,porosity:0,areaM2:1,capacityM3:1})),actors:[{id:'agent',positionM:[0,.5,0],reachM:1,forceN:100,gripN:100,gripFriction:.5,torqueNm:10,workUJ:100000}],heatUJ:1e9,gravityMps2:gravity,handlingUJPerG:10,excavationUJPerG:100,compactionPa:100},bodies:rows.map(([id])=>({id,shape:box(.05),velocityMps:z,angularMomentum:z,orientation:[1,0,0,0],friction:0,restitution:0})),supports:[],actorBindings:[{actorId:'agent',bodyId:'body'}],actorSegments:[{actorId:'agent',bodyId:'segment'}]};
 return pw.create(cfg);
}
const cmd=(s,id,kind,p)=>({id,kind,expectedRevision:s.revision,...p});
const transfer=(s,id,from,to,purpose,grams,src,dst)=>cmd(s,id,'transfer-body-material',{actor:'agent',from,to,purpose,phase:'liquid',constituent:1,grams,sourceShape:box(src),targetShape:box(dst)});
const advance=(s,id,options={})=>cmd(s,id,'advance',{durationS:.004,substeps:1,iterations:32,skinM:.001,...options});
test('MET: intake and excretion of represented liquid preserve mass, volume and exact ledgers',()=>{
 const s=fixture(),snapshot=JSON.stringify(s),a=pw.step(s,transfer(s,'intake','reservoir','body','intake',100,.045,.055));
 assert.equal(JSON.stringify(s),snapshot);assert.deepEqual(pw.audit(a.state).constituentG,[5000,500]);
 const body=observeBodyConstituents(a.state,'agent');assert.equal(body.massKg,4.1);assert.equal(body.totals[1].liquidG,100);
 assert.equal(a.receipt.result.workUJ,1000);assert.equal(a.receipt.result.chemicalConversionUJ,0);
 const b=pw.step(a.state,transfer(a.state,'out','body','reservoir','excretion',100,.05,.05));
 assert.equal(observeBodyConstituents(b.state,'agent').totals[1].liquidG,0);assert.deepEqual(pw.audit(b.state).constituentG,[5000,500]);
 assert.deepEqual(pw.restore(pw.checkpoint(b.state)),b.state);
 const o=obs.stepWorld(s,transfer(s,'intake','reservoir','body','intake',100,.045,.055),{includeContacts:false});
 assert.equal(o.observation.actors[0].metabolism.totals[1].liquidG,100);assert.deepEqual(o.state,a.state);
 assert.throws(()=>pw.step(s,transfer(s,'bad','reservoir','body','excretion',100,.045,.055)),/ownership/);
 assert.equal(JSON.stringify(s),snapshot);
});
test('MET: vital debits follow physical time, remain separate from actuation, and do not mint joules',()=>{
 let s=fixture(),initial=pw.audit(s),c=advance(s,'tick-one'),a=pw.step(s,c);
 assert.equal(a.receipt.result.metabolism[0].vitalWorkUJ,4000);assert.equal(a.receipt.result.metabolism[0].actuationWorkUJ,0);
 assert.equal(a.state.matter.actors[0].workUJ,96000);assert.equal(a.state.mechanics.actuators[0].remainingUJ,96000);
 assert.equal(pw.step(a.state,c).retry,true);assert.deepEqual(pw.restore(pw.checkpoint(a.state)),a.state);
 const b=pw.step(a.state,advance(a.state,'tick-two',{wrenches:[{actor:'agent',forceN:[1,0,0],torqueNm:z}]}));
 const r=b.receipt.result.metabolism[0];assert.ok(r.actuationWorkUJ>0);assert.equal(r.vitalWorkUJ,4000);
 assert.equal(pw.audit(b.state).workRemainingUJ+pw.audit(b.state).workSpentUJ,initial.workRemainingUJ+initial.workSpentUJ);
 assert.equal(pw.audit(b.state).heatUJ,initial.heatUJ);
});
test('MET: passive motor withdrawal preserves joints, matter and allows native gravity/contact evolution',()=>{
 let s=fixture({gravity:10});
 s=pw.step(s,cmd(s,'joint','attach-joint',{actor:'agent',a:'body',b:'segment',jointId:'j',jointKind:'hinge',contactIndex:'centroid',axisWorld:[0,1,0],min:-.3,max:.3,limitTolerance:.001,maxAxisErrorRad:.1,maxGapM:.01,maxForceN:100,maxTorqueNm:10,maxMotorEffort:5})).state;
 const a=pw.step(s,cmd(s,'passive','passivate-anatomy',{actor:'agent'}));
 assert.deepEqual(a.state.mechanics.bodies,s.mechanics.bodies);assert.deepEqual(a.state.matter,s.matter);assert.equal(a.state.mechanics.joints[0].maxMotorEffort,0);assert.equal(a.state.mechanics.joints[0].id,'j');
 assert.throws(()=>pw.step(a.state,advance(a.state,'bad',{contractions:[{actor:'agent',jointId:'j',positive:1,negative:0,activationCostW:0}]})),/passive actor/);
 assert.throws(()=>pw.step(a.state,advance(a.state,'bad-eq',{equilibrium:{gain:.1,maxLinearMps:.25,maxAngularRadps:2}})),/passive anatomy/);
 const b=pw.step(a.state,advance(a.state,'passive-step'));assert.equal(b.state.mechanics.joints.length,1);assert.ok(b.state.mechanics.bodies[0].velocityMps[1]<0);assert.equal(b.receipt.result.metabolism[0].actuationWorkUJ,0);
 assert.deepEqual(pw.restore(pw.checkpoint(b.state)),b.state);
});
