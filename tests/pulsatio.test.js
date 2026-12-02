import test from 'node:test';
import assert from 'node:assert/strict';
import {HydrosMaterials,cinematicaPhysicalWorldPort as pw,vascularisPort as vas} from '../index.js';
const z=[0,0,0],shape=g=>({kind:'box',halfM:[.05+g*.00005,.05,.05]});
export function createPulsatioFixture({workUJ=1000000,headPa=1000}={}){
 const reg=new HydrosMaterials();for(const [id,density] of [['matrix',2000],['water',1000]])reg.registerSubstance({id,revision:1,properties:{density:{value:density,status:'estimated',source:'synthetic'}},provenance:{kind:'test',source:'synthetic'}});
 // All three boxes touch on lateral faces. Growth is along X, tangential to contacts.
 // A linear geometry cannot make three distinct boxes pairwise touch without
 // introducing overlap, so use a T-shaped arrangement: a/b and b/c share Z
 // faces; the return path uses a/c contact through the wider central geometry.
 // For this reduced ring use three boxes meeting along common edges.
 const rows=[['a',[0,.5,0]],['b',[0,.6,0]],['c',[0,.5,.1]]];
 return pw.create({materialModel:'condensed-rigid-v1',vascularPolicy:[{id:'ring',actorId:'agent',constituent:1,compartments:rows.map(([bodyId])=>({bodyId,role:'tissue',referenceG:0,referencePressurePa:0,stiffnessPaPerG:10,minG:25,maxG:200})),edges:[{id:'ab',a:'a',b:'b',conductanceGPerPaS:.1,maxRateGps:100},{id:'bc',a:'b',b:'c',conductanceGPerPaS:.1,maxRateGps:100},{id:'ca',a:'c',b:'a',conductanceGPerPaS:.1,maxRateGps:100}],pump:{edgeId:'ab',headPa,sampleS:.125,contractSamples:2,relaxSamples:2}}],matter:{registry:reg.snapshot(),materials:['matrix','water'].map(id=>({ref:{id,revision:1},latentUJPerG:null})),slots:rows.map(([id,positionM])=>({id,kind:'bulk',positionM,grams:[[2000,0,0],[0,50,0]],porosity:0,areaM2:1,capacityM3:1})),actors:[{id:'agent',positionM:[0,.5,0],reachM:1,forceN:100,gripN:100,gripFriction:0,torqueNm:10,workUJ}],heatUJ:1e9,gravityMps2:0,handlingUJPerG:10,excavationUJPerG:100,compactionPa:100},bodies:rows.map(([id])=>({id,shape:shape(50),velocityMps:z,angularMomentum:z,orientation:[1,0,0,0],friction:0,restitution:0})),supports:[],actorBindings:[{actorId:'agent',bodyId:'a'}],actorSegments:rows.slice(1).map(([bodyId])=>({actorId:'agent',bodyId}))});
}
const cmd=(s,id,kind,p)=>({id,kind,expectedRevision:s.revision,...p});
function sample(s,i){
 const a=pw.step(s,cmd(s,'advance-'+i,'advance',{durationS:.125,substeps:1,iterations:32,skinM:.001})).state,p=vas.plan(a,'ring'),v=vas.observe(a,'ring'),q=p.selected,g=id=>v.compartments.find(c=>c.bodyId===id).liquidG;
 return {a,p,c:cmd(a,'pump-'+i,'circulate-material',{networkId:'ring',...(q?{sourceShape:shape(g(q.from)-q.grams),targetShape:shape(g(q.to)+q.grams)}:{})})};
}
test('PUL: first contraction funds uphill transfer, compliance and loss close, retry exact',()=>{
 const s=createPulsatioFixture(),{a,p,c}=sample(s,0),snap=JSON.stringify(a),r=pw.step(a,c),v=vas.observe(r.state,'ring');
 assert.equal(p.phase,'contraction');assert.equal(p.selected.edgeId,'ab');assert.equal(p.selected.grams,12);assert.equal(p.pumpWorkUJ,12000);
 assert.ok(Math.abs(v.complianceEnergyJ-p.complianceEnergyBeforeJ-.00144)<1e-12);
 assert.ok(Math.abs(v.ledger.pumpWorkUJ/1e6-v.ledger.complianceDeltaJ-v.ledger.hydraulicLossJ)<1e-12);
 assert.equal(a.matter.actors[0].workUJ-r.state.matter.actors[0].workUJ,12120);assert.deepEqual(pw.audit(r.state).constituentG,[6000,150]);
 assert.equal(JSON.stringify(a),snap);assert.ok(pw.step(r.state,c).retry);assert.deepEqual(pw.restore(pw.checkpoint(r.state)),r.state);
});
test('PUL: insufficient pump reserve refuses entire material transaction',()=>{
 const s=createPulsatioFixture({workUJ:12119}),{a,c}=sample(s,0),snap=JSON.stringify(a);
 assert.throws(()=>pw.step(a,c),/pump work budget/);assert.equal(JSON.stringify(a),snap);
});
test('PUL: 64 samples in directed ring, funded flow and exact replay',()=>{
 let s=createPulsatioFixture();
 for(let i=0;i<64;i++){const {a,c}=sample(s,i);s=pw.step(a,c).state;assert.deepEqual(pw.audit(s).constituentG,[6000,150]);}
 const v=vas.observe(s,'ring');assert.equal(v.ledger.samples,64);assert.ok(v.ledger.edgeTransportG.every(e=>e.grams>0));assert.equal(v.ledger.pumpSamples,32);
 assert.ok(Math.abs(v.ledger.pumpWorkUJ/1e6-v.ledger.complianceDeltaJ-v.ledger.hydraulicLossJ)<1e-9);assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});
