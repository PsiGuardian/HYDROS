import test from 'node:test';
import assert from 'node:assert/strict';
import {HydrosMaterials,cinematicaPhysicalWorldPort as pw,physicalObservationPortV5 as obs,vascularisPort as vas} from '../index.js';
const z=[0,0,0],box=x=>({kind:'box',halfM:[x,.05,.05]});
export function createVascularFixture(){
 const reg=new HydrosMaterials();for(const [id,density] of [['matrix',2000],['water',1000]])reg.registerSubstance({id,revision:1,properties:{density:{value:density,status:'estimated',source:'synthetic'}},provenance:{kind:'test',source:'synthetic'}});
 const rows=[['a',[0,.5,0],100],['b',[0,.5,.1],0]];
 const compartments=rows.map(([bodyId],i)=>({bodyId,role:i?'tissue':'reservoir',referenceG:0,referencePressurePa:0,stiffnessPaPerG:10,minG:25,maxG:200}));
 return pw.create({materialModel:'condensed-rigid-v1',vascularPolicy:[{id:'blood',actorId:'agent',constituent:1,compartments,edges:[{id:'ab',a:'a',b:'b',conductanceGPerPaS:.1,maxRateGps:100}]}],matter:{registry:reg.snapshot(),materials:['matrix','water'].map(id=>({ref:{id,revision:1},latentUJPerG:null})),slots:rows.map(([id,positionM,g])=>({id,kind:'bulk',positionM,grams:[[2000,0,0],[0,g,0]],porosity:0,areaM2:1,capacityM3:1})),actors:[{id:'agent',positionM:[0,.5,0],reachM:1,forceN:100,gripN:100,gripFriction:.5,torqueNm:10,workUJ:100000}],heatUJ:1e9,gravityMps2:0,handlingUJPerG:10,excavationUJPerG:100,compactionPa:100},bodies:rows.map(([id,,g])=>({id,shape:box(.05+g*.00005),velocityMps:z,angularMomentum:z,orientation:[1,0,0,0],friction:0,restitution:0})),supports:[],actorBindings:[{actorId:'agent',bodyId:'a'}],actorSegments:[{actorId:'agent',bodyId:'b'}]});
}
const cmd=(s,id,kind,p)=>({id,kind,expectedRevision:s.revision,...p});
export function vascularCommands(s,i){
 const a=pw.step(s,cmd(s,'advance-'+i,'advance',{durationS:.125,substeps:1,iterations:32,skinM:.001})).state;
 const p=vas.plan(a,'blood'),q=p.selected,view=vas.observe(a,'blood');
 const stock=id=>view.compartments.find(c=>c.bodyId===id).liquidG;
 const c=cmd(a,'circulate-'+i,'circulate-material',{networkId:'blood',...(q?{sourceShape:box(.05+(stock(q.from)-q.grams)*.00005),targetShape:box(.05+(stock(q.to)+q.grams)*.00005)}:{})});
 return {a,p,c};
}
test('VAS: pressure gradient drives a real native liquid transfer with conserved mass',()=>{
 const s=createVascularFixture(),{a,p,c}=vascularCommands(s,0),snap=JSON.stringify(a);
 assert.equal(p.selected.grams,12);assert.equal(p.selected.from,'a');assert.equal(p.selected.to,'b');
 const r=pw.step(a,c),v=vas.observe(r.state,'blood');
 assert.equal(JSON.stringify(a),snap);assert.equal(v.compartments[0].liquidG,88);assert.equal(v.compartments[1].liquidG,12);assert.equal(v.compartments[1].deficitG,13);
 assert.equal(r.receipt.result.transfer.workUJ,120);assert.equal(v.ledger.transportedG,12);assert.equal(v.ledger.handlingWorkUJ,120);
 assert.deepEqual(pw.audit(r.state).constituentG,[4000,100]);assert.equal(r.state.mechanics.timeS,a.mechanics.timeS);
 assert.equal(r.state.mechanics.bodies.find(b=>b.id==='b').massKg,2.012);
 assert.deepEqual(pw.restore(pw.checkpoint(r.state)),r.state);
 const o=obs.stepWorld(a,c,{includeContacts:false});assert.deepEqual(o.state,r.state);assert.equal(o.observation.actors[0].metabolism.vascularNetworks[0].compartments[1].liquidG,12);
 assert.ok(pw.step(r.state,c).retry);
 assert.throws(()=>pw.step(r.state,cmd(r.state,'same-time','circulate-material',{networkId:'blood'})),/elapsed physical time/);
});
test('VAS: no transfer on malformed geometry, invalid policy or unfunded sample',()=>{
 const s=createVascularFixture(),{a,c}=vascularCommands(s,0),snap=JSON.stringify(a);
 assert.throws(()=>pw.step(a,{...c,targetShape:box(.05)}),/shape volume mismatch/);assert.equal(JSON.stringify(a),snap);
 const cfg=structuredClone(s.genesis);cfg.vascularPolicy[0].edges[0].b='missing';assert.throws(()=>pw.create(cfg),/edge law/);
 const low=structuredClone(s.genesis);low.matter.actors[0].workUJ=119;const r=vascularCommands(pw.create(low),0);
 assert.throws(()=>pw.step(r.a,r.c),/work budget/);
});
test('VAS: 64 physical samples, no pressure overshoot, no invented mass, exact replay',()=>{
 let s=createVascularFixture(),transported=0;
 for(let i=0;i<64;i++){
  const {a,p,c}=vascularCommands(s,i),r=pw.step(a,c);s=r.state;transported+=p.selected?.grams??0;
  const v=vas.observe(s,'blood');assert.ok(v.compartments[0].pressurePa>=v.compartments[1].pressurePa);
  assert.deepEqual(pw.audit(s).constituentG,[4000,100]);
 }
 const v=vas.observe(s,'blood');assert.equal(v.ledger.samples,64);assert.equal(v.ledger.transportedG,transported);assert.equal(transported,50);
 assert.equal(v.compartments[1].deficitG,0);assert.equal(v.ledger.handlingWorkUJ,10*transported);assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});

test('VAS: subgram demand accumulates without fractional stock or duplicate flow',()=>{
 const cfg=structuredClone(createVascularFixture().genesis);
 cfg.vascularPolicy[0].edges[0].conductanceGPerPaS=.001;
 let s=pw.create(cfg),transferred=0;
 for(let i=0;i<8;i++){
  const {a,p,c}=vascularCommands(s,i),r=pw.step(a,c);s=r.state;transferred+=p.selected?.grams??0;
  assert.ok(vas.observe(s,'blood').ledger.fractions[0].carryG<1);
  assert.deepEqual(pw.audit(s).constituentG,[4000,100]);
 }
 assert.equal(transferred,1);
 assert.equal(vas.observe(s,'blood').compartments[1].liquidG,1);
 assert.deepEqual(pw.restore(pw.checkpoint(s)),s);
});
test('VAS: reversible gradient transfers only down the current pressure',()=>{
 const cfg=structuredClone(createVascularFixture().genesis);
 const a=cfg.matter.slots.find(x=>x.id==='a'),b=cfg.matter.slots.find(x=>x.id==='b');
 a.grams[1][1]=0;b.grams[1][1]=100;
 cfg.bodies.find(x=>x.id==='a').shape=box(.05);cfg.bodies.find(x=>x.id==='b').shape=box(.055);
 const s=pw.create(cfg),r=vascularCommands(s,0);
 assert.equal(r.p.selected.from,'b');assert.equal(r.p.selected.to,'a');assert.equal(r.p.selected.grams,12);
 const n=pw.step(r.a,r.c).state;assert.equal(vas.observe(n,'blood').compartments[0].liquidG,12);
 assert.deepEqual(pw.audit(n).constituentG,[4000,100]);
});
