import {splitAnatomicalBody,mergeAnatomicalBodies} from './transfiguratio.js';
import {partitionFaceWithinRoundoff,partitionBox} from './differentiatio.js';
import {commonBoxAnchorMigration} from './physiologia.js';
import {diagonalPrismPartition,planarConvexPartition} from './fabricatio-geometry.js';
import {toolContactEnvelope,connectorContactEnvelope} from './artifex-tool.js';
import {validateInstrumentFatigue,instrumentHistory,sampledInstrumentLoads,observeInstrumentContactGeometry,instrumentContactLoads} from './instrumentum.js';
import {surfaceWearHistory,rotateWearVector} from './attritio.js';
import {surfaceDamageRegions,surfaceExcisionPlan} from './reparatio.js';
import {interfaceSample} from './integritas.js';
import {createCohesivePatches,cohesiveRate,cohesiveEnergy,evaluateCohesive,reconstructCohesivePatches,validateCohesiveLaw,observeCohesiveAlignment} from './cohaerentia.js';
import {materialMaintenanceHistory,materialLineage,residualConnectorHistory} from './restitutio.js';
import {cinematicaPort as cin} from './cinematica.js';
import {createPerturbatio,auditPerturbatio,issuePerturbation} from './perturbatio.js';
import {auditAeternitas,attenuateMotors} from './aeternitas.js';
import {createRegeneratio,auditRegeneratio,recordDamage,planRepair,settleRepair,planStructuralRepair,settleStructuralRepair} from './regeneratio.js';
import {createPerfusio,auditPerfusio,settlePerfusio,chargeRegionalVital,allocateRegionalWork,allocateFunctionalWork,rebalanceRegionalReservations} from './perfusio.js';
import {createVascularLedger,auditVascularLedger,planVascularSample,commitVascularSample,reconfigureVascularEdges,effectiveVascularPolicy,extendVascularNetwork,adaptPhysiology} from './vascularis.js';
import {createMetabolicLedger,auditMetabolicLedger,chargeMetabolicSample,createFuelLedger,auditFuelLedger,convertIntakeLot} from './metabolismos.js';
import {auditLocomotionBindings,bindLocomotion,unbindLocomotion,prepareWorldLocomotion,finishWorldLocomotion,setLocomotionIntent,prepareGrowthController,finishGrowthController} from './world-locomotion.js';
import {actuatedManipulationPort as act} from './actuated-manipulation.js';
import {dynamicManipulationPort as grip} from './dynamic-manipulation.js';
import {convexHybridWorldPort as hybrid} from './hybrid-world.js';
import {convexMassProperties} from './convex-contact.js';
// Opt-in unified reduced physical domain. Material slots are authoritative for mobile mass.
import {spatialMatterPort as matter,evaluateMixtureBond} from './spatial-matter.js';
import {orientedWorldPort as rigid,orientedCandidates,rigidInertia,rigidManifold,mixedRigidInertia,mixedOrientedCandidates,convexWorldManifold,articulatedJointFrame} from './rigid-contact.js';
import {manipulationPort as manipulation,axialLinkPort as axial} from './manipulation.js';
const req=(x,m)=>{if(!x)throw new RangeError('HYDROS PHYSICAL WORLD: '+m)};
const num=(x,l,h)=>typeof x==='number'&&Number.isFinite(x)&&x>=l&&x<=h;
const nat=(x,m)=>Number.isSafeInteger(x)&&x>=0&&x<=m;
const id=x=>typeof x==='string'&&/^[A-Za-z0-9][A-Za-z0-9_.:-]{0,95}$/.test(x);
const copy=x=>JSON.parse(JSON.stringify(x));
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k);
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),norm=x=>Math.hypot(...x),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const mass=x=>x.grams.flat().reduce((s,n)=>s+n,0)/1000;
const zero=x=>x.every(n=>n===0);
const L=Object.freeze({bodies:512,links:128,transactions:1024,substeps:128,work:20000000});
export const PHYSICAL_WORLD_LIMITS=L;
function slot(s,i){const x=s.matter.slots.find(x=>x.id===i);req(x,'slot');return x;}
function body(s,i){const x=s.mechanics.bodies.find(x=>x.id===i);req(x,'body');return x;}
function actor(s,i){const x=s.matter.actors.find(x=>x.id===i);req(x,'actor');return x;}
function mapped(s,id){return s.mappedIds.includes(id);}
function model(s){return s.version===5?cin:s.version===4?act:s.version===3?grip:s.version===2?hybrid:rigid;}
function actorBody(s,actorId){const b=s.actorBindings.find(x=>x.actorId===actorId);req(b,'actor mechanical binding');return body(s,b.bodyId);}
function actorOwnsBody(s,actorId,bodyId){return s.actorBindings.some(x=>x.actorId===actorId&&x.bodyId===bodyId)||(s.version===5&&s.actorSegments.some(x=>x.actorId===actorId&&x.bodyId===bodyId));}
function actorForBody(s,bodyId){return s.actorBindings.find(x=>x.bodyId===bodyId)??(s.version===5?s.actorSegments.find(x=>x.bodyId===bodyId):undefined);}
function shapeVolume(d){return d.kind==='sphere'?4*Math.PI*d.radiusM**3/3:d.kind==='box'?8*d.halfM?.reduce((a,b)=>a*b,1):convexMassProperties(d.vertices,d.triangles).volumeM3;}
const condensed=s=>s.version===5&&s.genesis?.materialModel==='condensed-rigid-v1';
const passive=(s,id)=>s.motorPassiveActorIds?.includes(id)??false;
function audit(s){
 req([1,2,3,4,5].includes(s?.version)&&nat(s.revision,L.transactions)&&Array.isArray(s.journal)&&s.journal.length===s.revision,'revision');
 req(s.journal.every((x,i)=>x&&id(x.id)&&typeof x.command==='string'&&x.command.length<=8192&&x.receipt?.id===x.id&&x.receipt.revision===i+1)&&new Set(s.journal.map(x=>x.id)).size===s.journal.length,'journal');
 const m=matter.audit(s.matter);
 req(s.genesis?.materialModel===undefined||condensed(s),'material model');
 if(s.version===5){auditMetabolicLedger(s);auditVascularLedger(s);auditPerfusio(s);auditRegeneratio(s);auditAeternitas(s);auditPerturbatio(s);}
 else req(s.genesis?.metabolicPolicy===undefined&&s.metabolism===undefined&&s.genesis?.fuelPolicy===undefined&&s.fuelLedger===undefined&&s.genesis?.vascularPolicy===undefined&&s.vascular===undefined&&s.genesis?.perfusioPolicy===undefined&&s.perfusion===undefined&&s.genesis?.regeneratioPolicy===undefined&&s.regeneration===undefined&&s.genesis?.aeternitasPolicy===undefined&&s.genesis?.perturbatioPolicy===undefined&&s.perturbations===undefined&&s.vascularTopology===undefined&&s.vascularPartitions===undefined,'metabolism requires v5');
 // Closed aggregate work ledger: reallocation changes individual initial
 // allocations, never the total issued at genesis. No implicit energy imports.
 if(s.version===5){
  const issued=s.genesis?.matter?.actors;
  req(Array.isArray(issued)&&issued.every(a=>nat(a.workUJ,1e15)),'genesis work allocation');
  const total=issued.reduce((n,a)=>n+a.workUJ,0)+auditFuelLedger(s);
  req(Number.isSafeInteger(total)&&m.workRemainingUJ+m.workSpentUJ===total,'global work allocation');
 }
 req(s.mechanics?.version===(s.version===5?8:s.version===4?6:s.version===3?5:s.version===2?4:1)&&num(s.mechanics.timeS,0,1e9)&&s.mechanics.bodies.length<=L.bodies&&s.links.length<=L.links,'mechanics');
 req(s.mappedIds.length===new Set(s.mappedIds).size&&new Set(s.mechanics.bodies.map(b=>b.id)).size===s.mechanics.bodies.length,'identity');
 req(s.mechanics.gravityMps2.every((g,i)=>g===[0,-s.matter.gravityMps2,0][i]),'gravity mismatch');
 if(s.version===5)cin.observe(s.mechanics);else if(s.version===4)act.observe(s.mechanics);else model(s).create(s.mechanics);if(s.version>=2)req(Array.isArray(s.mechanics.cache)&&s.mechanics.cache.length<=100000&&num(s.mechanics.lastStepS,0,1),'mechanical cache');for(const b of s.mechanics.bodies){if(mapped(s,b.id)){const x=slot(s,b.id);req(!b.fixed&&b.massKg===mass(x)&&x.positionM.every((n,i)=>n===b.positionM[i]),'material binding');if(s.version>=2){const v=shapeVolume(b.shape),p=matter.observe(s.matter,x.id),expected=condensed(s)?p.volumeM3:p.solidM3;req(!condensed(s)||x.kind==='bulk'&&x.porosity===0&&x.grams.every(g=>!g[2]),'condensed rigid stock');req(Math.abs(v-expected)<=1e-8*Math.max(v,expected),'shape volume mismatch');}}else req(b.fixed,'unbacked mobile mass');}
 req(s.mappedIds.every(i=>s.mechanics.bodies.some(b=>b.id===i)),'missing mobile body');
 req(new Set(s.links.map(x=>x.id)).size===s.links.length,'link identity');
 for(const l of s.links){req(l.a!==l.b&&l.version===1&&typeof l.broken==='boolean','link');req(num(l.restLengthM,1e-6,1e5)&&num(l.stiffnessNpm,0,1e9)&&num(l.breakForceN,0,1e12),'link coefficients');body(s,l.a);body(s,l.b);if(l.cohesive){req(s.version===5&&l.materialSlot!==undefined&&[l.a,l.b].every(id=>mapped(s,id)&&!actorForBody(s,id)&&body(s,id).shape.kind==='box')&&['isotropic-point-cohesion-v1','mixed-point-cohesion-v1'].includes(l.cohesive.model)&&l.cohesive.patches.length>=(l.cohesive.patches.every(p=>Number.isInteger(p.sourcePatchId))?1:3)&&l.cohesive.patches.length<=8&&l.broken===l.cohesive.patches.every(p=>p.broken),'cohesive interface invariant');const ps=l.cohesive.patches;if(l.cohesive.model==='mixed-point-cohesion-v1'){validateCohesiveLaw(l.cohesive.law);req(ps.every(p=>num(p.damage,0,1)&&(p.damage!==1||p.broken)),'cohesive damage invariant');req(ps.every(p=>{const h=p.fatigueState;return l.cohesive.law.fatigue?h&&num(h.overloadDamage,0,1)&&num(h.exposureDamage,0,1)&&num(h.loadedDurationS,0,1e9)&&num(h.dissipatedJ,0,1e30)&&nat(h.samples,1e9)&&Math.abs(p.damage-(1-(1-h.overloadDamage)*(1-h.exposureDamage)))<1e-12:h===undefined;}),'cohesive fatigue state invariant');}else req(l.cohesive.law===undefined&&ps.every(p=>p.damage===undefined),'legacy cohesive invariant');req(ps.every((p,i)=>p.id===i&&typeof p.broken==='boolean'&&num(p.areaM2,1e-12,1e4)&&num(p.stiffnessNpm,1e-12,1e9)&&num(p.breakForceN,1e-12,1e12)&&[p.anchorALocalM,p.anchorBLocalM].every((v,k)=>Array.isArray(v)&&v.length===3&&v.every((x,j)=>num(x,-body(s,[l.a,l.b][k]).shape.halfM[j]-.0001,body(s,[l.a,l.b][k]).shape.halfM[j]+.0001))))&&Math.abs(ps.reduce((n,p)=>n+p.stiffnessNpm,0)-l.stiffnessNpm)<=1e-10*l.stiffnessNpm&&Math.abs(ps.reduce((n,p)=>n+p.breakForceN,0)-l.breakForceN)<=1e-10*l.breakForceN&&Array.isArray(l.cohesive.normalALocal)&&l.cohesive.normalALocal.length===3&&Math.abs(norm(l.cohesive.normalALocal)-1)<1e-8,'cohesive patch coefficients');}if(l.materialSlot!==undefined){req(!mapped(s,l.materialSlot),'bond stock');const stock=slot(s,l.materialSlot),al=l.cohesive?.allocation;if(al){const n=l.cohesive.patches.length;req(al.mode==='equal-area-grams-v1'&&Array.isArray(al.recoveredPatchIds)&&new Set(al.recoveredPatchIds).size===al.recoveredPatchIds.length&&al.recoveredPatchIds.every(i=>l.cohesive.patches[i]?.damage===1)&&Array.isArray(al.gramsPerPatch)&&al.gramsPerPatch.length===stock.grams.length&&al.gramsPerPatch.every((g,i)=>g.length===3&&g.every((v,k)=>nat(v,1e12)&&stock.grams[i][k]===v*(n-al.recoveredPatchIds.length)))&&Array.isArray(al.originalPointsM)&&al.originalPointsM.length===n&&al.originalPointsM.every(v=>v.length===3&&v.every(x=>Number.isFinite(x)))&&num(al.thicknessM,1e-6,.1),'cohesive allocated material closure');}}}
 req(new Set(s.links.filter(l=>!l.broken&&l.materialSlot!==undefined).map(l=>l.materialSlot)).size===s.links.filter(l=>!l.broken&&l.materialSlot!==undefined).length,'duplicate bond stock');
 if(s.version>=3){req(Array.isArray(s.actorBindings)&&s.actorBindings.length<=128&&new Set(s.actorBindings.map(x=>x.actorId)).size===s.actorBindings.length&&new Set(s.actorBindings.map(x=>x.bodyId)).size===s.actorBindings.length,'actor bindings');for(const x of s.actorBindings){const a=actor(s,x.actorId),b=body(s,x.bodyId);req(mapped(s,b.id)&&!b.fixed&&a.positionM.every((v,i)=>v===b.positionM[i]),'actor pose binding');req(num(a.torqueNm,0,1e10),'actor torque');}if(s.version===5){req(Array.isArray(s.actorSegments)&&s.actorSegments.length<=128,'actor segments');const all=[...s.actorBindings,...s.actorSegments];req(new Set(all.map(x=>x.bodyId)).size===all.length,'duplicate actor segment');for(const x of s.actorSegments){req(s.actorBindings.some(b=>b.actorId===x.actorId)&&mapped(s,x.bodyId)&&!body(s,x.bodyId).fixed,'actor segment binding');}}
 for(const g of (s.version===5?cin.observe(s.mechanics).grips:(s.version===4?act:grip).observe(s.mechanics))){const bind=actorForBody(s,g.a);req(bind&&mapped(s,g.b),'grip binding');const a=actor(s,bind.actorId);req(g.preloadN<=a.gripN&&g.friction===a.gripFriction&&g.maxForceN<=a.forceN&&g.maxTorqueNm<=a.torqueNm,'grip capacity');}}
 if(s.version>=4){req(s.mechanics.actuators.length===s.actorBindings.length,'actuator binding count');for(const x of s.actorBindings){const a=actor(s,x.actorId),r=s.mechanics.actuators.find(y=>y.body===x.bodyId);req(r&&r.remainingUJ===a.workUJ&&r.spentUJ===a.spentUJ&&r.initialUJ===a.initialWorkUJ&&r.maxForceN===a.forceN&&r.maxTorqueNm===a.torqueNm,'actuator ledger mismatch');const gs=s.mechanics.grips.filter(g=>actorOwnsBody(s,x.actorId,g.a)&&g.status==='active');req(gs.reduce((n,g)=>n+g.preloadN,0)<=a.gripN+1e-8&&gs.reduce((n,g)=>n+g.maxForceN,0)<=a.forceN+1e-8&&gs.reduce((n,g)=>n+g.maxTorqueNm+(g.angularTorqueNm??0),0)<=a.torqueNm+1e-8,'aggregate grip capacity');}}
 if(s.version===5){req(s.mechanics.bodies.length<=128&&s.mechanics.joints.length<=32,'physical v5 cardinality');for(const j of s.mechanics.joints){const bind=s.actorBindings.find(x=>x.bodyId===j.ownerBody);req(bind&&mapped(s,j.a)&&mapped(s,j.b),'joint material binding');const a=actor(s,bind.actorId);req(j.maxForceN<=a.forceN&&j.maxTorqueNm<=a.torqueNm,'joint declared capacity');}}
 if(s.locomotion!==undefined){req(s.version===5,'locomotion requires v5');auditLocomotionBindings(s);}
 if(s.motorPassiveActorIds!==undefined){req(s.version===5&&Array.isArray(s.motorPassiveActorIds)&&new Set(s.motorPassiveActorIds).size===s.motorPassiveActorIds.length&&s.motorPassiveActorIds.every(id=>s.matter.actors.some(a=>a.id===id)&&!s.locomotion?.some(b=>b.actorId===id)&&!s.mechanics.grips.some(g=>g.status==='active'&&actorOwnsBody(s,id,g.a))&&s.mechanics.joints.every(j=>!actorOwnsBody(s,id,j.ownerBody)||j.maxMotorEffort===0)),'passive anatomy invariant');}
 return {...m,revision:s.revision,physicalTimeS:s.mechanics.timeS,bodyCount:s.mechanics.bodies.length,linkCount:s.links.length};
}
function createWorld(config,version){
 req(config&&Array.isArray(config.bodies)&&Array.isArray(config.supports)&&config.bodies.length+config.supports.length<=(version>=2?128:L.bodies),'config');
 req(config.materialModel===undefined||version===5&&config.materialModel==='condensed-rigid-v1','material model');
 req(config.metabolicPolicy===undefined||version===5,'metabolic policy requires v5');
 req(config.perturbatioPolicy===undefined||version===5&&Array.isArray(config.vascularPolicy),'perturbatio requires vascular v5');
 req(config.aeternitasPolicy===undefined||version===5&&Array.isArray(config.regeneratioPolicy),'aeternitas requires regeneration v5');
 req(config.regeneratioPolicy===undefined||version===5&&Array.isArray(config.perfusioPolicy),'regeneration requires perfusio v5');
 req(config.perfusioPolicy===undefined||version===5&&Array.isArray(config.vascularPolicy),'perfusio requires vascular v5');
 req(config.vascularPolicy===undefined||version===5&&config.materialModel==='condensed-rigid-v1','vascular policy requires condensed v5');
 req(config.fuelPolicy===undefined||version===5&&config.materialModel==='condensed-rigid-v1','fuel policy requires condensed v5');
 req(config.populationProfile===undefined||(version===5&&config.populationProfile==='scala-v1'),'physical population profile');
 const m=matter.create(config.matter),s={version,revision:0,matter:m,mappedIds:[],links:[],journal:[],genesis:copy(config)};
 for(const a of m.actors)req(num(a.gripN,0,1e9)&&num(a.gripFriction,0,2),'grip declaration');
 const mobile=Array.from(config.bodies,d=>{
  const x=slot(s,d.id),p=matter.observe(m,x.id);req(x.kind==='bulk'&&x.porosity===0&&x.grams.every(g=>!g[2]&&(condensed(s)||!g[1]))&&p.massG>0,'solid slot');
  req(d.shape&&(version>=2?['sphere','box','convex']:['sphere','box']).includes(d.shape.kind),'shape');
  const volume=shapeVolume(d.shape);
  const expected=condensed(s)?p.volumeM3:p.solidM3;
  req(Number.isFinite(volume)&&Math.abs(volume-expected)<=1e-8*Math.max(volume,expected),'shape volume mismatch');
  s.mappedIds.push(x.id);return {...d,id:x.id,fixed:false,massKg:mass(x),positionM:x.positionM.slice()};
 });
 const supports=Array.from(config.supports,d=>{req(!m.slots.some(x=>x.id===d.id),'support identity');return {...d,fixed:true};});
 if(version>=3){req(Array.isArray(config.actorBindings),'actor bindings required');s.actorBindings=copy(config.actorBindings);if(version===5)s.actorSegments=copy(config.actorSegments??[]);}
 const actuators=version>=4?s.actorBindings.map(x=>{const a=actor(s,x.actorId);return {body:x.bodyId,maxForceN:a.forceN,maxTorqueNm:a.torqueNm,workUJ:a.workUJ};}):undefined;
 s.mechanics=model(s).create({bodies:[...supports,...mobile],gravityMps2:[0,-m.gravityMps2,0],...(version>=4?{actuators}:{}),...(version===5&&config.populationProfile?{populationProfile:config.populationProfile}:{})});if(config.metabolicPolicy!==undefined)s.metabolism=createMetabolicLedger(config.metabolicPolicy,s.matter.actors);if(config.fuelPolicy!==undefined)s.fuelLedger=createFuelLedger(s);if(config.vascularPolicy!==undefined)s.vascular=createVascularLedger(s);if(config.perfusioPolicy!==undefined)s.perfusion=createPerfusio(s);if(config.regeneratioPolicy!==undefined)s.regeneration=createRegeneratio(s);if(config.perturbatioPolicy!==undefined)s.perturbations=createPerturbatio(s);audit(s);return s;
}
// ONT-C02: funded actor registration. All changes remain in the private
// PHYSICAL WORLD transaction candidate until final audit succeeds.
function createFundedActor(s,c){
 req(s.version===5,'cinematica world required');
 const n=c.newActor,f=c.funding;
 req(n&&typeof n==='object'&&!Array.isArray(n)&&Object.keys(n).every(k=>['id','positionSlotId','reachM','forceN','gripN','gripFriction','torqueNm'].includes(k)),'new actor declaration');
 req(id(n.id)&&!s.matter.actors.some(a=>a.id===n.id)&&s.matter.actors.length<128,'actor identity or cardinality');
 req(id(n.positionSlotId)&&num(n.reachM,0,100)&&num(n.forceN,0,1e8)&&num(n.gripN,0,1e9)&&num(n.gripFriction,0,2)&&num(n.torqueNm,0,1e10),'actor capabilities');
 req(f&&typeof f==='object'&&!Array.isArray(f)&&Object.keys(f).every(k=>['fromActorId','workUJ'].includes(k))&&id(f.fromActorId)&&nat(f.workUJ,1e15),'funding declaration');
 req(Object.keys(c).every(k=>['id','kind','expectedRevision','newActor','funding','anatomy'].includes(k)),'create actor command fields');
 const donor=actor(s,f.fromActorId),anchor=slot(s,n.positionSlotId);
 req(!mapped(s,anchor.id)&&!bondedSlot(s,anchor.id)&&anchor.kind==='bulk'&&anchor.porosity===0&&anchor.grams.every(g=>!g[1]&&!g[2])&&mass(anchor)>0,'unmapped solid anchor');
 access(donor,anchor);
 req(f.workUJ<=donor.workUJ,'insufficient funding reserve');
 const anatomy=c.anatomy;
 if(anatomy!==undefined){
  req(anatomy&&typeof anatomy==='object'&&!Array.isArray(anatomy)&&Object.keys(anatomy).every(k=>['primaryBodyId','segments','joints','controller'].includes(k))&&anatomy.primaryBodyId===anchor.id&&Array.isArray(anatomy.segments),'anatomy anchor');
  for(const segment of anatomy.segments)access(donor,slot(s,segment.id));
 }
 const before=matter.audit(s.matter),timeS=s.mechanics.timeS;
 const donorBefore={initialWorkUJ:donor.initialWorkUJ,workUJ:donor.workUJ,spentUJ:donor.spentUJ};
 donor.initialWorkUJ-=f.workUJ;donor.workUJ-=f.workUJ;
 const a={id:n.id,positionM:anchor.positionM.slice(),reachM:n.reachM,forceN:n.forceN,gripN:n.gripN,gripFriction:n.gripFriction,torqueNm:n.torqueNm,initialWorkUJ:f.workUJ,workUJ:f.workUJ,spentUJ:0};
 s.matter.actors.push(a);
 // Synchronize a bound donor before any subsequent native anatomy validation.
 syncActuatorLedgers(s);
 const admitted=anatomy===undefined?null:admitAnatomy(s,{...anatomy,actor:a.id});
 const after=matter.audit(s.matter);
 req(before.constituentG.every((g,i)=>g===after.constituentG[i])&&before.workRemainingUJ===after.workRemainingUJ&&before.workSpentUJ===after.workSpentUJ&&before.heatUJ===after.heatUJ&&before.latentUJ===after.latentUJ&&s.mechanics.timeS===timeS,'actor creation conservation');
 return {contractVersion:1,actorId:a.id,positionSlotId:anchor.id,mechanicallyBound:admitted!==null,anatomy:admitted,funding:{fromActorId:donor.id,toActorId:a.id,transferredUJ:f.workUJ,donorBefore,donorAfter:{initialWorkUJ:donor.initialWorkUJ,workUJ:donor.workUJ,spentUJ:donor.spentUJ},recipient:{initialWorkUJ:a.initialWorkUJ,workUJ:a.workUJ,spentUJ:a.spentUJ}},constituentDeltaG:before.constituentG.map(()=>0),workRemainingDeltaUJ:0,workSpentDeltaUJ:0,heatDeltaUJ:0,latentDeltaUJ:0,physicalTimeDeltaS:0,model:'reserve reallocation; not mechanical work or biological synthesis'};
}
// Admission maps existing solid stock at its existing position; it is not mass creation.
function admitAnatomy(s,c){
 req(s.version===5,'cinematica world required');
 const a=actor(s,c.actor);
 req(!s.actorBindings.some(x=>x.actorId===a.id)&&Array.isArray(c.segments)&&c.segments.length>=1&&c.segments.length<=32&&Array.isArray(c.joints)&&c.joints.length<=32,'anatomy admission');
 const ids=new Set(c.segments.map(d=>d.id));req(ids.size===c.segments.length&&ids.has(c.primaryBodyId)&&s.mechanics.bodies.length+ids.size<=128&&s.mechanics.joints.length+c.joints.length<=32,'anatomy cardinality');
 const segments=c.segments.map(d=>{
  req(id(d.id)&&!mapped(s,d.id)&&!s.mechanics.bodies.some(b=>b.id===d.id)&&!bondedSlot(s,d.id),'segment identity or reserved stock');
  const x=slot(s,d.id),p=matter.observe(s.matter,d.id);
  req(x.kind==='bulk'&&x.porosity===0&&x.grams.every(g=>!g[1]&&!g[2])&&p.massG>0,'solid slot');
  req(d.shape&&['sphere','box','convex'].includes(d.shape.kind)&&Math.abs(shapeVolume(d.shape)-p.solidM3)<=1e-8*Math.max(shapeVolume(d.shape),p.solidM3),'shape volume mismatch');
  req(Object.keys(d).every(k=>['id','shape','orientation','friction','restitution'].includes(k)),'segment placement is material-authoritative');
  access(a,x);
  return {id:d.id,shape:d.shape,positionM:x.positionM.slice(),massKg:mass(x),fixed:false,orientation:d.orientation??[1,0,0,0],velocityMps:[0,0,0],angularMomentum:[0,0,0],friction:d.friction??.8,restitution:d.restitution??0};
 });
 req(segments.find(b=>b.id===c.primaryBodyId).positionM.every((v,i)=>v===a.positionM[i]),'actor pose binding');
 const fresh=cin.create({gravityMps2:s.mechanics.gravityMps2,bodies:segments,actuators:[{body:c.primaryBodyId,maxForceN:a.forceN,maxTorqueNm:a.torqueNm,workUJ:a.workUJ}]});
 const all=[...s.mechanics.bodies,...fresh.bodies];
 for(const x of fresh.bodies)for(const y of all)if(x.id!==y.id)req(convexWorldManifold(x,y).every(p=>p.depthM<=.0001),'admission penetration');
 const connected=new Set([c.primaryBodyId]);
 for(const j of c.joints)req(id(j.id)&&ids.has(j.a)&&ids.has(j.b)&&j.a!==j.b&&num(j.maxForceN,0,a.forceN)&&num(j.maxTorqueNm,0,a.torqueNm),'anatomy joint scope or capacity');
 for(let i=0;i<ids.size;i++)for(const j of c.joints){if(connected.has(j.a))connected.add(j.b);if(connected.has(j.b))connected.add(j.a);}
 req(connected.size===ids.size,'disconnected anatomy');
 s.mechanics={...s.mechanics,bodies:all,actuators:[...s.mechanics.actuators,{...fresh.actuators[0],initialUJ:a.initialWorkUJ,remainingUJ:a.workUJ,spentUJ:a.spentUJ}],cache:[],lastStepS:0};
 s.mappedIds.push(...ids);s.actorBindings.push({actorId:a.id,bodyId:c.primaryBodyId});s.actorSegments.push(...[...ids].filter(i=>i!==c.primaryBodyId).map(bodyId=>({actorId:a.id,bodyId})));
 for(const j of c.joints){
  const points=convexWorldManifold(body(s,j.a),body(s,j.b)),p=j.contactIndex==='centroid'&&points.length?{pointM:mul(points.reduce((sum,c)=>add(sum,c.pointM),[0,0,0]),1/points.length)}:points[j.contactIndex];
  req(p,'confirmed contact required');access(a,{positionM:p.pointM});
  s.mechanics=cin.attachJoint(s.mechanics,{...j,ownerBody:c.primaryBodyId,workUJ:0});
 }
 if(c.controller)bindLocomotion(s,{actor:a.id,profile:c.controller.profile,config:c.controller.config});
 return {actorId:a.id,primaryBodyId:c.primaryBodyId,bodyIds:[...ids],jointIds:c.joints.map(j=>j.id),massKg:segments.reduce((n,b)=>n+b.massKg,0),mechanicalPotentialIntroducedJ:segments.reduce((n,b)=>n-b.massKg*dot(s.mechanics.gravityMps2,b.positionM),0),constituentDeltaG:s.matter.initialG.map(()=>0),model:'admission of existing stationary solid stock'};
}
function releaseAnatomy(s,c){
 req(s.version===5,'cinematica world required');
 const a=actor(s,c.actor),primary=s.actorBindings.find(x=>x.actorId===a.id);req(primary,'actor mechanical binding');
 const ids=new Set([primary.bodyId,...s.actorSegments.filter(x=>x.actorId===a.id).map(x=>x.bodyId)]);
 req(!s.locomotion?.some(b=>b.actorId===a.id),'unbind locomotion first');
 req(!s.mechanics.joints.some(j=>ids.has(j.a)||ids.has(j.b)||j.ownerBody===primary.bodyId)&&!s.mechanics.grips.some(g=>ids.has(g.a)||ids.has(g.b)),'detach joints and clear grip references first');
 s.actorBindings=s.actorBindings.filter(x=>x.actorId!==a.id);s.actorSegments=s.actorSegments.filter(x=>x.actorId!==a.id);
 s.mechanics.actuators=s.mechanics.actuators.filter(x=>x.body!==primary.bodyId);
 return {actorId:a.id,bodyIds:[...ids],materialRetained:true,mechanicalBodiesRetained:true,workUJ:a.workUJ,spentUJ:a.spentUJ};
}
// Conservative withdrawal of a resting anatomy. Explicitly surrender the
// controller and all its internal joint constraints; matter and accounts stay.
function retireAnatomy(s,c){
 req(s.version===5&&Object.keys(c).every(k=>['id','kind','expectedRevision','actor','detachJointIds'].includes(k)),'retirement declaration');
 const a=actor(s,c.actor),primary=actorBody(s,a.id),ids=new Set([primary.id,...s.actorSegments.filter(x=>x.actorId===a.id).map(x=>x.bodyId)]);
 req([...ids].every(id=>zero(body(s,id).velocityMps)&&zero(body(s,id).angularMomentum)&&!active(s,id)),'retirement requires resting unlinked anatomy');
 const joints=s.mechanics.joints.filter(j=>ids.has(j.a)||ids.has(j.b)||j.ownerBody===primary.id);
 req(joints.every(j=>j.ownerBody===primary.id&&ids.has(j.a)&&ids.has(j.b)),'retirement external joint');
 req(Array.isArray(c.detachJointIds)&&new Set(c.detachJointIds).size===c.detachJointIds.length&&c.detachJointIds.length===joints.length&&joints.every(j=>c.detachJointIds.includes(j.id)),'explicit retirement joint list');
 const frames=cin.observe(s.mechanics).joints.filter(j=>c.detachJointIds.includes(j.id));
 req(frames.every(j=>(j.kind==='slider'?j.transverseGapM:j.anchorGapM)<=1e-8&&(j.kind==='ball'||j.axisErrorRad<=1e-8&&j.angleRad!==null&&(j.kind==='slider'?Math.abs(j.angleRad)<=1e-8&&j.displacementM>=j.min&&j.displacementM<=j.max:j.angleRad>=j.min&&j.angleRad<=j.max))),'retirement requires undeformed joint frames');
 const related=s.mechanics.grips.filter(g=>ids.has(g.a)||ids.has(g.b));
 req(related.every(g=>g.status!=='active'),'release active grips first');
 // Other actors' historical incoming references stay valid because the
 // bodies remain. Archive only our outgoing inactive constraint rows.
 const archived=related.filter(g=>ids.has(g.a));
 const before=matter.audit(s.matter),energyBefore=energy(s),controller=s.locomotion?.find(b=>b.actorId===a.id)??null;
 if(controller)unbindLocomotion(s,{actor:a.id});
 s.mechanics.joints=s.mechanics.joints.filter(j=>!c.detachJointIds.includes(j.id));
 s.mechanics.grips=s.mechanics.grips.filter(g=>!archived.some(x=>x.id===g.id));
 s.actorBindings=s.actorBindings.filter(x=>x.actorId!==a.id);s.actorSegments=s.actorSegments.filter(x=>x.actorId!==a.id);
 s.mechanics.actuators=s.mechanics.actuators.filter(x=>x.body!==primary.id);
 const after=matter.audit(s.matter);req(JSON.stringify(before)===JSON.stringify(after)&&energy(s)===energyBefore,'retirement conservation');
 // This is disassembly and withdrawal of motor authority, not biological death.
 return {contractVersion:1,actorId:a.id,bodyIds:[...ids],detachedJoints:joints,archivedGrips:archived,controller,materialRetained:true,mechanicalBodiesRetained:true,actorAccountRetained:true,workUJ:0,mechanicalEnergyChangeJ:0};
}
// VASCULARIS: plan against native stocks and execute the existing atomic remesh.
function physiologicalRemodelAnchors(s,q,sourceShape,targetShape){
 const proposed=new Map([[q.from,sourceShape],[q.to,targetShape]]);
 const candidate=id=>({...body(s,id),shape:proposed.get(id)??body(s,id).shape});
 const migrations=[];
 for(const j of s.mechanics.joints.filter(j=>proposed.has(j.a)||proposed.has(j.b))){
  if(j.kind!=='ball')continue;
  const a=candidate(j.a),b=candidate(j.b);
  if(![a,b].every(x=>x.shape?.kind==='box'&&JSON.stringify(x.orientation)==='[1,0,0,0]'))continue;
  const needs=(x,p)=>p.some((v,i)=>Math.abs(v)>x.shape.halfM[i]+1e-8);
  if(needs(a,j.anchorALocalM)||needs(b,j.anchorBLocalM))migrations.push(commonBoxAnchorMigration(a,b,j));
 }
 return migrations;
}
function circulateMaterial(s,c){
 req(s.version===5&&Object.keys(c).every(k=>['id','kind','expectedRevision','networkId','sourceShape','targetShape','remodelMode'].includes(k))&&(c.remodelMode===undefined||c.remodelMode==='common-box-anchor-v1'),'vascular sample declaration');
 const plan=planVascularSample(s,c.networkId);req(plan.elapsedS>0,'vascular sample requires elapsed physical time');req(!passive(s,plan.actorId),'passive actor');
 const q=plan.selected;let transfer=null;
 if(q){req(c.sourceShape&&c.targetShape,'vascular remesh required');const jointAnchors=c.remodelMode?physiologicalRemodelAnchors(s,q,c.sourceShape,c.targetShape):undefined;transfer=growRestingAnatomy(s,{id:c.id,kind:'transfer-body-material',expectedRevision:c.expectedRevision,actor:plan.actorId,from:q.from,to:q.to,constituent:plan.constituent,grams:q.grams,phase:'liquid',purpose:'distribution',sourceShape:c.sourceShape,targetShape:c.targetShape,...(jointAnchors?{jointAnchors}:{})},true,true);}
 else req(c.sourceShape===undefined&&c.targetShape===undefined,'no-flow sample has no remesh');
 if(plan.phase){
  const a=actor(s,plan.actorId),pumpUJ=plan.pumpWorkUJ;
  req(nat(pumpUJ,1e15)&&a.workUJ>=pumpUJ,'pump work budget');
  a.workUJ-=pumpUJ;a.spentUJ+=pumpUJ;
  // Verify actual mass-driven compliance change, not merely the planned value.
  const n=effectiveVascularPolicy(s,plan.networkId),density=s.matter.materials[n.constituent].density;
  const stored=n.compartments.reduce((sum,c)=>{const g=slot(s,c.bodyId).grams[n.constituent][1];return sum+.5*c.stiffnessPaPerG*(g-c.referenceG+c.referencePressurePa/c.stiffnessPaPerG)**2/(1000*density);},0);
  req(Math.abs(stored-plan.complianceEnergyBeforeJ-(q?.complianceDeltaJ??0))<=1e-9*Math.max(1,stored,plan.complianceEnergyBeforeJ),'pump compliance witness');
 }
 const receipt=commitVascularSample(s,plan,transfer),perfusion=settlePerfusio(s,plan);
 return {...receipt,...(c.remodelMode?{remodelMode:c.remodelMode}:{}),...(perfusion?{perfusion}: {})};
}
// MET-09: keep the mechanical anatomy and ownership, suppress its motor authority.
function passivateAnatomy(s,c){
 req(s.version===5&&Object.keys(c).every(k=>['id','kind','expectedRevision','actor'].includes(k))&&!passive(s,c.actor),'passivation declaration');
 const a=actor(s,c.actor),primary=actorBody(s,a.id);
 req(!s.mechanics.grips.some(g=>g.status==='active'&&actorOwnsBody(s,a.id,g.a)),'release active grips first');
 const controller=s.locomotion?.find(b=>b.actorId===a.id)??null;
 if(controller)unbindLocomotion(s,{actor:a.id});
 const joints=s.mechanics.joints.filter(j=>j.ownerBody===primary.id),prior=joints.map(j=>({jointId:j.id,maxMotorEffort:j.maxMotorEffort}));
 for(const j of joints)j.maxMotorEffort=0;
 s.motorPassiveActorIds=[...(s.motorPassiveActorIds??[]),a.id];
 return {contractVersion:1,actorId:a.id,controller,formerMotorEfforts:prior,passiveJointIds:joints.map(j=>j.id),bodiesRetained:true,materialRetained:true,accountRetained:true,workUJ:0,model:'motor withdrawal; not biological death'};
}
// C07: dematerialization is forbidden; only the mechanical representation
// of an isolated quiescent stock can be withdrawn. Its material slot remains.
function restituteRestingMaterial(s,c){
 req(s.version===5&&Object.keys(c).every(k=>['id','kind','expectedRevision','actor','body'].includes(k)),'restitution declaration');
 const a=actor(s,c.actor),b=body(s,c.body),x=slot(s,b.id);
 req(mapped(s,b.id)&&!actorForBody(s,b.id)&&!b.fixed&&zero(b.velocityMps)&&zero(b.angularMomentum),'restitution requires unowned resting stock');
 req(zero(s.mechanics.gravityMps2),'restitution requires zero gravity');
 req(!s.mechanics.joints.some(j=>j.a===b.id||j.b===b.id||j.ownerBody===b.id)&&!s.mechanics.grips.some(g=>g.a===b.id||g.b===b.id)&&!s.links.some(l=>l.a===b.id||l.b===b.id||l.materialSlot===b.id)&&!s.mechanics.actuators.some(v=>v.body===b.id),'restitution requires no mechanical references');
 access(a,b);
 req(s.mechanics.bodies.every(y=>y.id===b.id||!convexWorldManifold(b,y).length),'restitution requires separated stock');
 const before=matter.audit(s.matter),energyBefore=energy(s),time=s.mechanics.timeS;
 s.mechanics.bodies=s.mechanics.bodies.filter(y=>y.id!==b.id);s.mappedIds=s.mappedIds.filter(id=>id!==b.id);
 req(JSON.stringify(matter.audit(s.matter))===JSON.stringify(before)&&energy(s)===energyBefore&&s.mechanics.timeS===time,'restitution conservation');
 return {contractVersion:1,bodyId:b.id,materialSlotId:x.id,massKg:b.massKg,positionM:x.positionM.slice(),constituentsG:x.grams.map(g=>g.slice()),withdrawnBody:copy(b),materialRetained:true,mechanicalBodyRemoved:true,workUJ:0,momentumDeltaKgMps:[0,0,0],angularMomentumDeltaKgM2ps:[0,0,0],mechanicalEnergyChangeJ:0,physicalTimeDeltaS:0,model:'isolated stock representation withdrawal; not material destruction or transport'};
}
// Restricted remesh of a separated, resting unowned stock. No constitutive
// transformation or manufacturing energy is claimed by this representation operation.
// FABRICATIO: the stock is the mass authority, not a second inventory.
function fabricationDebit(s,a,grams,additionalUJ=0){
 req(nat(additionalUJ,1e15),'fabrication additional work');
 const workUJ=grams*s.matter.handlingUJPerG+additionalUJ;
 const reserved=(s.perfusion??[]).filter(r=>s.genesis.vascularPolicy.find(n=>n.id===r.networkId).actorId===a.id).flatMap(r=>r.regions).reduce((n,r)=>n+r.remainingUJ,0);
 req(nat(workUJ,1e15)&&workUJ>0&&workUJ<=a.workUJ-reserved,'fabrication work budget');
 a.workUJ-=workUJ;a.spentUJ+=workUJ;return workUJ;
}
function solidFreeStock(s,x){
 return x.kind==='bulk'&&x.porosity===0&&mass(x)>0&&x.grams.every(g=>!g[1]&&!g[2])&&!bondedSlot(s,x.id)&&!(s.genesis.fuelPolicy??[]).some(n=>n.sourceBodyId===x.id);
}
function fabricationMaterialize(s,c){
 req(s.version===5&&Object.keys(c).every(k=>['id','kind','expectedRevision','actor','slotId','shape','orientation','friction','restitution'].includes(k)),'materialize declaration');
 const a=actor(s,c.actor),x=slot(s,c.slotId);
 req(solidFreeStock(s,x)&&!mapped(s,x.id)&&!s.mechanics.bodies.some(b=>b.id===x.id)&&s.mechanics.bodies.length<128,'unmapped solid stock required');access(a,x);
 req(c.shape&&['box','sphere','convex'].includes(c.shape.kind),'materialized shape');
 const volume=shapeVolume(c.shape),expected=matter.observe(s.matter,x.id).solidM3;
 req(Number.isFinite(volume)&&Math.abs(volume-expected)<=1e-8*Math.max(volume,expected),'materialized shape volume');
 const b=cin.create({gravityMps2:s.mechanics.gravityMps2,bodies:[{id:x.id,shape:c.shape,positionM:x.positionM,massKg:mass(x),fixed:false,orientation:c.orientation??[1,0,0,0],velocityMps:[0,0,0],angularMomentum:[0,0,0],friction:c.friction??.5,restitution:c.restitution??0}],actuators:[]}).bodies[0];
 for(const other of s.mechanics.bodies)req(convexWorldManifold(b,other).every(p=>p.depthM<=.0001),'materialize penetration');
 const workUJ=fabricationDebit(s,a,x.grams.flat().reduce((n,g)=>n+g,0));
 s.mechanics.bodies.push(b);s.mappedIds.push(x.id);
 return {contractVersion:1,bodyId:b.id,slotId:x.id,massKg:b.massKg,volumeM3:volume,workUJ,mechanicalPotentialIntroducedJ:-b.massKg*dot(s.mechanics.gravityMps2,b.positionM),model:'representation of existing stationary solid stock; handling tariff, not shaping chemistry'};
}
function fabricationCut(s,c){
 req(s.version===5&&Object.keys(c).every(k=>['id','kind','expectedRevision','actor','bodyId','newBodyId','axis','partitionRatio','toolBodyId','gripGroup','cutMode','diagonalAxes','diagonalSign','normalXYZ','offsetM','constitutiveMode','processZoneM'].includes(k))&&id(c.newBodyId),'cut declaration');
 const diagonal=c.cutMode==='diagonal-prism-v1',planar=c.cutMode==='convex-plane-v1';
 req(planar?c.axis===undefined&&c.diagonalAxes===undefined&&c.diagonalSign===undefined: c.normalXYZ===undefined&&c.offsetM===undefined&&(diagonal?c.axis===undefined&&c.partitionRatio?.numerator===1&&c.partitionRatio?.denominator===2:c.cutMode===undefined&&c.diagonalAxes===undefined&&c.diagonalSign===undefined&&[0,1,2].includes(c.axis)),'cut geometry mode');
 const a=actor(s,c.actor),b=body(s,c.bodyId),x=slot(s,b.id),tool=body(s,c.toolBodyId);
 req(mapped(s,b.id)&&solidFreeStock(s,x)&&!actorForBody(s,b.id)&&!b.fixed&&(b.shape.kind==='box'||planar&&b.shape.kind==='convex')&&JSON.stringify(b.orientation)==='[1,0,0,0]'&&zero(b.velocityMps)&&zero(b.angularMomentum)&&!s.links.some(l=>l.a===b.id||l.b===b.id)&&!s.mechanics.joints.some(j=>j.a===b.id||j.b===b.id)&&!s.mechanics.grips.some(g=>g.a===b.id||g.b===b.id),'resting unowned unconstrained solid box required');
 req(tool.id!==b.id&&mapped(s,tool.id)&&solidFreeStock(s,slot(s,tool.id))&&!actorForBody(s,tool.id)&&zero(tool.velocityMps)&&zero(tool.angularMomentum),'resting material tool required');
 const gs=s.mechanics.grips.filter(g=>g.group===c.gripGroup);
 req(gs.length&&gs.every(g=>g.status==='active'&&g.b===tool.id&&actorOwnsBody(s,a.id,g.a)),'active owned tool grip required');access(a,b,tool);
 req(!s.matter.slots.some(y=>y.id===c.newBodyId)&&!s.mechanics.bodies.some(y=>y.id===c.newBodyId)&&!s.journal.some(j=>['cut-solid-body','abrade-solid-body','recombine-solid-fragments'].includes(j.receipt.kind)&&(j.receipt.result.newBodyId===c.newBodyId||j.receipt.result.otherBodyId===c.newBodyId))&&s.mechanics.bodies.length<128,'fresh cut fragment identity');
 const p=diagonal||planar?null:partitionBox(b.positionM,b.shape.halfM,c.axis,c.partitionRatio);
 const d=planar?planarConvexPartition(b.positionM,b.shape,c.normalXYZ,c.offsetM,c.partitionRatio):diagonal?diagonalPrismPartition(b.positionM,b.shape.halfM,c.diagonalAxes,c.diagonalSign??1):null;
 const planeM=d?d.planeM:b.positionM[c.axis]-b.shape.halfM[c.axis]+2*p.leftHalf[c.axis];
 const pieces=d?d.fragments:[{shape:{kind:'box',halfM:p.leftHalf},positionM:p.left},{shape:{kind:'box',halfM:p.rightHalf},positionM:p.right}];
 const normal=d?d.normal:[0,1,2].map(i=>i===c.axis?1:0),points=convexWorldManifold(tool,b);
 req(points.length&&points.every(q=>q.depthM<=.0001)&&Math.min(...points.map(q=>dot(q.pointM,normal)))<=planeM+1e-10&&Math.max(...points.map(q=>dot(q.pointM,normal)))>=planeM-1e-10,'tool contact intersects cut plane');
 access(a,...points.map(q=>({positionM:q.pointM})));
 req(c.constitutiveMode===undefined?c.processZoneM===undefined:planar&&c.constitutiveMode==='uniaxial-elastic-envelope-v1','constitutive cut mode');
 const constitutive=c.constitutiveMode?toolContactEnvelope(s,{actorId:a.id,toolBodyId:tool.id,bodyId:b.id,gripGroup:c.gripGroup,cutAreaM2:d.cutAreaM2,processZoneM:c.processZoneM}):null;
 req(!constitutive||constitutive.admissible,'constitutive tool or actuator envelope exceeded');
 const before=matter.audit(s.matter),op=matter.step(s.matter,{id:c.id,kind:'split-bulk',expectedRevision:s.matter.revision,actor:a.id,slot:b.id,otherId:c.newBodyId,positionM:pieces[0].positionM,otherPositionM:pieces[1].positionM,partitionRatio:c.partitionRatio});
 req(!op.retry,'unexpected matter retry');s.matter=op.state;
 const make=(id,piece)=>cin.create({gravityMps2:s.mechanics.gravityMps2,bodies:[{...b,id,shape:piece.shape,positionM:piece.positionM,massKg:mass(slot(s,id))}],actuators:[]}).bodies[0];
 const fragments=[make(b.id,pieces[0]),make(c.newBodyId,pieces[1])];
 const afterBodies=s.mechanics.bodies.filter(y=>y.id!==b.id);
 for(const f of fragments)for(const y of [...afterBodies,...fragments])if(f.id!==y.id)req(convexWorldManifold(f,y).every(q=>q.depthM<=.0001),'cut penetration');
 req(fragments.reduce((n,f)=>n+f.massKg,0)===b.massKg||Math.abs(fragments.reduce((n,f)=>n+f.massKg,0)-b.massKg)<1e-10,'cut mass closure');
 const moment=fragments.reduce((n,f)=>add(n,mul(f.positionM,f.massKg)),[0,0,0]),residual=norm(sub(moment,mul(b.positionM,b.massKg)));
 req(residual<=1e-9*Math.max(1,b.massKg,norm(moment)),'cut first moment closure');
 s.mechanics.bodies=s.mechanics.bodies.map(y=>y.id===b.id?fragments[0]:y);s.mechanics.bodies.push(fragments[1]);s.mappedIds.push(c.newBodyId);
 const workUJ=fabricationDebit(s,actor(s,c.actor),Math.round(b.massKg*1000),constitutive?.workUJ??0);
 req(JSON.stringify(matter.audit(s.matter).constituentG)===JSON.stringify(before.constituentG),'cut constituent closure');
 return {contractVersion:1,actorId:a.id,bodyId:b.id,newBodyId:c.newBodyId,toolBodyId:tool.id,...(planar?{cutMode:c.cutMode,planeNormalXYZ:normal,offsetM:c.offsetM,cutAreaM2:d.cutAreaM2,inertiaResidualKgM2:d.inertiaResidualPerKgM2*b.massKg}:diagonal?{cutMode:c.cutMode,diagonalAxes:copy(c.diagonalAxes),diagonalSign:c.diagonalSign??1,planeNormalXYZ:normal}:{axis:c.axis}),partitionRatio:copy(c.partitionRatio),planeM,fragments:fragments.map(f=>({bodyId:f.id,massKg:f.massKg,shape:f.shape,positionM:f.positionM})),firstMomentResidualKgM:residual,workUJ,...(!d&&surfaceDamageRegions(s).some(x=>x.bodyId===b.id&&x.regions.length)?{regionPartition:pieces.map(p=>({halfM:p.shape.halfM,centre:sub(p.positionM,b.positionM)}))}:{}),...(constitutive?{constitutive}:{}),model:constitutive?'ideal geometric partition; funded reduced uniaxial elastic envelope, no fracture propagation':'ideal homogeneous planar partition with held tool contact; handling tariff only, no fracture, kerf or sharpness law'};
}

function wearSolid(s,b){
 const x=slot(s,b.id);
 return mapped(s,b.id)&&solidFreeStock(s,x)&&!actorForBody(s,b.id)&&!b.fixed&&b.shape.kind==='box'&&x.grams.filter(g=>g[0]>0).length===1&&b.massKg*1000<=1e6;
}
function registerToolWear(s,c){
 req(s.version===5&&Object.keys(c).every(k=>['id','kind','expectedRevision','actor','bodyId','axis','sign','specificProxyUJPerG','damageDepthM'].includes(k))&&[0,1,2].includes(c.axis)&&[-1,1].includes(c.sign)&&nat(c.specificProxyUJPerG,1e12)&&c.specificProxyUJPerG>0,'surface wear policy declaration');
 const a=actor(s,c.actor),b=body(s,c.bodyId);
 req(wearSolid(s,b)&&!surfaceWearHistory(s).some(x=>x.bodyId===b.id),'fresh homogeneous solid box wear policy');access(a,b);
 req(c.damageDepthM===undefined||num(c.damageDepthM,1e-6,Math.min(.01,b.shape.halfM[c.axis])),'declared surface damage depth');
 return {bodyId:b.id,actorId:a.id,axis:c.axis,sign:c.sign,specificProxyUJPerG:c.specificProxyUJPerG,shape:copy(b.shape),massG:slot(s,b.id).grams.flat().reduce((n,g)=>n+g,0),...(c.damageDepthM===undefined?{}:{damageDepthM:c.damageDepthM}),workUJ:0,model:'explicit calibrated proxy threshold required; no physical wear coefficient inferred'};
}
function abradeSolid(s,c){
 req(s.version===5&&Object.keys(c).every(k=>['id','kind','expectedRevision','actor','bodyId','newBodyId','maxGrams','repairMode'].includes(k))&&id(c.newBodyId)&&nat(c.maxGrams,1e6)&&c.maxGrams>0,'abrasion declaration');
 const a=actor(s,c.actor),b=body(s,c.bodyId),history=surfaceWearHistory(s).find(x=>x.bodyId===b.id);
 req(history&&history.actorId===a.id&&history.status==='active'&&wearSolid(s,b)&&history.eligibleG>0,'unspent observed wear dose required');
 req(!s.links.some(l=>l.a===b.id||l.b===b.id)&&!s.mechanics.joints.some(j=>j.a===b.id||j.b===b.id),'abrasion requires no attached structural constraints');
 const grips=s.mechanics.grips.filter(g=>g.a===b.id||g.b===b.id);
 req(grips.every(g=>g.b===b.id&&(g.status!=='active'||actorOwnsBody(s,a.id,g.a)&&g.axisALocal===undefined)),'simple owned grip required');
 req(!s.matter.slots.some(x=>x.id===c.newBodyId)&&!s.mechanics.bodies.some(x=>x.id===c.newBodyId)&&s.mechanics.bodies.length<128,'fresh abrasion fragment');
 req(!s.journal.some(j=>['cut-solid-body','abrade-solid-body','recombine-solid-fragments'].includes(j.receipt.kind)&&(j.receipt.result.newBodyId===c.newBodyId||j.receipt.result.otherBodyId===c.newBodyId)),'retired fragment identity');
 const removedG=Math.min(c.maxGrams,history.eligibleG);
 const spatial=surfaceDamageRegions(s).find(x=>x.bodyId===b.id);
 req(c.repairMode===undefined||c.repairMode==='surface-excision-v1','surface repair mode');
 req(removedG>=history.minimumFragmentG,'fragment below native minimum half extent');
 const remainingG=history.massG-removedG,ratio={numerator:remainingG,denominator:history.massG};
 const cut=partitionBox([0,0,0],b.shape.halfM,history.axis,history.sign===1?ratio:{numerator:removedG,denominator:history.massG});
 const local=[{halfM:cut.leftHalf,centre:cut.left},{halfM:cut.rightHalf,centre:cut.right}];
 if(history.sign===-1)local.reverse();
 const excision=c.repairMode?surfaceExcisionPlan(s,b.id,spatial,local):null;
 const rot=v=>rotateWearVector(b.orientation,v),inverse=v=>rotateWearVector([b.orientation[0],...mul(b.orientation.slice(1),-1)],v);
 const pos=local.map(p=>add(b.positionM,rot(p.centre)));
 const omega=mixedRigidInertia(b).angularRadps,omegaLocal=inverse(omega),before=matter.audit(s.matter),mechanicalBefore=energy(s);
 access(a,b,...pos.map(positionM=>({positionM})));
 // All material and rigid-field quantities are split at the same time boundary.
 const op=matter.step(s.matter,{id:c.id,kind:'split-bulk',expectedRevision:s.matter.revision,actor:a.id,slot:b.id,otherId:c.newBodyId,positionM:pos[0],otherPositionM:pos[1],partitionRatio:ratio});
 req(!op.retry,'unexpected matter retry');s.matter=op.state;
 const fragments=[b.id,c.newBodyId].map((id,i)=>{
  const p=local[i],m=mass(slot(s,id)),inertia=p.halfM.map((_,j)=>m/3*(p.halfM[(j+1)%3]**2+p.halfM[(j+2)%3]**2)),angularMomentum=rot(inertia.map((v,j)=>v*omegaLocal[j]));
  return cin.create({gravityMps2:s.mechanics.gravityMps2,bodies:[{...b,id,positionM:pos[i],shape:{kind:'box',halfM:p.halfM},massKg:m,velocityMps:add(b.velocityMps,cross(omega,sub(pos[i],b.positionM))),angularMomentum}],actuators:[]}).bodies[0];
 });
 const P=bs=>bs.reduce((n,x)=>add(n,mul(x.velocityMps,x.massKg)),[0,0,0]),J=bs=>bs.reduce((n,x)=>add(n,add(x.angularMomentum,cross(sub(x.positionM,b.positionM),mul(x.velocityMps,x.massKg)))),[0,0,0]);
 const dP=sub(P(fragments),P([b])),dJ=sub(J(fragments),J([b]));
 req(norm(dP)<=1e-9*Math.max(1,norm(P([b])))&&norm(dJ)<=1e-9*Math.max(1,norm(J([b]))),'abrasion momentum closure');
 for(const g of grips){
  const next=sub(g.anchorBLocalM,local[0].centre);
  req(g.status!=='active'||next.every((v,i)=>Math.abs(v)<=local[0].halfM[i]+.0001),'abrasion removes active grip anchor');
  g.anchorBLocalM=next;
 }
 const depth=(a,b)=>Math.max(0,...convexWorldManifold(a,b).map(p=>p.depthM));
 req(depth(...fragments)<=.0001,'abrasion seam penetration');
 for(const other of s.mechanics.bodies.filter(x=>x.id!==b.id))for(const child of fragments)req(depth(child,other)<=Math.max(.0001,depth(b,other)+1e-8),'abrasion increases penetration');
 s.mechanics.bodies=s.mechanics.bodies.map(x=>x.id===b.id?fragments[0]:x);s.mechanics.bodies.push(fragments[1]);s.mappedIds.push(c.newBodyId);
 const mechanicalEnergyChangeJ=energy(s)-mechanicalBefore;
 req(Math.abs(mechanicalEnergyChangeJ)<=1e-8*Math.max(1,Math.abs(mechanicalBefore)),'abrasion mechanical energy closure');
 const workUJ=fabricationDebit(s,actor(s,c.actor),removedG,excision?.additionalWorkUJ??0);
 req(JSON.stringify(matter.audit(s.matter).constituentG)===JSON.stringify(before.constituentG),'abrasion constituent closure');
 const consumedProxyUJ=removedG*history.specificProxyUJPerG,archivedProxyUJ=history.availableProxyUJ-consumedProxyUJ;
 return {bodyId:b.id,newBodyId:c.newBodyId,actorId:a.id,axis:history.axis,sign:history.sign,epoch:history.epoch,removedG,massGAfter:remainingG,shapeAfter:copy(fragments[0].shape),availableProxyUJ:history.availableProxyUJ,consumedProxyUJ,archivedProxyUJ,workUJ,momentumDeltaKgMps:dP,angularMomentumDeltaKgM2ps:dJ,mechanicalEnergyChangeJ,physicalTimeDeltaS:0,...(excision?{excision}:{}),...(spatial?.regions.length||spatial?.policy?{regionPartition:copy(local)}:{}),fragments:fragments.map(x=>({bodyId:x.id,massKg:x.massKg,shape:x.shape,positionM:x.positionM,velocityMps:x.velocityMps,angularMomentum:x.angularMomentum})),model:'reduced local-face slab shedding from observed friction proxy; rigid velocity field preserved; not microscopic fracture or exact dissipation'};
}

// Maintenance never erases historical damage or fabricates a fresh connector.
function serviceInstrumentJoint(s,c){
 req(s.version===5&&Object.keys(c).every(k=>['id','kind','expectedRevision','actor','jointId','gripGroup','mode'].includes(k))&&['derate','dismantle'].includes(c.mode),'instrument maintenance declaration');
 const a=actor(s,c.actor),owner=actorBody(s,a.id),j=s.mechanics.joints.find(j=>j.id===c.jointId),history=instrumentHistory(s).find(x=>x.jointId===c.jointId);
 req(j&&history&&history.status==='active'&&history.damage>0&&j.ownerBody===owner.id&&j.maxMotorEffort===0,'damaged owned passive instrument joint required');
 const connector=body(s,history.connectorBodyId),endpoints=[body(s,j.a),body(s,j.b)];
 req(endpoints.some(b=>b.id===connector.id)&&endpoints.every(b=>mapped(s,b.id)&&!actorForBody(s,b.id))&&solidFreeStock(s,slot(s,connector.id)),'material connector required');
 const grips=s.mechanics.grips.filter(g=>g.group===c.gripGroup);
 req(grips.length&&grips.every(g=>g.status==='active'&&g.b===connector.id&&actorOwnsBody(s,a.id,g.a)),'held connector required');
 access(a,...endpoints);
 const initial=s.journal.find(x=>x.receipt.kind==='funded-attach-joint'&&x.receipt.result.jointId===j.id);
 const original=JSON.parse(initial.command),before={maxForceN:j.maxForceN,maxTorqueNm:j.maxTorqueNm},mechanicalBefore=energy(s),balance=matter.audit(s.matter);
 let after=null;
 if(c.mode==='derate'){
  // Explicit conservative linear policy on the reduced fatigue index, not a
  // calibrated residual strength law. Reference the original installation.
  const scale=1-history.damage;
  after={maxForceN:Math.min(j.maxForceN,original.maxForceN*scale),maxTorqueNm:Math.min(j.maxTorqueNm,original.maxTorqueNm*scale)};
  req(after.maxForceN<j.maxForceN||after.maxTorqueNm<j.maxTorqueNm,'no new maintenance derating');
  Object.assign(j,after);
 }else s.mechanics=cin.detachJoint(s.mechanics,j.id);
 const workUJ=fabricationDebit(s,a,slot(s,connector.id).grams.flat().reduce((n,g)=>n+g,0));
 req(energy(s)===mechanicalBefore&&JSON.stringify(matter.audit(s.matter).constituentG)===JSON.stringify(balance.constituentG),'instrument maintenance closure');
 return {jointId:j.id,connectorBodyId:connector.id,actorId:a.id,mode:c.mode,damage:history.damage,before,after,workUJ,mechanicalEnergyChangeJ:0,physicalTimeDeltaS:0,model:'funded passive maintenance; linear derating of reduced fatigue index or conservative dismantling; no repair or fatigue reset'};
}

// Reduced reconditioning of separated resting material. Never resets damage.
function reconditionSolid(s,c){
 req(s.version===5&&Object.keys(c).every(k=>['id','kind','expectedRevision','actor','body','shape'].includes(k)),'reconditioning declaration');
 const b=body(s,c.body),a=actor(s,c.actor);
 req(solidFreeStock(s,slot(s,b.id))&&!s.links.some(l=>l.a===b.id||l.b===b.id),'free solid stock required');
 const before=energy(s),balance=matter.audit(s.matter),r=remeshRestingBody(s,c);
 const workUJ=fabricationDebit(s,a,slot(s,b.id).grams.flat().reduce((n,g)=>n+g,0));
 req(energy(s)===before&&JSON.stringify(matter.audit(s.matter).constituentG)===JSON.stringify(balance.constituentG),'reconditioning closure');
 return {...r,bodyId:b.id,shapeBefore:b.shape,shapeAfter:copy(body(s,b.id).shape),workUJ,model:'paid equal-volume resting primitive reconditioning; no material healing'};
}
// Recombine only directly recorded sibling boxes at their actual common seam.
function recombineSolid(s,c){
 req(s.version===5&&Object.keys(c).every(k=>['id','kind','expectedRevision','actor','bodyId','otherBodyId','axis','mode','toolBodyId','gripGroup'].includes(k))&&[0,1,2].includes(c.axis)&&c.bodyId!==c.otherBodyId,'recombination declaration');
 const incorporation=c.mode==='material-incorporation-v1';
 req(incorporation?id(c.toolBodyId)&&id(c.gripGroup):c.mode===undefined&&c.toolBodyId===undefined&&c.gripGroup===undefined,'recombination mode');
 const a=actor(s,c.actor),b=body(s,c.bodyId),d=body(s,c.otherBodyId),x=slot(s,b.id),y=slot(s,d.id),ids=[b.id,d.id];
 const history=s.journal.filter(j=>['cut-solid-body','abrade-solid-body'].includes(j.receipt.kind)&&j.receipt.result.bodyId===b.id&&j.receipt.result.newBodyId===d.id);
 req((incorporation||history.length===1)&&!s.journal.some(j=>j.receipt.kind==='recombine-solid-fragments'&&j.receipt.result.otherBodyId===d.id),'direct unrecombined siblings required');
 req([b,d].every(v=>mapped(s,v.id)&&solidFreeStock(s,slot(s,v.id))&&!actorForBody(s,v.id)&&!v.fixed&&v.shape.kind==='box'&&JSON.stringify(v.orientation)==='[1,0,0,0]'&&zero(v.velocityMps)&&zero(v.angularMomentum))&&!s.links.some(l=>ids.includes(l.a)||ids.includes(l.b))&&!s.mechanics.joints.some(l=>ids.includes(l.a)||ids.includes(l.b))&&!s.mechanics.grips.some(l=>ids.includes(l.a)||ids.includes(l.b)),'resting unowned unconstrained sibling boxes required');
 access(a,b,d);
 const axis=c.axis,h=b.shape.halfM.slice(),k=d.shape.halfM,delta=sub(d.positionM,b.positionM);
 req(h.every((n,i)=>i===axis||Math.abs(n-k[i])<=1e-12&&Math.abs(delta[i])<=1e-10)&&Math.abs(Math.abs(delta[axis])-h[axis]-k[axis])<=1e-10,'matching physical seam required');
 req(convexWorldManifold(b,d).length>=3,'actual sibling face contact required');
 let incorporationEvidence=null;
 if(incorporation){
  const lineage=materialLineage(s),lots=ids.map(id=>lineage.live.find(x=>x.bodyId===id));
  req(lots.every(x=>x?.complete),'incorporation requires complete material provenance');
  req(x.grams.filter(g=>g[0]>0).length===1&&y.grams.filter(g=>g[0]>0).length===1&&x.grams.findIndex(g=>g[0]>0)===y.grams.findIndex(g=>g[0]>0),'incorporation requires same homogeneous solid');
  const tool=body(s,c.toolBodyId),gs=s.mechanics.grips.filter(g=>g.group===c.gripGroup);
  req(!ids.includes(tool.id)&&mapped(s,tool.id)&&solidFreeStock(s,slot(s,tool.id))&&!actorForBody(s,tool.id)&&zero(tool.velocityMps)&&zero(tool.angularMomentum)&&gs.length&&gs.every(g=>g.status==='active'&&g.b===tool.id&&actorOwnsBody(s,a.id,g.a)),'incorporation requires held resting tool');
  access(a,tool);
  const seam=b.positionM[axis]+Math.sign(delta[axis])*h[axis];
  const contacts=[b,d].map(v=>convexWorldManifold(tool,v));
  req(contacts.every(ps=>ps.length>=3&&ps.every(p=>p.depthM<=.0001)&&ps.some(p=>Math.abs(p.pointM[axis]-seam)<=1e-8)),'tool must contact both sides of incorporation seam');
  incorporationEvidence={mode:c.mode,toolBodyId:tool.id,gripGroup:c.gripGroup,seamM:seam,origins:lots.map(x=>({bodyId:x.bodyId,rootGrams:copy(x.rootGrams),damageSources:copy(x.damageSources)}))};
 }
 h[axis]+=k[axis];const gm=x.grams.flat().reduce((n,g)=>n+g,0),gn=y.grams.flat().reduce((n,g)=>n+g,0);
 const total=gm+gn,gcd=(a,b)=>b?gcd(b,a%b):a,g=gcd(gm,total),ratio={numerator:gm/g,denominator:total/g};
 const before=energy(s),balance=matter.audit(s.matter);
 const op=matter.step(s.matter,{id:c.id,kind:'merge-bulk',expectedRevision:s.matter.revision,actor:a.id,slot:b.id,otherId:d.id,partitionRatio:ratio});
 req(!op.retry,'unexpected matter retry');s.matter=op.state;
 const next=cin.create({gravityMps2:s.mechanics.gravityMps2,bodies:[{...b,positionM:slot(s,b.id).positionM,shape:{kind:'box',halfM:h},massKg:mass(slot(s,b.id))}],actuators:[]}).bodies[0];
 for(const other of s.mechanics.bodies.filter(v=>!ids.includes(v.id)))req(convexWorldManifold(next,other).every(p=>p.depthM<=.0001),'recombination penetration');
 s.mechanics.bodies=s.mechanics.bodies.filter(v=>v.id!==d.id).map(v=>v.id===b.id?next:v);s.mappedIds=s.mappedIds.filter(id=>id!==d.id);
 const workUJ=fabricationDebit(s,actor(s,c.actor),total),mechanicalEnergyChangeJ=energy(s)-before;
 req(Math.abs(mechanicalEnergyChangeJ)<=1e-8*Math.max(1,Math.abs(before))&&JSON.stringify(matter.audit(s.matter).constituentG)===JSON.stringify(balance.constituentG),'recombination closure');
 return {bodyId:b.id,otherBodyId:d.id,massG:total,shapeAfter:copy(next.shape),partitionRatio:ratio,workUJ,mechanicalEnergyChangeJ,...(surfaceDamageRegions(s).some(x=>ids.includes(x.bodyId)&&x.regions.length)?{regionMerge:[sub(b.positionM,next.positionM),sub(d.positionM,next.positionM)]}:{}),...(incorporationEvidence?{incorporation:incorporationEvidence}:{}),model:incorporation?'paid ideal homogeneous material incorporation at a contacted seam; not welding or damage healing':'paid ideal homogeneous sibling recombination at existing seam; not welding or damage healing'};
}

function remeshRestingBody(s,c){
 req(s.version===5,'cinematica world required');const a=actor(s,c.actor),b=body(s,c.body),x=slot(s,b.id);
 req(mapped(s,b.id)&&!actorForBody(s,b.id)&&zero(b.velocityMps)&&zero(b.angularMomentum)&&!s.mechanics.joints.some(j=>j.a===b.id||j.b===b.id)&&!s.mechanics.grips.some(g=>g.a===b.id||g.b===b.id)&&!active(s,b.id),'resting unowned unconstrained stock required');access(a,b);
 req(['sphere','box'].includes(b.shape.kind)&&['sphere','box'].includes(c.shape?.kind),'centered primitive remesh');
 const p=matter.observe(s.matter,x.id),volume=shapeVolume(c.shape);req(Number.isFinite(volume)&&Math.abs(volume-p.solidM3)<=1e-8*Math.max(volume,p.solidM3),'shape volume mismatch');
 const next=cin.create({gravityMps2:s.mechanics.gravityMps2,bodies:[{...b,shape:c.shape}],actuators:[]}).bodies[0];
 for(const other of s.mechanics.bodies)if(other.id!==b.id)req(!convexWorldManifold(b,other).length&&!convexWorldManifold(next,other).length,'remesh requires separated stock');
 replaceBody(s,next);
 return {body:b.id,massKg:b.massKg,volumeM3:volume,mechanicalEnergyChangeJ:0,model:'resting stock geometry; constitutive work not modeled'};
}
// ONT-C03/C04: reduced conservative material migration between two
// represented resting bodies. Both shapes are admitted by the native kernel.
// No unrepresented momentum, chemical reaction, or live joint migration.
function growRestingAnatomy(s,c,articulated=false,metabolic=false){
 req(s.version===5,'cinematica world required');
 req(Object.keys(c).every(k=>['id','kind','expectedRevision','actor','from','to','constituent','grams','sourceShape','targetShape',...(articulated?['jointLimits','jointAnchors']:[]),...(metabolic?['phase','purpose']:[])].includes(k)),'growth command fields');
 const a=actor(s,c.actor),source=body(s,c.from),target=body(s,c.to);
 const ownFrom=actorOwnsBody(s,a.id,source.id),ownTo=actorOwnsBody(s,a.id,target.id);
 const scope=metabolic?(c.purpose==='intake'&&!actorForBody(s,source.id)&&ownTo||c.purpose==='distribution'&&ownFrom&&ownTo||c.purpose==='excretion'&&ownFrom&&!actorForBody(s,target.id)):(!actorForBody(s,source.id)||articulated&&ownFrom)&&ownTo;
 req(source!==target&&mapped(s,source.id)&&mapped(s,target.id)&&scope,'growth source and recipient ownership');
 if(metabolic)req(condensed(s)&&['solid','liquid'].includes(c.phase),'condensed material transfer profile');
 if(!articulated)req(!s.locomotion?.some(b=>b.actorId===a.id),'growth requires unbound locomotion');
 const bodies=[source,target],ids=new Set(bodies.map(b=>b.id));
 for(const b of bodies){
  req(!b.fixed&&zero(b.velocityMps)&&zero(b.angularMomentum),'growth requires exact rest');
  req(['sphere','box'].includes(b.shape.kind)&&!active(s,b.id)&&!bondedSlot(s,b.id),'growth requires unlinked primitive stock');
 }
 const touchedJoints=s.mechanics.joints.filter(j=>ids.has(j.a)||ids.has(j.b)),touchedGrips=s.mechanics.grips.filter(g=>ids.has(g.a)||ids.has(g.b));
 if(!articulated)req(!touchedJoints.length&&!touchedGrips.length,'growth requires detached joints and grips');
 const controller=articulated?prepareGrowthController(s,a.id):null;
 if(articulated){
  const primary=actorBody(s,a.id);
  req(touchedJoints.every(j=>j.ownerBody===primary.id&&actorOwnsBody(s,a.id,j.a)&&actorOwnsBody(s,a.id,j.b)),'growth joint ownership');
  const related=new Set([...touchedJoints,...touchedGrips].flatMap(j=>[j.a,j.b]));
  req([...related].every(id=>zero(body(s,id).velocityMps)&&zero(body(s,id).angularMomentum)),'connected bodies require exact rest');
 }
 access(a,source,target);
 // Use native contact evidence, not just abstract reach or a shared cell.
 const contact=convexWorldManifold(source,target);
 const partitionLiquid=metabolic&&c.phase==='liquid'&&c.purpose==='distribution'&&s.vascularPartitions?.some(p=>[p.bodyId,p.newBodyId].some(id=>ids.has(id)));
 req(contact.length?contact.every(p=>Number.isFinite(p.depthM)&&p.depthM<=.0001):partitionLiquid&&partitionFaceWithinRoundoff(source,target),'growth requires confirmed nonpenetrating contact');
 const from=slot(s,source.id),to=slot(s,target.id),i=c.constituent;
 req(Number.isInteger(i)&&i>=0&&i<s.matter.materials.length&&nat(c.grams,1e12)&&c.grams>0,'growth quantity');
 const phase=metabolic?c.phase:'solid',kPhase=phase==='liquid'?1:0;
 for(const x of [from,to])req(x.kind==='bulk'&&x.porosity===0&&x.grams.every((g,j)=>metabolic?!g[2]:!g[1]&&!g[2]&&(j===i||!g[0])),'growth requires homogeneous solid constituent or declared condensed stock');
 if(metabolic)req(from.grams[i][kPhase]>=c.grams&&mass(from)>c.grams/1000&&mass(to)>0,'transfer retains positive source and target mass');
 else req(from.grams[i][0]>c.grams&&to.grams[i][0]>0,'growth retains positive source and target mass');
 // At exact rest and equal gravitational potential per unit mass, migration
 // carries zero momentum and changes neither potential nor kinetic energy.
 const gravity=s.mechanics.gravityMps2;
 req(Math.abs(dot(gravity,sub(source.positionM,target.positionM)))<=1e-12,'growth requires equal gravitational potential');
 const before=matter.audit(s.matter),timeS=s.mechanics.timeS,energyBefore=energy(s),inertiaBefore=bodies.map(b=>mixedRigidInertia(b));
 const massBefore=bodies.map(b=>b.massKg),volumeBefore=bodies.map(b=>shapeVolume(b.shape));
 const op=matter.step(s.matter,{id:c.id,kind:'transfer',expectedRevision:s.matter.revision,actor:a.id,from:source.id,to:target.id,constituent:i,phase,grams:c.grams});
 req(!op.retry,'unexpected matter retry');s.matter=op.state;
 const next=bodies.map((b,k)=>{
  const shape=k===0?c.sourceShape:c.targetShape,x=slot(s,b.id),p=matter.observe(s.matter,x.id);
  req(shape&&['sphere','box'].includes(shape.kind),'growth primitive shape');
  const volume=shapeVolume(shape),expected=metabolic?p.volumeM3:p.solidM3;req(Number.isFinite(volume)&&Math.abs(volume-expected)<=1e-8*Math.max(volume,expected),'growth shape volume mismatch');
  return cin.create({gravityMps2:gravity,bodies:[{...b,shape,massKg:mass(x)}],actuators:[]}).bodies[0];
 });
 const proposed=s.mechanics.bodies.map(b=>next.find(n=>n.id===b.id)??b);
 for(const x of next)for(const y of proposed)if(x.id!==y.id){
  const old=convexWorldManifold(body(s,x.id),body(s,y.id)),fresh=convexWorldManifold(x,y);
  const oldDepth=Math.max(0,...old.map(p=>p.depthM));
  req(fresh.every(p=>Number.isFinite(p.depthM)&&p.depthM<=Math.min(.0001,oldDepth+1e-10)),'growth introduces penetration');
 }
 const jointChanges=[],gripWitnesses=[];
 if(articulated){
  const changed=new Map(next.map(b=>[b.id,b])),oldObs=cin.observe(s.mechanics);
  const localMargin=(b,p)=>b.shape.kind==='sphere'?b.shape.radiusM-norm(p):Math.min(...p.map((x,k)=>b.shape.halfM[k]-Math.abs(x)));
  const anchor=(id,p,surface=false)=>{
   const b=changed.get(id);if(!b)return;
   const margin=localMargin(b,p);req(margin>=-1e-8&&(!surface||Math.abs(margin)<=1e-8),surface?'growth grip anchor leaves surface':'growth joint anchor leaves material');
  };
  const limits=c.jointLimits??[];
  req(Array.isArray(limits)&&limits.length<=touchedJoints.length&&new Set(limits.map(x=>x.jointId)).size===limits.length&&limits.every(x=>x&&Object.keys(x).every(k=>['jointId','min','max','maxMotorEffort'].includes(k))&&touchedJoints.some(j=>j.id===x.jointId)),'growth joint limits');
  const migrations=c.jointAnchors??[];
  req(Array.isArray(migrations)&&migrations.length<=touchedJoints.length&&new Set(migrations.map(x=>x?.jointId)).size===migrations.length&&migrations.every(x=>x&&Object.keys(x).every(k=>['jointId','anchorALocalM','anchorBLocalM'].includes(k))&&touchedJoints.some(j=>j.id===x.jointId)&&[x.anchorALocalM,x.anchorBLocalM].every(p=>Array.isArray(p)&&p.length===3&&p.every(Number.isFinite))),'growth anchor migration declaration');
  for(const j of touchedJoints){
   const migration=migrations.find(x=>x.jointId===j.id),oldFrame=oldObs.joints.find(x=>x.id===j.id);
   let migrationWitness=null;
   if(migration){
    const ba=changed.get(j.a)??body(s,j.a),bb=changed.get(j.b)??body(s,j.b);
    req([ba,bb].every(b=>['sphere','box'].includes(b.shape.kind)),'migration primitive anchors');
    req(localMargin(ba,migration.anchorALocalM)>=-1e-8&&localMargin(bb,migration.anchorBLocalM)>=-1e-8,'migration anchor leaves material');
    const proposedJoint={...j,anchorALocalM:copy(migration.anchorALocalM),anchorBLocalM:copy(migration.anchorBLocalM)},f=articulatedJointFrame(ba,bb,proposedJoint);
    const da=sub(f.anchorAWorldM,oldFrame.anchorAWorldM),db=sub(f.anchorBWorldM,oldFrame.anchorBWorldM);
    req(norm(da)<=.05&&norm(db)<=.05&&norm(sub(da,db))<=1e-10,'migration requires equal world displacement');
    access(a,{positionM:f.anchorAWorldM},{positionM:f.anchorBWorldM});
    migrationWitness={before:{anchorALocalM:copy(j.anchorALocalM),anchorBLocalM:copy(j.anchorBLocalM),anchorAWorldM:oldFrame.anchorAWorldM,anchorBWorldM:oldFrame.anchorBWorldM},worldDisplacementM:da};
    j.anchorALocalM=proposedJoint.anchorALocalM;j.anchorBLocalM=proposedJoint.anchorBLocalM;
   }
   anchor(j.a,j.anchorALocalM);anchor(j.b,j.anchorBLocalM);
   const patch=limits.find(x=>x.jointId===j.id),prior={min:j.min??null,max:j.max??null,maxMotorEffort:j.maxMotorEffort};
   if(patch){
    req(j.kind!=='ball'&&num(patch.min,j.min,0)&&num(patch.max,0,j.max)&&patch.min<patch.max&&num(patch.maxMotorEffort,0,j.maxMotorEffort),'growth may only tighten motor limits');
    j.min=patch.min;j.max=patch.max;j.maxMotorEffort=patch.maxMotorEffort;
   }
   const f=migration?articulatedJointFrame(changed.get(j.a)??body(s,j.a),changed.get(j.b)??body(s,j.b),j):oldFrame,q=j.kind==='slider'?f.displacementM:j.kind==='hinge'?f.angleRad:null;
   req((j.kind==='slider'?f.transverseGapM:f.anchorGapM)<=j.maxGapM&&(j.kind==='ball'||f.axisErrorRad<=j.maxAxisErrorRad&&f.angleRad!==null&&q>=j.min-j.limitTolerance&&q<=j.max+j.limitTolerance),'growth joint frame inadmissible');
   jointChanges.push({jointId:j.id,...(migrationWitness?{migration:migrationWitness}:{}),anchorAWorldM:f.anchorAWorldM,anchorBWorldM:f.anchorBWorldM,anchorALocalM:j.anchorALocalM,anchorBLocalM:j.anchorBLocalM,before:prior,after:{min:j.min??null,max:j.max??null,maxMotorEffort:j.maxMotorEffort}});
  }
  for(const g of touchedGrips.filter(g=>g.status==='active')){
   anchor(g.a,g.anchorALocalM,true);anchor(g.b,g.anchorBLocalM,true);
   const f=oldObs.grips.find(x=>x.id===g.id);
   req(f.anchorGapM<=g.releaseDistanceM&&(!g.axisALocal||f.axisErrorRad<=g.maxAxisErrorRad),'growth grip frame inadmissible');
   gripWitnesses.push({gripId:g.id,group:g.group,anchorAWorldM:f.anchorAWorldM,anchorBWorldM:f.anchorBWorldM,anchorGapM:f.anchorGapM});
  }
 }
 for(const n of next)replaceBody(s,n);
 syncActuatorLedgers(s);
 if(articulated)cin.observe(s.mechanics);
 const controllerMigration=controller?finishGrowthController(s,a.id,controller):null;
 const after=matter.audit(s.matter),energyChangeJ=energy(s)-energyBefore,workUJ=op.receipt.workUJ;
 req(before.constituentG.every((g,j)=>g===after.constituentG[j])&&before.heatUJ===after.heatUJ&&before.latentUJ===after.latentUJ&&before.workRemainingUJ-after.workRemainingUJ===workUJ&&after.workSpentUJ-before.workSpentUJ===workUJ,'growth material and work ledger');
 req(s.mechanics.timeS===timeS&&Math.abs(energyChangeJ)<=1e-8,'growth mechanical energy closure');
 const changes=next.map((n,k)=>({bodyId:n.id,massBeforeKg:massBefore[k],massAfterKg:n.massKg,volumeBeforeM3:volumeBefore[k],volumeAfterM3:shapeVolume(n.shape),inertiaBefore:inertiaBefore[k],inertiaAfter:mixedRigidInertia(n)}));
 return {contractVersion:1,actorId:a.id,from:source.id,to:target.id,constituent:{...s.matter.materials[i].ref},grams:c.grams,workUJ,changes,constituentDeltaG:before.constituentG.map(()=>0),momentumDeltaKgMps:[0,0,0],angularMomentumDeltaKgM2ps:[0,0,0],mechanicalEnergyChangeJ:energyChangeJ,physicalTimeDeltaS:0,...(articulated?{jointChanges,gripWitnesses,controllerMigration}:{}),...(metabolic?{phase,purpose:c.purpose,materialModel:'condensed-rigid-v1',chemicalConversionUJ:0}:{}),model:metabolic?'quiescent condensed transfer; homogeneous rigid equivalent, no fluid transport or chemistry':articulated?'quiescent articulated growth with retained anchors; constitutive chemistry not modeled':'quiescent homogeneous solid transfer and native rigid-body growth; constitutive chemistry not modeled'};
}
function replaceBody(s,b){const i=s.mechanics.bodies.findIndex(x=>x.id===b.id);s.mechanics.bodies[i]=b;slot(s,b.id).positionM=b.positionM.slice();}
function work(a,j){const n=Math.ceil(j*1e6);req(nat(n,1e15)&&n<=a.workUJ,'work budget');a.workUJ-=n;a.spentUJ+=n;return n;}
function access(a,...bs){req(bs.every(b=>norm(sub(a.positionM,b.positionM))<=a.reachM),'reach');}
function bondedSlot(s,i){return typeof i==='string'&&s.links.some(l=>(!l.broken||l.cohesive?.allocation)&&l.materialSlot===i);}
function active(s,i){return s.links.some(l=>!l.broken&&(l.a===i||l.b===i));}
function restoreStructuralLink(s,c,remodel=false){
 req(condensed(s)&&Object.keys(c).every(k=>['id','kind','expectedRevision','actor','networkId','bodyId','linkId','areaM2','thicknessM','law'].includes(k)),'structural repair declaration');
 const i=s.links.findIndex(l=>l.id===c.linkId),l=s.links[i];
 req(l&&l.broken===!remodel&&typeof l.materialSlot==='string'&&(c.bodyId===l.a||c.bodyId===l.b),'broken or active material-backed link required');
 const a=body(s,l.a),b=body(s,l.b),agent=actor(s,c.actor),x=slot(s,l.materialSlot);
 req([a,b].every(y=>actorOwnsBody(s,c.actor,y.id)&&!y.fixed&&zero(y.velocityMps)&&zero(y.angularMomentum))&&!mapped(s,x.id)&&!s.links.some(y=>y.id!==l.id&&!y.broken&&y.materialSlot===x.id),'resting owned endpoints and available bond stock required');
 access(agent,a,b,x);
 req(num(c.areaM2,1e-8,1e4)&&num(c.thicknessM,1e-6,.1),'structural repair geometry');
 const points=convexWorldManifold(a,b);req(points.length>=3&&points.every(p=>Number.isFinite(p.depthM)&&p.depthM<=.0001),'structural repair face contact');
 const centre=mul(points.reduce((sum,c)=>add(sum,c.pointM),[0,0,0]),1/points.length),normal=points[0].normal;
 const area=Math.abs(points.reduce((sum,c,i)=>sum+dot(cross(sub(c.pointM,centre),sub(points[(i+1)%points.length].pointM,centre)),normal),0))*.5;
 req(c.areaM2<=area+1e-12&&norm(sub(centre,x.positionM))<=c.thicknessM,'structural repair contact area or deposit');
 const constituent=x.grams.findIndex(g=>g[0]>0);
 req(constituent>=0&&x.grams.every((g,i)=>g[1]===0&&g[2]===0&&(i===constituent||g[0]===0)),'homogeneous solid repair stock required');
 if(remodel){
  const original=s.journal.find(j=>['bond','funded-bond'].includes(j.receipt.kind)&&j.receipt.result.link===l.id),law=original?JSON.parse(original.command).law:null;
  req(law&&c.law&&Object.keys(law).length===Object.keys(c.law).length&&Object.keys(law).every(k=>law[k]===c.law[k]),'remodel retains original material law');
  req(norm(sub(a.positionM,b.positionM))===l.restLengthM,'remodel requires unloaded link');
 }
 const material=evaluateMixtureBond(s.matter,x.id,c.law),grams=Math.ceil(c.areaM2*c.thicknessM*s.matter.materials[constituent].density*1000);
 req(nat(grams,1e12)&&grams>0&&grams<=x.grams[constituent][0]&&c.areaM2*c.thicknessM<=material.volumeM3+1e-12,'insufficient repair stock');
 const stiffnessNpm=material.youngPa*c.areaM2/c.thicknessM,breakForceN=material.cohesionPa*c.areaM2;
 req(stiffnessNpm>0&&breakForceN>0&&(remodel||stiffnessNpm<=l.stiffnessNpm*(1+1e-12)&&breakForceN<=l.breakForceN*(1+1e-12)),'repair cannot exceed prior capacity');
 if(remodel)req(stiffnessNpm!==l.stiffnessNpm||breakForceN!==l.breakForceN,'remodel requires capacity change');
 const plan=planStructuralRepair(s,c,grams,constituent),before=energy(s),ledger=matter.audit(s.matter);
 const repaired=axial.create(a,b,{id:l.id,restLengthM:norm(sub(a.positionM,b.positionM)),stiffnessNpm:remodel?stiffnessNpm:Math.min(stiffnessNpm,l.stiffnessNpm),breakForceN:remodel?breakForceN:Math.min(breakForceN,l.breakForceN)});
 s.links[i]={...repaired,materialSlot:l.materialSlot};
 const funding=settleStructuralRepair(s,c,plan),after=matter.audit(s.matter);
 req(JSON.stringify(after.constituentG)===JSON.stringify(ledger.constituentG)&&after.workRemainingUJ===ledger.workRemainingUJ-plan.workUJ&&after.workSpentUJ===ledger.workSpentUJ+plan.workUJ&&energy(s)===before,'structural repair closure');
 return {contractVersion:1,linkId:l.id,actorId:c.actor,bodyId:c.bodyId,networkId:c.networkId,materialSlot:l.materialSlot,previousCapacity:{stiffnessNpm:l.stiffnessNpm,breakForceN:l.breakForceN},restoredCapacity:{stiffnessNpm:repaired.stiffnessNpm,breakForceN:repaired.breakForceN},...funding,workUJ:plan.workUJ,mechanicalCapacityRestored:!remodel,...(remodel?{mechanicalCapacityRemodeled:true}:{}),storedJ:0,physicalTimeDeltaS:0,model:remodel?'funded reconfiguration of existing unloaded native bond stock; no chemical or thermal process modeled':'reconditioned native solid bond at current relaxed length; funded work not thermalized'};
}
function linkEnergy(s){return s.links.reduce((e,l)=>e+(l.broken?0:l.cohesive?cohesiveEnergy(l,body(s,l.a),body(s,l.b)):.5*l.stiffnessNpm*(norm(sub(body(s,l.a).positionM,body(s,l.b).positionM))-l.restLengthM)**2),0);}
function energy(s){return linkEnergy(s)+s.mechanics.bodies.reduce((e,b)=>e+(b.fixed?0:.5*b.massKg*dot(b.velocityMps,b.velocityMps)+.5*dot(b.angularMomentum,mixedRigidInertia(b).angularRadps)-b.massKg*dot(s.mechanics.gravityMps2,b.positionM)),0);}
function syncActuatorLedgers(s){if(s.version<4)return;for(const x of s.actorBindings){const a=actor(s,x.actorId),r=s.mechanics.actuators.find(y=>y.body===x.bodyId);req(r,'actuator binding');r.remainingUJ=a.workUJ;r.spentUJ=a.spentUJ;r.initialUJ=a.initialWorkUJ;}}
function activeLinkRates(s){
 const rates=new Map();for(const l of s.links){if(l.broken)continue;for(const i of [l.a,l.b]){const b=body(s,i);if(!b.fixed)rates.set(i,(rates.get(i)??0)+(l.cohesive?cohesiveRate(l,b):l.stiffnessNpm/b.massKg));}}
 return [...rates.values()];
}
export function minimumNativeLinkSubsteps(s,durationS){
 req(s.version===5&&num(durationS,1e-6,1),'stable advance options');
 const rates=activeLinkRates(s);
 const admissible=n=>rates.every(r=>durationS/n*Math.sqrt(2*r)<=.1);
 let n=Math.max(1,Math.ceil(durationS*Math.sqrt(2*Math.max(0,...rates))/.1));
 while(n<=L.substeps&&!admissible(n))n++;
 req(Number.isSafeInteger(n)&&n<=L.substeps,'stable advance requires shorter duration');
 while(n>1&&admissible(n-1))n--;
 return n;
}
function advance(s,c){
 req(num(c.durationS,1e-6,1)&&Number.isInteger(c.substeps)&&c.substeps>=1&&c.substeps<=L.substeps&&Number.isInteger(c.iterations)&&c.iterations>=1&&c.iterations<=64,'advance options');
 const previousTimeS=s.mechanics.timeS,h=c.durationS/c.substeps,end=previousTimeS+c.durationS;
 req(activeLinkRates(s).every(r=>h*Math.sqrt(2*r)<=.1),'aggregate link step guard');req(end>s.mechanics.timeS&&end<=1e9,'clock');
 // Only exact rest in zero gravity, no links and no broadphase candidates is admitted.
 if(s.version<3&&c.adaptive!==false&&zero(s.mechanics.gravityMps2)&&s.links.every(x=>x.broken)&&s.mechanics.bodies.every(b=>zero(b.velocityMps)&&zero(b.angularMomentum))){
  const p=(s.version>=2?mixedOrientedCandidates:orientedCandidates)(s.mechanics.bodies);if(!p.pairs.length){s.mechanics.timeS=end;return {mode:'invariant-rest',work:p.work,energyChangeJ:0,fractureLossJ:0,splitResidualJ:0,projectionChangeJ:0,impulseChangeJ:0,freeDriftJ:0};}
 }
 const spentBefore=new Map(s.matter.actors.map(a=>[a.id,a.spentUJ]));
 const activeBefore=s.regeneration?new Set(s.links.filter(l=>!l.broken).map(l=>l.id)):null;
 req(!s.motorPassiveActorIds?.length||!c.equilibrium,'equilibrium unavailable with passive anatomy');
 const before=energy(s);let fracture=0,projection=0,impulse=0,free=0,workUnits=0;const gripReports=[];let externalChangeJ=0;const actuationReceipts=[];
 const wrenches=s.version>=4?(c.wrenches??[]):[];req(Array.isArray(wrenches)&&wrenches.length<=128&&wrenches.every(x=>!passive(s,x.actor)),'wrenches or passive actor');const nativeWrenches=wrenches.map(x=>({body:actorBody(s,x.actor).id,forceN:x.forceN,torqueNm:x.torqueNm}));
 const kernel=c.kernel??'reference';
 req(['reference','nucleus','nucleus-parallel'].includes(kernel)&&(kernel==='reference'||s.version===5&&s.mechanics.populationProfile==='scala-v1'),'physical packed execution profile');
 const locomotion=s.version===5&&s.locomotion?.length?prepareWorldLocomotion(s,c):null;
 const contractions=s.version===5?[...(c.contractions??[]),...(locomotion?.contractions??[])]:[];req(Array.isArray(c.contractions??[])&&contractions.length<=32,'contractions');
 const nativeSamples=locomotion?[]:null;const toolPairs=c.toolLoadPairs??[],toolContactLoads=[],toolFriction=[];
 const interfaceIds=c.observeInterfaceLinks??[],interfaceLoads=[],cohesiveLoads=[];
 const alignmentIds=c.observeAlignmentLinks??[],alignmentSamples=[];
 req(Array.isArray(alignmentIds)&&alignmentIds.length<=16&&new Set(alignmentIds).size===alignmentIds.length&&(!alignmentIds.length||s.version===5)&&alignmentIds.every(i=>id(i)&&s.links.some(l=>l.id===i&&l.cohesive)),'cohesive alignment observation declaration');
 const sampleAlignment=(k,phase)=>{
  for(const linkId of alignmentIds){
   const o=observeCohesiveAlignment(s,linkId);
   if(o)alignmentSamples.push({linkId,outerSubstep:k,phase,durationS:h,timeS:previousTimeS+(k+(phase==='post'?1:0))*h,observation:o,activeGrips:s.mechanics.grips.filter(g=>g.status==='active'&&o.bodyIds.includes(g.b)).map(g=>({a:g.a,b:g.b,group:g.group}))});
  }
 };
 req(Array.isArray(interfaceIds)&&interfaceIds.length<=16&&new Set(interfaceIds).size===interfaceIds.length&&(!interfaceIds.length||s.version===5)&&interfaceIds.every(i=>id(i)&&s.links.some(l=>l.id===i&&!l.broken&&l.materialSlot!==undefined)),'material interface observation declaration');
 req(c.observeToolFriction===undefined||typeof c.observeToolFriction==='boolean'&&s.version===5&&toolPairs.length>0,'tool friction observation requires pairs');
 req(Array.isArray(toolPairs)&&toolPairs.length<=16&&(!toolPairs.length||s.version===5)&&new Set(toolPairs.map(p=>JSON.stringify([p.toolBodyId,p.workpieceBodyId].sort()))).size===toolPairs.length&&toolPairs.every(p=>p&&Object.keys(p).length===2&&id(p.toolBodyId)&&id(p.workpieceBodyId)&&p.toolBodyId!==p.workpieceBodyId&&mapped(s,p.toolBodyId)&&mapped(s,p.workpieceBodyId)&&!actorForBody(s,p.toolBodyId)&&!actorForBody(s,p.workpieceBodyId)),'tool load observation pairs');
 let gripFallbackSubsteps=0;for(const x of contractions){const j=s.mechanics.joints.find(j=>j.id===x.jointId);req(j&&!passive(s,x.actor)&&j.ownerBody===actorBody(s,x.actor).id,'motor ownership or passive actor');}
 const attenuation=attenuateMotors(s,nativeWrenches,contractions,c.equilibrium);
 for(let k=0;k<c.substeps;k++){
  if(alignmentIds.length)sampleAlignment(k,'pre');
  const kicks=new Map(),angularKicks=new Map();for(let i=0;i<s.links.length;i++){const l=s.links[i];if(l.broken)continue;const a=body(s,l.a),b=body(s,l.b),ia=a.fixed?0:1/a.massKg,ib=b.fixed?0:1/b.massKg;
   if(l.cohesive){
    const r=evaluateCohesive(l,a,b);s.links[i]=r.link;fracture+=r.fractureLossJ;
    for(const [x,f,t] of [[a,r.forceOnAN,r.torqueOnANm],[b,r.forceOnBN,r.torqueOnBNm]]){kicks.set(x.id,add(kicks.get(x.id)??[0,0,0],mul(f,h/x.massKg)));angularKicks.set(x.id,add(angularKicks.get(x.id)??[0,0,0],mul(t,h)));}
    if(interfaceIds.includes(l.id))cohesiveLoads.push({linkId:l.id,outerSubstep:k,phase:'kick',durationS:h,patches:r.samples,forceOnAN:r.forceOnAN,forceOnBN:r.forceOnBN,torqueOnANm:r.torqueOnANm,torqueOnBNm:r.torqueOnBNm,fractureLossJ:r.fractureLossJ});
    workUnits+=l.cohesive.patches.length;continue;
   }
   req(h*Math.sqrt(l.stiffnessNpm*(ia+ib))<=.1,'link step guard');
   const r=axial.evaluate(l,a,b);s.links[i]=r.link;fracture+=r.fractureLossJ;
   if(interfaceIds.includes(l.id))interfaceLoads.push(interfaceSample(l,r,k,'kick',h));
   for(const [x,f] of [[a,r.forceOnAN],[b,r.forceOnBN]])if(!x.fixed)kicks.set(x.id,add(kicks.get(x.id)??[0,0,0],mul(f,h/x.massKg)));
  }
  const linkImpulses=locomotion?[...kicks].map(([i,dv])=>({body:i,impulseNs:mul(dv,body(s,i).massKg)})):null;
  for(const [i,dv] of kicks){const b=body(s,i);b.velocityMps=add(b.velocityMps,dv);}for(const [i,dj] of angularKicks){const b=body(s,i);b.angularMomentum=add(b.angularMomentum,dj);}
  const toolBefore=toolPairs.length?observeInstrumentContactGeometry(s,toolPairs):null;
  const r=model(s).step(s.mechanics,{durationS:h,substeps:1,iterations:c.iterations,...(s.version>=2?{skinM:c.skinM??.0001,maxSteps:c.maxSteps??4096}:{}),...(s.version>=4?{actuationSteps:1,wrenches:attenuation.wrenches}:{}),...(s.version===5?{contractions:attenuation.contractions,...(locomotion||toolPairs.length?{observeMobileReactions:true}:{}),...(c.observeToolFriction?{toolFrictionPairs:toolPairs}:{}),...(locomotion||c.equilibrium!==undefined?{equilibrium:c.equilibrium??null}:{}),...(kernel!=='reference'?{kernel,compiled:true,accelerator:true,topology:cin.compileTopology(s.mechanics)}:{})}:{})});
  if(kernel!=='reference')gripFallbackSubsteps+=(r.report.execution??[]).reduce((n,e)=>n+(e.nucleus?.gripFallbackSubsteps??0),0);
  if(locomotion)nativeSamples.push({report:r.report,linkImpulses});s.mechanics=r.state;if(toolPairs.length)toolContactLoads.push(...instrumentContactLoads(toolPairs,toolBefore,observeInstrumentContactGeometry(s,toolPairs),r.report,h,k));if(c.observeToolFriction)for(const sample of r.report.constraints)for(const f of sample.toolFriction??[])toolFriction.push({...f,toolShape:copy(body(s,f.toolBodyId).shape),toolMassG:slot(s,f.toolBodyId).grams.flat().reduce((n,g)=>n+g,0),outerSubstep:k,durationS:h});workUnits+=r.report.work+s.links.length;req(workUnits<=L.work,'work cap');
  if(s.version===3)gripReports.push({outerSubstep:k,grips:r.report.grips});
  if(s.version>=4){externalChangeJ+=r.report.externalChangeJ;gripReports.push({outerSubstep:k,constraints:r.report.constraints});for(const x of s.actorBindings){const a=actor(s,x.actorId),ledger=s.mechanics.actuators.find(y=>y.body===x.bodyId),debit=a.workUJ-ledger.remainingUJ;req(nat(debit,a.workUJ)&&ledger.spentUJ===a.spentUJ+debit,'actuator debit');a.workUJ-=debit;a.spentUJ+=debit;}for(const x of r.report.receipts)actuationReceipts.push({...x,outerSubstep:k});}
  projection+=r.report.projectionChangeJ;impulse+=r.report.impulseChangeJ;free+=r.report.freeDriftJ;
  for(let i=0;i<s.links.length;i++){const l=s.links[i];if(l.broken)continue;const r=l.cohesive?evaluateCohesive(l,body(s,l.a),body(s,l.b),h):axial.evaluate(l,body(s,l.a),body(s,l.b));s.links[i]=r.link;fracture+=r.fractureLossJ;if(l.cohesive){workUnits+=l.cohesive.patches.length;if(interfaceIds.includes(l.id))cohesiveLoads.push({linkId:l.id,outerSubstep:k,phase:'post',durationS:h,patches:r.samples,forceOnAN:r.forceOnAN,forceOnBN:r.forceOnBN,torqueOnANm:r.torqueOnANm,torqueOnBNm:r.torqueOnBNm,fractureLossJ:r.fractureLossJ});}else if(interfaceIds.includes(l.id))interfaceLoads.push(interfaceSample(l,r,k,'post',h));}
  if(alignmentIds.length)sampleAlignment(k,'post');
 }
 s.mechanics.timeS=end;for(const i of s.mappedIds)slot(s,i).positionM=body(s,i).positionM.slice();
 for(const l of s.links)if(!l.broken&&l.materialSlot!==undefined)slot(s,l.materialSlot).positionM=mul(add(body(s,l.a).positionM,body(s,l.b).positionM),.5);
 if(s.version>=3)for(const x of s.actorBindings)actor(s,x.actorId).positionM=body(s,x.bodyId).positionM.slice();
 const locomotionReport=locomotion?finishWorldLocomotion(s,locomotion,nativeSamples):null;
 const metabolism=chargeMetabolicSample(s,spentBefore),regionalVital=chargeRegionalVital(s),regeneration=recordDamage(s,regionalVital,activeBefore?s.links.filter(l=>l.broken&&activeBefore.has(l.id)):[]),physiologicalRebalance=rebalanceRegionalReservations(s,previousTimeS);
 const instrumentLoads=s.version===5?sampledInstrumentLoads(s,gripReports,h):[];
 // Passive rigid constraints store no explicit elastic energy. Release at
 // the sample boundary, never invent a fracture impulse or material loss.
 for(const row of instrumentLoads.filter(r=>r.failed)){s.mechanics=cin.detachJoint(s.mechanics,row.jointId);s.mechanics.cache=[];s.mechanics.lastStepS=0;}
 const delta=energy(s)-before;return {mode:'numeric',...(alignmentIds.length?{alignmentSamples}:{}),...(cohesiveLoads.length?{cohesiveLoads}:{}),...(interfaceIds.length?{interfaceLoads}:{}),...(instrumentLoads.length?{instrumentLoads}:{}),...(toolContactLoads.length?{toolContactLoads}:{}),...(c.observeToolFriction?{toolFriction}:{}),...(metabolism?{metabolism}:{}),...(regionalVital?{regionalVital}:{}),...(regeneration?{regeneration}:{}),...(physiologicalRebalance?{physiologicalRebalance}:{}),...(attenuation.report?{motorAttenuation:attenuation.report}:{}),...(kernel!=='reference'?{executionKernel:kernel,gripFallbackSubsteps}:{}),...(locomotion?{locomotion:locomotionReport}:{}),...(s.version>=3?{gripReports}:{}),...(s.version>=4?{externalChangeJ,actuationReceipts}:{}),work:workUnits,energyChangeJ:delta,fractureLossJ:fracture,splitResidualJ:delta+fracture-projection-impulse-free-externalChangeJ,projectionChangeJ:projection,impulseChangeJ:impulse,freeDriftJ:free};
}
function stepWorld(state,command){
 audit(state);req(command&&id(command.id)&&typeof command.kind==='string','command');const encoded=JSON.stringify(command);req(encoded.length<=8192,'command size');
 const prior=state.journal.find(x=>x.id===command.id);if(prior){req(prior.command===encoded,'transaction conflict');return {state:copy(state),receipt:copy(prior.receipt),retry:true};}
 req(command.expectedRevision===state.revision&&state.revision<L.transactions,'revision conflict');
 const s=copy(state);let r;
 req(command.kind==='retire-anatomy'||![command.actor,command.operation?.actor,command.funding?.fromActorId].some(id=>passive(s,id)),'passive actor has no active authority');
 if(command.kind==='set-locomotion-intent')r=setLocomotionIntent(s,command);
 else if(command.kind==='create-actor')r=createFundedActor(s,command);
 else if(command.kind==='admit-anatomy')r=admitAnatomy(s,command);
 else if(command.kind==='release-anatomy')r=releaseAnatomy(s,command);
 else if(command.kind==='materialize-solid-stock')r=fabricationMaterialize(s,command);
 else if(command.kind==='cut-solid-body')r=fabricationCut(s,command);
 else if(command.kind==='register-tool-wear')r=registerToolWear(s,command);
 else if(command.kind==='abrade-solid-body')r=abradeSolid(s,command);
 else if(command.kind==='service-instrument-joint')r=serviceInstrumentJoint(s,command);
 else if(command.kind==='recondition-solid-body')r=reconditionSolid(s,command);
 else if(command.kind==='recombine-solid-fragments')r=recombineSolid(s,command);
 else if(command.kind==='remesh-resting-body')r=remeshRestingBody(s,command);
 else if(command.kind==='grow-anatomy')r=growRestingAnatomy(s,command);
 else if(command.kind==='grow-articulated-anatomy')r=growRestingAnatomy(s,command,true);
 else if(command.kind==='split-anatomical-body')r=splitAnatomicalBody(s,command);
 else if(command.kind==='merge-anatomical-bodies')r=mergeAnatomicalBodies(s,command);
 else if(command.kind==='restore-structural-link')r=restoreStructuralLink(s,command);
 else if(command.kind==='remodel-structural-link')r=restoreStructuralLink(s,command,true);
 else if(command.kind==='repair-tissue'){
  const plan=planRepair(s,command),purpose=actorOwnsBody(s,command.actor,command.from)?'distribution':'intake';
  const {networkId,...transferCommand}=command;
  const transfer=growRestingAnatomy(s,{...transferCommand,kind:'transfer-body-material',phase:'solid',purpose},true,true);
  r=settleRepair(s,command,plan,transfer);
 }
 else if(command.kind==='emit-psi-pulse')r=issuePerturbation(s,command);
 else if(command.kind==='extend-vascular-network'){
  req(s.version===5,'cinematica world required');
  const before=energy(s),a=actor(s,command.actor),n=effectiveVascularPolicy(s,command.networkId);
  req(n.actorId===a.id&&n.compartments.every(c=>zero(body(s,c.bodyId).velocityMps)&&zero(body(s,c.bodyId).angularMomentum)),'extension requires resting owned network');
  const x=body(s,command.edge?.a),y=body(s,command.edge?.b);access(a,x,y);
  const pts=convexWorldManifold(x,y);
  req(pts.length>=3&&pts.every(q=>Number.isFinite(q.depthM)&&q.depthM<=.0001)&&pts.slice(1).some((q,i)=>pts.slice(i+2).some(z=>norm(cross(sub(q.pointM,pts[0].pointM),sub(z.pointM,pts[0].pointM)))>1e-12)),'extension requires confirmed face contact');
  const ledger=matter.audit(s.matter);
  r=extendVascularNetwork(s,command);
  req(JSON.stringify(matter.audit(s.matter))===JSON.stringify(ledger)&&energy(s)===before,'extension conservation');
 }
 else if(command.kind==='reconfigure-vascular-network'){
  req(s.version===5,'cinematica world required');
  const before=energy(s),a=actor(s,command.actor),n=s.genesis.vascularPolicy?.find(n=>n.id===command.networkId);
  req(n&&n.actorId===a.id&&n.compartments.every(c=>zero(body(s,c.bodyId).velocityMps)&&zero(body(s,c.bodyId).angularMomentum)),'reconfiguration requires resting owned network');
  r=reconfigureVascularEdges(s,command);
  for(const e of r.edgesAfter){const x=body(s,e.a),y=body(s,e.b);access(a,x,y);const points=convexWorldManifold(x,y);req(points.length&&points.every(p=>Number.isFinite(p.depthM)&&p.depthM<=.0001),'reconfiguration requires confirmed contact');}
  req(energy(s)===before,'reconfiguration mechanical energy closure');
 }
 else if(command.kind==='adapt-physiology')r=adaptPhysiology(s,command);
 else if(command.kind==='allocate-functional-work')r=allocateFunctionalWork(s,command);
 else if(command.kind==='allocate-regional-work')r=allocateRegionalWork(s,command);
 else if(command.kind==='circulate-material')r=circulateMaterial(s,command);
 else if(command.kind==='transfer-body-material')r=convertIntakeLot(s,command,growRestingAnatomy(s,command,true,true));
 else if(command.kind==='passivate-anatomy')r=passivateAnatomy(s,command);
 else if(command.kind==='retire-anatomy')r=retireAnatomy(s,command);
 else if(command.kind==='restitute-material')r=restituteRestingMaterial(s,command);
 else if(command.kind==='bind-locomotion'){
  req(s.version===5,'cinematica world required');r=bindLocomotion(s,command);
 }else if(command.kind==='unbind-locomotion'){
  req(s.version===5,'cinematica world required');r=unbindLocomotion(s,command);
 }else if(command.kind==='matter'){
  const c=command.operation;req(c&&!['split-bulk','merge-bulk'].includes(c.kind),'bulk topology requires anatomical transaction');req(c&&[c.from,c.to,c.slot].every(i=>!mapped(s,i)),'mapped solid mass requires mechanical remesh');req([c.from,c.to,c.slot].every(i=>!bondedSlot(s,i)),'active bond material reserved');
  const out=matter.step(s.matter,{...c,id:command.id,expectedRevision:s.matter.revision});s.matter=out.state;r=out.receipt;
 }else if(command.kind==='attach-joint'||command.kind==='funded-attach-joint'){
  const funded=command.kind==='funded-attach-joint';
  req(command.constitutiveMode===undefined||funded&&command.constitutiveMode==='uniform-traction-ceiling-v1'&&command.contactIndex==='centroid','connector constitutive mode');
  req(!s.journal.some(j=>j.receipt.kind==='funded-attach-joint'&&j.receipt.result.fatigue&&j.receipt.result.jointId===command.jointId),'instrument joint identity retired');
  // A new constraint identifier is not evidence that damaged material was
  // repaired. Until material-lineage-aware replacement exists, refuse the
  // same damaged endpoint pair, including the untracked attach path.
  const damaged=new Set(instrumentHistory(s).filter(r=>r.damage>0).map(r=>r.jointId));
  req(command.replacementMode==='recycle-v1'||!s.journal.some(j=>{
   if(j.receipt.kind!=='funded-attach-joint'||!damaged.has(j.receipt.result.jointId))return false;
   const q=JSON.parse(j.command);
   return q.a===command.a&&q.b===command.b||q.a===command.b&&q.b===command.a;
  }),'damaged material connection requires genuine replacement');
  const fatigue=command.fatigue===undefined?null:validateInstrumentFatigue(command.fatigue);
  req(!fatigue||funded&&command.constitutiveMode==='uniform-traction-ceiling-v1','fatigue requires material connector');
  let replacement=null,residual=null;
  req(command.replacementMode===undefined||['lineage-v1','recycle-v1'].includes(command.replacementMode)&&command.replacesJointId!==undefined,'replacement provenance mode');
  if(command.replacesJointId!==undefined){
   req(funded&&fatigue&&id(command.replacesJointId)&&command.constitutiveMode==='uniform-traction-ceiling-v1','tracked material replacement required');
   const h=instrumentHistory(s).find(x=>x.jointId===command.replacesJointId);
   const record=s.journal.find(x=>x.receipt.kind==='funded-attach-joint'&&x.receipt.result.jointId===command.replacesJointId);
   req(h&&record&&h.damage>0&&['maintenance-dismantled','fatigue-released'].includes(h.status)&&!s.mechanics.joints.some(j=>j.id===h.jointId),'retired damaged joint required');
   req(!s.journal.some(j=>j.receipt.kind==='funded-attach-joint'&&j.receipt.result.replacement?.replacesJointId===h.jointId),'replacement already installed');
   const old=JSON.parse(record.command),survivor=old.a===h.connectorBodyId?old.b:old.a,spare=command.connectorBodyId;
   req(old.actor===command.actor&&old.jointKind===command.jointKind&&spare!==h.connectorBodyId&&spare!==survivor&&[command.a,command.b].includes(survivor)&&[command.a,command.b].includes(spare),'distinct connector and original surviving endpoint required');
   req(s.mappedIds.includes(h.connectorBodyId)&&s.mappedIds.includes(spare)&&!s.mechanics.joints.some(j=>[j.a,j.b].includes(spare))&&!s.links.some(j=>[j.a,j.b].includes(spare)),'physical spare and recovered old connector required');
   const provenance=materialMaintenanceHistory(s).find(x=>x.bodyId===spare);
   const recycled=command.replacementMode==='lineage-v1'?materialLineage(s).live.find(x=>x.bodyId===spare):null;
   if(command.replacementMode==='recycle-v1'){
    residual=residualConnectorHistory(s,[spare,survivor]);req(residual.admissible&&!actorForBody(s,spare),'residual connector history not admissible');
   }else if(command.replacementMode==='lineage-v1')req(recycled?.admissibleSpare&&!actorForBody(s,spare),'spare lineage incomplete, damaged or previously connected');
   else{
   req(!provenance||!provenance.retired&&!provenance.damageSources.length&&!provenance.parents.length&&!provenance.events.some(e=>e.kind==='funded-attach-joint'),'spare has prior damage or connection lineage');
   req(!s.journal.some(j=>['attach-joint','funded-attach-joint','attach','bond','funded-bond'].includes(j.receipt.kind)&&[JSON.parse(j.command).a,JSON.parse(j.command).b].includes(spare)),'spare has prior mechanical connection');
   req(s.genesis.matter.slots.some(x=>x.id===spare)&&!s.matter.journal.some(j=>{const q=JSON.parse(j.command);return [q.from,q.to,q.slot,q.otherId].includes(spare);}), 'spare must be an untransferred original stock');
   }
   const oldBody=body(s,h.connectorBodyId),newBody=body(s,spare),survivingBody=body(s,survivor);
   req(!convexWorldManifold(oldBody,newBody).some(p=>p.depthM>.0001),'replacement intersects retired connector');
   req([newBody,survivingBody].every(x=>norm(x.velocityMps)<=.05&&norm(mixedRigidInertia(x).angularRadps)<=1),'replacement requires low-speed native contact');
   replacement={replacesJointId:h.jointId,oldConnectorBodyId:h.connectorBodyId,newConnectorBodyId:spare,survivingBodyId:survivor,oldDamage:h.damage,oldStatus:h.status,...(recycled?{provenanceMode:'lineage-v1',spareOriginGrams:copy(recycled.rootGrams),spareVersion:recycled.version}:{}),model:'new connection at actual contact; old damage retained; survivor healing not asserted'};
  }
  req(s.version===5,'cinematica world required');const a=actor(s,command.actor),owner=actorBody(s,a.id),b=body(s,command.a),c=body(s,command.b);req(mapped(s,b.id)&&mapped(s,c.id)&&num(command.maxForceN,0,a.forceN)&&num(command.maxTorqueNm,0,a.torqueNm),'joint capacity');const points=convexWorldManifold(b,c),p=command.contactIndex==='centroid'&&points.length>=3?{pointM:mul(points.reduce((sum,c)=>add(sum,c.pointM),[0,0,0]),1/points.length)}:points[command.contactIndex];req(p,'confirmed contact required');access(a,{positionM:p.pointM});
  let installation=null;
  if(funded){
   req(['ball','hinge','slider'].includes(command.jointKind)&&(command.maxMotorEffort??0)===0,'passive fabrication joint required');
   const connector=body(s,command.connectorBodyId);
   req([b.id,c.id].includes(connector.id)&&!actorForBody(s,connector.id)&&solidFreeStock(s,slot(s,connector.id))&&[b,c].every(x=>!actorForBody(s,x.id)&&(replacement||zero(x.velocityMps)&&zero(x.angularMomentum))),'resting material connector and workpieces required');
   const gs=s.mechanics.grips.filter(g=>g.group===command.gripGroup);
   req(gs.length&&gs.every(g=>g.status==='active'&&g.b===connector.id&&actorOwnsBody(s,a.id,g.a)),'held connector required');
   const constitutive=command.constitutiveMode?connectorContactEnvelope(s,b.id,c.id):null;
   req(!constitutive||command.maxForceN<=constitutive.forceCeilingN&&command.maxTorqueNm<=constitutive.torqueCeilingNm,'connector constitutive ceiling exceeded');
   req(!residual||command.maxForceN<=constitutive.forceCeilingN*residual.capacityScale&&command.maxTorqueNm<=constitutive.torqueCeilingNm*residual.capacityScale,'residual connector capacity exceeded');
   const grams=slot(s,connector.id).grams.flat().reduce((n,g)=>n+g,0),workUJ=fabricationDebit(s,a,grams);
   installation={connectorBodyId:connector.id,connectorMassG:grams,workUJ,...(constitutive?{constitutive}:{}),...(fatigue?{fatigue}:{}),...(replacement?{replacement}:{}),...(residual?{residual}:{}),model:constitutive?'passive native articulation with reduced material admission ceilings; not a fracture model':'passive native articulation on existing connector; handling tariff, not fastener strength derivation'};
  }
  s.mechanics=cin.attachJoint(s.mechanics,{id:command.jointId,ownerBody:owner.id,a:b.id,b:c.id,kind:command.jointKind,contactIndex:command.contactIndex,axisWorld:command.axisWorld,min:command.min,max:command.max,limitTolerance:command.limitTolerance,maxAxisErrorRad:command.maxAxisErrorRad,maxGapM:command.maxGapM,maxForceN:command.maxForceN,maxTorqueNm:command.maxTorqueNm,maxMotorEffort:command.maxMotorEffort});r={jointId:command.jointId,status:'attached',...(installation??{})};
 }else if(command.kind==='detach-joint'){
  req(s.version===5,'cinematica world required');const owner=actorBody(s,command.actor),j=s.mechanics.joints.find(j=>j.id===command.jointId);req(j&&j.ownerBody===owner.id,'joint ownership');s.mechanics=cin.detachJoint(s.mechanics,j.id);r={jointId:j.id,status:'detached'};
 }else if(command.kind==='constrain'||command.kind==='funded-constrain'){
  const funded=command.kind==='funded-constrain';req(!funded||s.version===5,'funded grip requires v5');
  req(s.version>=4,'actuated world required');const a=actor(s,command.actor),hand=s.version===5&&command.manipulatorBody!==undefined?body(s,command.manipulatorBody):actorBody(s,a.id),target=body(s,command.body);req(actorOwnsBody(s,a.id,hand.id),'manipulator ownership');req(mapped(s,target.id)&&id(command.group)&&!s.journal.some(x=>x.receipt.kind==='retire-anatomy'&&x.receipt.result.archivedGrips.some(g=>g.group===command.group))&&num(command.preloadN,0,a.gripN)&&num(command.maxForceN,0,a.forceN)&&num(command.maxTorqueNm,0,a.torqueNm),'constraint capacity');
  const points=convexWorldManifold(hand,target);req(Array.isArray(command.contactIndices)&&command.contactIndices.every(i=>Number.isInteger(i)&&points[i]),'confirmed contact required');access(a,...command.contactIndices.map(i=>({positionM:points[i].pointM})));
  const installationWorkUJ=funded?fabricationDebit(s,a,slot(s,target.id).grams.flat().reduce((n,g)=>n+g,0)):0;
  s.mechanics=(s.version===5?cin.attachGrip:act.attach)(s.mechanics,{id:command.group,kind:command.constraintKind,a:hand.id,b:target.id,contactIndices:command.contactIndices,preloadN:command.preloadN,friction:a.gripFriction,maxForceN:command.maxForceN,maxTorqueNm:command.maxTorqueNm,releaseDistanceM:command.releaseDistanceM,axisWorld:command.axisWorld,maxAxisErrorRad:command.maxAxisErrorRad});r={group:command.group,status:'active',actor:a.id,body:target.id,...(funded?{workUJ:installationWorkUJ,model:'native grip admission with material handling tariff; dynamic actuation funded separately'}:{})};
 }else if(command.kind==='release-constraint'){
  req(s.version>=4,'actuated world required');actorBody(s,command.actor);const gs=s.mechanics.grips.filter(g=>g.group===command.group);req(gs.length&&gs.every(g=>actorOwnsBody(s,command.actor,g.a)),'constraint ownership');s.mechanics=(s.version===5?cin.releaseGrip:act.release)(s.mechanics,command.group);r={group:command.group,status:'released'};
 }else if(command.kind==='grasp'){
  req(s.version===3,'dynamic world required');const a=actor(s,command.actor),hand=actorBody(s,a.id),target=body(s,command.body);req(mapped(s,target.id)&&id(command.gripId)&&num(command.preloadN,0,a.gripN),'grip admission');
  const points=convexWorldManifold(hand,target),p=points[command.contactIndex];req(p,'confirmed contact required');access(a,{positionM:p.pointM});
  s.mechanics=grip.attach(s.mechanics,{id:command.gripId,a:hand.id,b:target.id,contactIndex:command.contactIndex,preloadN:command.preloadN,friction:a.gripFriction,maxForceN:a.forceN,maxTorqueNm:a.torqueNm,releaseDistanceM:command.releaseDistanceM});r={gripId:command.gripId,status:'active',actor:a.id,body:target.id};
 }else if(command.kind==='release-grip'){
  req(s.version===3,'dynamic world required');const hand=actorBody(s,command.actor),g=s.mechanics.grips.find(x=>x.id===command.gripId);req(g?.a===hand.id,'grip ownership');s.mechanics=grip.release(s.mechanics,g.id);r={gripId:g.id,status:'released'};
 }else if(command.kind==='actuate'){
  req(s.version===3,'dynamic world required');const a=actor(s,command.actor),hand=actorBody(s,a.id);const out=grip.actuate(s.mechanics,{body:hand.id,impulseNs:command.impulseNs,effortIntervalS:command.effortIntervalS,maxForceN:a.forceN,workBudgetJ:a.workUJ/1e6});const w=work(a,out.receipt.workJ);s.mechanics=out.state;r={...out.receipt,actor:a.id,workUJ:w};
 }else if(command.kind==='carry'){
  req(s.version<3,'prescribed carry disabled; use dynamic grasp and actuation');
  const b=body(s,command.body),a=actor(s,command.actor);req(mapped(s,b.id)&&!active(s,b.id),'carry binding or link');
  const out=manipulation.carry(b,s.mechanics.bodies,{path:command.path,actorPositionM:a.positionM,reachM:a.reachM,maxForceN:a.forceN,maxGripN:a.gripN,friction:a.gripFriction,gravityMps2:s.mechanics.gravityMps2,durationS:command.durationS,workBudgetJ:a.workUJ/1e6});req(out.accepted,out.reason);
  const w=work(a,out.workJ);replaceBody(s,out.body);r={body:b.id,positionM:out.body.positionM,workUJ:w,workJ:out.workJ,potentialChangeJ:out.gravityPotentialChangeJ,peakForceN:out.peakForceN};
 }else if(command.kind==='impulse'){
  req(s.version<3,'direct target impulse disabled; actuate bound body');
  const b=body(s,command.body),a=actor(s,command.actor);req(mapped(s,b.id),'impulse binding');access(a,b,{positionM:command.pointM});
  req(num(command.maxTorqueNm,0,1e12)&&num(a.torqueNm,0,1e12),'torque');
  const out=manipulation.impulse(b,{impulseNs:command.impulseNs,pointM:command.pointM,durationS:command.durationS,maxForceN:a.forceN,maxTorqueNm:Math.min(a.torqueNm,command.maxTorqueNm),workBudgetJ:a.workUJ/1e6});req(out.accepted,out.reason);
  const w=work(a,out.workJ);replaceBody(s,out.body);r={body:b.id,workUJ:w,kineticChangeJ:out.kineticChangeJ,exportedWorkJ:out.exportedWorkJ};
 }else if(command.kind==='attach'){
  const a=body(s,command.a),b=body(s,command.b),agent=actor(s,command.actor);access(agent,a,b);req(id(command.linkId)&&!s.links.some(l=>l.id===command.linkId)&&s.links.length<L.links&&!(a.fixed&&b.fixed),'link identity');
  const l=axial.create(a,b,{id:command.linkId,restLengthM:norm(sub(a.positionM,b.positionM)),stiffnessNpm:command.stiffnessNpm,breakForceN:command.breakForceN});s.links.push(l);r={link:l.id,storedJ:0};
  }else if(command.kind==='bond'||command.kind==='funded-bond'){
  const funded=command.kind==='funded-bond';
  req(!funded||s.version===5,'funded bond requires v5');
  const partial=command.repairMode==='cohesive-patch-rebuild-v1';
  req(command.repairMode===undefined?command.replacesLinkId===undefined:funded&&['interface-rebuild-v1','cohesive-patch-rebuild-v1'].includes(command.repairMode)&&id(command.replacesLinkId),'interface reconstruction declaration');
  req(partial?['isotropic-point-cohesion-v1','mixed-point-cohesion-v1'].includes(command.interfaceMode)&&Array.isArray(command.patchIds):command.patchIds===undefined,'patch reconstruction declaration');
  const a=body(s,command.a),b=body(s,command.b),agent=actor(s,command.actor),x=slot(s,command.materialSlot);access(agent,a,b,x);
  req(a.id!==b.id&&!(a.fixed&&b.fixed)&&id(command.linkId)&&!s.links.some(l=>l.id===command.linkId)&&s.links.length<L.links&&!mapped(s,x.id)&&!bondedSlot(s,x.id),'bond identity');
  req(num(command.areaM2,1e-8,1e4)&&num(command.thicknessM,1e-6,.1),'bond geometry');
  const points=(s.version>=2?convexWorldManifold:rigidManifold)(a,b);req(points.length>=3,'face contact required');
  const centre=mul(points.reduce((sum,c)=>add(sum,c.pointM),[0,0,0]),1/points.length),normal=points[0].normal;
  const area=Math.abs(points.reduce((sum,c,i)=>sum+dot(cross(sub(c.pointM,centre),sub(points[(i+1)%points.length].pointM,centre)),normal),0))*.5;
  req(command.areaM2<=area+1e-12&&norm(sub(centre,x.positionM))<=command.thicknessM,'contact area or local deposit');
  const material=evaluateMixtureBond(s.matter,x.id,command.law);
  req(command.areaM2*command.thicknessM<=material.volumeM3+1e-12&&material.youngPa>0&&material.cohesionPa>0,'insufficient bonding material');
  const l=axial.create(a,b,{id:command.linkId,restLengthM:norm(sub(a.positionM,b.positionM)),stiffnessNpm:material.youngPa*command.areaM2/command.thicknessM,breakForceN:material.cohesionPa*command.areaM2});
  req(command.interfaceMode===undefined||funded&&['isotropic-point-cohesion-v1','mixed-point-cohesion-v1'].includes(command.interfaceMode),'cohesive interface declaration');
  const cohesiveLaw=command.interfaceMode==='mixed-point-cohesion-v1'?validateCohesiveLaw(command.cohesiveLaw):undefined;
  req(cohesiveLaw!==undefined||command.cohesiveLaw===undefined,'mixed law requires mixed interface');
  if(command.interfaceMode){
   req([a,b].every(v=>mapped(s,v.id)&&!actorForBody(s,v.id)&&!v.fixed&&zero(v.velocityMps)&&zero(v.angularMomentum))&&(partial||!s.links.some(v=>!v.broken&&(v.a===a.id&&v.b===b.id||v.a===b.id&&v.b===a.id))),'resting unowned distinct interface required');
   req(!s.links.some(v=>v.materialSlot===x.id),'unused cohesive deposit required');
   if(!partial)l.cohesive=createCohesivePatches(a,b,points,centre,normal,command.areaM2,l,cohesiveLaw);
  }
  let repair=null;
  if(command.repairMode){
   const prior=s.links.find(l=>l.id===command.replacesLinkId),pair=l=>l.a===a.id&&l.b===b.id||l.a===b.id&&l.b===a.id;
   if(partial){
    req(prior?.cohesive&&prior.a===a.id&&prior.b===b.id&&prior.cohesive.patches.every(p=>p.sourcePatchId===undefined),'original cohesive interface required');
    req(!s.links.some(v=>v.id!==prior.id&&!v.broken&&pair(v)&&!s.journal.some(j=>j.receipt.result.link===v.id&&j.receipt.result.repair?.mode==='cohesive-patch-rebuild-v1'&&j.receipt.result.repair.replacesLinkId===prior.id)),'unrelated active interface');
    req(!s.journal.some(j=>j.receipt.result.repair?.replacesLinkId===prior.id&&(j.receipt.result.repair.mode!=='cohesive-patch-rebuild-v1'||j.receipt.result.repair.patchIds.some(id=>command.patchIds.includes(id)))),'patch already reconstructed');
    const originalArea=prior.cohesive.patches.reduce((n,p)=>n+p.areaM2,0);
    req(prior.cohesive.model===command.interfaceMode&&JSON.stringify(prior.cohesive.law)===JSON.stringify(cohesiveLaw),'original cohesive law required for partial reconstruction');
    const current=createCohesivePatches(a,b,points,centre,normal,originalArea,prior,cohesiveLaw);
    l.cohesive=reconstructCohesivePatches(prior,current,command.patchIds,command.areaM2,l.stiffnessNpm,l.breakForceN);
   }else{
    req(prior?.broken&&prior.materialSlot!==undefined&&pair(prior)&&!s.links.some(l=>!l.broken&&pair(l)),'retired material interface and same endpoints required');
    req(!s.journal.some(j=>j.receipt.result.repair?.replacesLinkId===prior.id),'interface already reconstructed');
   }
   req(!s.links.some(l=>l.materialSlot===x.id),'fresh independent repair deposit required');
   req([a,b].every(v=>mapped(s,v.id)&&!actorForBody(s,v.id)&&!v.fixed&&zero(v.velocityMps)&&zero(v.angularMomentum))&&points.every(p=>p.depthM<=.0001),'resting nonanatomical repair endpoints and admissible contact required');
   const lineage=materialLineage(s),deposit=lineage.live.find(v=>v.bodyId===x.id);
   req(deposit?.complete&&deposit.massG>0&&!deposit.damageSources.length&&!deposit.connectionSources.length,'complete unused repair deposit provenance required');
   const referenceJ=command.areaM2*command.thicknessM*material.cohesionPa**2/(2*material.youngPa),additionalWorkUJ=Math.ceil(referenceJ*1e6);
   req(nat(additionalWorkUJ,1e15)&&additionalWorkUJ>0,'interface reference work');
   repair={mode:command.repairMode,replacesLinkId:prior.id,...(partial?{patchIds:copy(command.patchIds)}:{}),previousDepositId:prior.materialSlot,previousCapacity:{stiffnessNpm:prior.stiffnessNpm,breakForceN:prior.breakForceN},depositOriginGrams:copy(deposit.rootGrams),contactCentreM:centre.slice(),contactNormalXYZ:normal.slice(),referenceJ,additionalWorkUJ,model:'new native axial interface with new material deposit; old damage history retained; no metallurgical healing'};
  }
  req(command.depositAllocation===undefined||command.depositAllocation==='equal-area-grams-v1'&&l.cohesive?.model==='mixed-point-cohesion-v1','cohesive deposit allocation declaration');
  if(command.depositAllocation){
   const ps=l.cohesive.patches,n=ps.length;
   req(ps.every(p=>Math.abs(p.areaM2-command.areaM2/n)<=1e-10*command.areaM2)&&x.grams.every(g=>!g[2]&&g.every(v=>v%n===0)),'exact equal-area constituent allocation required');
   l.cohesive.allocation={mode:command.depositAllocation,gramsPerPatch:x.grams.map(g=>g.map(v=>v/n)),originalPointsM:ps.map(p=>add(a.positionM,rotateWearVector(a.orientation,p.anchorALocalM))),thicknessM:command.thicknessM,recoveredPatchIds:[]};
  }
  let funding=null;
  if(funded){
   // The entire deposit is reserved by the material-backed link. Charge
   // its existing handling tariff; do not claim a chemical reaction cost.
   const boundG=x.grams.flat().reduce((n,g)=>n+g,0),workUJ=boundG*s.matter.handlingUJPerG+(repair?.additionalWorkUJ??0);
   const reserved=(s.perfusion??[]).filter(r=>s.genesis.vascularPolicy.find(n=>n.id===r.networkId).actorId===agent.id).flatMap(r=>r.regions).reduce((n,r)=>n+r.remainingUJ,0);
   req(nat(boundG,1e12)&&boundG>0&&nat(workUJ,1e15)&&workUJ>0&&workUJ<=agent.workUJ-reserved,'funded bond installation work budget');
   agent.workUJ-=workUJ;agent.spentUJ+=workUJ;
   funding={boundG,workUJ,handlingUJPerG:s.matter.handlingUJPerG,fundingModel:repair?'handling plus reduced constitutive reference tariff; no chemical conversion':'existing native handling tariff for reserved bond deposit; no chemical conversion'};
  }
  s.links.push({...l,materialSlot:x.id});r={link:l.id,materialSlot:x.id,contactAreaM2:area,stiffnessNpm:l.stiffnessNpm,breakForceN:l.breakForceN,model:material.model,storedJ:0,...(l.cohesive?{cohesive:copy(l.cohesive)}:{}),...(repair?{repair}:{}),...(funding??{})};
 }else if(command.kind==='recover-cohesive-deposit'){
  req(s.version===5&&Object.keys(command).every(k=>['id','kind','expectedRevision','actor','linkId','patchId','to'].includes(k)),'cohesive recovery declaration');
  const l=s.links.find(l=>l.id===command.linkId),al=l?.cohesive?.allocation,p=l?.cohesive?.patches[command.patchId],a=actor(s,command.actor);
  req(al&&Number.isInteger(command.patchId)&&p?.broken&&p.damage===1&&!al.recoveredPatchIds.includes(p.id),'unrecovered dynamically damaged allocated patch required');
  const observed=s.journal.find(j=>j.receipt.kind==='advance'&&(j.receipt.result.cohesiveLoads??[]).some(x=>x.linkId===l.id&&x.patches.some(q=>q.patchId===p.id&&q.failed)));
  req(observed,'observed native rupture required');
  const from=slot(s,l.materialSlot),to=slot(s,command.to),left=body(s,l.a),right=body(s,l.b);
  req(from!==to&&to.kind==='bulk'&&!mapped(s,to.id)&&!bondedSlot(s,to.id)&&to.grams.every(g=>g.every(v=>v===0))&&norm(sub(from.positionM,to.positionM))<=.05,'nearby empty recovery stock required');
  access(a,left,right,from,to);
  const positions=[add(left.positionM,rotateWearVector(left.orientation,p.anchorALocalM)),add(right.positionM,rotateWearVector(right.orientation,p.anchorBLocalM))];
  req(positions.every(v=>norm(sub(v,al.originalPointsM[p.id]))<=2*al.thicknessM+.001),'ruptured patch must remain near installation seam');
  const grams=al.gramsPerPatch.flat().reduce((n,g)=>n+g,0),before=energy(s),balance=matter.audit(s.matter),remaining=a.workUJ;
  const reserved=(s.perfusion??[]).filter(r=>s.genesis.vascularPolicy.find(n=>n.id===r.networkId).actorId===a.id).flatMap(r=>r.regions).reduce((n,r)=>n+r.remainingUJ,0);
  const out=matter.step(s.matter,{id:command.id,expectedRevision:s.matter.revision,kind:'transfer-mixture',actor:a.id,from:from.id,to:to.id,grams});s.matter=out.state;
  req(JSON.stringify(slot(s,to.id).grams)===JSON.stringify(al.gramsPerPatch)&&remaining-actor(s,a.id).workUJ===out.receipt.workUJ&&out.receipt.workUJ<=remaining-reserved,'allocated recovery mass and work closure');
  al.recoveredPatchIds.push(p.id);
  req(energy(s)===before&&JSON.stringify(matter.audit(s.matter).constituentG)===JSON.stringify(balance.constituentG),'cohesive recovery closure');
  r={link:l.id,patchId:p.id,from:from.id,to:to.id,grams,parts:copy(out.receipt.parts),workUJ:out.receipt.workUJ,ruptureRevision:observed.receipt.revision,model:'exact native stock recovery from failed allocated patch; deposit has no resolved rigid fragment inertia'};
 }else if(command.kind==='service-cohesive-patches'){
  req(s.version===5&&Object.keys(command).every(k=>['id','kind','expectedRevision','actor','linkId','patchIds'].includes(k)),'cohesive service declaration');
  const l=s.links.find(l=>l.id===command.linkId),a=actor(s,command.actor),ids=command.patchIds;
  req(l?.cohesive&&!l.broken&&Array.isArray(ids)&&ids.length>0&&ids.length<l.cohesive.patches.filter(p=>!p.broken).length&&new Set(ids).size===ids.length&&ids.every(i=>Number.isInteger(i)&&l.cohesive.patches[i]&&!l.cohesive.patches[i].broken),'active proper subset of patches required');
  const left=body(s,l.a),right=body(s,l.b);access(a,left,right,slot(s,l.materialSlot));
  req([left,right].every(b=>zero(b.velocityMps)&&zero(b.angularMomentum))&&cohesiveEnergy(l,left,right)<=1e-12,'unloaded resting interface required');
  const workUJ=fabricationDebit(s,a,slot(s,l.materialSlot).grams.flat().reduce((n,g)=>n+g,0)),storedBefore=cohesiveEnergy(l,left,right);
  for(const i of ids)l.cohesive.patches[i].broken=true;
  r={link:l.id,patchIds:copy(ids),workUJ,exportedStoredEnergyJ:storedBefore-cohesiveEnergy(l,left,right),materialSlot:l.materialSlot,model:'paid selective retirement of unloaded cohesive patches; full original deposit retained'};
 }else if(command.kind==='detach'){
  const l=s.links.find(l=>l.id===command.linkId);req(l&&!l.broken,'active link');const a=body(s,l.a),b=body(s,l.b);access(actor(s,command.actor),a,b);
  const e=l.cohesive?cohesiveEnergy(l,a,b):.5*l.stiffnessNpm*(norm(sub(a.positionM,b.positionM))-l.restLengthM)**2;if(l.cohesive)for(const p of l.cohesive.patches)p.broken=true;l.broken=true;r={link:l.id,exportedStoredEnergyJ:e};
 }else if(command.kind==='advance')r=advance(s,command);
 else throw new RangeError('HYDROS PHYSICAL WORLD: unsupported operation');
 syncActuatorLedgers(s);
 if(s.version>=2&&command.kind!=='advance'&&command.kind!=='set-locomotion-intent'){s.mechanics.cache=[];s.mechanics.lastStepS=0;}
 s.revision++;const receipt={id:command.id,kind:command.kind,revision:s.revision,result:r};s.journal.push({id:command.id,command:encoded,receipt});audit(s);return {state:s,receipt:copy(receipt),retry:false};
}

function checkpoint(s){audit(s);const checkpoint={version:s.version,config:copy(s.genesis),journal:s.journal.map(x=>JSON.parse(x.command))};req(JSON.stringify(restore(checkpoint))===JSON.stringify(s),'checkpoint state differs from replay');return checkpoint;}
function restore(c){req([1,2,3,4,5].includes(c?.version)&&Array.isArray(c.journal)&&c.journal.length<=L.transactions,'checkpoint');let s=createWorld(c.config,c.version);for(const command of c.journal){const o=stepWorld(s,command);req(!o.retry,'duplicate replay');s=o.state;}return s;}
function requireVersion(s,v){req(s?.version===v,'world version');return s;}
export function createPhysicalWorld(config){return createWorld(config,1);}
export function stepPhysicalWorld(s,c){return stepWorld(requireVersion(s,1),c);}
export function checkpointPhysicalWorld(s){return checkpoint(requireVersion(s,1));}
export function restorePhysicalWorld(c){return restore(requireVersion(c,1));}
export const physicalWorldPort=Object.freeze({version:1,create:createPhysicalWorld,step:stepPhysicalWorld,audit:s=>audit(requireVersion(s,1)),checkpoint:checkpointPhysicalWorld,restore:restorePhysicalWorld});
export const convexPhysicalWorldPort=Object.freeze({version:2,create:c=>createWorld(c,2),step:(s,c)=>stepWorld(requireVersion(s,2),c),audit:s=>audit(requireVersion(s,2)),checkpoint:s=>checkpoint(requireVersion(s,2)),restore:c=>restore(requireVersion(c,2))});

export const dynamicPhysicalWorldPort=Object.freeze({version:3,create:c=>createWorld(c,3),step:(s,c)=>stepWorld(requireVersion(s,3),c),audit:s=>audit(requireVersion(s,3)),checkpoint:s=>checkpoint(requireVersion(s,3)),restore:c=>restore(requireVersion(c,3))});

export const actuatedPhysicalWorldPort=Object.freeze({version:4,create:c=>createWorld(c,4),step:(s,c)=>stepWorld(requireVersion(s,4),c),audit:s=>audit(requireVersion(s,4)),checkpoint:s=>checkpoint(requireVersion(s,4)),restore:c=>restore(requireVersion(c,4))});

export const cinematicaPhysicalWorldPort=Object.freeze({version:5,create:c=>createWorld(c,5),step:(s,c)=>stepWorld(requireVersion(s,5),c),audit:s=>audit(requireVersion(s,5)),checkpoint:s=>checkpoint(requireVersion(s,5)),restore:c=>restore(requireVersion(c,5))});
