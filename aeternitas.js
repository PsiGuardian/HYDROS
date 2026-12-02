// AETERNITAS: opt-in reversible constitutive response of declared
// active motor and hydraulic capacities to native REGENERATIO damage.
import {effectiveVascularPolicy} from './vascularis.js';
import {effectivePerfusioPolicy} from './perfusio.js';
import {observeRegeneratio} from './regeneratio.js';
const MAX=1000000,req=(x,m)=>{if(!x)throw RangeError('HYDROS AETERNITAS: '+m)};
const ppm=x=>Number.isSafeInteger(x)&&x>=0&&x<=MAX;
const num=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
const vector=x=>Array.isArray(x)&&x.length===3&&x.every(Number.isFinite);
const scale=(v,f)=>v.map(x=>x*f);
const keys=(x,allowed)=>x&&typeof x==='object'&&!Array.isArray(x)&&Object.keys(x).every(k=>allowed.includes(k));
export function auditAeternitas(s){
 const p=s.genesis?.aeternitasPolicy;if(p===undefined)return;
 req(s.version===5&&Array.isArray(p)&&p.length<=32&&new Set(p.map(n=>n.networkId)).size===p.length,'policy');
 for(const n of p)req(keys(n,['networkId','minimumMotorPPM','minimumVascularPPM','viableIntegrityPPM'])&&s.regeneration?.some(r=>r.networkId===n.networkId)&&ppm(n.minimumMotorPPM)&&ppm(n.minimumVascularPPM)&&ppm(n.viableIntegrityPPM)&&n.viableIntegrityPPM>0,'regional response law');
}
function response(p,intact){
 // The floor is declared, not inferred from material chemistry.
 const factor=m=>m+Math.floor((MAX-m)*intact/MAX);
 return {integrityPPM:intact,motorPPM:factor(p.minimumMotorPPM),vascularPPM:factor(p.minimumVascularPPM)};
}
function network(s,networkId){
 const p=s.genesis?.aeternitasPolicy?.find(n=>n.networkId===networkId);if(!p)return null;
 const n=effectiveVascularPolicy(s,networkId),l=observeRegeneratio(s,networkId),r=s.perfusion.find(n=>n.networkId===networkId);
 const regional=effectivePerfusioPolicy(s,networkId);
 const regions=l.regions.map(d=>{
  const c=n.compartments.find(x=>x.bodyId===d.bodyId),a=r.regions.find(x=>x.bodyId===d.bodyId),q=regional.regions.find(x=>x.bodyId===d.bodyId);
  const liquidG=s.matter.slots.find(x=>x.id===d.bodyId).grams[n.constituent][1];
  const f=response(p,d.integrityPPM),reserveDeficitUJ=Math.max(0,q.targetWorkUJ-a.remainingUJ),liquidDeficitG=Math.max(0,c.minG-liquidG);
  return {bodyId:d.bodyId,...f,remainingWorkUJ:a.remainingUJ,reserveDeficitUJ,liquidDeficitG,damage:d.damage,status:f.integrityPPM<p.viableIntegrityPPM?'integrity-limited':reserveDeficitUJ||liquidDeficitG?'resource-limited':'snapshot-adequate'};
 });
 return {version:1,networkId,actorId:n.actorId,physicalTimeS:s.mechanics.timeS,regions,status:regions.every(r=>r.status==='snapshot-adequate')?'snapshot-adequate':'at-risk',model:'declared reversible capacity attenuation; no lifetime guarantee'};
}
export function observeAeternitas(s,networkId){auditAeternitas(s);const v=network(s,networkId);req(v,'network identity');return v;}
export function vascularAttenuation(s,networkId){return network(s,networkId);}
export function attenuateMotors(s,wrenches,contractions,equilibrium){
 if(!s.genesis?.aeternitasPolicy?.length)return {wrenches,contractions,report:null};
 const views=s.genesis.aeternitasPolicy.map(n=>network(s,n.networkId)),factors=new Map(views.flatMap(v=>v.regions.map(r=>[r.bodyId,r.motorPPM])));
 const actorFactor=body=>{const b=s.actorBindings.find(x=>x.bodyId===body);return b?Math.min(MAX,...views.filter(v=>v.actorId===b.actorId).flatMap(v=>v.regions.map(r=>r.motorPPM))):MAX;};
 const actuator=body=>s.mechanics.actuators.find(a=>a.body===body);
 const jointFactor=j=>Math.min(actorFactor(j.ownerBody),factors.get(j.a)??MAX,factors.get(j.b)??MAX);
 // Validate unattenuated commands against nominal limits first. Otherwise
 // damage could inadvertently authorize malformed or excessive requests.
 req(new Set(wrenches.map(x=>x.body)).size===wrenches.length&&new Set(contractions.map(x=>x.jointId)).size===contractions.length,'unique motor commands');
 const caps=new Map();
 for(const w of wrenches){const a=actuator(w.body);req(a&&vector(w.forceN)&&vector(w.torqueNm)&&Math.hypot(...w.forceN)<=a.maxForceN&&Math.hypot(...w.torqueNm)<=a.maxTorqueNm,'nominal wrench capacity');}
 for(const c of contractions){const j=s.mechanics.joints.find(j=>j.id===c.jointId);req(j&&j.kind!=='ball'&&num(c.positive,0,1)&&num(c.negative,0,1)&&num(c.activationCostW,0,1e6),'nominal contraction');const cap=caps.get(j.ownerBody)??{force:0,torque:0};cap[j.kind==='hinge'?'torque':'force']+=(c.positive+c.negative)*j.maxMotorEffort;caps.set(j.ownerBody,cap);}
 for(const a of s.mechanics.actuators){const c=caps.get(a.body)??{force:0,torque:0},w=wrenches.find(w=>w.body===a.body);req(c.force+(w?Math.hypot(...w.forceN):0)<=a.maxForceN+1e-10&&c.torque+(w?Math.hypot(...w.torqueNm):0)<=a.maxTorqueNm+1e-10,'nominal aggregate effort');}
 // Equilibrium correction is a separate powered path without a regional cap.
 req(!equilibrium||views.every(v=>v.regions.every(r=>r.motorPPM===MAX)),'equilibrium unavailable under motor impairment');
 const report={wrenches:[],contractions:[]};
 const ws=wrenches.map(w=>{const factorPPM=actorFactor(w.body),f=factorPPM/MAX,forceN=scale(w.forceN,f),torqueNm=scale(w.torqueNm,f);report.wrenches.push({bodyId:w.body,factorPPM,requestedForceN:w.forceN,appliedForceN:forceN,requestedTorqueNm:w.torqueNm,appliedTorqueNm:torqueNm});return {...w,forceN,torqueNm};});
 const cs=contractions.map(c=>{const j=s.mechanics.joints.find(j=>j.id===c.jointId),factorPPM=jointFactor(j),f=factorPPM/MAX,positive=c.positive*f,negative=c.negative*f;report.contractions.push({jointId:c.jointId,factorPPM,requestedPositive:c.positive,requestedNegative:c.negative,appliedPositive:positive,appliedNegative:negative,nominalMotorEffort:j.maxMotorEffort,effectiveMotorEffort:j.maxMotorEffort*f});return {...c,positive,negative};});
 return {wrenches:ws,contractions:cs,report};
}
export const aeternitasPort=Object.freeze({version:1,observe:observeAeternitas});
