// PERTURBATIO: externally funded fictional field, no direct force or tissue damage.
import {effectiveVascularPolicy} from './vascularis.js';
const MAX=1000000,req=(x,m)=>{if(!x)throw RangeError('HYDROS PERTURBATIO: '+m)};
const nat=(x,m)=>Number.isSafeInteger(x)&&x>=0&&x<=m;
const num=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
const vector=x=>Array.isArray(x)&&x.length===3&&x.every(v=>num(v,-1e6,1e6));
const keys=(x,allowed)=>x&&typeof x==='object'&&!Array.isArray(x)&&Object.keys(x).every(k=>allowed.includes(k));
const copy=x=>JSON.parse(JSON.stringify(x));
function policy(s){
 const p=s.genesis?.perturbatioPolicy;
 req(s.version===5&&keys(p,['initialWorkUJ','costUJPerMs','maxRadiusM','propagationMps','maxDurationMs','maxPhaseDelaySamples'])&&nat(p.initialWorkUJ,1e15)&&nat(p.costUJPerMs,1e9)&&p.costUJPerMs>0&&num(p.maxRadiusM,.001,1000)&&num(p.propagationMps,.001,1e6)&&nat(p.maxDurationMs,10000)&&p.maxDurationMs>0&&nat(p.maxPhaseDelaySamples,64),'external policy');
 return p;
}
function validatePulse(p,x){
 req(keys(x,['id','originM','radiusM','amplitudePPM','durationMs','issuedTimeS','workUJ'])&&typeof x.id==='string'&&/^[A-Za-z0-9][A-Za-z0-9_.:-]{0,95}$/.test(x.id)&&vector(x.originM)&&num(x.radiusM,.001,p.maxRadiusM)&&nat(x.amplitudePPM,MAX)&&x.amplitudePPM>0&&nat(x.durationMs,p.maxDurationMs)&&x.durationMs>0&&num(x.issuedTimeS,0,1e9),'pulse declaration');
 const cost=Number((BigInt(p.costUJPerMs)*BigInt(x.durationMs)*BigInt(x.amplitudePPM)+999999n)/1000000n);
 req(nat(cost,1e15)&&cost>0,'external cost');return cost;
}
export function createPerturbatio(s){const p=policy(s);return {remainingUJ:p.initialWorkUJ,spentUJ:0,pulses:[]};}
export function auditPerturbatio(s){
 if(s.genesis?.perturbatioPolicy===undefined){req(s.perturbations===undefined,'undeclared state');return;}
 const p=policy(s),r=s.perturbations;
 req(r&&nat(r.remainingUJ,p.initialWorkUJ)&&nat(r.spentUJ,p.initialWorkUJ)&&r.remainingUJ+r.spentUJ===p.initialWorkUJ&&Array.isArray(r.pulses)&&r.pulses.length<=128&&new Set(r.pulses.map(x=>x.id)).size===r.pulses.length,'external ledger');
 let total=0;for(const x of r.pulses){req(x.issuedTimeS<=s.mechanics.timeS&&validatePulse(p,x)===x.workUJ,'pulse accounting');total+=x.workUJ;req(nat(total,p.initialWorkUJ),'pulse total');}
 req(total===r.spentUJ,'external expenditure');
}
export function issuePerturbation(s,c){
 auditPerturbatio(s);const p=policy(s),r=s.perturbations;
 req(keys(c,['id','kind','expectedRevision','originM','radiusM','amplitudePPM','durationMs'])&&r.pulses.length<128,'intervention command');
 const x={id:c.id,originM:copy(c.originM),radiusM:c.radiusM,amplitudePPM:c.amplitudePPM,durationMs:c.durationMs,issuedTimeS:s.mechanics.timeS};
 const workUJ=validatePulse(p,x);req(r.remainingUJ>=workUJ,'external work budget');
 x.workUJ=workUJ;r.remainingUJ-=workUJ;r.spentUJ+=workUJ;r.pulses.push(x);
 return {contractVersion:1,pulse:copy(x),externalRemainingUJ:r.remainingUJ,externalSpentUJ:r.spentUJ,mechanicalEnergyImportedJ:0,physicalTimeDeltaS:0,model:'fictional phase and conductance modulation; external expenditure not deposited in tissue'};
}
export function exposureAt(s,positionM){
 if(!s.perturbations)return {exposurePPM:0,phaseDelaySamples:0,pulseIds:[]};
 const p=s.genesis.perturbatioPolicy,t=s.mechanics.timeS;
 let exposurePPM=0;const pulseIds=[];
 for(const x of s.perturbations.pulses){
  const measuredDistance=Math.hypot(...positionM.map((v,i)=>v-x.originM[i]));
  // Treat representationally coincident centres as the same point. An
  // inverse native partition can differ by one ulp; without this bounded
  // origin-only rule the arrival discontinuity at t=issuedTimeS is spurious.
  const coincidenceM=Math.min(1e-10,4*Number.EPSILON*Math.max(1,...positionM.map(Math.abs),...x.originM.map(Math.abs)));
  const d=measuredDistance<=coincidenceM?0:measuredDistance;
  const age=t-x.issuedTimeS-d/p.propagationMps;
  if(d>=x.radiusM||age<0||age>=x.durationMs/1000)continue;
  const e=Math.max(0,Math.floor(x.amplitudePPM*(1-d/x.radiusM)*(1-age/(x.durationMs/1000))));
  if(e>0){pulseIds.push(x.id);exposurePPM=Math.max(exposurePPM,e);}
 }
 return {exposurePPM,phaseDelaySamples:Math.floor(p.maxPhaseDelaySamples*exposurePPM/MAX),pulseIds};
}
export function observePerturbatio(s){
 auditPerturbatio(s);req(s.perturbations,'undeclared state');
 return {version:1,physicalTimeS:s.mechanics.timeS,externalRemainingUJ:s.perturbations.remainingUJ,externalSpentUJ:s.perturbations.spentUJ,regions:(s.genesis.vascularPolicy??[]).flatMap(base=>effectiveVascularPolicy(s,base.id).compartments.map(c=>({networkId:base.id,bodyId:c.bodyId,...exposureAt(s,s.mechanics.bodies.find(b=>b.id===c.bodyId).positionM)}))),model:'bounded spatial envelope; no direct tissue energy deposition'};
}
export const perturbatioPort=Object.freeze({version:1,observe:observePerturbatio});
