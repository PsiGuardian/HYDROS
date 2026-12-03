// INTEGRITAS: read-only native material interface and finite proof-load observations.
import {cohesiveObservation} from './cohaerentia.js';
const copy=x=>JSON.parse(JSON.stringify(x));
export function observeMaterialInterfaces(s){
 return s.links.filter(l=>l.materialSlot!==undefined).map(l=>{
  const install=s.journal.find(j=>['bond','funded-bond'].includes(j.receipt.kind)&&j.receipt.result.link===l.id),c=install?JSON.parse(install.command):null;
  const stock=s.matter.slots.find(x=>x.id===l.materialSlot),a=s.mechanics.bodies.find(x=>x.id===l.a),b=s.mechanics.bodies.find(x=>x.id===l.b);
  const lengthM=Math.hypot(...a.positionM.map((x,i)=>x-b.positionM[i])),extensionM=lengthM-l.restLengthM;
  return {linkId:l.id,a:l.a,b:l.b,materialSlot:l.materialSlot,materialG:stock.grams.flat().reduce((n,g)=>n+g,0),active:!l.broken,installationRevision:install?.receipt.revision??null,areaM2:c?.areaM2??null,thicknessM:c?.thicknessM??null,restLengthM:l.restLengthM,lengthM,extensionM,stiffnessNpm:l.stiffnessNpm,breakForceN:l.breakForceN,axialForceN:l.cohesive?null:l.broken?0:l.stiffnessNpm*extensionM,storedJ:l.cohesive?cohesiveObservation(l,a,b).storedJ:l.broken?0:.5*l.stiffnessNpm*extensionM**2,...(l.cohesive?{cohesive:cohesiveObservation(l,a,b)}:{}),repair:copy(install?.receipt.result.repair??null),model:l.cohesive?'distributed point-cohesive interface':'native centre-to-centre axial material link, not distributed stress or bending'};
 });
}
export function interfaceSample(l,r,outerSubstep,phase,h){
 const trialForceN=l.stiffnessNpm*(r.lengthM-l.restLengthM);
 return {linkId:l.id,outerSubstep,phase,durationS:h,lengthM:r.lengthM,extensionM:r.lengthM-l.restLengthM,trialForceN,forceOnAN:copy(r.forceOnAN),forceOnBN:copy(r.forceOnBN),transmittedForceN:Math.hypot(...r.forceOnAN),impulseOnANs:r.forceOnAN.map(x=>phase==='kick'?x*h:0),impulseOnBNs:r.forceOnBN.map(x=>phase==='kick'?x*h:0),broken:r.link.broken,storedJ:r.storedJ,fractureLossJ:r.fractureLossJ};
}
export function observeInterfaceProof(s,linkId){
 const l=observeMaterialInterfaces(s).find(x=>x.linkId===linkId);
 if(!l||l.cohesive)return null;
 // Earlier samples do not qualify a subsequently reconditioned interface.
 const changed=s.journal.filter(j=>['restore-structural-link','remodel-structural-link'].includes(j.receipt.kind)&&j.receipt.result.linkId===linkId).at(-1)?.receipt.revision??0;
 const from=Math.max(l.installationRevision??0,changed);
 const samples=s.journal.filter(j=>j.receipt.revision>from&&j.receipt.kind==='advance').flatMap(j=>(j.receipt.result.interfaceLoads??[]).filter(x=>x.linkId===linkId));
 const applied=samples.filter(x=>x.phase==='kick'&&!x.broken);
 return {linkId,active:l.active,capacityRevision:from,samples:applied.length,observedDurationS:applied.reduce((n,x)=>n+x.durationS,0),peakTensionN:applied.reduce((n,x)=>Math.max(n,x.trialForceN),0),peakCompressionN:applied.reduce((n,x)=>Math.max(n,-x.trialForceN),0),transmittedImpulseMagnitudeNs:applied.reduce((n,x)=>n+Math.hypot(...x.impulseOnANs),0),fractureObserved:samples.some(x=>x.broken),model:'observed finite applied axial loads only; no extrapolation of strength or service life'};
}

// Longest contiguous sequence of observed applied substeps above a declared
// threshold. Unobserved steps and intervening operations break the sequence.
export function observeInterfaceHold(s,q){
 const req=(x,m)=>{if(!x)throw RangeError('HYDROS INTEGRITAS: '+m)};
 req(q&&typeof q.linkId==='string'&&['tension','compression','magnitude'].includes(q.mode)&&Number.isFinite(q.minForceN)&&q.minForceN>0&&Number.isFinite(q.minDurationS)&&q.minDurationS>0,'hold declaration');
 const proof=observeInterfaceProof(s,q.linkId);
 if(!proof)return null;
 let duration=0,longestDurationS=0,currentSamples=0,longestSamples=0;
 const reset=()=>{duration=0;currentSamples=0;};
 const force=x=>q.mode==='tension'?x.trialForceN:q.mode==='compression'?-x.trialForceN:Math.abs(x.trialForceN);
 for(const j of s.journal){
  if(j.receipt.revision<=proof.capacityRevision)continue;
  if(j.receipt.kind!=='advance'){reset();continue;}
  const command=JSON.parse(j.command),rows=(j.receipt.result.interfaceLoads??[]).filter(x=>x.linkId===q.linkId);
  const bySample=new Map(rows.map(x=>[x.outerSubstep+':'+x.phase,x]));
  for(let k=0;k<command.substeps;k++){
   const a=bySample.get(k+':kick'),b=bySample.get(k+':post'),h=command.durationS/command.substeps;
   if(!a||!b||a.broken||b.broken||force(a)<q.minForceN||force(b)<q.minForceN||a.durationS!==h||b.durationS!==h){reset();continue;}
   duration+=h;currentSamples++;
   if(duration>longestDurationS){longestDurationS=duration;longestSamples=currentSamples;}
  }
 }
 return {...proof,mode:q.mode,minForceN:q.minForceN,minDurationS:q.minDurationS,longestDurationS,longestSamples,qualified:proof.active&&!proof.fractureObserved&&longestDurationS+1e-12>=q.minDurationS,model:'contiguous observed native kick/post samples at threshold; not continuous-time or fatigue certification'};
}
