// REGENERATIO v1: explicit bounded integrity model backed by native
// regional reserve and real solid material transfers. No age-driven damage.
import {partitionRegionalRecord,mergeRegionalRecords,partitionInteger,regionalPartitionRatio} from './differentiatio.js';
const MAX=1000000,req=(x,m)=>{if(!x)throw RangeError('HYDROS REGENERATIO: '+m)};
const nat=(x,m=Number.MAX_SAFE_INTEGER)=>Number.isSafeInteger(x)&&x>=0&&x<=m;
const sum=xs=>xs.reduce((a,b)=>a+b,0),copy=x=>JSON.parse(JSON.stringify(x));
const keys=(x,allowed)=>x&&typeof x==='object'&&!Array.isArray(x)&&Object.keys(x).every(k=>allowed.includes(k));
function policies(s){
 const p=s.genesis?.regeneratioPolicy;
 req(s.version===5&&Array.isArray(p)&&p.length<=32&&new Set(p.map(n=>n.networkId)).size===p.length,'policy');
 for(const n of p){
  const v=s.genesis.perfusioPolicy?.find(x=>x.networkId===n.networkId);
  req(keys(n,['networkId','regions'])&&v&&Array.isArray(n.regions)&&n.regions.length===v.regions.length&&new Set(n.regions.map(r=>r.bodyId)).size===n.regions.length,'regional policy');
  for(const r of n.regions)req(keys(r,['bodyId','initialDamage','damagePerUnmetUJ','damagePerBrokenLink','repairConstituent','repairPointsPerG','repairUJPerG'])&&v.regions.some(x=>x.bodyId===r.bodyId)&&nat(r.initialDamage,MAX)&&nat(r.damagePerUnmetUJ,1000)&&nat(r.damagePerBrokenLink,MAX)&&nat(r.repairConstituent,s.matter.materials.length-1)&&nat(r.repairPointsPerG,MAX)&&r.repairPointsPerG>0&&nat(r.repairUJPerG,1e9)&&r.repairUJPerG>0,'integrity law');
 }
 return p.map(n=>effectiveRegeneratioPolicy(s,n.networkId));
}
const historyFields=['damage','damageApplied','repairApplied','repairMaterialG','repairSpentUJ'];
const capacity=d=>d.damageCapacity??MAX;
const integrity=(d,r)=>Math.floor(MAX*(capacity(d)-r.damage)/capacity(d));
function effectiveRegeneratioPolicy(s,networkId){
 const n=s.genesis?.regeneratioPolicy?.find(x=>x.networkId===networkId);if(!n)return null;
 let regions=n.regions;
 for(const q of (s.vascularPartitions??[]).filter(x=>x.networkId===networkId)){
  const parent=regions.find(r=>r.bodyId===q.bodyId);req(parent,'partition integrity source');
  const caps=partitionInteger(capacity(parent),regionalPartitionRatio(q));req(caps.every(x=>x>0),'positive integrity capacity');
  regions=regions.flatMap(r=>r.bodyId===q.bodyId?partitionRegionalRecord(r,q,['initialDamage']).map((d,i)=>({...d,damageCapacity:caps[i]})):[r]);
 }
 req(regions.every(r=>nat(r.initialDamage,capacity(r))),'partition integrity law');
 return {...n,regions};
}
export function migrateRegeneratioPartition(s,q,merge=false){
 const l=s.regeneration?.find(n=>n.networkId===q.networkId);if(!l)return null;
 const i=l.regions.findIndex(r=>r.bodyId===q.bodyId),a=l.regions[i];req(a,'partition integrity source');
 const structural=a.structuralRepairSpentUJ!==undefined||merge&&l.regions[i+1]?.structuralRepairSpentUJ!==undefined;
 const fields=[...historyFields,...(structural?['structuralRepairSpentUJ','structuralReconditionedG']:[])];
 const normalize=r=>structural?{...r,structuralRepairSpentUJ:r.structuralRepairSpentUJ??0,structuralReconditionedG:r.structuralReconditionedG??0}:r;
 let before,after;
 if(merge){
  const b=l.regions[i+1];req(b?.bodyId===q.newBodyId,'partition integrity siblings');
  before=[copy(normalize(a)),copy(normalize(b))];after=[mergeRegionalRecords(normalize(a),normalize(b),fields)];l.regions.splice(i,2,...after);
 }else{
  req(!l.regions.some(r=>r.bodyId===q.newBodyId),'fresh integrity identity');
  before=[copy(normalize(a))];after=partitionRegionalRecord(normalize(a),q,fields);l.regions.splice(i,1,...after);
 }
 for(const k of fields)req(sum(before.map(r=>r[k]))===sum(after.map(r=>r[k])),'regional integrity history conservation');
 return {before,after:copy(after),extensiveFields:fields};
}
export function createRegeneratio(s){
 return policies(s).map(n=>({networkId:n.networkId,regions:n.regions.map(d=>({bodyId:d.bodyId,damage:d.initialDamage,damageApplied:0,repairApplied:0,repairMaterialG:0,repairSpentUJ:0}))}));
}
export function auditRegeneratio(s){
 if(s.genesis?.regeneratioPolicy===undefined){req(s.regeneration===undefined,'undeclared state');return;}
 const p=policies(s);req(Array.isArray(s.regeneration)&&s.regeneration.length===p.length,'ledger');
 for(let i=0;i<p.length;i++){
  const n=p[i],l=s.regeneration[i],allocation=s.perfusion.find(x=>x.networkId===n.networkId);
  req(l?.networkId===n.networkId&&Array.isArray(l.regions)&&l.regions.length===n.regions.length&&allocation,'network ledger');
  for(let j=0;j<n.regions.length;j++){
   const r=l.regions[j],d=n.regions[j],a=allocation.regions.find(x=>x.bodyId===d.bodyId);
   req(r.bodyId===d.bodyId&&nat(r.damage,capacity(d))&&['damageApplied','repairApplied','repairMaterialG','repairSpentUJ'].every(k=>nat(r[k]))&&nat(d.initialDamage+r.damageApplied)&&r.damage===d.initialDamage+r.damageApplied-r.repairApplied&&r.repairSpentUJ===r.repairMaterialG*d.repairUJPerG&&a.repairSpentUJ===r.repairSpentUJ&&r.repairApplied<=r.repairMaterialG*d.repairPointsPerG,'integrity balance');
   req(r.structuralRepairSpentUJ===undefined?r.structuralReconditionedG===undefined&&a.structuralRepairSpentUJ===undefined:nat(r.structuralRepairSpentUJ)&&nat(r.structuralReconditionedG)&&r.structuralRepairSpentUJ===r.structuralReconditionedG*d.repairUJPerG&&a.structuralRepairSpentUJ===r.structuralRepairSpentUJ,'structural repair balance');
  }
 }
}
function context(s,networkId,bodyId){
 const n=effectiveRegeneratioPolicy(s,networkId),d=n?.regions.find(r=>r.bodyId===bodyId),r=s.regeneration?.find(n=>n.networkId===networkId)?.regions.find(r=>r.bodyId===bodyId),allocation=s.perfusion?.find(n=>n.networkId===networkId)?.regions.find(r=>r.bodyId===bodyId),v=s.genesis.vascularPolicy?.find(n=>n.id===networkId),a=s.matter.actors.find(a=>a.id===v?.actorId);
 req(d&&r&&allocation&&a,'region identity');return {d,r,allocation,a};
}
export function observeRegeneratio(s,networkId){
 auditRegeneratio(s);const n=effectiveRegeneratioPolicy(s,networkId);req(n,'network');
 const regions=n.regions.map(d=>{const c=context(s,networkId,d.bodyId);return {...copy(c.r),integrityPPM:integrity(d,c.r),...(d.damageCapacity!==undefined?{damageCapacity:d.damageCapacity}:{}),remainingWorkUJ:c.allocation.remainingUJ,repairConstituent:copy(s.matter.materials[d.repairConstituent].ref),repairConstituentIndex:d.repairConstituent,repairPointsPerG:d.repairPointsPerG,repairUJPerG:d.repairUJPerG,maxUsefulRepairG:Math.ceil(c.r.damage/d.repairPointsPerG),fundedRepairG:Math.min(Math.ceil(c.r.damage/d.repairPointsPerG),Math.floor(c.allocation.remainingUJ/d.repairUJPerG)),status:c.r.damage===0?'intact':c.allocation.remainingUJ<d.repairUJPerG?'unfunded-damage':'repairable-by-model'};});
 return {version:1,networkId,actorId:context(s,networkId,n.regions[0].bodyId).a.id,physicalTimeS:s.mechanics.timeS,regions,model:'bounded declared integrity points; not tissue mechanics or age'};
}
export function recordDamage(s,vital,broken){
 if(!s.regeneration)return null;
 return s.regeneration.flatMap(n=>n.regions.map(r=>{
  const {d}=context(s,n.networkId,r.bodyId),v=vital?.find(x=>x.networkId===n.networkId&&x.bodyId===r.bodyId);
  req(v&&nat(v.unmetUJ),'native regional vital witness');
  const links=broken.filter(l=>l.a===r.bodyId||l.b===r.bodyId).map(l=>l.id);
  const proposed=BigInt(v.unmetUJ)*BigInt(d.damagePerUnmetUJ)+BigInt(links.length)*BigInt(d.damagePerBrokenLink);
  const applied=Number(proposed>BigInt(capacity(d)-r.damage)?BigInt(capacity(d)-r.damage):proposed);
  r.damage+=applied;r.damageApplied+=applied;
  return {networkId:n.networkId,bodyId:r.bodyId,unmetVitalUJ:v.unmetUJ,brokenLinkIds:links,damageApplied:applied,integrityPPM:integrity(d,r)};
 }));
}
export function planRepair(s,c){
 req(keys(c,['id','kind','expectedRevision','actor','networkId','from','to','constituent','grams','sourceShape','targetShape','jointAnchors'])&&nat(c.grams,1e9)&&c.grams>0,'repair declaration');
 const {d,r,allocation,a}=context(s,c.networkId,c.to);
 req(c.actor===a.id&&c.constituent===d.repairConstituent&&c.from!==c.to,'repair authority or constituent');
 req(r.damage>0&&c.grams<=Math.ceil(r.damage/d.repairPointsPerG),'repair quantity exceeds damage');
 const workUJ=c.grams*d.repairUJPerG;
 req(nat(workUJ)&&workUJ<=allocation.remainingUJ&&workUJ<=a.workUJ,'local repair reserve');
 return {workUJ,points:Math.min(r.damage,c.grams*d.repairPointsPerG),damageBefore:r.damage};
}
export function settleRepair(s,c,plan,transfer){
 const {d,r,allocation,a}=context(s,c.networkId,c.to);
 req(transfer.grams===c.grams&&transfer.to===c.to&&transfer.from===c.from&&transfer.phase==='solid'&&r.damage===plan.damageBefore&&allocation.remainingUJ>=plan.workUJ&&a.workUJ>=plan.workUJ,'repair witness');
 allocation.remainingUJ-=plan.workUJ;allocation.repairSpentUJ+=plan.workUJ;a.workUJ-=plan.workUJ;a.spentUJ+=plan.workUJ;
 r.damage-=plan.points;r.repairApplied+=plan.points;r.repairMaterialG+=c.grams;r.repairSpentUJ+=plan.workUJ;
 return {contractVersion:1,networkId:c.networkId,actorId:a.id,bodyId:c.to,repairMaterialG:c.grams,repairWorkUJ:plan.workUJ,handlingWorkUJ:transfer.workUJ,damageBefore:plan.damageBefore,damageAfter:r.damage,integrityPPM:integrity(d,r),pointsRestored:plan.points,transfer,physicalTimeDeltaS:0,mechanicalCapacityRestored:false};
}
// Recondition existing native bond stock; separate from incorporated tissue.
export function planStructuralRepair(s,c,grams,constituent){
 const {d,r,allocation,a}=context(s,c.networkId,c.bodyId);
 req(c.actor===a.id&&constituent===d.repairConstituent&&nat(grams)&&grams>0,'structural repair authority or constituent');
 const workUJ=grams*d.repairUJPerG;
 req(nat(workUJ)&&workUJ>0&&workUJ<=allocation.remainingUJ&&workUJ<=a.workUJ,'local structural repair reserve');
 return {grams,workUJ,damageBefore:r.damage};
}
export function settleStructuralRepair(s,c,plan){
 const {r,allocation,a}=context(s,c.networkId,c.bodyId);
 req(r.damage===plan.damageBefore&&allocation.remainingUJ>=plan.workUJ&&a.workUJ>=plan.workUJ,'structural repair funding witness');
 allocation.remainingUJ-=plan.workUJ;allocation.structuralRepairSpentUJ=(allocation.structuralRepairSpentUJ??0)+plan.workUJ;
 r.structuralRepairSpentUJ=(r.structuralRepairSpentUJ??0)+plan.workUJ;r.structuralReconditionedG=(r.structuralReconditionedG??0)+plan.grams;
 a.workUJ-=plan.workUJ;a.spentUJ+=plan.workUJ;
 return {structuralRepairWorkUJ:plan.workUJ,reconditionedMaterialG:plan.grams,regionalRemainingUJ:allocation.remainingUJ,tissueDamageUnchanged:true};
}
export const regeneratioPort=Object.freeze({version:1,observe:observeRegeneratio});
