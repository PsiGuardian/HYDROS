// REGENERATIO v1: explicit bounded integrity model backed by native
// regional reserve and real solid material transfers. No age-driven damage.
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
 return p;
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
   req(r.bodyId===d.bodyId&&nat(r.damage,MAX)&&['damageApplied','repairApplied','repairMaterialG','repairSpentUJ'].every(k=>nat(r[k]))&&nat(d.initialDamage+r.damageApplied)&&r.damage===d.initialDamage+r.damageApplied-r.repairApplied&&r.repairSpentUJ===r.repairMaterialG*d.repairUJPerG&&a.repairSpentUJ===r.repairSpentUJ&&r.repairApplied<=r.repairMaterialG*d.repairPointsPerG,'integrity balance');
  }
 }
}
function context(s,networkId,bodyId){
 const n=s.genesis.regeneratioPolicy?.find(n=>n.networkId===networkId),d=n?.regions.find(r=>r.bodyId===bodyId),r=s.regeneration?.find(n=>n.networkId===networkId)?.regions.find(r=>r.bodyId===bodyId),allocation=s.perfusion?.find(n=>n.networkId===networkId)?.regions.find(r=>r.bodyId===bodyId),v=s.genesis.vascularPolicy?.find(n=>n.id===networkId),a=s.matter.actors.find(a=>a.id===v?.actorId);
 req(d&&r&&allocation&&a,'region identity');return {d,r,allocation,a};
}
export function observeRegeneratio(s,networkId){
 auditRegeneratio(s);const n=s.genesis.regeneratioPolicy?.find(n=>n.networkId===networkId);req(n,'network');
 const regions=n.regions.map(d=>{const c=context(s,networkId,d.bodyId);return {...copy(c.r),integrityPPM:MAX-c.r.damage,remainingWorkUJ:c.allocation.remainingUJ,repairConstituent:copy(s.matter.materials[d.repairConstituent].ref),repairConstituentIndex:d.repairConstituent,repairPointsPerG:d.repairPointsPerG,repairUJPerG:d.repairUJPerG,maxUsefulRepairG:Math.ceil(c.r.damage/d.repairPointsPerG),fundedRepairG:Math.min(Math.ceil(c.r.damage/d.repairPointsPerG),Math.floor(c.allocation.remainingUJ/d.repairUJPerG)),status:c.r.damage===0?'intact':c.allocation.remainingUJ<d.repairUJPerG?'unfunded-damage':'repairable-by-model'};});
 return {version:1,networkId,actorId:context(s,networkId,n.regions[0].bodyId).a.id,physicalTimeS:s.mechanics.timeS,regions,model:'bounded declared integrity points; not tissue mechanics or age'};
}
export function recordDamage(s,vital,broken){
 if(!s.regeneration)return null;
 return s.regeneration.flatMap(n=>n.regions.map(r=>{
  const {d}=context(s,n.networkId,r.bodyId),v=vital?.find(x=>x.networkId===n.networkId&&x.bodyId===r.bodyId);
  req(v&&nat(v.unmetUJ),'native regional vital witness');
  const links=broken.filter(l=>l.a===r.bodyId||l.b===r.bodyId).map(l=>l.id);
  const proposed=BigInt(v.unmetUJ)*BigInt(d.damagePerUnmetUJ)+BigInt(links.length)*BigInt(d.damagePerBrokenLink);
  const applied=Number(proposed>BigInt(MAX-r.damage)?BigInt(MAX-r.damage):proposed);
  r.damage+=applied;r.damageApplied+=applied;
  return {networkId:n.networkId,bodyId:r.bodyId,unmetVitalUJ:v.unmetUJ,brokenLinkIds:links,damageApplied:applied,integrityPPM:MAX-r.damage};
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
 const {r,allocation,a}=context(s,c.networkId,c.to);
 req(transfer.grams===c.grams&&transfer.to===c.to&&transfer.from===c.from&&transfer.phase==='solid'&&r.damage===plan.damageBefore&&allocation.remainingUJ>=plan.workUJ&&a.workUJ>=plan.workUJ,'repair witness');
 allocation.remainingUJ-=plan.workUJ;allocation.repairSpentUJ+=plan.workUJ;a.workUJ-=plan.workUJ;a.spentUJ+=plan.workUJ;
 r.damage-=plan.points;r.repairApplied+=plan.points;r.repairMaterialG+=c.grams;r.repairSpentUJ+=plan.workUJ;
 return {contractVersion:1,networkId:c.networkId,actorId:a.id,bodyId:c.to,repairMaterialG:c.grams,repairWorkUJ:plan.workUJ,handlingWorkUJ:transfer.workUJ,damageBefore:plan.damageBefore,damageAfter:r.damage,integrityPPM:MAX-r.damage,pointsRestored:plan.points,transfer,physicalTimeDeltaS:0,mechanicalCapacityRestored:false};
}
export const regeneratioPort=Object.freeze({version:1,observe:observeRegeneratio});
