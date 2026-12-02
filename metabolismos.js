// METABOLISMOS v1: explicit SI reserve expenditure, not biochemical synthesis.
const req=(x,m)=>{if(!x)throw RangeError('HYDROS METABOLISMOS: '+m)};
const nat=x=>Number.isSafeInteger(x)&&x>=0;
const copy=x=>JSON.parse(JSON.stringify(x));
export function createMetabolicLedger(policy,actors){
 req(Array.isArray(policy)&&policy.length<=128&&new Set(policy.map(x=>x.actorId)).size===policy.length,'policy');
 return policy.map(p=>{
  req(p&&Object.keys(p).every(k=>['actorId','vitalRateUJPerS'].includes(k))&&actors.some(a=>a.id===p.actorId)&&nat(p.vitalRateUJPerS)&&p.vitalRateUJPerS<=1e9,'vital rate');
  return {actorId:p.actorId,vitalRateUJPerS:p.vitalRateUJPerS,dueUJ:0,vitalSpentUJ:0,unmetUJ:0,actuationSpentUJ:0};
 });
}
export function auditMetabolicLedger(s){
 const policy=s.genesis?.metabolicPolicy;
 if(policy===undefined){req(s.metabolism===undefined,'undeclared ledger');return;}
 const initial=createMetabolicLedger(policy,s.matter.actors);
 req(Array.isArray(s.metabolism)&&s.metabolism.length===initial.length,'ledger');
 for(let i=0;i<initial.length;i++){
  const r=s.metabolism[i],p=initial[i],a=s.matter.actors.find(x=>x.id===p.actorId);
  req(r.actorId===p.actorId&&r.vitalRateUJPerS===p.vitalRateUJPerS&&[r.dueUJ,r.vitalSpentUJ,r.unmetUJ,r.actuationSpentUJ].every(nat)&&r.dueUJ===Math.floor(s.mechanics.timeS*r.vitalRateUJPerS)&&r.vitalSpentUJ+r.unmetUJ===r.dueUJ&&r.vitalSpentUJ+r.actuationSpentUJ<=a.spentUJ,'ledger balance');
 }
}
export function chargeMetabolicSample(s,spentBefore){
 if(!s.metabolism)return null;
 return s.metabolism.map(r=>{
  const a=s.matter.actors.find(x=>x.id===r.actorId),actuationUJ=a.spentUJ-spentBefore.get(a.id),due=Math.floor(s.mechanics.timeS*r.vitalRateUJPerS),requested=due-r.dueUJ;
  req(nat(actuationUJ)&&nat(requested),'sample debit');
  const paid=Math.min(a.workUJ,requested);
  a.workUJ-=paid;a.spentUJ+=paid;r.dueUJ=due;r.vitalSpentUJ+=paid;r.unmetUJ+=requested-paid;r.actuationSpentUJ+=actuationUJ;
  return {actorId:a.id,physicalTimeS:s.mechanics.timeS,requestedVitalUJ:requested,vitalWorkUJ:paid,unmetVitalUJ:requested-paid,actuationWorkUJ:actuationUJ,remainingWorkUJ:a.workUJ,ledger:copy(r)};
 });
}
// Read directly from the native mapped material slots, never an independent inventory.
export function observeBodyConstituents(s,actorId){
 req(s?.version===5&&s.matter.actors.some(a=>a.id===actorId),'actor');
 const ids=[...s.actorBindings,...s.actorSegments].filter(x=>x.actorId===actorId).map(x=>x.bodyId);
 const segments=ids.map(bodyId=>{
  const b=s.mechanics.bodies.find(x=>x.id===bodyId),x=s.matter.slots.find(x=>x.id===bodyId);
  req(b&&x&&s.mappedIds.includes(bodyId),'material binding');
  return {bodyId,massKg:b.massKg,constituents:x.grams.map((g,i)=>({ref:copy(s.matter.materials[i].ref),solidG:g[0],liquidG:g[1],vapourG:g[2]}))};
 });
 const totals=s.matter.materials.map((m,i)=>({ref:copy(m.ref),solidG:segments.reduce((n,x)=>n+x.constituents[i].solidG,0),liquidG:segments.reduce((n,x)=>n+x.constituents[i].liquidG,0),vapourG:segments.reduce((n,x)=>n+x.constituents[i].vapourG,0)}));
 return {version:1,actorId,revision:s.revision,massKg:segments.reduce((n,x)=>n+x.massKg,0),segments,totals,motorPassive:s.motorPassiveActorIds?.includes(actorId)??false,energy:copy(s.metabolism?.find(x=>x.actorId===actorId)??null)};
}
