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

// Explicit finite constitutive energy LOT model. No real chemical law is inferred.
// At most one law per genesis source slot; the source cannot be refilled.
function fuelGenesis(s){
 const policy=s.genesis?.fuelPolicy;
 req(Array.isArray(policy)&&policy.length<=64&&new Set(policy.map(p=>p.sourceBodyId)).size===policy.length,'fuel policy');
 return policy.map(p=>{
  const slot=s.genesis.matter.slots.find(x=>x.id===p.sourceBodyId),k=p.phase==='solid'?0:1;
  req(p&&Object.keys(p).every(k=>['sourceBodyId','constituent','phase','potentialUJPerG','recoverableUJPerG'].includes(k))&&slot&&s.genesis.bodies.some(b=>b.id===p.sourceBodyId)&&['solid','liquid'].includes(p.phase)&&Number.isInteger(p.constituent)&&p.constituent>=0&&p.constituent<s.matter.materials.length&&nat(p.potentialUJPerG)&&p.potentialUJPerG>0&&p.potentialUJPerG<=1e9&&nat(p.recoverableUJPerG)&&p.recoverableUJPerG<=p.potentialUJPerG,'fuel law');
  const initialG=slot.grams[p.constituent][k],initialPotentialUJ=initialG*p.potentialUJPerG;
  req(initialG>0&&nat(initialPotentialUJ)&&initialPotentialUJ<=1e15,'fuel lot');
  return {...copy(p),initialG,initialPotentialUJ,consumedG:0,releasedWorkUJ:0,unrecoveredUJ:0};
 });
}
export function createFuelLedger(s){return fuelGenesis(s);}
export function auditFuelLedger(s){
 if(s.genesis?.fuelPolicy===undefined){req(s.fuelLedger===undefined,'undeclared fuel ledger');return 0;}
 const initial=fuelGenesis(s);
 req(Array.isArray(s.fuelLedger)&&s.fuelLedger.length===initial.length,'fuel ledger');
 let released=0,potential=0;
 for(let i=0;i<initial.length;i++){
  const p=initial[i],r=s.fuelLedger[i],x=s.matter.slots.find(x=>x.id===p.sourceBodyId),k=p.phase==='solid'?0:1;
  req(r&&Object.keys(p).every(key=>['consumedG','releasedWorkUJ','unrecoveredUJ'].includes(key)||r[key]===p[key])&&nat(r.consumedG)&&r.consumedG<=p.initialG&&r.releasedWorkUJ===r.consumedG*p.recoverableUJPerG&&r.unrecoveredUJ===r.consumedG*(p.potentialUJPerG-p.recoverableUJPerG),'fuel accounting');
  req(x&&s.mappedIds.includes(x.id)&&![...s.actorBindings,...s.actorSegments].some(b=>b.bodyId===x.id)&&x.grams[p.constituent][k]===p.initialG-r.consumedG,'fuel lot stock changed outside authorized conversion');
  released+=r.releasedWorkUJ;potential+=p.initialPotentialUJ;req(nat(released)&&nat(potential)&&potential<=1e15,'fuel aggregate');
 }
 return released;
}
export function convertIntakeLot(s,c,receipt){
 const r=s.fuelLedger?.find(x=>x.sourceBodyId===c.from&&x.constituent===c.constituent&&x.phase===c.phase);
 if(!r)return receipt;
 req(c.purpose==='intake'&&nat(c.grams)&&r.consumedG+c.grams<=r.initialG,'fuel intake');
 const a=s.matter.actors.find(x=>x.id===c.actor),potentialUJ=c.grams*r.potentialUJPerG,usableUJ=c.grams*r.recoverableUJPerG,unrecoveredUJ=potentialUJ-usableUJ;
 req(nat(a.initialWorkUJ+usableUJ)&&a.initialWorkUJ+usableUJ<=1e15,'converted reserve capacity');
 r.consumedG+=c.grams;r.releasedWorkUJ+=usableUJ;r.unrecoveredUJ+=unrecoveredUJ;
 a.initialWorkUJ+=usableUJ;a.workUJ+=usableUJ;
 return {...receipt,chemicalConversionUJ:0,energyConversion:{model:'declared finite lot potential; no chemical reaction',sourceBodyId:r.sourceBodyId,consumedG:c.grams,potentialDebitedUJ:potentialUJ,workCreditedUJ:usableUJ,unrecoveredUJ,remainingPotentialUJ:r.initialPotentialUJ-r.consumedG*r.potentialUJPerG,thermalDisposition:'not-modeled'}};
}
