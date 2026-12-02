// PERFUSIO: regional allocations of one native actor work reserve, in integer uJ.
import {rhythmosContractionAmplitude} from './rhythmos.js';
import {allocateDeficits} from './organogenesis-allocation.js';
import {partitionRegionalRecord,mergeRegionalRecords,partitionCumulative,regionalPartitionRatio,validateDifferentiation,differentiatedCumulative} from './differentiatio.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS PERFUSIO: '+m)};
const nat=x=>Number.isSafeInteger(x)&&x>=0;
const bounded=(x,max)=>nat(x)&&x<=max;
const sum=xs=>xs.reduce((a,b)=>a+b,0);
const copy=x=>JSON.parse(JSON.stringify(x));
const keys=(x,allowed)=>x&&typeof x==='object'&&!Array.isArray(x)&&Object.keys(x).every(k=>allowed.includes(k));
function policies(s){
 const p=s.genesis?.perfusioPolicy;
 req(s.version===5&&Array.isArray(p)&&p.length<=32&&new Set(p.map(n=>n.networkId)).size===p.length,'policy');
 for(const n of p){
  const v=s.genesis.vascularPolicy?.find(x=>x.id===n.networkId);
  req(keys(n,['networkId','regions'])&&v?.pump&&Array.isArray(n.regions)&&n.regions.length===v.compartments.length&&new Set(n.regions.map(r=>r.bodyId)).size===n.regions.length,'pumped network required');
  for(const r of n.regions)req(keys(r,['bodyId','initialWorkUJ','targetWorkUJ','vitalRateUJPerS'])&&v.compartments.some(c=>c.bodyId===r.bodyId)&&bounded(r.initialWorkUJ,1e15)&&bounded(r.targetWorkUJ,1e15)&&r.targetWorkUJ>0&&bounded(r.vitalRateUJPerS,1e9),'region policy');
 }
 return p.map(n=>effectivePerfusioPolicy(s,n.networkId));
}
const policyFields=['initialWorkUJ','targetWorkUJ','vitalRateUJPerS'];
const ledgerFields=['remainingUJ','allocatedUJ','releasedUJ','receivedUJ','exportedUJ','pumpSpentUJ','vitalSpentUJ','vitalDueUJ','unmetVitalUJ'];
export function effectivePerfusioPolicy(s,networkId,partitions=(s.vascularPartitions??[]).filter(x=>x.networkId===networkId)){
 const n=s.genesis?.perfusioPolicy?.find(x=>x.networkId===networkId);if(!n)return null;
 let regions=n.regions;
 for(const q of partitions){
 req(regions.some(r=>r.bodyId===q.bodyId),'partition source policy');
 regions=regions.flatMap(r=>{
  if(r.bodyId!==q.bodyId)return [r];
  if(!q.differentiation)return partitionRegionalRecord(r,q,policyFields);
  const d=validateDifferentiation(q.differentiation,r);
  return partitionRegionalRecord(r,q,['initialWorkUJ']).map((child,i)=>({...child,targetWorkUJ:d.targetWorkUJ[i],vitalRateUJPerS:d.vitalRateUJPerS[i]}));
 });
 }
 req(regions.every(r=>bounded(r.initialWorkUJ,1e15)&&bounded(r.targetWorkUJ,1e15)&&r.targetWorkUJ>0&&bounded(r.vitalRateUJPerS,1e9)),'partition region policy');
 return {...n,regions};
}
function dueAt(s,n,d){
 const base=s.genesis.perfusioPolicy.find(x=>x.networkId===n.networkId),clocks=new Map(base.regions.map(r=>[r.bodyId,t=>Math.floor(t*r.vitalRateUJPerS)]));
 for(const q of (s.vascularPartitions??[]).filter(x=>x.networkId===n.networkId)){
  const parent=clocks.get(q.bodyId),ratio=regionalPartitionRatio(q);req(parent,'parent demand clock');
  const split=t=>q.differentiation?differentiatedCumulative(parent(t),parent(q.splitTimeS),ratio,q.differentiation.vitalRateUJPerS):partitionCumulative(parent(t),ratio);
  // Before the split instant only homogeneous historical attribution exists.
  const memo=new Map();
  const historical=t=>{if(!memo.has(t))memo.set(t,q.differentiation&&t<q.splitTimeS?partitionCumulative(parent(t),ratio):split(t));return memo.get(t);};
  clocks.set(q.bodyId,t=>historical(t)[0]);clocks.set(q.newBodyId,t=>historical(t)[1]);
 }
 return clocks.get(d.bodyId)(s.mechanics.timeS);
}
export function migratePerfusioPartition(s,q,merge=false){
 const l=s.perfusion?.find(n=>n.networkId===q.networkId);if(!l)return null;
 const i=l.regions.findIndex(r=>r.bodyId===q.bodyId),a=l.regions[i];req(a,'partition reserve source');
 const structural=a.structuralRepairSpentUJ!==undefined||merge&&l.regions[i+1]?.structuralRepairSpentUJ!==undefined;
 const fields=[...ledgerFields,...(a.repairSpentUJ===undefined?[]:['repairSpentUJ']),...(structural?['structuralRepairSpentUJ']:[])];
 const normalize=r=>structural?{...r,structuralRepairSpentUJ:r.structuralRepairSpentUJ??0}:r;
 let before,after;
 if(merge){
  const b=l.regions[i+1];req(b?.bodyId===q.newBodyId,'partition reserve siblings');
  before=[copy(normalize(a)),copy(normalize(b))];const merged=mergeRegionalRecords(normalize(a),normalize(b),fields);merged.lastIncomingS=Math.max(a.lastIncomingS,b.lastIncomingS);
  after=[merged];l.regions.splice(i,2,merged);
 }else{
  req(!l.regions.some(r=>r.bodyId===q.newBodyId),'fresh reserve identity');
  before=[copy(normalize(a))];after=partitionRegionalRecord(normalize(a),q,fields);l.regions.splice(i,1,...after);
 }
 for(const k of fields)req(sum(before.map(r=>r[k]))===sum(after.map(r=>r[k])),'regional migration conservation');
 return {before,after:copy(after),extensiveFields:fields};
}
export function createPerfusio(s){
 return policies(s).map(n=>({networkId:n.networkId,regions:n.regions.map(r=>({bodyId:r.bodyId,remainingUJ:r.initialWorkUJ,allocatedUJ:r.initialWorkUJ,releasedUJ:0,receivedUJ:0,exportedUJ:0,pumpSpentUJ:0,vitalSpentUJ:0,vitalDueUJ:0,unmetVitalUJ:0,lastIncomingS:0,...(s.genesis.regeneratioPolicy?.some(x=>x.networkId===n.networkId)?{repairSpentUJ:0}:{})}))}));
}
export function auditPerfusio(s){
 if(s.genesis?.perfusioPolicy===undefined){req(s.perfusion===undefined,'undeclared state');return;}
 const p=policies(s);req(Array.isArray(s.perfusion)&&s.perfusion.length===p.length,'state');
 for(let i=0;i<p.length;i++){
  const n=p[i],l=s.perfusion[i],v=s.genesis.vascularPolicy.find(x=>x.id===n.networkId),vascular=s.vascular.find(x=>x.networkId===n.networkId);
  req(l?.networkId===n.networkId&&Array.isArray(l.regions)&&l.regions.length===n.regions.length,'network ledger');
  for(let j=0;j<n.regions.length;j++){
   const r=l.regions[j],d=n.regions[j];
   req(r.bodyId===d.bodyId&&['remainingUJ','allocatedUJ','releasedUJ','receivedUJ','exportedUJ','pumpSpentUJ','vitalSpentUJ','vitalDueUJ','unmetVitalUJ'].every(k=>nat(r[k]))&&r.allocatedUJ>=d.initialWorkUJ&&Number.isFinite(r.lastIncomingS)&&r.lastIncomingS>=0&&r.lastIncomingS<=s.mechanics.timeS,'region ledger');
   const repairEnabled=s.genesis.regeneratioPolicy?.some(x=>x.networkId===n.networkId)??false;
   req(repairEnabled?nat(r.repairSpentUJ)&&(r.structuralRepairSpentUJ===undefined||nat(r.structuralRepairSpentUJ)):r.repairSpentUJ===undefined&&r.structuralRepairSpentUJ===undefined,'regional repair account');
   const income=r.allocatedUJ+r.receivedUJ,out=r.releasedUJ+r.exportedUJ+r.pumpSpentUJ+r.vitalSpentUJ+(r.repairSpentUJ??0)+(r.structuralRepairSpentUJ??0)+r.remainingUJ;
   req(nat(income)&&nat(out)&&income===out&&r.vitalDueUJ===dueAt(s,n,d)&&r.vitalSpentUJ+r.unmetVitalUJ===r.vitalDueUJ,'regional conservation');
  }
  req(sum(l.regions.map(r=>r.receivedUJ))===sum(l.regions.map(r=>r.exportedUJ))&&sum(l.regions.map(r=>r.pumpSpentUJ))===vascular.pumpWorkUJ,'network transfer and pump conservation');
 }
 for(const a of s.matter.actors){
  const rs=s.perfusion.filter(n=>s.genesis.vascularPolicy.find(v=>v.id===n.networkId).actorId===a.id).flatMap(n=>n.regions);
  const reserved=sum(rs.map(r=>r.remainingUJ)),spent=sum(rs.map(r=>r.pumpSpentUJ+r.vitalSpentUJ+(r.repairSpentUJ??0)+(r.structuralRepairSpentUJ??0)));
  req(nat(reserved)&&reserved<=a.workUJ&&nat(spent)&&spent<=a.spentUJ,'regional reserve encroachment');
 }
}
function context(s,networkId){
 const n=effectivePerfusioPolicy(s,networkId);if(!n)return null;
 const v=s.genesis.vascularPolicy.find(x=>x.id===networkId),l=s.perfusion.find(x=>x.networkId===networkId),a=s.matter.actors.find(x=>x.id===v.actorId);
 return {n,v,l,a};
}
function actorReserved(s,actorId){return sum((s.perfusion??[]).filter(n=>s.genesis.vascularPolicy.find(v=>v.id===n.networkId).actorId===actorId).flatMap(n=>n.regions.map(r=>r.remainingUJ)));}
export function observePerfusio(s,networkId){
 auditPerfusio(s);const c=context(s,networkId);req(c,'network');
 const {n,v,l,a}=c,period=v.pump.sampleS*(v.pump.contractSamples+v.pump.relaxSamples);
 const regions=l.regions.map((r,i)=>{
  const d=n.regions[i],deficitUJ=Math.max(0,d.targetWorkUJ-r.remainingUJ),sinceIncomingS=s.mechanics.timeS-r.lastIncomingS;
  return {...copy(r),targetWorkUJ:d.targetWorkUJ,vitalRateUJPerS:d.vitalRateUJPerS,deficitUJ,sinceIncomingS,deliveryStatus:deficitUJ>0&&sinceIncomingS>=2*period?'delivery-deficit':deficitUJ>0?'reserve-deficit':'adequate'};
 });
 return {version:1,networkId,actorId:a.id,physicalTimeS:s.mechanics.timeS,regions,regionalRemainingUJ:sum(regions.map(r=>r.remainingUJ)),actorRemainingUJ:a.workUJ,actorUnallocatedUJ:a.workUJ-actorReserved(s,a.id),unit:'microjoule',model:'allocated native work reserve; proportional advection, not chemistry'};
}
// Reuse only RHYTHMOS' dimensionless triangular waveform. The pressure
// amplitude is explicitly calibrated by the PULSATIO policy, never by points.
export function perfusioHead(view,edge,from,to){
 const r=view.perfusion,focus=view.pumpFoci?.find(f=>f.edgeId===edge.id);
 if(!r||(view.pumpFoci?focus?.phase!=='contraction':view.phase!=='contraction'||edge.id!==view.pump.edgeId))return null;
 const phaseIndex=focus?.phaseIndex??view.perturbation?.effectivePhaseIndex??view.ledger.samples%(view.pump.contractSamples+view.pump.relaxSamples);
 const phase=Math.floor(256*(phaseIndex+.5)/view.pump.contractSamples);
 const amplitude=rhythmosContractionAmplitude(phase)/128;
 const dest=r.regions.find(x=>x.bodyId===to.bodyId);
 const deficit=Math.max(dest.deficitUJ/dest.targetWorkUJ,to.deficitG/Math.max(1,to.minG));
 const gain=.5+.5*Math.min(1,deficit);
 return {phase,amplitude,deficitGain:gain,headPa:(focus?.headPa??view.pump.headPa)*amplitude*gain};
}
export function regionalFlowBudget(view,from,to,headPa,grams){
 const src=view.perfusion.regions.find(r=>r.bodyId===from.bodyId);
 const perG=headPa*view.volumePerG*1e6,cost=g=>Math.ceil(headPa*view.volumePerG*g*1e6);
 let g=grams;
 if(perG>0){g=Math.min(g,Math.floor(src.remainingUJ/perG));while(g>0&&cost(g)>src.remainingUJ)g--;}
 const pumpWorkUJ=cost(g),available=src.remainingUJ-pumpWorkUJ;
 const transportedWorkUJ=g===0?0:Number(BigInt(available)*BigInt(g)/BigInt(from.liquidG));
 return {grams:g,pumpWorkUJ,transportedWorkUJ,sourceReserveBeforeUJ:src.remainingUJ,localFundingLimited:g<grams};
}
export function settlePerfusio(s,plan){
 const c=context(s,plan.networkId);if(!c)return null;
 const q=plan.selected;if(!q)return {networkId:plan.networkId,transportedWorkUJ:0,pumpWorkUJ:0};
 const src=c.l.regions.find(r=>r.bodyId===q.from),dst=c.l.regions.find(r=>r.bodyId===q.to),work=q.transportedWorkUJ,pump=q.pumpWorkUJ;
 req(nat(work)&&nat(pump)&&src.remainingUJ===q.sourceReserveBeforeUJ&&src.remainingUJ>=work+pump,'regional funding witness');
 src.remainingUJ-=work+pump;src.exportedUJ+=work;src.pumpSpentUJ+=pump;dst.remainingUJ+=work;dst.receivedUJ+=work;dst.lastIncomingS=s.mechanics.timeS;
 return {networkId:plan.networkId,from:q.from,to:q.to,transportedWorkUJ:work,pumpWorkUJ:pump,sourceRemainingUJ:src.remainingUJ,targetRemainingUJ:dst.remainingUJ};
}
export function chargeRegionalVital(s){
 if(!s.perfusion)return null;
 return s.perfusion.flatMap(n=>{
  const c=context(s,n.networkId);
  return n.regions.map((r,i)=>{
   const due=dueAt(s,c.n,c.n.regions[i]),requested=due-r.vitalDueUJ,paid=Math.min(requested,r.remainingUJ,c.a.workUJ);
   req(nat(due)&&nat(requested)&&nat(paid),'vital debit');
   r.remainingUJ-=paid;r.vitalDueUJ=due;r.vitalSpentUJ+=paid;r.unmetVitalUJ+=requested-paid;c.a.workUJ-=paid;c.a.spentUJ+=paid;
   return {networkId:n.networkId,bodyId:r.bodyId,requestedUJ:requested,paidUJ:paid,unmetUJ:requested-paid,remainingUJ:r.remainingUJ};
  });
 });
}
export function allocateRegionalWork(s,c){
 req(keys(c,['id','kind','expectedRevision','actor','networkId','bodyId','direction','workUJ'])&&nat(c.workUJ)&&c.workUJ>0&&['allocate','release'].includes(c.direction),'allocation declaration');
 const ctx=context(s,c.networkId);req(ctx&&ctx.a.id===c.actor,'allocation authority');const r=ctx.l.regions.find(r=>r.bodyId===c.bodyId);req(r,'region');
 const before=ctx.a.workUJ;
 if(c.direction==='allocate'){req(c.workUJ<=before-actorReserved(s,c.actor),'unallocated reserve');r.allocatedUJ+=c.workUJ;r.remainingUJ+=c.workUJ;}
 else{req(c.workUJ<=r.remainingUJ,'regional reserve');r.releasedUJ+=c.workUJ;r.remainingUJ-=c.workUJ;}
 return {contractVersion:1,actorId:c.actor,networkId:c.networkId,bodyId:c.bodyId,direction:c.direction,workUJ:c.workUJ,regionalRemainingUJ:r.remainingUJ,actorRemainingUJ:before,physicalTimeDeltaS:0};
}
export const perfusioPort=Object.freeze({version:1,observe:observePerfusio});

// ORG-06: assign only currently unallocated actor work, according to native
// differentiated regional target deficits. This is a reservation, not flow.
export function allocateFunctionalWork(s,c){
 auditPerfusio(s);
 req(keys(c,['id','kind','expectedRevision','actor','networkId','maxWorkUJ'])&&nat(c.maxWorkUJ)&&c.maxWorkUJ>0,'functional allocation declaration');
 const ctx=context(s,c.networkId);req(ctx&&ctx.a.id===c.actor,'functional allocation authority');
 const before=ctx.a.workUJ,spent=ctx.a.spentUJ,unallocatedBefore=before-actorReserved(s,c.actor);
 req(nat(unallocatedBefore),'unallocated reserve');
 const rows=ctx.l.regions.map((r,i)=>({bodyId:r.bodyId,deficitUJ:Math.max(0,ctx.n.regions[i].targetWorkUJ-r.remainingUJ)}));
 const plan=allocateDeficits(rows,Math.min(c.maxWorkUJ,unallocatedBefore));
 for(const q of plan.shares){
  const r=ctx.l.regions.find(x=>x.bodyId===q.bodyId);
  req(nat(r.allocatedUJ+q.allocatedUJ)&&nat(r.remainingUJ+q.allocatedUJ),'functional allocation overflow');
  r.allocatedUJ+=q.allocatedUJ;r.remainingUJ+=q.allocatedUJ;
 }
 auditPerfusio(s);
 const unallocatedAfter=ctx.a.workUJ-actorReserved(s,c.actor);
 req(before===ctx.a.workUJ&&spent===ctx.a.spentUJ&&unallocatedBefore-unallocatedAfter===plan.allocatedUJ,'functional allocation closure');
 return {contractVersion:1,actorId:c.actor,networkId:c.networkId,maxWorkUJ:c.maxWorkUJ,allocatedUJ:plan.allocatedUJ,shares:plan.shares,unallocatedBeforeUJ:unallocatedBefore,unallocatedAfterUJ:unallocatedAfter,actorRemainingUJ:before,workUJ:0,physicalTimeDeltaS:0,model:'exact allocation of existing unreserved native work by regional target deficits; not material transport'};
}

// Reallocate existing reservations, never the material or transported work.
// Cumulative physical-time budget avoids manufacturing allowance by substeps.
export function rebalanceRegionalReservations(s,previousTimeS){
 if(!s.perfusion)return null;
 const reports=[];
 for(const n of s.perfusion){
  const c=context(s,n.networkId),rate=c.v.pump.regulation?.rebalanceRateUJPerS;
  if(rate===undefined||s.motorPassiveActorIds?.includes(c.a.id))continue;
  const budget=Math.floor(s.mechanics.timeS*rate)-Math.floor(previousTimeS*rate);
  req(nat(budget),'rebalance physical clock');
  const before=c.a.workUJ,spent=c.a.spentUJ,reserved=actorReserved(s,c.a.id);
  const deficit=c.l.regions.map((r,i)=>({bodyId:r.bodyId,deficitUJ:Math.max(0,c.n.regions[i].targetWorkUJ-r.remainingUJ)}));
  const surplus=c.l.regions.map((r,i)=>({bodyId:r.bodyId,deficitUJ:Math.max(0,r.remainingUJ-c.n.regions[i].targetWorkUJ)}));
  const amount=Math.min(budget,sum(deficit.map(x=>x.deficitUJ)),sum(surplus.map(x=>x.deficitUJ)));
  const released=allocateDeficits(surplus,amount),allocated=allocateDeficits(deficit,amount);
  for(const q of released.shares){
   const r=c.l.regions.find(x=>x.bodyId===q.bodyId);r.remainingUJ-=q.allocatedUJ;r.releasedUJ+=q.allocatedUJ;
  }
  for(const q of allocated.shares){
   const r=c.l.regions.find(x=>x.bodyId===q.bodyId);r.remainingUJ+=q.allocatedUJ;r.allocatedUJ+=q.allocatedUJ;
  }
  req(c.a.workUJ===before&&c.a.spentUJ===spent&&actorReserved(s,c.a.id)===reserved&&released.allocatedUJ===allocated.allocatedUJ,'rebalance reservation closure');
  reports.push({networkId:n.networkId,actorId:c.a.id,rateBudgetUJ:budget,reallocatedUJ:amount,released:released.shares,allocated:allocated.shares,physicalTransportG:0,workUJ:0,model:'reservation reallocation for subsequent demand; not physical advection'});
 }
 return reports.length?reports:null;
}
