import {convexWorldManifold} from './rigid-contact.js';
import {adaptationState,adaptationProposal} from './physiological-adaptation.js';
import {validateRegulation,observePressureRegulation,edgeRegulation} from './physiologia.js';
import {pumpFocusDeclarations,pumpFocusPhase,pumpContractionCount,stronglyConnected} from './organogenesis-pump.js';
import {partitionFraction,partitionInteger,validateDifferentiation,partitionFaceWithinRoundoff} from './differentiatio.js';
import {exposureAt} from './perturbatio.js';
import {vascularAttenuation} from './aeternitas.js';
import {effectivePerfusioPolicy,observePerfusio,perfusioHead,regionalFlowBudget,migratePerfusioPartition,auditPerfusio} from './perfusio.js';
import {migrateRegeneratioPartition,auditRegeneratio} from './regeneratio.js';
// VASCULARIS v1: pressure-law-driven quasi-static transfers of native stocks.
// No secondary material inventory, free-fluid solver, or inferred pump energy.
const req=(x,m)=>{if(!x)throw RangeError('HYDROS VASCULARIS: '+m)};
const id=x=>typeof x==='string'&&/^[A-Za-z0-9][A-Za-z0-9_.:-]{0,95}$/.test(x);
const nat=(x,m=Number.MAX_SAFE_INTEGER)=>Number.isSafeInteger(x)&&x>=0&&x<=m;
const num=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
const keys=(x,allowed)=>x&&typeof x==='object'&&!Array.isArray(x)&&Object.keys(x).every(k=>allowed.includes(k));
const copy=x=>JSON.parse(JSON.stringify(x));
function declarations(s){
 const base=s.genesis?.vascularPolicy;
 const overrides=s.vascularTopology??[];
 req(Array.isArray(overrides)&&overrides.length<=32&&new Set(overrides.map(r=>r.networkId)).size===overrides.length,'topology overrides');
 for(const r of overrides){
  const n=base?.find(x=>x.id===r.networkId);
  req(keys(r,['networkId','topologyRevision','edges','addedEdgeIds'])&&n&&nat(r.topologyRevision,1024)&&r.topologyRevision>0&&Array.isArray(r.edges)&&r.edges.length>=n.edges.length&&r.edges.length<=64,'topology override');
  const added=r.addedEdgeIds??[];
  req(Array.isArray(added)&&added.length===r.edges.length-n.edges.length&&(!added.length||!n.pump)&&new Set(added).size===added.length&&r.edges.slice(n.edges.length).every((e,i)=>e.id===added[i]),'passive extension identity');
  req(r.edges.slice(0,n.edges.length).every((e,i)=>keys(e,['id','a','b','conductanceGPerPaS','maxRateGps'])&&e.id===n.edges[i].id&&e.conductanceGPerPaS===n.edges[i].conductanceGPerPaS&&e.maxRateGps===n.edges[i].maxRateGps),'topology identity and law');
 }
 const partitions=s.vascularPartitions??[];
 req(Array.isArray(partitions)&&partitions.length<=32&&new Set(partitions.map(x=>x.newBodyId)).size===partitions.length,'vascular partitions');
 for(const r of partitions)req(base?.some(n=>n.id===r.networkId)&&!overrides.some(n=>n.networkId===r.networkId),'partition topology authority');
 const p=base?.map(n=>{const r=overrides.find(x=>x.networkId===n.id);return partitions.filter(q=>q.networkId===n.id).reduce((network,q)=>partitionedNetwork(s,network,q),r?{...n,edges:r.edges}:n);});
 req(s.version===5&&s.genesis.materialModel==='condensed-rigid-v1'&&Array.isArray(p)&&p.length<=32&&new Set(p.map(n=>n.id)).size===p.length,'network policy');
 const used=new Set();
 for(const n of p){
  req(keys(n,['id','actorId','constituent','compartments','edges','pump'])&&id(n.id)&&id(n.actorId)&&s.matter.actors.some(a=>a.id===n.actorId)&&Number.isInteger(n.constituent)&&n.constituent>=0&&n.constituent<s.matter.materials.length,'network declaration');
  req(Array.isArray(n.compartments)&&n.compartments.length>=2&&n.compartments.length<=32&&new Set(n.compartments.map(c=>c.bodyId)).size===n.compartments.length,'compartments');
  const owned=new Set([...s.actorBindings,...s.actorSegments].filter(b=>b.actorId===n.actorId).map(b=>b.bodyId));
  for(const c of n.compartments){
   req(keys(c,['bodyId','role','referenceG','referencePressurePa','stiffnessPaPerG','minG','maxG'])&&id(c.bodyId)&&owned.has(c.bodyId)&&s.mappedIds.includes(c.bodyId)&&!used.has(c.bodyId),'compartment binding or duplicate');
   used.add(c.bodyId);
   req(['intake','tissue','residue','reservoir'].includes(c.role)&&nat(c.minG,1e9)&&nat(c.maxG,1e9)&&c.minG<c.maxG&&nat(c.referenceG,c.maxG)&&num(c.referencePressurePa,0,1e8)&&num(c.stiffnessPaPerG,1e-6,1e6),'compartment pressure law');
   const slot=s.matter.slots.find(x=>x.id===c.bodyId);req(slot&&slot.grams[n.constituent][1]<=c.maxG,'compartment liquid capacity');
  }
  const ids=new Set(n.compartments.map(c=>c.bodyId));
  req(Array.isArray(n.edges)&&n.edges.length>=1&&n.edges.length<=64&&new Set(n.edges.map(e=>e.id)).size===n.edges.length,'edges');
  const pairs=new Set();
  for(const e of n.edges){
   req(keys(e,['id','a','b','conductanceGPerPaS','maxRateGps'])&&id(e.id)&&ids.has(e.a)&&ids.has(e.b)&&e.a!==e.b&&num(e.conductanceGPerPaS,1e-9,1e3)&&num(e.maxRateGps,1e-6,1e6),'edge law');
   const pair=JSON.stringify([e.a,e.b].sort());req(!pairs.has(pair),'duplicate edge');pairs.add(pair);
  }
  const seen=new Set([n.compartments[0].bodyId]);for(let i=0;i<ids.size;i++)for(const e of n.edges){if(seen.has(e.a))seen.add(e.b);if(seen.has(e.b))seen.add(e.a);}
  req(seen.size===ids.size,'disconnected network');
  if(n.pump!==undefined){
   const p=n.pump;
   req(keys(p,['edgeId','headPa','sampleS','contractSamples','relaxSamples','topologyMode','additionalFoci','regulation'])&&n.edges.some(e=>e.id===p.edgeId)&&num(p.headPa,1,1e6)&&num(p.sampleS,.001,.25)&&nat(p.contractSamples,64)&&p.contractSamples>0&&nat(p.relaxSamples,64)&&p.relaxSamples>0,'pump policy');
   if(p.regulation!==undefined)validateRegulation(p.regulation);
   // Legacy ring stays unchanged; the opt-in graph must be strongly connected.
   req(p.topologyMode===undefined||p.topologyMode==='strongly-connected-v1','pump topology mode');
   if(p.topologyMode===undefined)req(ids.size>=3&&n.edges.length===ids.size&&[...ids].every(id=>n.edges.filter(e=>e.a===id).length===1&&n.edges.filter(e=>e.b===id).length===1),'pump requires directed closed ring');
   else req(ids.size>=3&&stronglyConnected([...ids],n.edges),'pump requires strongly connected directed graph');
   if(p.additionalFoci!==undefined){
    req(Array.isArray(p.additionalFoci)&&p.additionalFoci.length>=1&&p.additionalFoci.length<=7&&!s.genesis.perturbatioPolicy&&!s.genesis.aeternitasPolicy?.some(x=>x.networkId===n.id),'multifocus perturbation/attenuation or declaration unsupported');
    const foci=pumpFocusDeclarations(p);
    req(new Set(foci.map(f=>f.edgeId)).size===foci.length&&p.additionalFoci.every(f=>keys(f,['edgeId','headPa','phaseOffsetSamples'])&&n.edges.some(e=>e.id===f.edgeId)&&num(f.headPa,1,1e6)&&nat(f.phaseOffsetSamples,p.contractSamples+p.relaxSamples-1)),'pump focus declaration');
   }
  }
 }
 return p;
}
// Resolve the effective (journal-backed) network, not the immutable genesis declaration.
export function effectiveVascularPolicy(s,networkId){const n=declarations(s).find(x=>x.id===networkId);req(n,'network identity');return n;}
export function createVascularLedger(s){return declarations(s).map(n=>({networkId:n.id,lastTimeS:s.mechanics.timeS,samples:0,transportedG:0,handlingWorkUJ:0,fractions:n.edges.map(e=>({edgeId:e.id,from:null,carryG:0})),...(n.pump?{pumpWorkUJ:0,hydraulicLossJ:0,complianceDeltaJ:0,pumpSamples:0,edgeTransportG:n.edges.map(e=>({edgeId:e.id,grams:0})),zeroFlowSamples:0,...(n.pump.additionalFoci?{focusLedger:pumpFocusDeclarations(n.pump).map(f=>({edgeId:f.edgeId,contractionSamples:0,workUJ:0,fundedTransfers:0,transportedG:0}))}:{})}: {})}));}
export function auditVascularLedger(s){
 if(s.genesis?.vascularPolicy===undefined){req(s.vascular===undefined&&s.vascularTopology===undefined&&s.vascularPartitions===undefined,'undeclared vascular state');return;}
 const p=declarations(s);
 req(Array.isArray(s.vascular)&&s.vascular.length===p.length,'network ledger');
 for(let i=0;i<p.length;i++){
  const r=s.vascular[i],a=s.matter.actors.find(x=>x.id===p[i].actorId);
  req(r?.networkId===p[i].id&&num(r.lastTimeS,0,s.mechanics.timeS)&&nat(r.samples,1024)&&nat(r.transportedG)&&nat(r.handlingWorkUJ,a.spentUJ)&&Array.isArray(r.fractions)&&r.fractions.length===p[i].edges.length&&r.fractions.every((f,k)=>f.edgeId===p[i].edges[k].id&&(f.from===null||f.from===p[i].edges[k].a||f.from===p[i].edges[k].b)&&num(f.carryG,0,1)&&f.carryG<1&&(f.from!==null||f.carryG===0)),'network accounting');
  if(p[i].pump){
   const retired=r.retiredEdgeTransportG??[],activeIds=new Set(p[i].edges.map(e=>e.id));
   req(Array.isArray(retired)&&retired.length<=1024&&new Set(retired.map(e=>e.edgeId)).size===retired.length&&retired.every(e=>keys(e,['edgeId','grams'])&&id(e.edgeId)&&!activeIds.has(e.edgeId)&&nat(e.grams)),'retired pump edge history');
   if(p[i].pump.additionalFoci){
    const foci=pumpFocusDeclarations(p[i].pump),fl=r.focusLedger;
    req(Array.isArray(fl)&&fl.length===foci.length&&fl.every((f,k)=>keys(f,['edgeId','contractionSamples','workUJ','fundedTransfers','transportedG'])&&f.edgeId===foci[k].edgeId&&f.contractionSamples===pumpContractionCount(p[i].pump,foci[k],r.samples)&&nat(f.workUJ,a.spentUJ)&&nat(f.fundedTransfers,f.contractionSamples)&&nat(f.transportedG,r.edgeTransportG.find(e=>e.edgeId===f.edgeId)?.grams)&&f.fundedTransfers<=f.transportedG)&&fl.reduce((n,f)=>n+f.workUJ,0)===r.pumpWorkUJ,'multifocus work and clock ledger');
   }else req(r.focusLedger===undefined,'undeclared pump foci');
   req(nat(r.pumpWorkUJ,a.spentUJ)&&num(r.hydraulicLossJ,0,1e15)&&num(r.complianceDeltaJ,-1e15,1e15)&&nat(r.pumpSamples,r.samples)&&nat(r.zeroFlowSamples,r.samples)&&Array.isArray(r.edgeTransportG)&&r.edgeTransportG.length===p[i].edges.length&&r.edgeTransportG.every((e,k)=>e.edgeId===p[i].edges[k].id&&nat(e.grams))&&r.edgeTransportG.reduce((n,e)=>n+e.grams,0)+retired.reduce((n,e)=>n+e.grams,0)===r.transportedG&&Math.abs(r.pumpWorkUJ/1e6-r.complianceDeltaJ-r.hydraulicLossJ)<=1e-8*Math.max(1,r.pumpWorkUJ/1e6,r.hydraulicLossJ,Math.abs(r.complianceDeltaJ)),'pump ledger');
  }else req(r.retiredEdgeTransportG===undefined,'undeclared pump history');
 }
 for(const a of s.matter.actors)req(s.vascular.reduce((v,r,i)=>v+(p[i].actorId===a.id?r.handlingWorkUJ+(r.pumpWorkUJ??0):0),0)<=a.spentUJ,'aggregate handling debit');
}
function compartment(s,n,c){
 const grams=s.matter.slots.find(x=>x.id===c.bodyId).grams[n.constituent][1];
 // Signed gauge pressure relative to the declared reference.
 const pressurePa=c.referencePressurePa+c.stiffnessPaPerG*(grams-c.referenceG);
 return {...copy(c),liquidG:grams,pressurePa,deficitG:Math.max(0,c.minG-grams),capacityRemainingG:c.maxG-grams};
}
export function observeVascularNetwork(s,networkId){
 auditVascularLedger(s);
 const n=declarations(s).find(x=>x.id===networkId);req(n,'network identity');
 const topology=s.vascularTopology?.find(r=>r.networkId===networkId),partitions=(s.vascularPartitions??[]).filter(r=>r.networkId===networkId),partition=partitions[0];
 const ledger=s.vascular.find(r=>r.networkId===networkId),compartments=n.compartments.map(c=>compartment(s,n,c));
 const map=new Map(compartments.map(c=>[c.bodyId,c]));
 const volumePerG=1/(1000*s.matter.materials[n.constituent].density);
 const perfusion=s.genesis.perfusioPolicy?.some(p=>p.networkId===networkId)?observePerfusio(s,networkId):null;
 const aeternitas=vascularAttenuation(s,networkId);
 const exposure=s.perturbations?compartments.map(c=>({bodyId:c.bodyId,...exposureAt(s,s.mechanics.bodies.find(b=>b.id===c.bodyId).positionM)})):null;
 const pumpSource=n.pump?n.edges.find(e=>e.id===n.pump.edgeId).a:null,delay=exposure?.find(x=>x.bodyId===pumpSource)?.phaseDelaySamples??0;
 const period=n.pump?n.pump.contractSamples+n.pump.relaxSamples:1,phaseIndex=((ledger.samples-delay)%period+period)%period;
 const pumpFoci=n.pump?.additionalFoci?pumpFocusDeclarations(n.pump).map(f=>pumpFocusPhase(n.pump,f,ledger.samples)):null;
 const complianceEnergyJ=compartments.reduce((sum,c)=>sum+volumePerG*.5*c.stiffnessPaPerG*(c.liquidG-c.referenceG+c.referencePressurePa/c.stiffnessPaPerG)**2,0);
 const adaptation=adaptationState(s,n),regulation=n.pump?.regulation?observePressureRegulation(compartments,n.pump.regulation,adaptation):null;
 const edges=n.edges.map(e=>{
  const basePPM=aeternitas?Math.min(...aeternitas.regions.filter(r=>r.bodyId===e.a||r.bodyId===e.b).map(r=>r.vascularPPM)):1000000;
  const exposurePPM=exposure?Math.max(...exposure.filter(r=>r.bodyId===e.a||r.bodyId===e.b).map(r=>r.exposurePPM)):0;
  const factorPPM=Math.floor(basePPM*(1000000-exposurePPM)/1000000);
  return {...copy(e),pressureDifferencePa:map.get(e.a).pressurePa-map.get(e.b).pressurePa,...(aeternitas||exposure?{vascularFactorPPM:factorPPM,effectiveConductanceGPerPaS:e.conductanceGPerPaS*(factorPPM/1000000),effectiveMaxRateGps:e.maxRateGps*(factorPPM/1000000)}:{})};
 });
 return {version:1,networkId:n.id,actorId:n.actorId,constituent:{...s.matter.materials[n.constituent].ref},constituentIndex:n.constituent,physicalTimeS:s.mechanics.timeS,...(topology?{topologyRevision:topology.topologyRevision}:{}),...(partition?{compartmentPartition:copy(partition)}:{}),...(partitions.length>1?{compartmentPartitions:copy(partitions)}:{}),elapsedS:s.mechanics.timeS-ledger.lastTimeS,compartments,edges,ledger:copy(ledger),...(perfusion?{perfusion}:{}),...(aeternitas?{aeternitas}:{}),...(exposure?{perturbation:{regions:exposure,phaseDelaySamples:delay,...(n.pump?{effectivePhaseIndex:phaseIndex}:{})}}:{}),...(adaptation?{adaptation}:{}),...(regulation?{regulation}:{}),...(pumpFoci?{pumpFoci}:{}),...(n.pump?{pump:copy(n.pump),volumePerG,complianceEnergyJ,phase:phaseIndex<n.pump.contractSamples?'contraction':'relaxation',flowStatus:ledger.zeroFlowSamples>=n.pump.contractSamples+n.pump.relaxSamples?'no-flow-cycle':'observing'}:{}),model:'declared linear gauge pressure; no solved fluid field'};
}
export function planVascularSample(s,networkId){
 const view=observeVascularNetwork(s,networkId),dt=view.elapsedS;
 // No extrapolation through long unsampled periods; consume only this bounded interval.
 const durationS=Math.min(.25,dt),map=new Map(view.compartments.map(c=>[c.bodyId,c]));
 if(view.pump&&dt!==0)req(Math.abs(dt-view.pump.sampleS)<=1e-9,'pump sample cadence');
 const candidates=view.edges.map((e,i)=>{
  const forward=view.pump||e.pressureDifferencePa>=0,from=map.get(forward?e.a:e.b),to=map.get(forward?e.b:e.a);
  const focus=view.pumpFoci?.find(f=>f.edgeId===e.id),rhythm=perfusioHead(view,e,from,to),nominalHeadPa=rhythm?rhythm.headPa:view.pumpFoci?(focus?.phase==='contraction'?focus.headPa:0):view.pump&&view.phase==='contraction'&&e.id===view.pump.edgeId?view.pump.headPa:0;
  const regulation=view.regulation?edgeRegulation(view.regulation.regions.find(r=>r.bodyId===from.bodyId),view.regulation.regions.find(r=>r.bodyId===to.bodyId),view.regulation.policy):null;
  const factorPPM=e.vascularFactorPPM??1000000,headPa=nominalHeadPa*(factorPPM/1000000)*(regulation?regulation.headPPM/1000000:1);
  const dp=view.pump?Math.max(0,e.pressureDifferencePa+headPa):Math.abs(e.pressureDifferencePa);
  const rateGps=Math.min(e.effectiveMaxRateGps??e.maxRateGps,(e.effectiveConductanceGPerPaS??e.conductanceGPerPaS)*(view.adaptation?view.adaptation.edges.find(x=>x.edgeId===e.id).conductancePPM/1000000:1)*(regulation?regulation.conductancePPM/1000000:1)*dp);
  // Limit transfer to the amount at equal pressures, never overshoot.
  const equilibriumG=dp/(from.stiffnessPaPerG+to.stiffnessPaPerG);
  const cap=Math.min(equilibriumG,from.liquidG,to.capacityRemainingG,regulation?.capG??Infinity),prior=view.ledger.fractions[i];
  const carryBefore=prior.from===from.bodyId&&dp>0&&dt>0?prior.carryG:0;
  // Only fractional mass demand is remembered, never actual material.
  // Discard credit on reversal, blocked capacity, or subgram equilibrium.
  const demand=cap>=1&&factorPPM>0?Math.min(cap,rateGps*durationS+carryBefore):0;
  const requestedG=Math.max(0,Math.floor(demand)),budget=view.perfusion?regionalFlowBudget(view,from,to,headPa,requestedG):null,grams=budget?budget.grams:requestedG,carryAfter=budget?.localFundingLimited?0:demand-requestedG;
  const result={edgeId:e.id,from:from.bodyId,to:to.bodyId,pressureDifferencePa:dp,rateGps,grams,carryBeforeG:carryBefore,carryAfterG:carryAfter,...(regulation?{regulation}:{}),...(budget?{...budget,requestedG,rhythm}: {}),...(view.aeternitas||view.perturbation?{vascularFactorPPM:factorPPM,nominalHeadPa}: {})};
  if(view.pump){
   const complianceDeltaJ=view.volumePerG*((to.pressurePa-from.pressurePa)*grams+.5*(from.stiffnessPaPerG+to.stiffnessPaPerG)*grams**2);
   const pumpWorkUJ=Math.ceil(headPa*view.volumePerG*grams*1e6);
   const hydraulicLossJ=pumpWorkUJ/1e6-complianceDeltaJ;
   req(nat(pumpWorkUJ)&&Number.isFinite(hydraulicLossJ)&&hydraulicLossJ>=-1e-12,'hydraulic energy closure');
   Object.assign(result,{headPa,basePressureDifferencePa:e.pressureDifferencePa,pumpWorkUJ,complianceDeltaJ,hydraulicLossJ:Math.max(0,hydraulicLossJ)});
  }
  return result;
 });
 // One native remesh per network sample; stable ordering for ties.
 const ordered=view.pump?candidates.map((_,i)=>candidates[(i+view.ledger.samples)%candidates.length]):candidates;
 const selected=view.regulation?(ordered.filter(c=>c.grams>0).sort((a,b)=>b.regulation.urgencyPPM-a.regulation.urgencyPPM)[0]??null):view.pump?(ordered.find(c=>c.grams>0)??null):ordered.reduce((best,c)=>c.grams>0&&(!best||c.grams>best.grams)?c:best,null);
 return {version:1,networkId,actorId:view.actorId,constituent:view.constituentIndex,physicalTimeS:view.physicalTimeS,elapsedS:dt,durationS,...(view.perturbation?{perturbation:view.perturbation}:{}),...(view.regulation?{regulation:copy(view.regulation)}:{}),...(view.pumpFoci?{pumpFoci:copy(view.pumpFoci)}:{}),...(view.pump?{phase:view.phase,complianceEnergyBeforeJ:view.complianceEnergyJ,pumpWorkUJ:selected?.pumpWorkUJ??0}:{}),...(view.perfusion?{regionalFundingLimited:candidates.some(c=>c.localFundingLimited),perfusionStatus:selected?'flow':candidates.some(c=>c.localFundingLimited)?'local-reserve-limited':'no-admissible-flow'}:{}),candidates,selected,unservedEdges:candidates.filter(c=>c.grams>0&&c!==selected).map(c=>c.edgeId)};
}
export function commitVascularSample(s,plan,transfer){
 const r=s.vascular.find(x=>x.networkId===plan.networkId);
 req(r&&plan.physicalTimeS===s.mechanics.timeS&&plan.elapsedS>0&&r.lastTimeS<s.mechanics.timeS,'sample clock');
 req(plan.selected?transfer&&transfer.grams===plan.selected.grams&&nat(transfer.workUJ):transfer===null,'material witness');
 r.fractions=plan.candidates.map(c=>({edgeId:c.edgeId,from:c.pressureDifferencePa>0?c.from:null,carryG:c.carryAfterG}));
 r.lastTimeS=s.mechanics.timeS;r.samples++;r.transportedG+=transfer?.grams??0;r.handlingWorkUJ+=transfer?.workUJ??0;
 if(plan.phase){const q=plan.selected;if(q){r.pumpWorkUJ+=q.pumpWorkUJ;r.complianceDeltaJ+=q.complianceDeltaJ;r.hydraulicLossJ+=q.hydraulicLossJ;r.edgeTransportG.find(e=>e.edgeId===q.edgeId).grams+=q.grams;}r.pumpSamples+=Number(plan.phase==='contraction');r.zeroFlowSamples=q?0:r.zeroFlowSamples+1;}
 if(plan.pumpFoci){
  for(const [i,f] of plan.pumpFoci.entries()){
   const ledger=r.focusLedger[i];req(ledger.edgeId===f.edgeId,'focus identity');ledger.contractionSamples+=Number(f.phase==='contraction');
   if(plan.selected?.edgeId===f.edgeId&&plan.selected.pumpWorkUJ>0){req(f.phase==='contraction','inactive focus work');ledger.workUJ+=plan.selected.pumpWorkUJ;ledger.fundedTransfers++;ledger.transportedG+=plan.selected.grams;}
  }
 }
 return {contractVersion:1,...copy(plan),transfer,ledger:copy(r),pressureWorkStatus:plan.phase?'declared compliance and pump head; hydraulic loss accounted, not thermalized':'not modeled; existing material handling debit only',physicalTimeDeltaS:0};
}
export const vascularisPort=Object.freeze({version:1,observe:observeVascularNetwork,plan:planVascularSample});

// Reduced topological migration: reconnect existing compartments, retaining
// edge identity and coefficients; no physical vessel or compartment created.
export function reconfigureVascularEdges(s,c){
 auditVascularLedger(s);
 req(keys(c,['id','kind','expectedRevision','actor','networkId','edges']),'topology command');
 const n=declarations(s).find(n=>n.id===c.networkId),r=s.vascular.find(r=>r.networkId===c.networkId);
 req(n&&r&&n.actorId===c.actor&&!n.pump?.regulation?.adaptation&&!s.vascularPartitions?.some(p=>p.networkId===n.id),'network authority or active compartment partition');
 req(r.lastTimeS===s.mechanics.timeS,'reconfiguration requires sample boundary');
 req(Array.isArray(c.edges)&&c.edges.length===n.edges.length&&c.edges.every((e,i)=>keys(e,['edgeId','a','b'])&&e.edgeId===n.edges[i].id),'topology edge declaration');
 const edges=n.edges.map((e,i)=>({...e,a:c.edges[i].a,b:c.edges[i].b}));
 req(edges.some((e,i)=>e.a!==n.edges[i].a||e.b!==n.edges[i].b),'unchanged topology');
 const prior=s.vascularTopology?.find(x=>x.networkId===n.id),topologyRevision=(prior?.topologyRevision??0)+1;
 const next={networkId:n.id,topologyRevision,edges,...(prior?.addedEdgeIds?{addedEdgeIds:copy(prior.addedEdgeIds)}:{})};
 s.vascularTopology=[...(s.vascularTopology??[]).filter(x=>x.networkId!==n.id),next];
 const discardedFractionalDemand=copy(r.fractions);r.fractions=edges.map(e=>({edgeId:e.id,from:null,carryG:0}));
 auditVascularLedger(s);
 return {contractVersion:1,networkId:n.id,actorId:n.actorId,topologyRevision,edgesBefore:copy(n.edges),edgesAfter:copy(edges),discardedFractionalDemand,retainedTransportG:r.transportedG,retainedPumpWorkUJ:r.pumpWorkUJ??0,physicalTimeDeltaS:0,mechanicalEnergyChangeJ:0,model:'logical rewiring of existing contact-connected compartments, no vessel construction'};
}

function partitionedNetwork(s,n,q){
 req(!n.pump?.regulation?.adaptation,'adaptive history migration across topology unsupported');
 req(!n.pump?.topologyMode,'branched pump topology partition unsupported');
 const c=n.compartments.find(x=>x.bodyId===q.bodyId);
 req(keys(q,['networkId','bodyId','newBodyId','seamEdgeId','childEdgeIds','conductanceGPerPaS','maxRateGps','partitionRatio','differentiation','splitTimeS'])&&c&&id(q.newBodyId)&&!n.compartments.some(x=>x.bodyId===q.newBodyId)&&id(q.seamEdgeId)&&!n.edges.some(e=>e.id===q.seamEdgeId)&&Array.isArray(q.childEdgeIds)&&new Set(q.childEdgeIds).size===q.childEdgeIds.length&&q.childEdgeIds.every(id=>n.edges.some(e=>e.id===id&&(e.a===q.bodyId||e.b===q.bodyId)))&&num(q.conductanceGPerPaS,1e-9,1e3)&&num(q.maxRateGps,1e-6,1e6),'partition declaration');
 let left,right;
 if(q.partitionRatio===undefined){
  req([c.referenceG,c.minG,c.maxG].every(g=>g%2===0)&&c.stiffnessPaPerG<=5e5,'exact compartment pressure partition');
  left={...c,referenceG:c.referenceG/2,minG:c.minG/2,maxG:c.maxG/2,stiffnessPaPerG:c.stiffnessPaPerG*2};right={...left,bodyId:q.newBodyId};
 }else{
  const f=partitionFraction(q.partitionRatio),[r0,r1]=partitionInteger(c.referenceG,q.partitionRatio),[m0,m1]=partitionInteger(c.minG,q.partitionRatio),[x0,x1]=partitionInteger(c.maxG,q.partitionRatio);
  left={...c,referenceG:r0,minG:m0,maxG:x0,stiffnessPaPerG:c.stiffnessPaPerG/f};
  right={...c,bodyId:q.newBodyId,referenceG:r1,minG:m1,maxG:x1,stiffnessPaPerG:c.stiffnessPaPerG/(1-f)};
 }
 if(q.differentiation!==undefined){
  const prior=(s.vascularPartitions??[]).filter(p=>p.networkId===n.id),at=prior.findIndex(p=>p.newBodyId===q.newBodyId);
  const base=effectivePerfusioPolicy(s,n.id,at<0?prior:prior.slice(0,at))?.regions.find(r=>r.bodyId===q.bodyId);
  const d=validateDifferentiation(q.differentiation,base);
  req(num(q.splitTimeS,0,s.mechanics.timeS),'functional split clock');
  left.role=d.roles[0];right.role=d.roles[1];
 }else req(q.splitTimeS===undefined,'undeclared functional clock');
 const compartments=n.compartments.flatMap(x=>x.bodyId===q.bodyId?[left,right]:[x]);
 const edges=n.edges.map(e=>q.childEdgeIds.includes(e.id)?{...e,a:e.a===q.bodyId?q.newBodyId:e.a,b:e.b===q.bodyId?q.newBodyId:e.b}:e);
 let a=q.bodyId,b=q.newBodyId;
 if(n.pump){
  req(q.childEdgeIds.length===1,'directed pump partition must move exactly one incident edge');
  const moved=n.edges.find(e=>e.id===q.childEdgeIds[0]);
  if(moved.b===q.bodyId){a=q.newBodyId;b=q.bodyId;}
 }
 edges.push({id:q.seamEdgeId,a,b,conductanceGPerPaS:q.conductanceGPerPaS,maxRateGps:q.maxRateGps});
 return {...n,compartments,edges};
}
function physiologicalPartitionWitness(s,networkId){
 const hasAttenuation=s.genesis.aeternitasPolicy?.some(p=>p.networkId===networkId),hasField=s.perturbations!==undefined;
 if(!hasAttenuation&&!hasField)return null;
 const v=observeVascularNetwork(s,networkId);
 return {phase:v.phase??null,samples:v.ledger.samples,...(hasAttenuation?{attenuation:copy(v.aeternitas.regions)}:{}),...(hasField?{exposure:copy(v.perturbation),externalLedger:copy(s.perturbations)}:{})};
}
function passiveStorage(s,n){
 const volumePerG=1/(1000*s.matter.materials[n.constituent].density);
 return n.compartments.reduce((sum,c)=>sum+volumePerG*.5*c.stiffnessPaPerG*(s.matter.slots.find(x=>x.id===c.bodyId).grams[n.constituent][1]-c.referenceG+c.referencePressurePa/c.stiffnessPaPerG)**2,0);
}
function contactNetwork(s,n){
 const bodies=new Map(s.mechanics.bodies.map(b=>[b.id,b])),a=s.matter.actors.find(a=>a.id===n.actorId);
 for(const e of n.edges){
  const x=bodies.get(e.a),y=bodies.get(e.b);req(x&&y&&[x,y].every(b=>Math.hypot(...b.positionM.map((v,i)=>v-a.positionM[i]))<=a.reachM),'partition edge reach');
  const points=convexWorldManifold(x,y);req(points.length?points.every(p=>Number.isFinite(p.depthM)&&p.depthM<=.0001):partitionFaceWithinRoundoff(x,y),'partition edge confirmed contact '+e.id);
 }
}
export function preparePassivePartition(s,c){
 if(c.vascularPartition===undefined)return null;
 auditVascularLedger(s);
 const q=c.vascularPartition;
 req(keys(q,['networkId','seamEdgeId','childEdgeIds','conductanceGPerPaS','maxRateGps','differentiation']),'partition proposal');
 const n=declarations(s).find(n=>n.id===q.networkId),r=s.vascular.find(r=>r.networkId===q.networkId);
 req(n&&r&&n.actorId===c.actor&&!s.vascularTopology?.some(p=>p.networkId===n.id)&&r.lastTimeS===s.mechanics.timeS,'partition requires base network sample boundary');
 req((s.vascularPartitions??[]).length<32,'partition limit');
 const partition={...copy(q),bodyId:c.bodyId,newBodyId:c.newBodyId,...(c.partitionRatio!==undefined?{partitionRatio:copy(c.partitionRatio)}:{}),...(q.differentiation!==undefined?{splitTimeS:s.mechanics.timeS}:{})};
 req(!s.journal.some(j=>j.receipt.kind==='split-anatomical-body'&&j.receipt.result.vascularMigration?.partition?.networkId===n.id&&j.receipt.result.vascularMigration.partition.seamEdgeId===q.seamEdgeId),'fresh vascular seam identity');
 const next=partitionedNetwork(s,n,partition);
 return {partition,n,next,storageBeforeJ:passiveStorage(s,n),ledgerBefore:copy(r),pressureBeforePa:compartment(s,n,n.compartments.find(x=>x.bodyId===c.bodyId)).pressurePa,physiologyBefore:physiologicalPartitionWitness(s,n.id)};
}
export function preparePassiveFusion(s,c,original){
 const partition=s.vascularPartitions?.find(p=>p.bodyId===c.bodyId&&p.newBodyId===c.otherBodyId);
 if(!partition){req(!original.vascularMigration,'missing vascular partition');return null;}
 auditVascularLedger(s);const n=declarations(s).find(n=>n.id===partition.networkId),r=s.vascular.find(r=>r.networkId===partition.networkId),base=s.genesis.vascularPolicy.find(n=>n.id===partition.networkId),stack=s.vascularPartitions.filter(p=>p.networkId===partition.networkId);
 req(stack.at(-1)===partition,'vascular fusion requires reverse network partition order');
 const next=stack.slice(0,-1).reduce((network,q)=>partitionedNetwork(s,network,q),base);
 req(original.vascularMigration&&r.lastTimeS===s.mechanics.timeS&&n.actorId===c.actor,'fusion requires partition sample boundary');
 return {partition:copy(partition),n,next,storageBeforeJ:passiveStorage(s,n),ledgerBefore:copy(r),pressureBeforePa:compartment(s,n,n.compartments.find(x=>x.bodyId===c.bodyId)).pressurePa,physiologyBefore:physiologicalPartitionWitness(s,n.id)};
}
export function settlePassivePartition(s,plan,merge=false){
 if(!plan)return null;
 const q=plan.partition,r=s.vascular.find(r=>r.networkId===q.networkId);
 if(merge){s.vascularPartitions=s.vascularPartitions.filter(x=>x.newBodyId!==q.newBodyId);if(!s.vascularPartitions.length)delete s.vascularPartitions;}
 else s.vascularPartitions=[...(s.vascularPartitions??[]),copy(q)];
 // Fractional demand is not material. Preserve untouched edge credit only
 // when the endpoints are unchanged; discard credit at transformed edges.
 const oldFractions=copy(r.fractions);
 r.fractions=plan.next.edges.map(e=>{
  const old=plan.n.edges.find(x=>x.id===e.id);
  return old&&old.a===e.a&&old.b===e.b&&!([e.a,e.b].some(id=>id===q.bodyId||id===q.newBodyId))?copy(oldFractions.find(x=>x.edgeId===e.id)):{edgeId:e.id,from:null,carryG:0};
 });
 if(plan.n.pump){
  const previous=copy(r.edgeTransportG),ids=new Set(plan.next.edges.map(e=>e.id));
  const removed=previous.filter(e=>!ids.has(e.edgeId));
  if(removed.length)r.retiredEdgeTransportG=[...(r.retiredEdgeTransportG??[]),...removed];
  r.edgeTransportG=plan.next.edges.map(e=>previous.find(x=>x.edgeId===e.id)??{edgeId:e.id,grams:0});
 }
 const regionalReserveMigration=migratePerfusioPartition(s,q,merge),regionalIntegrityMigration=migrateRegeneratioPartition(s,q,merge);
 auditVascularLedger(s);auditPerfusio(s);auditRegeneratio(s);contactNetwork(s,plan.next);
 const physiologyAfter=plan.physiologyBefore?physiologicalPartitionWitness(s,q.networkId):null;
 if(physiologyAfter){
  const before=plan.physiologyBefore;
  req(before.samples===physiologyAfter.samples,'physiological clock continuity');
  if(before.externalLedger)req(JSON.stringify(before.externalLedger)===JSON.stringify(physiologyAfter.externalLedger),'external field ledger continuity');
  if(before.attenuation){
   const affected=x=>x.filter(r=>r.bodyId===q.bodyId||r.bodyId===q.newBodyId),a=affected(before.attenuation),b=affected(physiologyAfter.attenuation);
   req(a.length===(merge?2:1)&&b.length===(merge?1:2)&&a.every(r=>b.every(z=>['integrityPPM','motorPPM','vascularPPM'].every(k=>r[k]===z[k]))),'homogeneous attenuation required for conservative partition or fusion');
  }
 }
 const storageAfterJ=passiveStorage(s,plan.next),pressureAfterPa=plan.next.compartments.filter(c=>c.bodyId===q.bodyId||c.bodyId===q.newBodyId).map(c=>compartment(s,plan.next,c).pressurePa);
 req(Math.abs(storageAfterJ-plan.storageBeforeJ)<=1e-10*Math.max(1,Math.abs(plan.storageBeforeJ))&&pressureAfterPa.every(p=>Math.abs(p-plan.pressureBeforePa)<=1e-10*Math.max(1,Math.abs(p))),'compartment pressure and storage closure');
 return {networkId:q.networkId,kind:merge?'fusion':'partition',partition:copy(q),compartmentsBefore:copy(plan.n.compartments),compartmentsAfter:copy(plan.next.compartments),edgesBefore:copy(plan.n.edges),edgesAfter:copy(plan.next.edges),pressureBeforePa:plan.pressureBeforePa,pressureAfterPa,storageBeforeJ:plan.storageBeforeJ,storageAfterJ,retainedTransportG:r.transportedG,retainedHandlingWorkUJ:r.handlingWorkUJ,...(plan.n.pump?{retainedPumpWorkUJ:r.pumpWorkUJ,retainedSamples:r.samples,retainedPumpSamples:r.pumpSamples,phase:physiologyAfter?.phase??(r.samples%(plan.n.pump.contractSamples+plan.n.pump.relaxSamples)<plan.n.pump.contractSamples?'contraction':'relaxation'),retainedHydraulicLossJ:r.hydraulicLossJ,retiredEdgeTransportG:copy(r.retiredEdgeTransportG??[])}:{}),...(regionalReserveMigration?{regionalReserveMigration}:{}),...(regionalIntegrityMigration?{regionalIntegrityMigration}:{}),...(physiologyAfter?{physiologicalMigration:{before:plan.physiologyBefore,after:physiologyAfter,clockReset:false,fieldReevaluated:!!physiologyAfter.externalLedger}}:{}),physicalTimeDeltaS:0};
}

// ORG-04: admit an extra passive transport edge across existing contact.
// This creates no vessel material, volume, energy or pumping authority.
export function extendVascularNetwork(s,c){
 auditVascularLedger(s);
 req(keys(c,['id','kind','expectedRevision','actor','networkId','edge']),'extension command');
 const n=declarations(s).find(n=>n.id===c.networkId),r=s.vascular.find(r=>r.networkId===c.networkId);
 req(n&&r&&n.actorId===c.actor&&!n.pump&&!s.vascularPartitions?.some(p=>p.networkId===n.id),'passive network authority or active partition');
 req(r.lastTimeS===s.mechanics.timeS,'extension requires sample boundary');
 const e=c.edge;
 req(keys(e,['id','a','b','conductanceGPerPaS','maxRateGps'])&&id(e.id)&&e.a!==e.b&&n.compartments.some(x=>x.bodyId===e.a)&&n.compartments.some(x=>x.bodyId===e.b)&&!n.edges.some(x=>x.id===e.id||x.a===e.a&&x.b===e.b||x.a===e.b&&x.b===e.a)&&num(e.conductanceGPerPaS,1e-9,1e3)&&num(e.maxRateGps,1e-6,1e6)&&n.edges.length<64,'new passive edge law');
 const prior=s.vascularTopology?.find(x=>x.networkId===n.id),topologyRevision=(prior?.topologyRevision??0)+1;
 const edges=[...n.edges,copy(e)],addedEdgeIds=[...(prior?.addedEdgeIds??[]),e.id];
 s.vascularTopology=[...(s.vascularTopology??[]).filter(x=>x.networkId!==n.id),{networkId:n.id,topologyRevision,edges,addedEdgeIds}];
 r.fractions.push({edgeId:e.id,from:null,carryG:0});
 auditVascularLedger(s);
 return {contractVersion:1,networkId:n.id,actorId:n.actorId,topologyRevision,edgesBefore:copy(n.edges),edgesAfter:copy(edges),addedEdge:copy(e),retainedTransportG:r.transportedG,retainedHandlingWorkUJ:r.handlingWorkUJ,physicalTimeDeltaS:0,mechanicalEnergyChangeJ:0,model:'passive transport law over existing physical contact; no new vessel construction'};
}

export function adaptPhysiology(s,c){
 req(keys(c,['id','kind','expectedRevision','actor','networkId','adaptationKind','targetId']),'adaptation command');
 const n=effectiveVascularPolicy(s,c.networkId),l=s.vascular.find(r=>r.networkId===n.id);
 req(n.actorId===c.actor&&l.lastTimeS===s.mechanics.timeS,'adaptation requires owned sample boundary');
 const memory=adaptationState(s,n),q=adaptationProposal(memory,c.adaptationKind,c.targetId);
 const a=s.matter.actors.find(x=>x.id===c.actor);
 const reserved=(s.perfusion??[]).filter(r=>s.genesis.vascularPolicy.find(n=>n.id===r.networkId).actorId===a.id).flatMap(r=>r.regions).reduce((n,r)=>n+r.remainingUJ,0);
 req(a.workUJ-reserved>=q.workUJ,'unallocated adaptation work');
 a.workUJ-=q.workUJ;a.spentUJ+=q.workUJ;
 return {contractVersion:1,networkId:n.id,actorId:a.id,change:{kind:q.kind,id:q.id,beforePPM:q.beforePPM,afterPPM:q.afterPPM},sample:q.sample,...(q.trigger?{trigger:q.trigger}:{}),workUJ:q.workUJ,physicalTimeDeltaS:0,materialDeltaG:0,model:'paid bounded calibration; no new material or nominal hydraulic capacity'};
}
