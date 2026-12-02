// VASCULARIS v1: pressure-law-driven quasi-static transfers of native stocks.
// No secondary material inventory, free-fluid solver, or inferred pump energy.
const req=(x,m)=>{if(!x)throw RangeError('HYDROS VASCULARIS: '+m)};
const id=x=>typeof x==='string'&&/^[A-Za-z0-9][A-Za-z0-9_.:-]{0,95}$/.test(x);
const nat=(x,m=Number.MAX_SAFE_INTEGER)=>Number.isSafeInteger(x)&&x>=0&&x<=m;
const num=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
const keys=(x,allowed)=>x&&typeof x==='object'&&!Array.isArray(x)&&Object.keys(x).every(k=>allowed.includes(k));
const copy=x=>JSON.parse(JSON.stringify(x));
function declarations(s){
 const p=s.genesis?.vascularPolicy;
 req(s.version===5&&s.genesis.materialModel==='condensed-rigid-v1'&&Array.isArray(p)&&p.length<=32&&new Set(p.map(n=>n.id)).size===p.length,'network policy');
 const used=new Set();
 for(const n of p){
  req(keys(n,['id','actorId','constituent','compartments','edges'])&&id(n.id)&&id(n.actorId)&&s.matter.actors.some(a=>a.id===n.actorId)&&Number.isInteger(n.constituent)&&n.constituent>=0&&n.constituent<s.matter.materials.length,'network declaration');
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
 }
 return p;
}
export function createVascularLedger(s){return declarations(s).map(n=>({networkId:n.id,lastTimeS:s.mechanics.timeS,samples:0,transportedG:0,handlingWorkUJ:0,fractions:n.edges.map(e=>({edgeId:e.id,from:null,carryG:0}))}));}
export function auditVascularLedger(s){
 if(s.genesis?.vascularPolicy===undefined){req(s.vascular===undefined,'undeclared vascular state');return;}
 const p=declarations(s);
 req(Array.isArray(s.vascular)&&s.vascular.length===p.length,'network ledger');
 for(let i=0;i<p.length;i++){
  const r=s.vascular[i],a=s.matter.actors.find(x=>x.id===p[i].actorId);
  req(r?.networkId===p[i].id&&num(r.lastTimeS,0,s.mechanics.timeS)&&nat(r.samples,1024)&&nat(r.transportedG)&&nat(r.handlingWorkUJ,a.spentUJ)&&Array.isArray(r.fractions)&&r.fractions.length===p[i].edges.length&&r.fractions.every((f,k)=>f.edgeId===p[i].edges[k].id&&(f.from===null||f.from===p[i].edges[k].a||f.from===p[i].edges[k].b)&&num(f.carryG,0,1)&&f.carryG<1&&(f.from!==null||f.carryG===0)),'network accounting');
 }
 for(const a of s.matter.actors)req(s.vascular.reduce((v,r,i)=>v+(p[i].actorId===a.id?r.handlingWorkUJ:0),0)<=a.spentUJ,'aggregate handling debit');
}
function compartment(s,n,c){
 const grams=s.matter.slots.find(x=>x.id===c.bodyId).grams[n.constituent][1];
 // Signed gauge pressure relative to the declared reference.
 const pressurePa=c.referencePressurePa+c.stiffnessPaPerG*(grams-c.referenceG);
 return {...copy(c),liquidG:grams,pressurePa,deficitG:Math.max(0,c.minG-grams),capacityRemainingG:c.maxG-grams};
}
export function observeVascularNetwork(s,networkId){
 auditVascularLedger(s);
 const n=s.genesis.vascularPolicy?.find(x=>x.id===networkId);req(n,'network identity');
 const ledger=s.vascular.find(r=>r.networkId===networkId),compartments=n.compartments.map(c=>compartment(s,n,c));
 const map=new Map(compartments.map(c=>[c.bodyId,c]));
 const edges=n.edges.map(e=>({...copy(e),pressureDifferencePa:map.get(e.a).pressurePa-map.get(e.b).pressurePa}));
 return {version:1,networkId:n.id,actorId:n.actorId,constituent:{...s.matter.materials[n.constituent].ref},constituentIndex:n.constituent,physicalTimeS:s.mechanics.timeS,elapsedS:s.mechanics.timeS-ledger.lastTimeS,compartments,edges,ledger:copy(ledger),model:'declared linear gauge pressure; no solved fluid field'};
}
export function planVascularSample(s,networkId){
 const view=observeVascularNetwork(s,networkId),dt=view.elapsedS;
 // No extrapolation through long unsampled periods; consume only this bounded interval.
 const durationS=Math.min(.25,dt),map=new Map(view.compartments.map(c=>[c.bodyId,c]));
 const candidates=view.edges.map((e,i)=>{
  const forward=e.pressureDifferencePa>=0,from=map.get(forward?e.a:e.b),to=map.get(forward?e.b:e.a),dp=Math.abs(e.pressureDifferencePa);
  const rateGps=Math.min(e.maxRateGps,e.conductanceGPerPaS*dp);
  // Limit transfer to the amount at equal pressures, never overshoot.
  const equilibriumG=dp/(from.stiffnessPaPerG+to.stiffnessPaPerG);
  const cap=Math.min(equilibriumG,from.liquidG,to.capacityRemainingG),prior=view.ledger.fractions[i];
  const carryBefore=prior.from===from.bodyId&&dp>0?prior.carryG:0;
  // Only fractional mass demand is remembered, never actual material.
  // Discard credit on reversal, blocked capacity, or subgram equilibrium.
  const demand=cap>=1?Math.min(cap,rateGps*durationS+carryBefore):0;
  const grams=Math.max(0,Math.floor(demand)),carryAfter=demand-grams;
  return {edgeId:e.id,from:from.bodyId,to:to.bodyId,pressureDifferencePa:dp,rateGps,grams,carryBeforeG:carryBefore,carryAfterG:carryAfter};
 });
 // One native remesh per network sample; stable ordering for ties.
 const selected=candidates.reduce((best,c)=>c.grams>0&&(!best||c.grams>best.grams)?c:best,null);
 return {version:1,networkId,actorId:view.actorId,constituent:view.constituentIndex,physicalTimeS:view.physicalTimeS,elapsedS:dt,durationS,candidates,selected,unservedEdges:candidates.filter(c=>c.grams>0&&c!==selected).map(c=>c.edgeId)};
}
export function commitVascularSample(s,plan,transfer){
 const r=s.vascular.find(x=>x.networkId===plan.networkId);
 req(r&&plan.physicalTimeS===s.mechanics.timeS&&plan.elapsedS>0&&r.lastTimeS<s.mechanics.timeS,'sample clock');
 req(plan.selected?transfer&&transfer.grams===plan.selected.grams&&nat(transfer.workUJ):transfer===null,'material witness');
 r.fractions=plan.candidates.map(c=>({edgeId:c.edgeId,from:c.pressureDifferencePa>0?c.from:null,carryG:c.carryAfterG}));
 r.lastTimeS=s.mechanics.timeS;r.samples++;r.transportedG+=transfer?.grams??0;r.handlingWorkUJ+=transfer?.workUJ??0;
 return {contractVersion:1,...copy(plan),transfer,ledger:copy(r),pressureWorkStatus:'not modeled; existing material handling debit only',physicalTimeDeltaS:0};
}
export const vascularisPort=Object.freeze({version:1,observe:observeVascularNetwork,plan:planVascularSample});
