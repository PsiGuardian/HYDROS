// ORGANOGENESIS v1: read-only native anatomical and functional projection.
// No second physical state, no independent reserves, no organ catalogue.
import {cinematicaPhysicalWorldPort as pw} from './physical-world.js';
import {observeVascularNetwork} from './vascularis.js';
import {observeRegeneratio} from './regeneratio.js';
import {activeAnatomicalPartitions} from './differentiatio.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS ORGANOGENESIS: '+m)};
const copy=x=>JSON.parse(JSON.stringify(x));
const order=(a,b)=>a<b?-1:a>b?1:0;
const sum=xs=>{const n=xs.reduce((a,b)=>a+b,0);req(Number.isSafeInteger(n)&&n>=0,'aggregate integer overflow');return n;};
function components(ids,edges){
 const roots=new Map(ids.map(id=>[id,id]));
 const root=id=>{while(roots.get(id)!==id)id=roots.get(id);return id;};
 for(const e of edges){if(!roots.has(e.a)||!roots.has(e.b))continue;const a=root(e.a),b=root(e.b);if(a!==b)roots.set(b,a);}
 const groups=new Map();
 for(const id of ids){const r=root(id);if(!groups.has(r))groups.set(r,[]);groups.get(r).push(id);}
 return [...groups.values()].map(g=>g.sort(order)).sort((a,b)=>order(a[0],b[0]));
}
function lastFlow(s,networkId){
 for(let i=s.journal.length-1;i>=0;i--){
  const {kind,revision,result:r}=s.journal[i].receipt;
  if((kind==='split-anatomical-body'||kind==='merge-anatomical-bodies')&&r.vascularMigration?.networkId===networkId||kind==='reconfigure-vascular-network'&&r.networkId===networkId||kind==='extend-vascular-network'&&r.networkId===networkId)return null;
  if(kind==='circulate-material'&&r.networkId===networkId){
   const q=r.selected;
   return {revision,physicalTimeS:r.physicalTimeS,edgeId:q?.edgeId??null,fromBodyId:q?.from??null,toBodyId:q?.to??null,transportedG:r.transfer?.grams??0,pumpWorkUJ:r.pumpWorkUJ??0};
  }
 }
 return null;
}
export function observeOrganogenesis(s,actorId){
 pw.audit(s);
 const actor=s.matter.actors.find(a=>a.id===actorId),root=s.actorBindings.find(a=>a.actorId===actorId);
 req(actor&&root,'native embodied actor required');
 const ids=[root.bodyId,...s.actorSegments.filter(x=>x.actorId===actorId).map(x=>x.bodyId)].sort(order),owned=new Set(ids);
 const joints=s.mechanics.joints.filter(j=>owned.has(j.a)&&owned.has(j.b)).map(j=>({id:j.id,a:j.a,b:j.b,kind:'joint'}));
 const links=s.links.filter(l=>!l.broken&&owned.has(l.a)&&owned.has(l.b)).map(l=>({id:l.id,a:l.a,b:l.b,kind:'axial-link'}));
 const mechanicalEdges=[...joints,...links];
 const partitions=activeAnatomicalPartitions(s.journal).filter(p=>p.actorId===actorId&&owned.has(p.bodyId)&&owned.has(p.newBodyId));
 const groups=(s.genesis.vascularPolicy??[]).filter(n=>n.actorId===actorId).map(n=>{
  const v=observeVascularNetwork(s,n.id),bodyIds=v.compartments.map(c=>c.bodyId).sort(order),roles=[...new Set(v.compartments.map(c=>c.role))].sort(order),ids=new Set(bodyIds);
  const localEdges=mechanicalEdges.filter(e=>ids.has(e.a)&&ids.has(e.b));
  const mechanicalComponents=components(bodyIds,localEdges);
  const integrity=s.genesis.regeneratioPolicy?.some(p=>p.networkId===n.id)?observeRegeneratio(s,n.id):null;
  const regions=v.compartments.map(c=>({bodyId:c.bodyId,role:c.role,liquidG:c.liquidG,pressurePa:c.pressurePa,deficitG:c.deficitG,remainingWorkUJ:v.perfusion?.regions.find(r=>r.bodyId===c.bodyId)?.remainingUJ??null,integrityPPM:integrity?.regions.find(r=>r.bodyId===c.bodyId)?.integrityPPM??null}));
  const lastSample=lastFlow(s,n.id);
  return {networkId:n.id,bodyIds,roles,classification:roles.length>1?'differentiated-functional-candidate':'homogeneous-functional-candidate',vascularEdges:v.edges.map(e=>({edgeId:e.id,fromBodyId:e.a,toBodyId:e.b})),mechanicalEdges:localEdges,mechanicalComponents,mechanicallyConnected:mechanicalComponents.length===1,regions,liquidG:sum(regions.map(r=>r.liquidG)),regionalRemainingUJ:v.perfusion?sum(regions.map(r=>r.remainingWorkUJ)):null,transportedGHistorical:v.ledger.transportedG,lastSample,activityEvidence:lastSample===null?'no-sample-since-topology-change':lastSample.transportedG>0?'last-sample-transport':'last-sample-no-transfer',phase:v.phase??null,...(v.regulation?{regulation:copy(v.regulation)}:{}),...(v.adaptation?{adaptation:copy(v.adaptation)}:{}),...(v.pumpFoci?{pumpFoci:copy(v.pumpFoci),focusLedger:copy(v.ledger.focusLedger)}:{})};
 }).sort((a,b)=>order(a.networkId,b.networkId));
 return copy({contractVersion:1,domain:'organogenesis',sourceWorldVersion:5,revision:s.revision,physicalTimeS:s.mechanics.timeS,actorId,primaryBodyId:root.bodyId,bodyIds:ids,partitions,mechanicalComponents:components(ids,mechanicalEdges),functionalGroups:groups,actorRemainingUJ:actor.workUJ,model:'native network candidates; no organ identity or autonomous function inferred'});
}
// Preview executes the real native transaction on its isolated candidate state.
// The caller must submit the returned command to PHYSICAL WORLD to commit.
export function previewOrganogenesisPartition(s,command){
 req(command?.kind==='split-anatomical-body'&&command.expectedRevision===s.revision&&!s.journal.some(j=>j.id===command.id),'fresh native partition proposal required');
 const out=pw.step(s,copy(command));
 req(!out.retry,'fresh proposal required');
 return copy({contractVersion:1,status:'admissible-preview',baseRevision:s.revision,command,receipt:out.receipt,observation:observeOrganogenesis(out.state,command.actor),committed:false});
}
export const organogenesisPort=Object.freeze({version:1,observe:observeOrganogenesis,previewPartition:previewOrganogenesisPartition});

export function previewAdaptiveProposal(s,command){
 req(command?.expectedRevision===s.revision&&['adapt-physiology','remodel-structural-link'].includes(command.kind)&&!s.journal.some(j=>j.id===command.id),'fresh adaptive native proposal required');
 const out=pw.step(s,copy(command));
 req(!out.retry,'fresh adaptive proposal required');
 return copy({contractVersion:1,domain:'physiological-adaptation',status:'admissible-preview',baseRevision:s.revision,command,receipt:out.receipt,observation:observeOrganogenesis(out.state,command.actor),committed:false});
}
export const physiologicalAdaptationPort=Object.freeze({version:1,observe:(s,networkId)=>{pw.audit(s);return copy(observeVascularNetwork(s,networkId).adaptation??null);},preview:previewAdaptiveProposal});
