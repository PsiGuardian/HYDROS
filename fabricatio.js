// FABRICATIO read projection. The single native stock ledger is authoritative.
import {cinematicaPhysicalWorldPort as pw} from './physical-world.js';
import {physicalObservationPortV5 as physical} from './physical-observation.js';
import {physicalCompositionPort as composition} from './exsecutio.js';
import {toolContactEnvelope,connectorContactEnvelope} from './artifex-tool.js';
import {dynamicCompositionPort as dynamic} from './compositio.js';
import {instrumentHistory} from './instrumentum.js';
import {surfaceWearHistory} from './attritio.js';
import {surfaceDamageRegions,observeSurfaceExcision} from './reparatio.js';
import {observeMaterialInterfaces,observeInterfaceProof,observeInterfaceHold} from './integritas.js';
import {observeCohesiveProof,observeCohesiveDamage,observeMixedCohesiveHold,observeFatigueBudget,observeCohesiveAlignment} from './cohaerentia.js';
import {materialMaintenanceHistory,materialLineage,residualConnectorHistory} from './restitutio.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS FABRICATIO: '+m)};
const copy=x=>JSON.parse(JSON.stringify(x));
const sum=a=>a.reduce((n,x)=>n+x,0);
const sorted=a=>a.slice().sort((a,b)=>a<b?-1:a>b?1:0);
export function observeFabrication(s){
 req(s.version===5,'physical v5 required');
 const audit=pw.audit(s),o=physical.world(s,{includeContacts:false}),byBody=new Map(o.bodies.filter(b=>b.materialSlotId!==null).map(b=>[b.materialSlotId,b]));
 const owners=new Map([...s.actorBindings,...s.actorSegments].map(b=>[b.bodyId,b.actorId]));
 const rows=o.slots.map(x=>{
  const b=byBody.get(x.id),bindings=o.links.filter(l=>(!l.broken||l.cohesive?.allocation&&x.massG>0)&&l.materialSlotId===x.id).map(l=>l.id);
  const heldBy=o.grips.filter(g=>g.status==='active'&&g.b===b?.id).map(g=>({actorId:owners.get(g.a),manipulatorBodyId:g.a,gripId:g.id,group:g.group}));
  req(!b||Math.abs(b.massKg*1000-x.massG)<=1e-8,'stock/body mass correspondence');
  return {slotId:x.id,massG:x.massG,materialStocks:x.materialStocks,positionM:x.positionM,representation:b?'mechanical-body':bindings.length?'reserved-bond-deposit':'stock-only',body:b?{id:b.id,shape:b.shape,positionM:b.positionM,orientationWXYZ:b.orientationWXYZ,velocityMps:b.velocityMps}:null,anatomicalOwnerActorId:b?owners.get(b.id)??null:null,heldBy,boundLinkIds:bindings};
 });
 const byId=new Map(rows.map(x=>[x.slotId,x])),mapped=rows.filter(x=>x.body),unmapped=rows.filter(x=>!x.body);
 const totalG=sum(rows.map(x=>x.massG)),mappedG=sum(mapped.map(x=>x.massG)),unmappedG=sum(unmapped.map(x=>x.massG)),reservedBondDepositG=sum(unmapped.filter(x=>x.boundLinkIds.length).map(x=>x.massG));
 req(totalG===sum(audit.constituentG)&&mappedG+unmappedG===totalG,'inventory mass closure');
 // Permanent mechanical connections only. A grip is an observed manipulation,
 // not ownership or a permanent structural edge.
 const connections=[...o.links.filter(l=>!l.broken).map(l=>({id:l.id,kind:l.cohesive?'cohesive-interface':'axial-link',a:l.a,b:l.b,materialSlotId:l.materialSlotId})),...o.joints.map(j=>({id:j.id,kind:j.kind,a:j.a,b:j.b,materialSlotId:null}))];
 const adjacency=new Map(o.bodies.map(b=>[b.id,new Set()]));
 for(const e of connections){req(adjacency.has(e.a)&&adjacency.has(e.b),'connection endpoint');adjacency.get(e.a).add(e.b);adjacency.get(e.b).add(e.a);}
 const seen=new Set(),assemblies=[];
 for(const id of sorted([...adjacency.keys()])){
  if(seen.has(id))continue;
  const stack=[id],members=[];while(stack.length){const b=stack.pop();if(seen.has(b))continue;seen.add(b);members.push(b);for(const n of adjacency.get(b))if(!seen.has(n))stack.push(n);}
  if(members.length<2)continue;
  const set=new Set(members),materialSlotIds=sorted([...new Set([...members.filter(id=>byId.get(id)?.body),...connections.filter(c=>set.has(c.a)&&set.has(c.b)&&c.materialSlotId!==null).map(c=>c.materialSlotId)])]);
  assemblies.push({bodyIds:sorted(members),materialSlotIds,connectionIds:sorted(connections.filter(c=>set.has(c.a)&&set.has(c.b)).map(c=>c.id)),nativeStockMassG:sum(materialSlotIds.map(id=>byId.get(id).massG))});
 }
 const cuts=s.journal.filter(j=>j.receipt.kind==='cut-solid-body').map(j=>({revision:j.receipt.revision,commandId:j.id,...j.receipt.result}));
 return copy({contractVersion:1,domain:'fabrication-inventory',revision:s.revision,physicalTimeS:s.mechanics.timeS,slots:rows,connections,assemblies,cuts,balances:{totalG,mappedG,unmappedG,reservedBondDepositG,constituentG:audit.constituentG,workRemainingUJ:audit.workRemainingUJ},model:'native stock projection; held objects are not assigned ownership; assembly mass is a subset of the inventory'});
}
export function prepareFabrication(s,plan){
 const before=observeFabrication(s),out=composition.execute(s,plan),after=observeFabrication(out.state);
 req(JSON.stringify(before.balances.constituentG)===JSON.stringify(after.balances.constituentG)&&before.balances.workRemainingUJ-after.balances.workRemainingUJ===out.receipt.workUJ,'fabrication preparation closure');
 const old=new Map(before.slots.map(x=>[x.slotId,x])),now=new Map(after.slots.map(x=>[x.slotId,x]));
 const delta=sorted([...new Set([...old.keys(),...now.keys()])]).filter(id=>JSON.stringify(old.get(id))!==JSON.stringify(now.get(id))).map(id=>({slotId:id,before:old.get(id)??null,after:now.get(id)??null}));
 return {contractVersion:1,committed:false,expectedRevision:s.revision,finalRevision:out.state.revision,checkpoint:pw.checkpoint(out.state),receipt:out.receipt,observation:after,delta};
}
export function prepareDynamicFabrication(s,program){
 const before=observeFabrication(s),candidate=dynamic.prepareMotus(s,program),state=pw.restore(candidate.checkpoint),after=observeFabrication(state);
 req(JSON.stringify(before.balances.constituentG)===JSON.stringify(after.balances.constituentG)&&before.balances.workRemainingUJ-after.balances.workRemainingUJ===candidate.receipt.workUJ,'dynamic fabrication closure');
 const old=new Map(before.slots.map(x=>[x.slotId,x])),now=new Map(after.slots.map(x=>[x.slotId,x]));
 const delta=sorted([...new Set([...old.keys(),...now.keys()])]).filter(id=>JSON.stringify(old.get(id))!==JSON.stringify(now.get(id))).map(id=>({slotId:id,before:old.get(id)??null,after:now.get(id)??null}));
 return {...candidate,domain:'fabrication-inventory',observation:after,delta};
}
export function prepareMaintenance(s,program){
 const before=materialLineage(s),candidate=prepareDynamicFabrication(s,program),state=pw.restore(candidate.checkpoint),after=materialLineage(state);
 req(candidate.expectedRevision===before.revision&&candidate.finalRevision===after.revision,'maintenance lineage revision closure');
 const oldIds=new Set(before.nodes.map(n=>n.id));
 const priorInterfaces=new Map(observeMaterialInterfaces(s).map(x=>[x.linkId,x])),nextInterfaces=new Map(observeMaterialInterfaces(state).map(x=>[x.linkId,x]));
 const interfaceDelta=sorted([...new Set([...priorInterfaces.keys(),...nextInterfaces.keys()])]).filter(id=>JSON.stringify(priorInterfaces.get(id))!==JSON.stringify(nextInterfaces.get(id))).map(linkId=>({linkId,before:priorInterfaces.get(linkId)??null,after:nextInterfaces.get(linkId)??null}));
 const priorRegions=new Map(surfaceDamageRegions(s).map(x=>[x.bodyId,x])),nextRegions=new Map(surfaceDamageRegions(state).map(x=>[x.bodyId,x]));
 const regionDelta=sorted([...new Set([...priorRegions.keys(),...nextRegions.keys()])]).filter(id=>JSON.stringify(priorRegions.get(id))!==JSON.stringify(nextRegions.get(id))).map(bodyId=>({bodyId,before:priorRegions.get(bodyId)??null,after:nextRegions.get(bodyId)??null}));
 return {...candidate,maintenance:{contractVersion:1,baseRevision:before.revision,finalRevision:after.revision,addedNodes:after.nodes.filter(n=>!oldIds.has(n.id)),addedEdges:after.edges.filter(e=>!oldIds.has(e.to)),live:after.live,damageRegionDelta:regionDelta,interfaceDelta,unsupportedRevisions:after.unsupportedRevisions,uncorrelatedMatterIds:after.uncorrelatedMatterIds}};
}
export const fabricationPort=Object.freeze({version:1,observe:observeFabrication,prepare:prepareFabrication,prepareDynamic:prepareDynamicFabrication,prepareMaintenance,observeTool:(s,q)=>{pw.audit(s);return copy(toolContactEnvelope(s,q));},observeConnector:(s,a,b)=>{pw.audit(s);return copy(connectorContactEnvelope(s,a,b));},observeInstruments:s=>{pw.audit(s);return copy(instrumentHistory(s));},observeWear:s=>{pw.audit(s);return copy(surfaceWearHistory(s));},observeMaintenance:s=>{pw.audit(s);return materialMaintenanceHistory(s);},observeLineage:s=>{pw.audit(s);return materialLineage(s);},observeResidual:(s,ids)=>{pw.audit(s);return residualConnectorHistory(s,ids);},observeDamageRegions:s=>{pw.audit(s);return surfaceDamageRegions(s);},observeSurfaceExcision:(s,bodyId)=>{pw.audit(s);return observeSurfaceExcision(s,bodyId);},observeInterfaces:s=>{pw.audit(s);return observeMaterialInterfaces(s);},observeInterfaceProof:(s,linkId)=>{pw.audit(s);return observeInterfaceProof(s,linkId);},observeInterfaceHold:(s,q)=>{pw.audit(s);return observeInterfaceHold(s,q);},observeCohesiveProof:(s,q)=>{pw.audit(s);return observeCohesiveProof(s,q);},observeCohesiveDamage:(s,id)=>{pw.audit(s);return observeCohesiveDamage(s,id);},observeMixedCohesiveHold:(s,q)=>{pw.audit(s);return observeMixedCohesiveHold(s,q);},observeFatigueBudget:(s,id)=>{pw.audit(s);return observeFatigueBudget(s,id);},observeCohesiveAlignment:(s,id)=>{pw.audit(s);return observeCohesiveAlignment(s,id);}});
