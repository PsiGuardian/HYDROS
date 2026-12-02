// RESTITUTIO: journal-derived provenance, not a second material ledger.
import {instrumentHistory} from './instrumentum.js';
import {surfaceWearHistory} from './attritio.js';
const copy=x=>JSON.parse(JSON.stringify(x));
export function materialMaintenanceHistory(s){
 const rows=new Map(),get=id=>{if(!rows.has(id))rows.set(id,{bodyId:id,parents:[],events:[],damageSources:[],retired:false});return rows.get(id);};
 const add=(id,event)=>get(id).events.push(event);
 const tag=(id,source)=>{const a=get(id).damageSources;if(!a.includes(source))a.push(source);};
 const union=(to,from)=>{for(const x of get(from).damageSources)tag(to,x);};
 const damage=new Map(instrumentHistory(s).map(x=>[x.jointId,x]));
 for(const j of s.journal){
  const r=j.receipt.result,k=j.receipt.kind,rev=j.receipt.revision;
  if(k==='funded-attach-joint'){
   const q=JSON.parse(j.command);
   for(const id of [q.a,q.b])add(id,{revision:rev,kind:k,jointId:r.jointId,connectorBodyId:r.connectorBodyId});
   if(r.replacement){add(r.replacement.oldConnectorBodyId,{revision:rev,kind:'connector-replaced',...copy(r.replacement)});add(r.replacement.newConnectorBodyId,{revision:rev,kind:'connector-replacement-installed',...copy(r.replacement)});}
  }else if(k==='advance'){
   for(const l of r.instrumentLoads??[])if(l.damageAfter>0){
    const h=damage.get(l.jointId);if(h)tag(h.connectorBodyId,'joint:'+l.jointId);
   }
  }else if(k==='cut-solid-body'||k==='abrade-solid-body'||k==='split-anatomical-body'){
   if(!r.bodyId||!r.newBodyId)continue;
   if(k==='abrade-solid-body')tag(r.bodyId,'wear:'+r.bodyId+':'+rev);
   const child=get(r.newBodyId);child.parents.push({bodyId:r.bodyId,revision:rev,kind:k});union(r.newBodyId,r.bodyId);
   add(r.bodyId,{revision:rev,kind:k,childId:r.newBodyId});add(r.newBodyId,{revision:rev,kind:k,sourceId:r.bodyId});
  }else if(k==='recondition-solid-body'){
   add(r.bodyId,{revision:rev,kind:k,workUJ:r.workUJ});
  }else if(k==='recombine-solid-fragments'){
   const child=get(r.otherBodyId);child.retired=true;union(r.bodyId,r.otherBodyId);
   get(r.bodyId).parents.push({bodyId:r.otherBodyId,revision:rev,kind:k});
   add(r.bodyId,{revision:rev,kind:k,otherBodyId:r.otherBodyId,workUJ:r.workUJ});add(r.otherBodyId,{revision:rev,kind:k,retainedBy:r.bodyId});
  }else if(k==='service-instrument-joint'){
   add(r.connectorBodyId,{revision:rev,kind:k,jointId:r.jointId,mode:r.mode,damage:r.damage,workUJ:r.workUJ});
  }
 }
 for(const h of surfaceWearHistory(s))if(h.availableProxyUJ>0||h.removedG>0)tag(h.bodyId,'surface-wear:'+h.bodyId);
 return copy([...rows.values()].map(x=>({...x,present:s.mappedIds.includes(x.bodyId),damageSources:x.damageSources.sort()})));
}
