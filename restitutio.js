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

// RENOVATIO: revision-indexed provenance for the supported solid operations.
// Unknown migrations taint the affected material rather than invent origins.
export function materialLineage(s){
 const rows=new Map(),edges=[],nodes=[],roots=new Map(),sum=g=>g.flat().reduce((n,x)=>n+x,0),clone=copy;
 const unsupportedWorld=new Set(['admit-anatomy','release-anatomy','retire-anatomy','split-anatomical-body','merge-anatomical-bodies','grow-anatomy','grow-articulated-anatomy','transfer-body-material','circulate-material','repair-tissue','consume-material','metabolize-material']);
 const unsupportedRevisions=[];
 const newRow=id=>({bodyId:id,version:null,rootGrams:{},rootConstituents:{},complete:false,damageSources:[],connectionSources:[],retired:false});
 const get=id=>{if(!rows.has(id))rows.set(id,newRow(id));return rows.get(id);};
 const tag=(x,field,value)=>{if(!x[field].includes(value))x[field].push(value);};
 const inherit=(to,from)=>{for(const field of ['damageSources','connectionSources'])for(const v of from[field])tag(to,field,v);};
 const snapshot=(x,revision,kind,parents=[])=>{
  const id=x.bodyId+'@'+revision;
  x.version=id;nodes.push({id,bodyId:x.bodyId,revision,kind,rootGrams:clone(x.rootGrams),rootConstituents:clone(x.rootConstituents),complete:x.complete,damageSources:x.damageSources.slice(),connectionSources:x.connectionSources.slice()});
  for(const p of new Set(parents.filter(Boolean)))edges.push({from:p,to:id,kind});
 };
 for(const x of s.genesis.matter.slots){
  const q=get(x.id);q.rootGrams={[x.id]:sum(x.grams)};q.rootConstituents={[x.id]:clone(x.grams)};q.complete=true;roots.set(x.id,sum(x.grams));snapshot(q,0,'genesis');
 }
 const matterById=new Map(s.matter.journal.map(j=>[j.id,j]));
 const seenMatter=new Set(),jointConnectors=new Map();
 for(const j of s.journal){
  const k=j.receipt.kind,r=j.receipt.result,rev=j.receipt.revision,c=JSON.parse(j.command),m=matterById.get(j.id),op=m?JSON.parse(m.command):null;
  if(m)seenMatter.add(m.id);
  if(unsupportedWorld.has(k))unsupportedRevisions.push(rev);
  if(['cut-solid-body','abrade-solid-body'].includes(k)){
   const a=get(r.bodyId),b=get(r.newBodyId),parent=a.version;
   const valid=op?.kind==='split-bulk'&&op.slot===a.bodyId&&op.otherId===b.bodyId;
   b.complete=a.complete&&valid&&b.version===null;a.complete=a.complete&&valid;
   inherit(b,a);if(k==='abrade-solid-body'){const source='wear:'+a.bodyId+':'+rev;tag(a,'damageSources',source);tag(b,'damageSources',source);}
   const ratio=op?.partitionRatio;
   if(a.complete&&b.complete){
    const n=BigInt(ratio.numerator),d=BigInt(ratio.denominator),origins=Object.values(a.rootConstituents);
    // Native homogeneous constituent division does not identify spatial origins
    // when the same constituent/phase came from multiple lots.
    const ambiguous=origins.some(g=>g.some((row,i)=>row.some((v,k)=>v>0&&origins.filter(h=>h[i]?.[k]>0).length>1)));
    if(ambiguous||origins.some(g=>g.flat().some(v=>BigInt(v)*n%d!==0n))){a.complete=false;b.complete=false;}
    else for(const [id,g] of Object.entries(a.rootConstituents)){const left=g.map(row=>row.map(v=>Number(BigInt(v)*n/d)));b.rootConstituents[id]=g.map((row,i)=>row.map((v,k)=>v-left[i][k]));a.rootConstituents[id]=left;}
   }
   if(a.complete&&b.complete){
    for(const [id,g] of Object.entries(a.rootGrams)){
     const n=BigInt(g)*BigInt(ratio.numerator),d=BigInt(ratio.denominator);
     if(n%d!==0n){a.complete=false;b.complete=false;break;}
    }
    if(a.complete)for(const [id,g] of Object.entries(a.rootGrams)){const n=Number(BigInt(g)*BigInt(ratio.numerator)/BigInt(ratio.denominator));a.rootGrams[id]=n;b.rootGrams[id]=g-n;}
   }
   if(!a.complete||!b.complete){a.complete=false;b.complete=false;a.rootGrams={};b.rootGrams={};a.rootConstituents={};b.rootConstituents={};}
   snapshot(a,rev,k,[parent]);snapshot(b,rev,k,[parent]);
  }else if(k==='recombine-solid-fragments'){
   const a=get(r.bodyId),b=get(r.otherBodyId),parents=[a.version,b.version];inherit(a,b);
   a.complete=a.complete&&b.complete&&op?.kind==='merge-bulk'&&op.slot===a.bodyId&&op.otherId===b.bodyId;
   if(a.complete){for(const [id,g] of Object.entries(b.rootGrams))a.rootGrams[id]=(a.rootGrams[id]??0)+g;for(const [id,g] of Object.entries(b.rootConstituents)){const old=a.rootConstituents[id];a.rootConstituents[id]=old?old.map((row,i)=>row.map((v,k)=>v+g[i][k])):clone(g);}}else{a.rootGrams={};a.rootConstituents={};}
   b.retired=true;snapshot(a,rev,k,parents);snapshot(b,rev,'retired',[parents[1]]);
  }else if((k==='matter'||k==='recover-cohesive-deposit')&&m&&['transfer','excavate','mix','deposit','separate','transfer-mixture','flow','infiltrate'].includes(op.kind)){
   const a=get(op.from),b=get(op.to),parents=[a.version,b.version],phase={solid:0,liquid:1,vapour:2};
   const parts=op.kind==='transfer-mixture'?m.receipt.parts:[{constituent:op.constituent,phase:['flow','infiltrate'].includes(op.kind)?'liquid':op.phase,grams:m.receipt.grams}];
   let valid=a.complete&&b.complete&&a!==b&&Array.isArray(parts);
   const moves=[];
   if(valid)for(const p of parts){
    const i=p.constituent,k=phase[p.phase],g=p.grams;
    if(!Number.isSafeInteger(g)||g<0||!Number.isInteger(i)||k===undefined){valid=false;break;}
    if(!g)continue;
    const available=Object.entries(a.rootConstituents).filter(([id,v])=>v[i]?.[k]>0);
    const total=available.reduce((n,[id,v])=>n+v[i][k],0);
    // Do not guess which origin was withdrawn from a mixed constituent.
    if(g>total||available.length!==1&&g!==total){valid=false;break;}
    for(const [id,v] of available)moves.push({id,i,k,g:g===total?v[i][k]:g});
   }
   if(valid){
    if(k==='recover-cohesive-deposit')tag(a,'damageSources','cohesive-rupture:'+r.link+':'+r.patchId);
    if(moves.length)inherit(b,a);
    for(const p of moves){
     const {id,i,k,g}=p,src=a.rootConstituents[id];
     if(!b.rootConstituents[id])b.rootConstituents[id]=src.map(row=>row.map(()=>0));
     src[i][k]-=g;b.rootConstituents[id][i][k]+=g;
    }
    for(const x of [a,b]){x.rootGrams={};for(const [id,g] of Object.entries(x.rootConstituents)){const n=sum(g);if(n)x.rootGrams[id]=n;else delete x.rootConstituents[id];}}
   }else{for(const x of [a,b]){x.complete=false;x.rootGrams={};x.rootConstituents={};tag(x,'damageSources','unqualified-matter:'+m.id);}}
   snapshot(a,rev,valid?'material-transfer':'unqualified-matter',[parents[0]]);if(a!==b)snapshot(b,rev,valid?'material-transfer':'unqualified-matter',parents);
  }else if(m){
   // Unsupported transfers, anatomical repartitions, phase changes etc.
   for(const id of new Set([op.from,op.to,op.slot,op.otherId].filter(x=>typeof x==='string'))){
    const x=get(id),p=x.version;x.complete=false;x.rootGrams={};x.rootConstituents={};tag(x,'damageSources','unqualified-matter:'+m.id);snapshot(x,rev,'unqualified-matter',[p]);
   }
  }
  if(k==='funded-bond'&&r.cohesive?.allocation){const x=get(r.materialSlot);tag(x,'connectionSources',j.id);snapshot(x,rev,'allocated-cohesive-deposit',[x.version]);}
  if(['attach-joint','funded-attach-joint','attach','bond','funded-bond'].includes(k)){
   for(const id of [c.a,c.b])if(typeof id==='string'){const x=get(id),p=x.version;tag(x,'connectionSources',j.id);snapshot(x,rev,k,[p]);}
   if(k==='funded-attach-joint'&&r.fatigue)jointConnectors.set(r.jointId,[r.connectorBodyId,c.a===r.connectorBodyId?c.b:c.a]);
  }
  if(k==='advance'){
   const touched=new Set();
   for(const d of r.instrumentLoads??[])if(d.damageAfter>0)for(const id of jointConnectors.get(d.jointId)??[]){const x=get(id);tag(x,'damageSources','joint:'+d.jointId);touched.add(id);}
   for(const d of r.toolFriction??[])if(d.positiveWorkProxyJ>0){const x=get(d.toolBodyId);tag(x,'damageSources','friction:'+d.toolBodyId);touched.add(x.bodyId);}
   for(const id of touched){const x=get(id);snapshot(x,rev,'observed-load',[x.version]);}
  }
  if(['materialize-solid-stock','recondition-solid-body','remesh-resting-body'].includes(k)){
   const x=get(r.bodyId??r.body??r.slotId);snapshot(x,rev,k,[x.version]);
  }
 }
 // Any uncorrelated native stock operation is outside the verified domain.
 const uncorrelated=s.matter.journal.filter(j=>!seenMatter.has(j.id)).map(j=>j.id);
 const live=s.matter.slots.map(slot=>{
  const x=get(slot.id),massG=sum(slot.grams),originMassG=Object.values(x.rootGrams).reduce((n,g)=>n+g,0);
  const constituentClosure=slot.grams.every((row,i)=>row.every((v,k)=>v===Object.values(x.rootConstituents).reduce((n,g)=>n+(g[i]?.[k]??0),0)));
  const complete=x.complete&&!x.retired&&constituentClosure&&originMassG===massG&&!uncorrelated.length&&!unsupportedRevisions.length;
  return {...clone(x),massG,complete,admissibleSpare:complete&&massG>0&&!x.damageSources.length&&!x.connectionSources.length};
 });
 const accounted=Object.create(null);for(const x of live.filter(x=>x.complete))for(const [id,g] of Object.entries(x.rootGrams))accounted[id]=(accounted[id]??0)+g;
 for(const source of s.genesis.matter.slots)for(let i=0;i<source.grams.length;i++)for(let k=0;k<3;k++)if(live.filter(x=>x.complete).reduce((n,x)=>n+(x.rootConstituents[source.id]?.[i]?.[k]??0),0)>source.grams[i][k])throw RangeError('HYDROS RECIRCULATIO: origin constituent duplicated');
 for(const [id,g] of Object.entries(accounted))if(g>roots.get(id))throw RangeError('HYDROS RENOVATIO: origin mass duplicated');
 return {contractVersion:1,revision:s.revision,nodes,edges,live,uncorrelatedMatterIds:uncorrelated,unsupportedRevisions,model:'exact original-stock mass shares for supported solid partitions and sibling recombinations; conservative historical damage tags, not a local residual-strength law'};
}

// Reduced residual capacity for fully traced material with tracked joint
// exposure only. Unknown damage modes cannot be assigned a scalar strength.
export function residualConnectorHistory(s,ids){
 const lineage=materialLineage(s),history=instrumentHistory(s),byJoint=new Map(history.map(h=>[h.jointId,h])),byCommand=new Map(s.journal.map(j=>[j.id,j]));
 const rows=ids.map(id=>{
  const lot=lineage.live.find(x=>x.bodyId===id);
  if(!lot?.complete||lot.massG<=0)return {bodyId:id,admissible:false,reason:'incomplete material lineage'};
  const sources=new Set();
  for(const source of lot.damageSources){
   if(!source.startsWith('joint:')||!byJoint.has(source.slice(6)))return {bodyId:id,admissible:false,reason:'unresolved damage mode'};
   sources.add(source.slice(6));
  }
  for(const source of lot.connectionSources){
   const j=byCommand.get(source),h=j&&byJoint.get(j.receipt.result.jointId);
   if(j?.receipt.kind!=='funded-attach-joint'||!h||h.status==='active')return {bodyId:id,admissible:false,reason:'unqualified or active previous connection'};
   sources.add(h.jointId);
  }
  // Prior reuse receipts carry the antecedent exposures even if the
  // subsequently detached connector is taken to another interface.
  const queue=[...sources];
  for(let i=0;i<queue.length;i++)for(const p of byJoint.get(queue[i])?.residual?.contributions??[]){
   if(!byJoint.has(p.jointId))return {bodyId:id,admissible:false,reason:'unresolved inherited fatigue source'};
   if(!sources.has(p.jointId)){sources.add(p.jointId);queue.push(p.jointId);}
  }
  return {bodyId:id,admissible:true,rootGrams:copy(lot.rootGrams),version:lot.version,sources:[...sources].sort()};
 });
 const sources=[...new Set(rows.flatMap(x=>x.sources??[]))].sort();
 const contributions=sources.map(jointId=>{const h=byJoint.get(jointId);return {jointId,increment:Math.max(0,h.damage-(h.initialDamage??0))};});
 const initialDamage=Math.min(1,contributions.reduce((n,x)=>n+x.increment,0));
 return {contractVersion:1,revision:s.revision,rows,contributions,initialDamage,capacityScale:1-initialDamage,admissible:rows.every(x=>x.admissible)&&initialDamage<1,model:'conservative scalar sum of distinct tracked joint exposure increments; whole-lot inheritance, no measured residual material strength'};
}
