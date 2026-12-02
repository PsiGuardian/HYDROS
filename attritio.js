// ATTRITIO: explicit reduced surface wear policy; receipt-derived dose is not an energy reservoir.
const req=(x,m)=>{if(!x)throw RangeError('HYDROS ATTRITIO: '+m)};
const copy=x=>JSON.parse(JSON.stringify(x));
const nat=x=>Number.isSafeInteger(x)&&x>=0;
const same=(a,b)=>JSON.stringify(a)===JSON.stringify(b);
// Match the native rigid box half-extent guard, without relaxing it.
export function wearFragmentBounds(massG,halfM){
 req(nat(massG)&&massG>0&&Number.isFinite(halfM)&&halfM>=.001,'wear geometry bounds');
 let minG=Math.max(1,Math.ceil(massG*.001/halfM)),maxG=Math.min(Math.floor(massG/20),Math.floor(massG*(1-.001/halfM)));
 // Match the exact partitionBox multiplication/subtraction for both sides.
 const fits=g=>{const left=halfM*(g/massG),right=halfM-left,other=halfM*((massG-g)/massG);return Math.min(left,right,other,halfM-other)>=.001;};
 while(minG<=maxG&&!fits(minG))minG++;
 while(maxG>=minG&&!fits(maxG))maxG--;
 return {minG,maxG:Math.max(0,maxG)};
}
export function surfaceWearHistory(s){
 const rows=new Map();
 for(const entry of s.journal){
  const r=entry.receipt.result,k=entry.receipt.kind;
  if(k==='register-tool-wear'){
   req(!rows.has(r.bodyId),'duplicate wear policy');
   rows.set(r.bodyId,{bodyId:r.bodyId,actorId:r.actorId,axis:r.axis,sign:r.sign,specificProxyUJPerG:r.specificProxyUJPerG,shape:copy(r.shape),massG:r.massG,creditedProxyUJ:0,consumedProxyUJ:0,archivedProxyUJ:0,availableProxyUJ:0,removedG:0,observedSamples:0,positiveWorkProxyJ:0,negativeWorkProxyJ:0,epoch:0});
  }else if(k==='advance'){
   for(const x of rows.values()){
    if(x.invalidatedRevision!==undefined)continue;
    const loads=(r.toolFriction??[]).filter(f=>f.toolBodyId===x.bodyId&&f.axis===x.axis&&f.sign===x.sign&&same(f.toolShape,x.shape)&&f.toolMassG===x.massG&&f.anchorMinM&&f.anchorMaxM&&[f.anchorMinM[x.axis],f.anchorMaxM[x.axis]].every(v=>Math.abs(v-x.sign*x.shape.halfM[x.axis])<=Math.min(.001,.1*x.shape.halfM[x.axis])));
    if(!loads.length)continue;
    const pos=loads.reduce((n,f)=>n+f.positiveWorkProxyJ,0),neg=loads.reduce((n,f)=>n+f.negativeWorkProxyJ,0),credit=Math.floor(Math.max(0,pos-neg)*1e6);
    req(nat(credit)&&nat(x.creditedProxyUJ+credit),'wear dose overflow');
    x.creditedProxyUJ+=credit;x.availableProxyUJ+=credit;x.observedSamples+=loads.length;x.positiveWorkProxyJ+=pos;x.negativeWorkProxyJ+=neg;
   }
  }else if(k==='abrade-solid-body'){
   const x=rows.get(r.bodyId);
   req(x&&r.epoch===x.epoch&&r.availableProxyUJ===x.availableProxyUJ&&r.consumedProxyUJ===r.removedG*x.specificProxyUJPerG&&r.consumedProxyUJ+r.archivedProxyUJ===x.availableProxyUJ&&r.massGAfter===x.massG-r.removedG,'wear receipt closure');
   x.consumedProxyUJ+=r.consumedProxyUJ;x.archivedProxyUJ+=r.archivedProxyUJ;x.availableProxyUJ=0;x.removedG+=r.removedG;x.massG=r.massGAfter;x.shape=copy(r.shapeAfter);x.epoch++;
  }else if(['recondition-solid-body','recombine-solid-fragments','cut-solid-body','remesh-resting-body'].includes(k)){
   for(const id of [r.bodyId??r.body,r.otherBodyId]){
    const x=rows.get(id);if(!x||x.invalidatedRevision!==undefined)continue;
    x.archivedProxyUJ+=x.availableProxyUJ;x.availableProxyUJ=0;x.invalidatedRevision=entry.receipt.revision;
   }
  }
 }
 for(const x of rows.values()){
  req(x.creditedProxyUJ===x.consumedProxyUJ+x.archivedProxyUJ+x.availableProxyUJ,'wear history closure');
  const b=s.mechanics.bodies.find(b=>b.id===x.bodyId),stock=s.matter.slots.find(y=>y.id===x.bodyId);
  x.status=x.invalidatedRevision===undefined&&b&&stock&&same(b.shape,x.shape)&&stock.grams.flat().reduce((n,g)=>n+g,0)===x.massG?'active':'geometry-changed';
  const bounds=wearFragmentBounds(x.massG,x.shape.halfM[x.axis]);
  x.minimumFragmentG=bounds.minG;
  const eligible=Math.min(bounds.maxG,Math.floor(x.availableProxyUJ/x.specificProxyUJPerG));
  x.eligibleG=x.status==='active'&&eligible>=bounds.minG?eligible:0;
 }
 return [...rows.values()];
}
export function rotateWearVector(q,v){
 const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
 const t=cross(q.slice(1),v).map(x=>2*x),u=cross(q.slice(1),t);
 return v.map((x,i)=>x+q[0]*t[i]+u[i]);
}
