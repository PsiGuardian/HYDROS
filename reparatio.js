// REPARATIO: geometry of an explicitly assumed surface-affected layer.
// The depth is a hypothesis, not a penetration-depth measurement.
const copy=x=>JSON.parse(JSON.stringify(x));
const volume=(lo,hi)=>lo.reduce((v,x,i)=>v*Math.max(0,hi[i]-x),1);
// Exact union of axis-aligned modeled regions on a bounded coordinate grid.
// Repeated identical observations do not inflate coverage. Refuse expensive
// grids rather than silently substitute a sum of overlapping volumes.
export function modeledRegionUnionVolume(regions){
 const unique=[...new Map(regions.map(p=>[JSON.stringify([p.minM,p.maxM]),p])).values()];
 if(!unique.length)return 0;
 const cuts=[0,1,2].map(i=>[...new Set(unique.flatMap(p=>[p.minM[i],p.maxM[i]]))].sort((a,b)=>a-b));
 const cells=cuts.reduce((n,x)=>n*Math.max(0,x.length-1),1);
 if(cells*unique.length>200000)return null;
 let result=0;
 for(let i=0;i<cuts[0].length-1;i++)for(let j=0;j<cuts[1].length-1;j++)for(let k=0;k<cuts[2].length-1;k++){
  const lo=[cuts[0][i],cuts[1][j],cuts[2][k]],hi=[cuts[0][i+1],cuts[1][j+1],cuts[2][k+1]];
  if(unique.some(p=>lo.every((v,n)=>v>=p.minM[n]&&hi[n]<=p.maxM[n])))result+=volume(lo,hi);
 }
 return result;
}
export function surfaceDamageRegions(s){
 const rows=new Map(),get=id=>{if(!rows.has(id))rows.set(id,{bodyId:id,regions:[],uncertainties:[],policy:null});return rows.get(id);};
 const uncertain=(r,reason)=>{if(!r.uncertainties.includes(reason))r.uncertainties.push(reason);};
 const split=(r,child,parts)=>{
  const prior=r.regions.slice();r.regions=[];child.regions=[];
  child.uncertainties=[...new Set([...child.uncertainties,...r.uncertainties])];
  for(const p of prior)for(let i=0;i<2;i++){
   const {halfM,centre}=parts[i],lo=p.minM.map((x,k)=>Math.max(x,centre[k]-halfM[k])),hi=p.maxM.map((x,k)=>Math.min(x,centre[k]+halfM[k]));
   if(volume(lo,hi)>0)(i===0?r:child).regions.push({...p,minM:lo.map((x,k)=>x-centre[k]),maxM:hi.map((x,k)=>x-centre[k])});
  }
 };
 const joints=new Map();
 for(const j of s.journal){
  const k=j.receipt.kind,r=j.receipt.result,rev=j.receipt.revision,c=JSON.parse(j.command);
  if(k==='register-tool-wear'&&r.damageDepthM!==undefined)get(r.bodyId).policy={axis:r.axis,sign:r.sign,depthM:r.damageDepthM};
  else if(k==='funded-attach-joint'&&r.fatigue)joints.set(r.jointId,[c.a,c.b]);
  else if(k==='advance'){
   for(const d of r.instrumentLoads??[])if(d.damageAfter>0)for(const id of joints.get(d.jointId)??[])uncertain(get(id),'diffuse-joint:'+d.jointId);
   for(const d of r.toolFriction??[]){
    if(d.positiveWorkProxyJ<=0)continue;
    const x=get(d.toolBodyId),p=x.policy,h=d.toolShape?.halfM;
    if(!p||!h||d.axis!==p.axis||d.sign!==p.sign||p.depthM>=2*h[p.axis]||![d.anchorMinM?.[p.axis],d.anchorMaxM?.[p.axis]].every(v=>Number.isFinite(v)&&Math.abs(v-p.sign*h[p.axis])<=Math.min(.001,.1*h[p.axis]))){uncertain(x,'unlocalized-friction:'+rev);continue;}
    const lo=h.map(v=>-v),hi=h.slice();
    if(p.sign===1)lo[p.axis]=hi[p.axis]-p.depthM;else hi[p.axis]=lo[p.axis]+p.depthM;
    x.regions.push({sourceRevision:rev,outerSubstep:d.outerSubstep,axis:p.axis,sign:p.sign,minM:lo,maxM:hi,model:'declared-full-face-layer-v1'});
   }
  }else if(k==='abrade-solid-body'||k==='cut-solid-body'){
   const x=get(r.bodyId),y=get(r.newBodyId);
   if(r.regionPartition){split(x,y,r.regionPartition);}
   else if(x.regions.length||x.uncertainties.length){
    uncertain(x,'unsupported-partition:'+rev);y.uncertainties=x.uncertainties.slice();x.regions=[];
   }
   if(k==='cut-solid-body')x.policy=null;
  }else if(k==='recombine-solid-fragments'){
   const x=get(r.bodyId),y=get(r.otherBodyId);
   if(r.regionMerge){
    x.regions=[...x.regions.map(p=>shift(p,r.regionMerge[0])),...y.regions.map(p=>shift(p,r.regionMerge[1]))];
    x.uncertainties=[...new Set([...x.uncertainties,...y.uncertainties])];
   }else if(x.regions.length||y.regions.length||x.uncertainties.length||y.uncertainties.length){
    x.uncertainties=[...new Set([...x.uncertainties,...y.uncertainties])];uncertain(x,'unsupported-merge:'+rev);x.regions=[];
   }
   x.policy=null;y.retired=true;
  }else if(['recondition-solid-body','remesh-resting-body'].includes(k)){
   const x=get(r.bodyId??r.body);if(x.regions.length){uncertain(x,'unsupported-remesh:'+rev);x.regions=[];}x.policy=null;
  }
 }
 return [...rows.values()].map(x=>{
  const b=s.mechanics.bodies.find(b=>b.id===x.bodyId);
  const bounded=!!b&&b.shape.kind==='box'&&x.regions.every(p=>p.minM.every((v,i)=>v>=-b.shape.halfM[i]-1e-10&&p.maxM[i]<=b.shape.halfM[i]+1e-10));
  const modeledCoveredVolumeM3=bounded?modeledRegionUnionVolume(x.regions):null,bodyVolumeM3=bounded?b.shape.halfM.reduce((n,h)=>n*2*h,1):null;
  return {...copy(x),present:!!b,localizedEnvelopeAvailable:bounded&&!x.uncertainties.length,regionCount:x.regions.length,regionVolumeSumM3:x.regions.reduce((n,p)=>n+volume(p.minM,p.maxM),0),modeledCoveredVolumeM3,uncoveredWithinModelM3:modeledCoveredVolumeM3===null||x.uncertainties.length?null:Math.max(0,bodyVolumeM3-modeledCoveredVolumeM3),limitations:'full-face hypotheses; union is modeled coverage only; uncovered volume is not certified undamaged material; no strength certification'};
 });
}
function shift(p,v){return {...p,minM:p.minM.map((x,i)=>x+v[i]),maxM:p.maxM.map((x,i)=>x+v[i])};}

export function surfaceExcisionPlan(s,bodyId,spatial,parts){
 const req=(x,m)=>{if(!x)throw RangeError('HYDROS REPARATIO: '+m)};
 req(spatial?.localizedEnvelopeAvailable&&spatial.regionCount>0,'localized affected-layer evidence required');
 const retained=parts[0],removed=parts[1],bounds=p=>({min:p.centre.map((x,i)=>x-p.halfM[i]),max:p.centre.map((x,i)=>x+p.halfM[i])}),keep=bounds(retained),discard=bounds(removed);
 req(spatial.regions.every(p=>p.minM.some((v,i)=>v>=keep.max[i]-1e-12||p.maxM[i]<=keep.min[i]+1e-12)&&p.minM.every((v,i)=>v>=discard.min[i]-1e-12&&p.maxM[i]<=discard.max[i]+1e-12)),'excision must contain every modeled affected layer');
 const stock=s.matter.slots.find(x=>x.id===bodyId),material=s.matter.materials[stock.grams.findIndex(g=>g[0]>0)];
 req(Number.isFinite(material.youngPa)&&material.youngPa>0&&Number.isFinite(material.rupturePa)&&material.rupturePa>0&&material.rupturePa/material.youngPa<=.1,'explicit small-strain constitutive data required');
 const removedVolumeM3=removed.halfM.reduce((n,h)=>n*2*h,1),elasticReferenceJ=removedVolumeM3*material.rupturePa**2/(2*material.youngPa),additionalWorkUJ=Math.ceil(elasticReferenceJ*1e6);
 req(Number.isSafeInteger(additionalWorkUJ)&&additionalWorkUJ>0,'invalid excision reference work');
 return {model:'surface-excision-v1',regionCount:spatial.regionCount,sourceRevisions:[...new Set(spatial.regions.map(p=>p.sourceRevision))],removedVolumeM3,materialRef:copy(material.ref),elasticReferenceJ,additionalWorkUJ,limitations:'explicit affected-layer hypothesis and elastic reference tariff; not fracture energy or restored strength'};
}
export function observeSurfaceExcision(s,bodyId){
 const x=surfaceDamageRegions(s).find(x=>x.bodyId===bodyId);
 const j=s.journal.findLast(j=>j.receipt.kind==='abrade-solid-body'&&j.receipt.result.bodyId===bodyId&&j.receipt.result.excision);
 const later=j?s.journal.slice(j.receipt.revision).some(j=>['cut-solid-body','recombine-solid-fragments','recondition-solid-body','remesh-resting-body'].includes(j.receipt.kind)&&[j.receipt.result.bodyId??j.receipt.result.body,j.receipt.result.otherBodyId].includes(bodyId)):false;
 return {qualified:!!j&&!later&&!!x?.localizedEnvelopeAvailable&&x.regionCount===0,excisionRevision:j?.receipt.revision??null,remainingRegionCount:x?.regionCount??null,uncertainties:x?.uncertainties??[],additionalWorkUJ:j?.receipt.result.excision.additionalWorkUJ??null};
}
