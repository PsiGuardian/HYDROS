// REPARATIO: geometry of an explicitly assumed surface-affected layer.
// The depth is a hypothesis, not a penetration-depth measurement.
const copy=x=>JSON.parse(JSON.stringify(x));
const volume=(lo,hi)=>lo.reduce((v,x,i)=>v*Math.max(0,hi[i]-x),1);
const same=(a,b)=>JSON.stringify(a)===JSON.stringify(b);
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
  return {...copy(x),present:!!b,localizedEnvelopeAvailable:bounded&&!x.uncertainties.length,regionCount:x.regions.length,regionVolumeSumM3:x.regions.reduce((n,p)=>n+volume(p.minM,p.maxM),0),limitations:'overlapping full-face hypotheses; volume sum is not damaged volume; no absence-of-damage or strength certification'};
 });
}
function shift(p,v){return {...p,minM:p.minM.map((x,i)=>x+v[i]),maxM:p.maxM.map((x,i)=>x+v[i])};}
