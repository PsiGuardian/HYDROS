// COHAERENTIA: distributed point-cohesive interface on rigid box faces.
// Isotropic spring at paired material anchors. Equal/opposite central forces
// conserve total angular momentum; normal/shear decomposition is diagnostic.
import {rotateWearVector as rotate} from './attritio.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS COHAERENTIA: '+m)};
const add=(a,b)=>a.map((v,i)=>v+b[i]),sub=(a,b)=>a.map((v,i)=>v-b[i]),mul=(a,k)=>a.map(v=>v*k),dot=(a,b)=>a.reduce((n,v,i)=>n+v*b[i],0),norm=a=>Math.hypot(...a),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const zero=()=>[0,0,0],local=(b,v)=>rotate([b.orientation[0],...mul(b.orientation.slice(1),-1)],v);
export function createCohesivePatches(a,b,points,centre,normal,area,l){
 req(a.shape.kind==='box'&&b.shape.kind==='box'&&points.length>=3&&points.length<=8&&points.every(p=>p.depthM<=.0001),'bounded box face required');
 const triangles=points.map((p,i)=>{const u=sub(p.pointM,centre),v=sub(points[(i+1)%points.length].pointM,centre);return {area:Math.abs(dot(cross(u,v),normal))*.5,offset:mul(add(u,v),1/3)};}).filter(p=>p.area>1e-12);
 const total=triangles.reduce((n,p)=>n+p.area,0);
 req(triangles.length>=3&&total>=area-1e-12,'nondegenerate interface discretization');
 const scale=Math.sqrt(Math.min(1,area/total));
 const patches=triangles.map((p,i)=>{
  const world=add(centre,mul(p.offset,scale)),fraction=p.area/total;
  return {id:i,areaM2:area*fraction,anchorALocalM:local(a,sub(world,a.positionM)),anchorBLocalM:local(b,sub(world,b.positionM)),stiffnessNpm:l.stiffnessNpm*fraction,breakForceN:l.breakForceN*fraction,broken:false};
 });
 req(patches.every(p=>[p.anchorALocalM,p.anchorBLocalM].every((v,i)=>v.every((x,k)=>Math.abs(x)<=[a,b][i].shape.halfM[k]+.0001))),'anchors inside contact faces');
 return {model:'isotropic-point-cohesion-v1',normalALocal:local(a,normal),patches};
}
export function cohesiveRate(l,b){
 const half=b.shape.halfM,Imin=b.massKg/3*Math.min(half[0]**2+half[1]**2,half[0]**2+half[2]**2,half[1]**2+half[2]**2);
 return l.cohesive.patches.filter(p=>!p.broken).reduce((n,p)=>n+p.stiffnessNpm*(1/b.massKg+norm(b.id===l.a?p.anchorALocalM:p.anchorBLocalM)**2/Imin),0);
}
export function cohesiveEnergy(l,a,b){
 return l.cohesive.patches.reduce((n,p)=>p.broken?n:n+.5*p.stiffnessNpm*norm(sub(add(b.positionM,rotate(b.orientation,p.anchorBLocalM)),add(a.positionM,rotate(a.orientation,p.anchorALocalM))))**2,0);
}
export function evaluateCohesive(l,a,b){
 let forceOnAN=zero(),torqueOnANm=zero(),torqueOnBNm=zero(),fractureLossJ=0,storedJ=0;
 const normal=rotate(a.orientation,l.cohesive.normalALocal),samples=[];
 const patches=l.cohesive.patches.map(p=>{
  const ra=rotate(a.orientation,p.anchorALocalM),rb=rotate(b.orientation,p.anchorBLocalM),pa=add(a.positionM,ra),pb=add(b.positionM,rb),d=sub(pb,pa),trial=mul(d,p.stiffnessNpm);
  const energy=.5*p.stiffnessNpm*dot(d,d),broken=p.broken||norm(trial)>p.breakForceN,failed=!p.broken&&broken,f=broken?zero():trial;
  const ta=cross(ra,f),tb=cross(rb,mul(f,-1));
  forceOnAN=add(forceOnAN,f);torqueOnANm=add(torqueOnANm,ta);torqueOnBNm=add(torqueOnBNm,tb);
  if(failed)fractureLossJ+=energy;if(!broken)storedJ+=energy;
  const normalForceN=dot(f,normal);
  samples.push({patchId:p.id,areaM2:p.areaM2,pointAM:pa,pointBM:pb,forceOnAN:f,normalForceN,shearForceN:norm(sub(f,mul(normal,normalForceN))),trialForceN:p.broken?0:norm(trial),torqueOnANm:ta,torqueOnBNm:tb,broken,failed,storedJ:broken?0:energy,fractureLossJ:failed?energy:0});
  return {...p,broken};
 });
 return {link:{...l,broken:patches.every(p=>p.broken),cohesive:{...l.cohesive,patches}},forceOnAN,forceOnBN:mul(forceOnAN,-1),torqueOnANm,torqueOnBNm,fractureLossJ,storedJ,samples};
}
export function cohesiveObservation(l,a,b){
 const r=evaluateCohesive(l,a,b);
 return {model:l.cohesive.model,patches:r.samples.map((p,i)=>({...p,broken:l.cohesive.patches[i].broken,wouldFail:p.failed})),activeAreaM2:l.cohesive.patches.reduce((n,p)=>n+(p.broken?0:p.areaM2),0),storedJ:cohesiveEnergy(l,a,b)};
}

export function observeCohesiveProof(s,q){
 const l=s.links.find(l=>l.id===q.linkId&&l.cohesive);if(!l)return null;
 const samples=s.journal.filter(j=>j.receipt.kind==='advance').flatMap(j=>(j.receipt.result.cohesiveLoads??[]).filter(x=>x.linkId===l.id&&x.phase==='kick'));
 let peakShearN=0,peakMomentNm=0,observedDurationS=0;
 for(const x of samples){
  peakShearN=Math.max(peakShearN,x.patches.reduce((n,p)=>n+p.shearForceN,0));
  peakMomentNm=Math.max(peakMomentNm,norm(x.torqueOnANm),norm(x.torqueOnBNm));observedDurationS+=x.durationS;
 }
 const activeAreaM2=l.cohesive.patches.reduce((n,p)=>n+(p.broken?0:p.areaM2),0),totalAreaM2=l.cohesive.patches.reduce((n,p)=>n+p.areaM2,0);
 return {linkId:l.id,samples:samples.length,observedDurationS,peakShearN,peakMomentNm,activeAreaM2,totalAreaM2,brokenPatches:l.cohesive.patches.filter(p=>p.broken).map(p=>p.id),qualified:!l.broken&&samples.length>0&&activeAreaM2/totalAreaM2>=q.minActiveFraction&&peakShearN>=q.minShearN&&peakMomentNm>=q.minMomentNm&&observedDurationS>=q.minDurationS,model:'finite observed patch shear magnitude sum and endpoint moment peaks; not simultaneous or continuous threshold proof'};
}

export function reconstructCohesivePatches(prior,current,ids,area,stiffness,breakForce){
 req(prior?.cohesive&&current?.model===prior.cohesive.model&&current.patches.length===prior.cohesive.patches.length&&norm(sub(current.normalALocal,prior.cohesive.normalALocal))<=1e-8,'original face discretization required');
 req(current.patches.every((p,i)=>{const q=prior.cohesive.patches[i];return Math.abs(p.areaM2-q.areaM2)<=1e-10*q.areaM2&&norm(sub(p.anchorALocalM,q.anchorALocalM))<=1e-8&&norm(sub(p.anchorBLocalM,q.anchorBLocalM))<=1e-8;}),'original patch anchors required');
 req(Array.isArray(ids)&&ids.length>0&&ids.length<=8&&new Set(ids).size===ids.length&&ids.every(id=>Number.isInteger(id)&&prior.cohesive.patches[id]?.broken),'retired patches required');
 const selected=ids.map(id=>current.patches[id]),sum=selected.reduce((n,p)=>n+p.areaM2,0);
 req(Math.abs(sum-area)<=1e-10*area,'repair area must equal selected patch area');
 return {model:current.model,normalALocal:current.normalALocal.slice(),patches:selected.map((p,i)=>({...p,id:i,sourcePatchId:ids[i],stiffnessNpm:stiffness*p.areaM2/sum,breakForceN:breakForce*p.areaM2/sum}))};
}
