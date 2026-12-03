// COHAERENTIA: distributed point-cohesive interface on rigid box faces.
// Isotropic spring at paired material anchors. Equal/opposite central forces
// conserve total angular momentum; normal/shear decomposition is diagnostic.
import {rotateWearVector as rotate} from './attritio.js';
import {convexWorldManifold,mixedRigidInertia} from './rigid-contact.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS COHAERENTIA: '+m)};
const add=(a,b)=>a.map((v,i)=>v+b[i]),sub=(a,b)=>a.map((v,i)=>v-b[i]),mul=(a,k)=>a.map(v=>v*k),dot=(a,b)=>a.reduce((n,v,i)=>n+v*b[i],0),norm=a=>Math.hypot(...a),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const zero=()=>[0,0,0],local=(b,v)=>rotate([b.orientation[0],...mul(b.orientation.slice(1),-1)],v);
export function validateCohesiveLaw(q){
 req(q&&Object.keys(q).every(k=>['tangentialStiffnessRatio','tangentialStrengthRatio','damageOnset','fatigue'].includes(k))&&['tangentialStiffnessRatio','tangentialStrengthRatio','damageOnset'].every(k=>typeof q[k]==='number'&&Number.isFinite(q[k]))&&q.tangentialStiffnessRatio>=.05&&q.tangentialStiffnessRatio<=1&&q.tangentialStrengthRatio>=.05&&q.tangentialStrengthRatio<=1&&q.damageOnset>=.05&&q.damageOnset<=.95,'explicit bounded mixed law');
 let fatigue;
 if(q.fatigue!==undefined){
  const f=q.fatigue;
  req(f&&Object.keys(f).length===3&&['referenceLifeS','exponent','enduranceUtilization'].every(k=>Number.isFinite(f[k]))&&f.referenceLifeS>=1e-6&&f.referenceLifeS<=1e9&&f.exponent>=1&&f.exponent<=8&&f.enduranceUtilization>=0&&f.enduranceUtilization<1,'explicit fatigue exposure law');
  fatigue={referenceLifeS:f.referenceLifeS,exponent:f.exponent,enduranceUtilization:f.enduranceUtilization};
 }
 return {tangentialStiffnessRatio:q.tangentialStiffnessRatio,tangentialStrengthRatio:q.tangentialStrengthRatio,damageOnset:q.damageOnset,...(fatigue?{fatigue}:{})};
}
export function createCohesivePatches(a,b,points,centre,normal,area,l,law){
 law=law===undefined?null:validateCohesiveLaw(law);
 req(a.shape.kind==='box'&&b.shape.kind==='box'&&points.length>=3&&points.length<=8&&points.every(p=>p.depthM<=.0001),'bounded box face required');
 const triangles=points.map((p,i)=>{const u=sub(p.pointM,centre),v=sub(points[(i+1)%points.length].pointM,centre);return {area:Math.abs(dot(cross(u,v),normal))*.5,offset:mul(add(u,v),1/3)};}).filter(p=>p.area>1e-12);
 const total=triangles.reduce((n,p)=>n+p.area,0);
 req(triangles.length>=3&&total>=area-1e-12,'nondegenerate interface discretization');
 const scale=Math.sqrt(Math.min(1,area/total));
 const patches=triangles.map((p,i)=>{
  const world=add(centre,mul(p.offset,scale)),fraction=p.area/total;
  return {id:i,areaM2:area*fraction,anchorALocalM:local(a,sub(world,a.positionM)),anchorBLocalM:local(b,sub(world,b.positionM)),stiffnessNpm:l.stiffnessNpm*fraction,breakForceN:l.breakForceN*fraction,broken:false,...(law?{damage:0}:{}),...(law?.fatigue?{fatigueState:{overloadDamage:0,exposureDamage:0,loadedDurationS:0,dissipatedJ:0,samples:0}}:{})};
 });
 req(patches.every(p=>[p.anchorALocalM,p.anchorBLocalM].every((v,i)=>v.every((x,k)=>Math.abs(x)<=[a,b][i].shape.halfM[k]+.0001))),'anchors inside contact faces');
 return {model:law?'mixed-point-cohesion-v1':'isotropic-point-cohesion-v1',...(law?{law}:{}),normalALocal:local(a,normal),patches};
}
export function cohesiveRate(l,b){
 const half=b.shape.halfM,Imin=b.massKg/3*Math.min(half[0]**2+half[1]**2,half[0]**2+half[2]**2,half[1]**2+half[2]**2);
 return l.cohesive.patches.filter(p=>!p.broken).reduce((n,p)=>{
  const arm=norm(b.id===l.a?p.anchorALocalM:p.anchorBLocalM),q=l.cohesive.law;
  // Include rotating material normal and bound of admissible anchor separation.
  const gap=q?Math.hypot(p.breakForceN/p.stiffnessNpm,p.breakForceN*q.tangentialStrengthRatio/(p.stiffnessNpm*q.tangentialStiffnessRatio)):0;
  return n+p.stiffnessNpm*(q?4:1)*(1/b.massKg+(arm+gap)**2/Imin);
 },0);
}
export function cohesiveEnergy(l,a,b){
 const normal=rotate(a.orientation,l.cohesive.normalALocal),q=l.cohesive.law;
 return l.cohesive.patches.reduce((n,p)=>{
  if(p.broken)return n;
  const d=sub(add(b.positionM,rotate(b.orientation,p.anchorBLocalM)),add(a.positionM,rotate(a.orientation,p.anchorALocalM)));
  if(!q)return n+.5*p.stiffnessNpm*norm(d)**2;
  const dn=dot(d,normal),dt=sub(d,mul(normal,dn));
  return n+.5*(1-p.damage)*p.stiffnessNpm*(dn**2+q.tangentialStiffnessRatio*dot(dt,dt));
 },0);
}
export function evaluateCohesive(l,a,b,exposureDurationS=0){
 req(Number.isFinite(exposureDurationS)&&exposureDurationS>=0&&exposureDurationS<=1,'fatigue exposure duration');
 let forceOnAN=zero(),torqueOnANm=zero(),torqueOnBNm=zero(),fractureLossJ=0,storedJ=0;
 const normal=rotate(a.orientation,l.cohesive.normalALocal),samples=[];
 const patches=l.cohesive.patches.map(p=>{
  const ra=rotate(a.orientation,p.anchorALocalM),rb=rotate(b.orientation,p.anchorBLocalM),pa=add(a.positionM,ra),pb=add(b.positionM,rb),d=sub(pb,pa),trial=mul(d,p.stiffnessNpm);
  const law=l.cohesive.law;
  if(law){
   const dn=dot(d,normal),dt=sub(d,mul(normal,dn)),kn=p.stiffnessNpm,kt=kn*law.tangentialStiffnessRatio;
   const fn=kn*dn,ft=mul(dt,kt),rho=Math.hypot(fn/p.breakForceN,norm(ft)/(p.breakForceN*law.tangentialStrengthRatio));
   const overload=Math.min(1,Math.max(0,(rho-law.damageOnset)/(1-law.damageOnset)));
   let history=law.fatigue?{...p.fatigueState}:null,exposureIncrement=0;
   if(history&&!p.broken){
    history.overloadDamage=Math.max(history.overloadDamage,overload);
    const f=law.fatigue,util=Math.max(0,Math.min(1,(rho-f.enduranceUtilization)/(1-f.enduranceUtilization)));
    if(exposureDurationS>0){
     exposureIncrement=Math.min(1-history.exposureDamage,exposureDurationS/f.referenceLifeS*util**f.exponent);
     history.exposureDamage+=exposureIncrement;
     history.samples++;
     if(util>0)history.loadedDurationS+=exposureDurationS;
    }
   }
   const damage=p.broken?p.damage:history?Math.max(p.damage,1-(1-history.overloadDamage)*(1-history.exposureDamage)):Math.max(p.damage,overload);
   const broken=p.broken||damage===1,failed=!p.broken&&broken,raw=.5*(kn*dn**2+kt*dot(dt,dt));
   const loss=p.broken?0:(damage-p.damage)*raw,f=broken?zero():mul(add(mul(normal,fn),ft),1-damage);
   if(history)history.dissipatedJ+=loss;
   // Derivative of the rotating normal in U adds the orientation torque.
   // This term exactly balances the noncentral force pair's orbital moment.
   const ta=add(cross(ra,f),cross(d,f)),tb=cross(rb,mul(f,-1)),stored=broken?0:(1-damage)*raw;
   forceOnAN=add(forceOnAN,f);torqueOnANm=add(torqueOnANm,ta);torqueOnBNm=add(torqueOnBNm,tb);
   fractureLossJ+=loss;storedJ+=stored;
   const normalForceN=dot(f,normal);
   samples.push({patchId:p.id,areaM2:p.areaM2,pointAM:pa,pointBM:pb,forceOnAN:f,normalForceN,shearForceN:norm(sub(f,mul(normal,normalForceN))),trialForceN:p.broken?0:Math.hypot(fn,norm(ft)),mixedUtilization:p.broken?0:rho,damageBefore:p.damage,damageAfter:damage,damageDissipationJ:loss,...(history?{fatigueExposureIncrement:exposureIncrement,fatigueState:{...history}}:{}),torqueOnANm:ta,torqueOnBNm:tb,broken,failed,storedJ:stored,fractureLossJ:loss});
   return {...p,broken,damage,...(history?{fatigueState:history}:{})};
  }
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
 return {model:current.model,...(current.law?{law:{...current.law}}:{}),normalALocal:current.normalALocal.slice(),patches:selected.map((p,i)=>({...p,id:i,sourcePatchId:ids[i],stiffnessNpm:stiffness*p.areaM2/sum,breakForceN:breakForce*p.areaM2/sum}))};
}

export function observeCohesiveDamage(s,linkId){
 const l=s.links.find(l=>l.id===linkId&&l.cohesive);if(!l)return null;
 const rows=l.cohesive.patches.map(p=>({patchId:p.id,areaM2:p.areaM2,damage:p.damage??null,broken:p.broken,...(p.fatigueState?{fatigueState:{...p.fatigueState}}:{}),observedDissipationJ:0,observedFailureRevision:null,observedSamples:0}));
 for(const j of s.journal)if(j.receipt.kind==='advance')for(const x of j.receipt.result.cohesiveLoads??[])if(x.linkId===linkId)for(const p of x.patches){
  const row=rows[p.patchId];row.observedSamples++;row.observedDissipationJ+=p.damageDissipationJ??p.fractureLossJ;
  if(p.failed)row.observedFailureRevision=j.receipt.revision;
 }
 return {linkId,model:l.cohesive.model,patches:rows,activeAreaM2:rows.reduce((n,p)=>n+(p.broken?0:p.areaM2),0),observedDissipationJ:rows.reduce((n,p)=>n+p.observedDissipationJ,0),limitations:'native current damage; dissipation and rupture revisions cover only explicitly observed samples'};
}

export function observeMixedCohesiveHold(s,q){
 req(q&&typeof q.linkId==='string'&&['tension','compression','magnitude'].includes(q.normalMode)&&[q.minNormalN,q.minShearN,q.minMomentNm,q.minDurationS,q.minActiveFraction].every(v=>Number.isFinite(v)&&v>0)&&q.minActiveFraction<=1&&Number.isFinite(q.maxDamage)&&q.maxDamage>=0&&q.maxDamage<=1,'mixed proof declaration');
 const l=s.links.find(l=>l.id===q.linkId&&l.cohesive?.model==='mixed-point-cohesion-v1');if(!l)return null;
 const totalArea=l.cohesive.patches.reduce((n,p)=>n+p.areaM2,0),activeArea=l.cohesive.patches.reduce((n,p)=>n+(p.broken?0:p.areaM2),0),maxDamage=Math.max(...l.cohesive.patches.map(p=>p.damage));
 const from=s.journal.find(j=>j.receipt.kind==='funded-bond'&&j.receipt.result.link===l.id)?.receipt.revision??0;
 let duration=0,longestDurationS=0,currentSamples=0,longestSamples=0;
 const reset=()=>{duration=0;currentSamples=0;};
 const metrics=x=>{
  const normalN=x.patches.reduce((n,p)=>n+(q.normalMode==='tension'?Math.max(0,p.normalForceN):q.normalMode==='compression'?Math.max(0,-p.normalForceN):Math.abs(p.normalForceN)),0),shearN=x.patches.reduce((n,p)=>n+p.shearForceN,0),momentNm=Math.max(norm(x.torqueOnANm),norm(x.torqueOnBNm));
  return {normalN,shearN,momentNm,activeFraction:x.patches.reduce((n,p)=>n+(p.broken?0:p.areaM2),0)/totalArea,maxDamage:Math.max(...x.patches.map(p=>p.damageAfter))};
 };
 const passes=x=>x.normalN>=q.minNormalN&&x.shearN>=q.minShearN&&x.momentNm>=q.minMomentNm&&x.activeFraction+1e-12>=q.minActiveFraction&&x.maxDamage<=q.maxDamage;
 for(const j of s.journal){
  if(j.receipt.revision<=from)continue;
  if(j.receipt.kind!=='advance'){reset();continue;}
  const c=JSON.parse(j.command),h=c.durationS/c.substeps,rows=new Map((j.receipt.result.cohesiveLoads??[]).filter(x=>x.linkId===l.id).map(x=>[x.outerSubstep+':'+x.phase,x]));
  for(let k=0;k<c.substeps;k++){
   const a=rows.get(k+':kick'),b=rows.get(k+':post');
   if(!a||!b||a.durationS!==h||b.durationS!==h||!passes(metrics(a))||!passes(metrics(b))){reset();continue;}
   duration+=h;currentSamples++;if(duration>longestDurationS){longestDurationS=duration;longestSamples=currentSamples;}
  }
 }
 return {linkId:l.id,normalMode:q.normalMode,longestDurationS,longestSamples,activeFraction:activeArea/totalArea,maxDamage,qualified:!l.broken&&activeArea/totalArea+1e-12>=q.minActiveFraction&&maxDamage<=q.maxDamage&&longestDurationS+1e-12>=q.minDurationS,model:'simultaneous sampled patch force magnitudes and endpoint moments at kick/post; no continuous-time or service life guarantee'};
}

export function observeFatigueBudget(s,linkId){
 const l=s.links.find(l=>l.id===linkId&&l.cohesive?.law?.fatigue);if(!l)return null;
 const rows=l.cohesive.patches.map(p=>({patchId:p.id,areaM2:p.areaM2,broken:p.broken,damage:p.damage,...p.fatigueState}));
 const totalArea=rows.reduce((n,p)=>n+p.areaM2,0),activeArea=rows.reduce((n,p)=>n+(p.broken?0:p.areaM2),0);
 return {linkId,active:!l.broken,activeFraction:activeArea/totalArea,maxDamage:Math.max(...rows.map(p=>p.damage)),maxExposureDamage:Math.max(...rows.map(p=>p.exposureDamage)),dissipatedJ:rows.reduce((n,p)=>n+p.dissipatedJ,0),patches:rows,model:'persistent native fatigue state independent of optional load instrumentation'};
}

export function observeCohesiveAlignment(s,linkId){
 const l=s.links.find(l=>l.id===linkId&&l.cohesive);if(!l)return null;
 const a=s.mechanics.bodies.find(b=>b.id===l.a),b=s.mechanics.bodies.find(b=>b.id===l.b);
 if(!a||!b)return null;
 const wa=mixedRigidInertia(a).angularRadps,wb=mixedRigidInertia(b).angularRadps;
 const gaps=l.cohesive.patches.map(p=>{
  const ra=rotate(a.orientation,p.anchorALocalM),rb=rotate(b.orientation,p.anchorBLocalM);
  const pointAM=add(a.positionM,ra),pointBM=add(b.positionM,rb);
  const relativeVelocityMps=sub(add(b.velocityMps,cross(wb,rb)),add(a.velocityMps,cross(wa,ra)));
  const delta=sub(pointBM,pointAM),gapM=norm(delta);
  return {patchId:p.id,broken:p.broken,pointAM,pointBM,gapM,relativeVelocityMps,relativeSpeedMps:norm(relativeVelocityMps),gapRateMps:gapM>1e-12?dot(delta,relativeVelocityMps)/gapM:null};
 });
 // Infer B's original face normal from the coplanar local material anchors.
 // Its sign is chosen outward using the local face centroid.
 const anchorsB=l.cohesive.patches.map(p=>p.anchorBLocalM);
 const centreB=mul(anchorsB.reduce(add,zero()),1/anchorsB.length);
 let normalBLocal=null,best=0;
 for(let i=1;i<anchorsB.length;i++)for(let j=i+1;j<anchorsB.length;j++){
  const n=cross(sub(anchorsB[i],anchorsB[0]),sub(anchorsB[j],anchorsB[0])),length=norm(n);
  if(length>best){best=length;normalBLocal=mul(n,1/length);}
 }
 const normalA=rotate(a.orientation,l.cohesive.normalALocal);
 const normalB=best>1e-12&&Math.abs(dot(normalBLocal,centreB))>1e-12?rotate(b.orientation,mul(normalBLocal,Math.sign(dot(normalBLocal,centreB)))):null;
 const normalOpposition=normalB?Math.max(-1,Math.min(1,-dot(normalA,normalB))):null;
 const contact=convexWorldManifold(a,b),maxGapM=Math.max(...gaps.map(p=>p.gapM)),maxSpeedMps=Math.max(norm(a.velocityMps),norm(b.velocityMps)),maxAngularMomentumKgM2ps=Math.max(norm(a.angularMomentum),norm(b.angularMomentum));
 // Project only native manifold points onto the original face plane.
 // This is a geometric footprint, not a pressure-bearing area measurement.
 const facePoints=contact.filter(p=>dot(p.normal,normalA)>1-1e-6).map(p=>p.pointM);
 let projectedContactAreaM2=0;
 if(facePoints.length>=3){
  const origin=mul(facePoints.reduce(add,zero()),1/facePoints.length);
  const seed=Math.abs(normalA[0])<.9?[1,0,0]:[0,1,0],u0=cross(normalA,seed),u=mul(u0,1/norm(u0)),v=cross(normalA,u);
  const xy=facePoints.map(p=>{const d=sub(p,origin);return [dot(d,u),dot(d,v)];}).sort((p,q)=>Math.atan2(p[1],p[0])-Math.atan2(q[1],q[0]));
  projectedContactAreaM2=Math.abs(xy.reduce((sum,p,i)=>{const q=xy[(i+1)%xy.length];return sum+p[0]*q[1]-p[1]*q[0];},0))*.5;
 }
 const residual=cohesiveObservation(l,a,b);
 const residualLoads=residual.patches.filter(p=>!p.broken).map(p=>({patchId:p.patchId,trialForceN:p.trialForceN,normalForceN:p.normalForceN,shearForceN:p.shearForceN,wouldFail:p.wouldFail}));
 return {linkId,bodyIds:[a.id,b.id],gaps,maxGapM,projectedContactAreaM2,residualStoredJ:residual.storedJ,residualLoads,normalA,normalB,normalOpposition,normalMisalignmentRad:normalOpposition===null?null:Math.acos(normalOpposition),maxRelativeAnchorSpeedMps:Math.max(...gaps.map(p=>p.relativeSpeedMps)),maxSpeedMps,maxAngularMomentumKgM2ps,contactPoints:contact.length,maxDepthM:contact.reduce((n,p)=>Math.max(n,p.depthM),0),model:'native anchor alignment and endpoint motion observation; not authorization to rebuild or move bodies'};
}

// CONTACTUS: instantaneous read-only witness; never a reconstruction authorization.
export function observeReconstructionContact(s,q){
 const limits=['maxGapM','maxRelativeAnchorSpeedMps','maxNormalMisalignmentRad','minProjectedContactAreaM2','maxDepthM','maxResidualStoredJ'];
 req(q&&typeof q.linkId==='string'&&typeof q.actorId==='string'&&Object.keys(q).length===limits.length+2&&limits.every(k=>Number.isFinite(q[k])&&q[k]>=0)&&q.maxNormalMisalignmentRad<=Math.PI/2&&q.minProjectedContactAreaM2>0,'explicit contact thresholds required');
 const o=observeCohesiveAlignment(s,q.linkId);if(!o)return null;
 const root=s.actorBindings.find(x=>x.actorId===q.actorId);
 const held=!!root&&s.mechanics.grips.some(g=>g.a===root.bodyId&&o.bodyIds.includes(g.b)&&g.status==='active');
 const checks={damaged:o.gaps.some(p=>p.broken),held,gap:o.maxGapM<=q.maxGapM,speed:o.maxRelativeAnchorSpeedMps<=q.maxRelativeAnchorSpeedMps,normals:o.normalMisalignmentRad!==null&&o.normalMisalignmentRad<=q.maxNormalMisalignmentRad,area:o.projectedContactAreaM2>=q.minProjectedContactAreaM2,depth:o.maxDepthM<=q.maxDepthM,residual:o.residualStoredJ<=q.maxResidualStoredJ&&!o.residualLoads.some(p=>p.wouldFail)};
 return {version:1,revision:s.revision,linkId:q.linkId,actorId:q.actorId,thresholds:{...q},checks,instantaneousCandidate:Object.values(checks).every(Boolean),observation:o,model:'instantaneous geometric and cohesive witness; no sustained hold proof, stock admission or reconstruction authorization'};
}
