// THERMOMECHANICA v1: read-only, small-strain axial material/fit queries.
// Profiles are caller-supplied constitutive data associated with an immutable
// MATERIALS reference, not a second registry or inferred material database.
import {materialCoefficients} from './materials.js';
const req=(ok,msg)=>{if(!ok)throw new RangeError('HYDROS THERMOMECHANICA: '+msg);};
const finite=(x,msg)=>{req(typeof x==='number'&&Number.isFinite(x),msg);return x;};
const positive=(x,msg)=>{req(finite(x,msg)>0,msg);return x;};
const nonnegative=(x,msg)=>{req(finite(x,msg)>=0,msg);return x;};
const keys=['youngPa','expansionPerK','tensileLimitPa','compressiveLimitPa'];
function prepare(registry,profile){
 req(profile&&typeof profile==='object','profile');
 req(typeof profile.source==='string'&&profile.source.trim().length>0&&profile.source.length<=512,'profile provenance');
 req(['measured','estimated'].includes(profile.status),'profile status');
 req(Number.isInteger(profile.axis)&&profile.axis>=0&&profile.axis<=2,'principal axis');
 req(Number.isSafeInteger(profile.revision)&&profile.revision>=1,'profile revision');
 const ref=materialCoefficients(registry,profile.materialRef,profile.axis).physicalRef;
 const points=profile.samples;
 req(Array.isArray(points)&&points.length>=2&&points.length<=256,'2..256 temperature samples');
 for(let i=0;i<points.length;i++){
  const p=points[i];positive(p.temperatureK,'temperature');
  req(i===0||p.temperatureK>points[i-1].temperatureK,'strictly increasing temperature samples');
  positive(p.youngPa,'Young modulus');finite(p.expansionPerK,'expansion coefficient');
  nonnegative(p.tensileLimitPa,'tensile limit');nonnegative(p.compressiveLimitPa,'compressive limit');
 }
 const lo=points[0].temperatureK,hi=points.at(-1).temperatureK;
 const reference=positive(profile.referenceTemperatureK,'reference temperature');
 req(reference>=lo&&reference<=hi,'reference outside profile');
 return {points,lo,hi,reference,ref};
}
function sample(p,T){
 req(positive(T,'temperature')>=p.lo&&T<=p.hi,'temperature outside calibrated profile');
 if(T===p.hi)return Object.fromEntries(keys.map(k=>[k,p.points.at(-1)[k]]));
 let i=0;while(p.points[i+1].temperatureK<T)i++;
 const a=p.points[i],b=p.points[i+1],w=(T-a.temperatureK)/(b.temperatureK-a.temperatureK);
 return Object.fromEntries(keys.map(k=>[k,finite((1-w)*a[k]+w*b[k],'interpolation range')]));
}
function strain(p,T){
 const a=Math.min(T,p.reference),b=Math.max(T,p.reference);
 const cuts=[a,...p.points.map(q=>q.temperatureK).filter(t=>t>a&&t<b),b];
 let e=0;
 for(let i=1;i<cuts.length;i++){
  const x=cuts[i-1],y=cuts[i];
  e+=(y-x)*(sample(p,x).expansionPerK/2+sample(p,y).expansionPerK/2);
 }
 return finite(T<p.reference?-e:e,'thermal strain range');
}
export function evaluateThermalMaterial(registry,profile,temperatureK){
 const p=prepare(registry,profile),properties=sample(p,temperatureK);
 return {version:1,physicalRef:p.ref,profileRevision:profile.revision,axis:profile.axis,
  source:profile.source,status:profile.status,temperatureK,referenceTemperatureK:p.reference,
  ...properties,thermalStrain:strain(p,temperatureK),numericEvaluation:'nominal piecewise linear interpolation; no extrapolation or certified property bounds'};
}
function member(registry,m){
 const r=evaluateThermalMaterial(registry,m.profile,m.temperatureK);
 req(Math.abs(r.thermalStrain)<=0.02,'outside small-strain model envelope');
 const L=positive(m.referenceLengthM,'reference length');
 const freeLengthM=positive(L*(1+r.thermalStrain),'expanded length');
 return {...r,referenceLengthM:L,freeLengthM};
}
// A bore/span and one inserted member, both free of constraints. Positive gap
// means clearance; negative means interference, not a calculated contact force.
export function evaluateThermalClearance(registry,{span,insert}={}){
 const a=member(registry,span),b=member(registry,insert);
 const clearanceM=finite(a.freeLengthM-b.freeLengthM,'clearance');
 return {version:1,span:a,insert:b,referenceClearanceM:a.referenceLengthM-b.referenceLengthM,clearanceM,
  status:clearanceM>0?'clearance':clearanceM<0?'interference':'touching',
  model:'one axis; freely expanded dimensions; nominal geometry, no contact response'};
}
// Axially aligned compression-only stack between two prescribed rigid faces.
// The available span is an observed current length, not a second geometric state.
// Small strain: EA/L uses reference length, as in the linear thermoelastic cell.
// A negative gap produces compression; failure thresholds do not mutate history.
function prepareStack(registry,{availableSpanM,members}={}){
 nonnegative(availableSpanM,'available span');
 req(Array.isArray(members)&&members.length>=1&&members.length<=64,'1..64 members');
 const ids=new Set();
 const rows=members.map(m=>{
  req(typeof m.id==='string'&&m.id.length>0&&m.id.length<=96&&!ids.has(m.id),'unique member id');ids.add(m.id);
  const r=member(registry,m),area=positive(m.areaM2,'area');
  const stiffnessNpm=positive(r.youngPa*area/r.referenceLengthM,'stiffness');
  return {...r,id:m.id,areaM2:area,stiffnessNpm};
 });
 const totalFreeLengthM=finite(rows.reduce((s,r)=>s+r.freeLengthM,0),'total length');
 const freeClearanceM=finite(availableSpanM-totalFreeLengthM,'free clearance');
 const complianceMperN=positive(rows.reduce((s,r)=>s+1/r.stiffnessNpm,0),'compliance');
 return {availableSpanM,totalFreeLengthM,freeClearanceM,complianceMperN,rows};
}
function evaluateStack(stack,closureM=0){
 const {rows,totalFreeLengthM,complianceMperN}=stack;
 const availableSpanM=nonnegative(stack.availableSpanM-closureM,'closed span');
 const freeClearanceM=finite(stack.freeClearanceM-closureM,'closed clearance');
 const forceN=nonnegative(Math.max(0,-freeClearanceM)/complianceMperN,'compression force');
 let storedElasticJ=0,thresholdExceeded=false;
 const evaluated=rows.map(r=>{
  const compressionM=finite(forceN/r.stiffnessNpm,'compression');
  req(compressionM/r.referenceLengthM<=0.02,'outside small-strain compression envelope');
  const compressedLengthM=positive(r.freeLengthM-compressionM,'compressed length');
  const stressPa=finite(forceN/r.areaM2,'stress');
  const remainingStressPa=finite(r.compressiveLimitPa-stressPa,'stress margin');
  const elasticJ=finite(.5*forceN*compressionM,'elastic energy');
  thresholdExceeded ||= remainingStressPa<0;
  storedElasticJ+=elasticJ;
  return {...r,compressionM,compressedLengthM,stressPa,remainingStressPa,elasticJ};
 });
 const lengthResidualM=finite(evaluated.reduce((s,r)=>s+r.compressedLengthM,0)-Math.min(availableSpanM,totalFreeLengthM),'length residual');
 return {version:1,status:thresholdExceeded?'outside-declared-elastic-threshold':freeClearanceM<0?'compressed-candidate':freeClearanceM>0?'open':'touching',
  availableSpanM,totalFreeLengthM,freeClearanceM,complianceMperN,compressionForceN:forceN,
  storedElasticJ:finite(storedElasticJ,'total elastic energy'),lengthResidualM,members:evaluated,
  model:'nominal quasistatic series compression; no buckling, friction, fatigue, or strength certification',
  physicalStateCommitted:false};
}

export function evaluateAxialThermalFit(registry,input){return evaluateStack(prepareStack(registry,input));}

// Parallel stacks with a single common closure coordinate. The faces are
// rigid, load is compression-only, temperatures and coefficients are frozen.
// Solve the monotone piecewise affine force balance by crossing gap events,
// not by time integration. At zero load the position is not unique.
export function solveParallelThermalMounts(registry,{mounts,loadN,movingMassKg=null}={}){
 nonnegative(loadN,'compressive load');
 if(movingMassKg!==null)positive(movingMassKg,'moving mass');
 req(Array.isArray(mounts)&&mounts.length>=1&&mounts.length<=64,'1..64 mounts');
 const ids=new Set(),stacks=mounts.map(m=>{
  req(typeof m.id==='string'&&m.id.length>0&&m.id.length<=96&&!ids.has(m.id),'unique mount id');ids.add(m.id);
  const stack=prepareStack(registry,m);
  return {...stack,id:m.id,k:positive(1/stack.complianceMperN,'stack stiffness')};
 });
 const order=stacks.slice().sort((a,b)=>a.freeClearanceM-b.freeClearanceM);
 let closure=order[0].freeClearanceM,remaining=loadN,k=0;
 for(let i=0;i<order.length;i++){
  const gap=order[i].freeClearanceM;
  if(i>0){
   const required=finite(k*(gap-closure),'activation load');
   if(remaining<=required){closure=finite(closure+remaining/k,'closure');remaining=0;break;}
   remaining-=required;closure=gap;
  }
  k=positive(k+order[i].k,'combined stiffness');
 }
 if(remaining>0)closure=finite(closure+remaining/k,'closure');
 const reactions=stacks.map(s=>({id:s.id,...evaluateStack(s,closure)}));
 const totalReactionN=finite(reactions.reduce((s,r)=>s+r.compressionForceN,0),'reaction sum');
 const forceResidualN=finite(totalReactionN-loadN,'force residual');
 const withinTolerance=Math.abs(forceResidualN)<=1e-8*Math.abs(loadN);
 const thresholdExceeded=reactions.some(r=>r.status==='outside-declared-elastic-threshold');
 const tangentStiffnessNpm=finite(stacks.reduce((sum,s)=>sum+(closure>s.freeClearanceM?s.k:0),0),'tangent stiffness');
 const smooth=loadN>0&&stacks.every(s=>closure!==s.freeClearanceM);
 // No eigenfrequency is claimed at a unilateral switch, outside the elastic
 // model or if the numerical equilibrium was not obtained.
 const naturalFrequencyHz=movingMassKg!==null&&smooth&&withinTolerance&&!thresholdExceeded?
  positive(Math.sqrt(tangentStiffnessNpm/movingMassKg)/(2*Math.PI),'frequency'):null;
 return {version:1,status:!withinTolerance?'indeterminate-numeric-balance':thresholdExceeded?'outside-declared-elastic-threshold':loadN===0?'unloaded-nonunique':'equilibrium-candidate',
  closureM:closure,loadN,totalReactionN,forceResidualN,tangentStiffnessNpm,
  naturalFrequencyHz,movingMassKg,reactions,physicalStateCommitted:false,
  model:'one common axial closure, parallel unilateral elastic stacks; frozen-temperature undamped local frequency only'};
}

// Conservative extrema over the complete cells touched by a temperature interval.
// The caller declares that the lower/upper affine envelopes enclose the real
// properties throughout each cell, not merely at the tabulated temperatures.
// Using knot extrema avoids introducing interpolation rounding into the bounds.
export function boundThermalMaterial(registry,profile,{temperatureMinK,temperatureMaxK,tensileStressUpperPa=null,compressiveStressUpperPa=null}={}){
 const p=prepare(registry,profile);
 req(profile.envelopeModel==='declared-piecewise-affine-bounds','explicit envelope assumption required');
 req(positive(temperatureMinK,'temperature min')>=p.lo&&positive(temperatureMaxK,'temperature max')<=p.hi&&temperatureMinK<=temperatureMaxK,'temperature interval outside profile');
 const intervals=p.points.map(point=>{
  req(point.bounds&&typeof point.bounds==='object','declared bounds required');
  return Object.fromEntries(keys.map(k=>{
   const b=point.bounds[k];req(b&&typeof b==='object','missing bounds '+k);
   const lo=finite(b.lower,'lower '+k),hi=finite(b.upper,'upper '+k);
   req(lo<=point[k]&&point[k]<=hi,'nominal property outside declared bounds');
   req(k==='expansionPerK'||(k==='youngPa'?lo>0:lo>=0),'invalid lower property bound');
   return [k,{lower:lo,upper:hi}];
  }));
 });
 const selected=new Set();
 for(let i=0;i<p.points.length-1;i++){
  if(p.points[i].temperatureK<=temperatureMaxK&&p.points[i+1].temperatureK>=temperatureMinK){selected.add(i);selected.add(i+1);}
 }
 const properties=Object.fromEntries(keys.map(k=>[k,{
  lower:Math.min(...[...selected].map(i=>intervals[i][k].lower)),
  upper:Math.max(...[...selected].map(i=>intervals[i][k].upper))
 }]));
 const margin=(upper,limit)=>{
  if(upper===null)return null;
  nonnegative(upper,'stress upper');
  return {stressUpperPa:upper,resistanceLowerPa:limit,
   status:upper<limit?'strictly-below-declared-limit':upper===limit?'at-declared-limit':'not-certified-below-limit'};
 };
 return {version:1,physicalRef:p.ref,profileRevision:profile.revision,axis:profile.axis,
  source:profile.source,status:profile.status,temperatureMinK,temperatureMaxK,
  properties,coveredKnots:selected.size,tension:margin(tensileStressUpperPa,properties.tensileLimitPa.lower),
  compression:margin(compressiveStressUpperPa,properties.compressiveLimitPa.lower),
  assumptions:'caller-supplied enclosing property curves over entire cells; conservative knot extrema, no inferred physical certification'};
}
