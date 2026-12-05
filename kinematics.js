/** KINEMATICS v1: conservative static ground-path admission, SI units.
 * No force integration, dynamic contacts, terrain interpolation or automatic obstacle detection.
 * Caller supplies a sampled ground polyline and the complete relevant static obstacles. */
export const KINEMATICS_PORT_VERSION=1;
const check=(v,m)=>{if(!v)throw new RangeError('HYDROS kinematics: '+m);};
const finite=x=>Number.isFinite(x)&&Math.abs(x)<=100000;
const vector=v=>Array.isArray(v)&&v.length===3&&v.every(finite);
const positive=v=>finite(v)&&v>0;
function segmentBox(a,b,lo,hi){let enter=0,exit=1;for(let i=0;i<3;i++){const d=b[i]-a[i];if(d===0){if(a[i]<lo[i]||a[i]>hi[i])return false;continue;}const t1=(lo[i]-a[i])/d,t2=(hi[i]-a[i])/d;enter=Math.max(enter,Math.min(t1,t2));exit=Math.min(exit,Math.max(t1,t2));if(enter>exit)return false;}return true;}
export function evaluateGroundPath({points,radiusM,heightM,maxGrade,maxSegmentM,maxDistanceM,bounds,obstacles=[]}={}){
 check(Array.isArray(points)&&points.length>=2&&points.length<=1024&&points.every(vector),'ground samples');check([radiusM,heightM,maxSegmentM,maxDistanceM].every(positive)&&finite(maxGrade)&&maxGrade>=0,'body or path constraints');
 check(vector(bounds?.min)&&vector(bounds?.max)&&bounds.min.every((x,i)=>x<bounds.max[i]),'bounds');check(Array.isArray(obstacles)&&obstacles.length<=4096&&obstacles.every(o=>typeof o.id==='string'&&o.id.length>0&&vector(o.min)&&vector(o.max)&&o.min.every((x,i)=>x<=o.max[i])),'static obstacles');
 check(points.length*obstacles.length<=100000,'contact query budget');
 const result=(accepted,reason,extra={})=>({schemaVersion:1,accepted,reason,...extra,model:'sampled ground polyline; conservative static swept body AABB'});
 for(let i=0;i<points.length;i++){const [x,y,z]=points[i],lo=[x-radiusM,y,z-radiusM],hi=[x+radiusM,y+heightM,z+radiusM];if(lo.some((v,j)=>v<bounds.min[j])||hi.some((v,j)=>v>bounds.max[j]))return result(false,'bounds',{sample:i});}
 let distanceM=0,gradeMax=0;
 for(let i=1;i<points.length;i++){const a=points[i-1],b=points[i],h=Math.hypot(b[0]-a[0],b[2]-a[2]),dy=Math.abs(b[1]-a[1]);const length=Math.hypot(h,dy);if(length>maxSegmentM+1e-10)return result(false,'sampling',{segment:i-1});const grade=h===0?(dy===0?0:Infinity):dy/h;if(grade>maxGrade)return result(false,'grade',{segment:i-1});gradeMax=Math.max(gradeMax,grade);distanceM+=length;if(distanceM>maxDistanceM+1e-10)return result(false,'distance',{segment:i-1});
  for(const o of obstacles){const lo=[o.min[0]-radiusM,o.min[1]-heightM,o.min[2]-radiusM],hi=[o.max[0]+radiusM,o.max[1],o.max[2]+radiusM];if(segmentBox(a,b,lo,hi))return result(false,'obstacle',{segment:i-1,obstacleId:o.id});}}
 return result(true,null,{distanceM,gradeMax,segments:points.length-1});
}

// Quasi-static planar ground envelope; inputs describe one uniform support plane.
export function evaluateGroundSupport({massKg,gravityMps2=9.81,gradeLong,gradeCross,friction,allowablePressurePa,contactAreaM2,halfWheelbaseM,halfTrackM,cgHeightM,drivenNormalFraction=1}={}){
 check([massKg,gravityMps2,contactAreaM2,halfWheelbaseM,halfTrackM].every(positive)&&Number.isFinite(allowablePressurePa)&&allowablePressurePa>0&&allowablePressurePa<=1e10&&finite(cgHeightM)&&cgHeightM>=0&&finite(gradeLong)&&finite(gradeCross)&&Math.abs(gradeLong)<=10&&Math.abs(gradeCross)<=10&&finite(friction)&&friction>=0&&finite(drivenNormalFraction)&&drivenNormalFraction>0&&drivenNormalFraction<=1,'ground support inputs');
 const norm=Math.hypot(1,gradeLong,gradeCross),normalN=massKg*gravityMps2/norm;
 const longitudinalN=normalN*gradeLong,lateralN=normalN*gradeCross;
 // Tangential gravity in slope axes is represented by its magnitude relative to the normal.
 const tangentN=Math.hypot(longitudinalN,lateralN),frictionN=friction*normalN;
 // Conservative simultaneous braking/drive bound: only the driven fraction may furnish the demand.
 const tractionN=frictionN*drivenNormalFraction;
 const meanPressurePa=normalN/contactAreaM2,offsetLongM=cgHeightM*gradeLong,offsetCrossM=cgHeightM*gradeCross;
 const checks={bearing:meanPressurePa<=allowablePressurePa,traction:tangentN<=tractionN,stability:Math.abs(offsetLongM)<halfWheelbaseM&&Math.abs(offsetCrossM)<halfTrackM};
 return {accepted:Object.values(checks).every(Boolean),checks,normalN,tangentN,tractionN,meanPressurePa,offsetLongM,offsetCrossM,model:'quasi-static uniform planar support; average pressure and conservative friction bound'};
}

/** ROTATIO v1: four coplanar supports, symmetric rectangular wheel positions.
 * Positive grade ratios point downhill in the declared longitudinal/lateral axes.
 * Bilinear load sharing is an explicit closure, not a suspension solver. */
function wheelLoads({massKg,gravityMps2=9.81,gradeLong,gradeCross,
 halfWheelbaseM,halfTrackM,cgHeightM,cgLongM,cgCrossM,wheels}={},accelerationLongMps2=0){
 check([halfWheelbaseM,halfTrackM].every(x=>finite(x)&&x>=1e-4)&&finite(cgLongM)&&finite(cgCrossM),'wheel geometry');
 check([massKg,gravityMps2].every(x=>finite(x)&&x>=1e-6),'wheel mass or gravity');
 check(Array.isArray(wheels)&&wheels.length===4&&Array.from(wheels).every(w=>w&&
  finite(w.areaM2)&&w.areaM2>=1e-8&&Number.isFinite(w.allowablePressurePa)&&w.allowablePressurePa>0&&w.allowablePressurePa<=1e10&&
  finite(w.friction)&&w.friction>=0&&finite(w.radiusM)&&w.radiusM>=1e-4&&
  finite(w.inertiaKgM2)&&w.inertiaKgM2>0&&finite(w.rollingCoefficient)&&w.rollingCoefficient>=0&&w.rollingCoefficient<=1&&
  typeof w.driven==='boolean'&&typeof w.braked==='boolean'),'wheel properties');
 // Reuse the native support decomposition; the mean bearing/traction checks are
 // superseded by wheel-specific checks, and the CG offset is applied below.
 const support=evaluateGroundSupport({massKg,gravityMps2,gradeLong,gradeCross,
  halfWheelbaseM,halfTrackM,cgHeightM,contactAreaM2:wheels.reduce((s,w)=>s+w.areaM2,0),
  friction:0,allowablePressurePa:1e10});
 // The ground-plane resultant balances translation and ideal wheel spin.
 // Body pitch is constrained; no other applied pitch couple is modeled.
 const spinMomentKgM=wheels.reduce((s,w)=>s+w.inertiaKgM2/w.radiusM,0);
 const longM=cgLongM+support.offsetLongM-accelerationLongMps2*(massKg*cgHeightM+spinMomentKgM)/support.normalN;
 const crossM=cgCrossM+support.offsetCrossM;
 const base={schemaVersion:1,normalN:support.normalN,centerOfPressureM:[longM,crossM],
  downhillLongN:support.normalN*gradeLong,downhillCrossN:support.normalN*gradeCross};
 if(Math.abs(longM)>=halfWheelbaseM||Math.abs(crossM)>=halfTrackM)
  return {...base,accepted:false,reason:'support-polygon',wheels:[]};
 // Order: front-left, front-right, rear-left, rear-right. Left is negative cross.
 const front=(1+longM/halfWheelbaseM)/2,right=(1+crossM/halfTrackM)/2;
 const fractions=[front*(1-right),front*right,(1-front)*(1-right),(1-front)*right];
 const rows=wheels.map((w,i)=>{const normalN=base.normalN*fractions[i],pressurePa=normalN/w.areaM2;
  return {normalN,pressurePa,bearing:pressurePa<=w.allowablePressurePa,
   longitudinalM:i<2?halfWheelbaseM:-halfWheelbaseM,lateralM:i%2?halfTrackM:-halfTrackM};});
 const accepted=rows.every(w=>w.bearing);
 return {...base,accepted,reason:accepted?null:'wheel-bearing',wheels:rows};
}

export function evaluateWheelLoads(input){return wheelLoads(input);}

/** Prescribed constant-speed straight rolling on the same plane. No state mutation,
 * no slip, no acceleration, no suspension, no energy reservoir transaction. */
export function evaluateRollingInterval(input={}){
 const {distanceM,speedMps,direction}=input;
 check(finite(distanceM)&&distanceM>=0&&finite(speedMps)&&speedMps>=1e-6&&(direction===1||direction===-1),'rolling interval');
 return rollingCore(input,{distanceM,speedMps,direction,initialSpeedMps:speedMps,durationS:distanceM/speedMps,accelerationMps2:0});
}
function rollingCore(input,{distanceM,speedMps,direction,initialSpeedMps,durationS,accelerationMps2,requestedEffortN}){
 const loads=wheelLoads(input,direction*accelerationMps2);
 if(!loads.accepted)return {schemaVersion:1,accepted:false,reason:loads.reason,loads};
 const wheelResistanceN=loads.wheels.map((w,i)=>w.normalN*input.wheels[i].rollingCoefficient);
 const rollingN=wheelResistanceN.reduce((s,n)=>s+n,0);
 const spinMassKg=input.wheels.reduce((s,w)=>s+w.inertiaKgM2/w.radiusM**2,0);
 const requiredEffortN=rollingN-direction*loads.downhillLongN+(input.massKg+spinMassKg)*accelerationMps2;
 if(requestedEffortN!==undefined&&Math.abs(requiredEffortN-requestedEffortN)>1e-8*Math.max(1,Math.abs(requestedEffortN),Math.abs(rollingN)))return {schemaVersion:1,accepted:false,reason:'force-residual',loads};
 const effortN=requestedEffortN??requiredEffortN;
 const enabled=input.wheels.map(w=>effortN>=0?w.driven:w.braked);
 const enabledNormalN=loads.wheels.reduce((s,w,i)=>s+(enabled[i]?w.normalN:0),0);
 const rows=loads.wheels.map((w,i)=>{
  const spec=input.wheels[i];
  const effort=enabled[i]&&enabledNormalN>0?effortN*w.normalN/enabledNormalN:0;
  const lateral=-loads.downhillCrossN*w.normalN/loads.normalN;
  // Conservative effort screen, not an exact resolved tire contact force.
  const demandN=Math.hypot(Math.abs(effort)+wheelResistanceN[i],lateral);
  return {...w,effortN:effort,lateralN:lateral,demandN,frictionLimitN:spec.friction*w.normalN,
   rollingResistanceN:wheelResistanceN[i],rollingLossJ:wheelResistanceN[i]*distanceM,
   traction:demandN<=spec.friction*w.normalN,angleRad:direction*distanceM/spec.radiusM,
   angularSpeedRadS:direction*speedMps/spec.radiusM,rotationalKineticJ:.5*spec.inertiaKgM2*(speedMps/spec.radiusM)**2};
 });
 const accepted=(effortN===0||enabledNormalN>0)&&rows.every(w=>w.traction);
 const gravityWorkJ=direction*loads.downhillLongN*distanceM,rollingLossJ=rollingN*distanceM;
 const driveWorkJ=Math.max(0,effortN)*distanceM,brakeLossJ=Math.max(0,-effortN)*distanceM;
 const deltaKineticJ=.5*(input.massKg+spinMassKg)*(speedMps-initialSpeedMps)*(speedMps+initialSpeedMps);
 return {schemaVersion:1,accepted,reason:accepted?null:'traction',loads,wheels:rows,
  distanceM,durationS,effortN,rollingN,effortPowerW:effortN*speedMps,
  initialSpeedMps,speedMps,accelerationMps2,direction,peakDrivePowerW:Math.max(0,effortN)*Math.max(initialSpeedMps,speedMps),peakBrakePowerW:Math.max(0,-effortN)*Math.max(initialSpeedMps,speedMps),
  gravityWorkJ,rollingLossJ,driveWorkJ,brakeLossJ,
  translationalKineticJ:.5*input.massKg*speedMps**2,rotationalKineticJ:rows.reduce((s,w)=>s+w.rotationalKineticJ,0),deltaKineticJ,
  residualJ:gravityWorkJ+driveWorkJ-rollingLossJ-brakeLossJ-deltaKineticJ};
}

/** Constant acceleration on one plane, without reversal within the interval.
 * Prescribed trajectory; diagnostic until a host commits an accepted transition. */
export function evaluateRollingMotion(input={}){
 const {initialSpeedMps,speedMps,durationS,direction}=input;
 check([initialSpeedMps,speedMps].every(v=>finite(v)&&v>=0&&v<=300)&&initialSpeedMps+speedMps>0&&finite(durationS)&&durationS>=1e-4&&durationS<=100&&(direction===1||direction===-1),'rolling motion');
 const accelerationMps2=(speedMps-initialSpeedMps)/durationS,distanceM=(initialSpeedMps+speedMps)*durationS/2;
 check(Math.abs(accelerationMps2)<=100&&distanceM<=100000,'rolling motion envelope');
 return rollingCore(input,{distanceM,speedMps,direction,initialSpeedMps,durationS,accelerationMps2});
}

/** Forward constant equivalent drive/brake effort; no reversal after a stop.
 * Rolling resistance is affine in longitudinal acceleration under this closure. */
export function evaluateRollingForce(input={}){
 const {initialSpeedMps,durationS,direction,requestedEffortN}=input;
 check(finite(initialSpeedMps)&&initialSpeedMps>=0&&initialSpeedMps<=300&&finite(durationS)&&durationS>=1e-4&&durationS<=100&&(direction===1||direction===-1)&&Number.isFinite(requestedEffortN)&&Math.abs(requestedEffortN)<=1e8,'rolling force');
 const base=wheelLoads(input),{normalN,centerOfPressureM}=base;
 if(Math.abs(centerOfPressureM[1])>=input.halfTrackM)return {schemaVersion:1,accepted:false,reason:'support-polygon',loads:base};
 const right=(1+centerOfPressureM[1]/input.halfTrackM)/2,front=(1+centerOfPressureM[0]/input.halfWheelbaseM)/2;
 const c=input.wheels.map(w=>w.rollingCoefficient),frontC=c[0]*(1-right)+c[1]*right,rearC=c[2]*(1-right)+c[3]*right;
 const resistance0=normalN*(front*frontC+(1-front)*rearC);
 const spinMass=input.wheels.reduce((s,w)=>s+w.inertiaKgM2/w.radiusM**2,0);
 const pitch=input.massKg*input.cgHeightM+input.wheels.reduce((s,w)=>s+w.inertiaKgM2/w.radiusM,0);
 const effectiveMass=input.massKg+spinMass-direction*pitch*(frontC-rearC)/(2*input.halfWheelbaseM);
 if(effectiveMass<=0)return {schemaVersion:1,accepted:false,reason:'force-closure'};
 const a=(requestedEffortN+direction*base.downhillLongN-resistance0)/effectiveMass;
 if(!finite(a)||Math.abs(a)>100)return {schemaVersion:1,accepted:false,reason:'acceleration-envelope'};
 if(initialSpeedMps===0&&a<=0)return {schemaVersion:1,accepted:false,reason:'stationary-hold-unmodeled'};
 const stop=a<0&&initialSpeedMps+a*durationS<=0,used=stop?initialSpeedMps/-a:durationS;
 const end=stop?0:initialSpeedMps+a*used;
 if(used<1e-4||end>300)return {schemaVersion:1,accepted:false,reason:'motion-envelope'};
 const result=rollingCore(input,{distanceM:(initialSpeedMps+end)*used/2,speedMps:end,direction,initialSpeedMps,durationS:used,accelerationMps2:a,requestedEffortN});
 return {...result,requestedEffortN,stopped:stop,remainingS:durationS-used};
}

/** Conservative validity screen for the existing fixed-plane rolling model.
 * Samples are actual patch intersections supplied by the geometry/material ports.
 * It does not fit a plane, invent suspension travel, or alter mechanical state. */
export function screenPlanarWheelSupport({patches,maxDeviationM,maxCells=256}={}){
 check(Array.isArray(patches)&&patches.length===4&&finite(maxDeviationM)&&maxDeviationM>=0&&Number.isInteger(maxCells)&&maxCells>0&&maxCells<=4096,'support observation');
 let cells=0,maxObservedDeviationM=0;
 const wheels=Array.from(patches,p=>{
  check(p&&finite(p.referenceHeightM)&&positive(p.areaM2)&&Array.isArray(p.cells)&&p.cells.length>0&&(cells+=p.cells.length)<=maxCells,'support cells');
  let area=0,weighted=0,minDeviationM=Infinity,maxDeviationM=-Infinity;
  for(const c of p.cells){check(c&&finite(c.heightM)&&positive(c.areaM2)&&c.areaM2<=p.areaM2+1e-12,'support sample');const d=c.heightM-p.referenceHeightM;area+=c.areaM2;weighted+=d*c.areaM2;minDeviationM=Math.min(minDeviationM,d);maxDeviationM=Math.max(maxDeviationM,d);}
  check(Math.abs(area-p.areaM2)<=1e-9*Math.max(1e-6,p.areaM2),'support area conservation');
  maxObservedDeviationM=Math.max(maxObservedDeviationM,Math.abs(minDeviationM),Math.abs(maxDeviationM));
  return {areaM2:area,minDeviationM,maxDeviationM,meanDeviationM:weighted/area,reliefM:maxDeviationM-minDeviationM};
 });
 const accepted=maxObservedDeviationM<=maxDeviationM;
 return {schemaVersion:1,accepted,reason:accepted?null:'fixed-plane-invalid',maxObservedDeviationM,maxDeviationM,cells,wheels,model:'fixed-plane model admission only; no suspension or new gravity work'};
}
