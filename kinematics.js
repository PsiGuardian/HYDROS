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
