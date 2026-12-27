// Quasi-steady sphere aerodynamics in SI. Coefficients are supplied by the
// caller. No empirical football calibration or hidden wind field is assumed.
const finite=(x,lo,hi)=>Number.isFinite(x)&&x>=lo&&x<=hi;
const vector=v=>Array.isArray(v)&&v.length===3&&v.every(x=>finite(x,-1e5,1e5));
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
export function evaluateSphereAerodynamics({velocityMps,windMps,angularRadps,radiusM,densityKgM3,dragCoefficient,liftSlope,maxLiftCoefficient}){
 if(![velocityMps,windMps,angularRadps].every(vector)||!finite(radiusM,.001,100)||!finite(densityKgM3,0,100)||!finite(dragCoefficient,0,10)||!finite(liftSlope,0,20)||!finite(maxLiftCoefficient,0,10))throw new RangeError('HYDROS aerodynamic sphere: invalid SI parameters');
 const relative=velocityMps.map((v,i)=>v-windMps[i]),speed=Math.hypot(...relative);
 if(speed<1e-10)return {forceN:[0,0,0],dragN:[0,0,0],liftN:[0,0,0],speedMps:speed,spinRatio:0,relativePowerW:0};
 const axis=cross(angularRadps,relative),axisLength=Math.hypot(...axis);
 const spinRatio=radiusM*axisLength/(speed*speed);
 const dynamic=.5*densityKgM3*Math.PI*radiusM**2*speed**2;
 const cl=Math.min(maxLiftCoefficient,liftSlope*spinRatio);
 const dragN=relative.map(v=>-dynamic*dragCoefficient*v/speed);
 const liftN=axis.map(v=>axisLength>1e-10?dynamic*cl*v/axisLength:0);
 const forceN=dragN.map((v,i)=>v+liftN[i]);
 return {forceN,dragN,liftN,speedMps:speed,spinRatio,relativePowerW:forceN.reduce((sum,v,i)=>sum+v*relative[i],0)};
}
