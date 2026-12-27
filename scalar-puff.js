// Free-space Gaussian scalar pulse in SI. No walls or ground boundary conditions.
const vec=v=>Array.isArray(v)&&v.length===3&&v.every(Number.isFinite);
export function sampleScalarPuff({originM,pointM,windMps,ageS,massKg,varianceM2,diffusivityM2s,decayPerS}){
 if(![originM,pointM,windMps].every(vec)||![ageS,massKg,diffusivityM2s,decayPerS].every(x=>Number.isFinite(x)&&x>=0)||!Number.isFinite(varianceM2)||varianceM2<=0)throw new RangeError('HYDROS scalar puff: invalid SI parameters');
 const variance=varianceM2+2*diffusivityM2s*ageS,mass=massKg*Math.exp(-decayPerS*ageS);
 const distance2=pointM.reduce((s,x,i)=>s+(x-originM[i]-windMps[i]*ageS)**2,0);
 const concentrationKgM3=mass*Math.exp(-distance2/(2*variance))/(2*Math.PI*variance)**1.5;
 if(!Number.isFinite(variance)||!Number.isFinite(concentrationKgM3))throw new RangeError('HYDROS scalar puff: overflow');
 return {concentrationKgM3,remainingMassKg:mass,varianceM2:variance};
}
