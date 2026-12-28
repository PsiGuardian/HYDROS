// Scalar-compartment v1: exact well-mixed open-volume balance in SI.
// Host prescribes constant source, exterior concentration, balanced volumetric
// exchange and first-order loss for this interval. No airflow or pressure solver.
const nn=x=>Number.isFinite(x)&&x>=0;
export function advanceScalarCompartment({massKg,volumeM3,emissionKgS,exchangeM3S,exteriorKgM3,decayPerS,durationS}={}){
 if(![massKg,volumeM3,emissionKgS,exchangeM3S,exteriorKgM3,decayPerS,durationS].every(nn)||volumeM3===0)throw RangeError('HYDROS scalar compartment: invalid SI parameters');
 const vent=exchangeM3S/volumeM3,k=vent+decayPerS,x=k*durationS,inRate=exchangeM3S*exteriorKgM3,source=emissionKgS+inRate;
 if(![vent,k,x,inRate,source].every(nn))throw RangeError('HYDROS scalar compartment: rate overflow');
 // phi = integral exp(-kt) dt; psi = integral phi(t) dt.
 // Taylor evaluation near zero avoids subtracting nearly equal durations.
 const phi=x===0?durationS:-Math.expm1(-x)/k;
 const psi=x<1e-4?durationS*durationS*(.5-x/6+x*x/24-x*x*x/120):(durationS-phi)/k;
 const integral=massKg*phi+source*psi;
 const remainingMassKg=massKg*Math.exp(-x)+source*phi;
 const emittedKg=emissionKgS*durationS,incomingKg=inRate*durationS,exhaustedKg=vent*integral,decayedKg=decayPerS*integral;
 const concentrationKgM3=remainingMassKg/volumeM3,residualKg=massKg+emittedKg+incomingKg-remainingMassKg-exhaustedKg-decayedKg;
 if(![remainingMassKg,emittedKg,incomingKg,exhaustedKg,decayedKg,concentrationKgM3].every(nn)||!Number.isFinite(residualKg))throw RangeError('HYDROS scalar compartment: numeric range');
 return {remainingMassKg,concentrationKgM3,emittedKg,incomingKg,exhaustedKg,decayedKg,residualKg};
}
