// CODEX XXXII PRAEVISIO: conditional, exact deadlines on a declared time grid.
// All supplied binary64 values are interpreted as their exact dyadic values.
// No acceleration bound is inferred from sampled trajectories.
import {binary64Ticks} from './residuum.js';
const Q=1n<<1074n;
function req(ok,what){if(!ok)throw new RangeError('HYDROS ANTICIPATIO: '+what);}
function nonnegative(x,what){req(typeof x==='number'&&Number.isFinite(x)&&x>=0,what);return binary64Ticks(x);}

/**
 * Largest grid index k in [0,maxSteps] satisfying the declared error bounds
 * throughout [0,k*stepS]. Position and velocity use a common norm.
 * strictPosition is useful for an exclusion/separation margin: equality
 * is not a certificate of separation.
 */
export function certifyPredictionWindow({
 stepS,maxSteps,positionErrorM,velocityErrorMps,accelerationBoundMps2,
 positionToleranceM,velocityToleranceMps=null,strictPosition=false
}={}){
 const a=nonnegative(accelerationBoundMps2,'accelerationBoundMps2');
 return certifyWindow({stepS,maxSteps,positionErrorM,velocityErrorMps,positionToleranceM,velocityToleranceMps,strictPosition},a,Q);
}
function certifyWindow({
 stepS,maxSteps,positionErrorM,velocityErrorMps,positionToleranceM,velocityToleranceMps=null,strictPosition=false
}, accelerationNumerator,accelerationDenominator){
 req(typeof stepS==='number'&&Number.isFinite(stepS)&&stepS>0,'positive finite stepS');
 req(Number.isSafeInteger(maxSteps)&&maxSteps>=0&&maxSteps<=1_000_000_000,'maxSteps 0..1e9');
 req(typeof strictPosition==='boolean','strictPosition');
 const dt=binary64Ticks(stepS), ex=nonnegative(positionErrorM,'positionErrorM'),
 ev=nonnegative(velocityErrorMps,'velocityErrorMps'),
 px=nonnegative(positionToleranceM,'positionToleranceM'),
 pv=velocityToleranceMps===null?null:nonnegative(velocityToleranceMps,'velocityToleranceMps');
 // Compare after multiplying by positive common denominators.
 // Acceleration is a nonnegative rational in SI units.
 const verdict=k=>{
  const t=BigInt(k)*dt;
  const x=(2n*(ex-px)*Q+2n*ev*t)*accelerationDenominator+accelerationNumerator*t*t;
  const v=pv===null?null:(ev-pv)*accelerationDenominator+accelerationNumerator*t;
  return {position:strictPosition?x<0n:x<=0n,velocity:v===null||v<=0n};
 };
 const passes=k=>{const r=verdict(k);return r.position&&r.velocity;};
 if(!passes(0))return {version:1,status:'initial-bound-failed',lastCertifiedStep:null,
  firstUncertifiedStep:0,checksAtFirstUncertifiedStep:verdict(0),stepS,maxSteps,elapsedTimeTicks:null,
  timeTickExponent:-1074};
 let lo=0,hi=maxSteps;
 while(lo<hi){const mid=lo+Math.ceil((hi-lo)/2);if(passes(mid))lo=mid;else hi=mid-1;}
 const next=lo<maxSteps?lo+1:null;
 return {version:1,status:next===null?'horizon-covered':'reevaluate-before-next-step',
  lastCertifiedStep:lo,firstUncertifiedStep:next,checksAtFirstUncertifiedStep:next===null?null:verdict(next),
  stepS,maxSteps,elapsedTimeTicks:(BigInt(lo)*dt).toString(),timeTickExponent:-1074};
}

/** Separation of two objects, conditional on a supplied lower initial
 * clearance and bounds on relative speed and acceleration in a common norm.
 * A failed certificate is NOT a collision prediction.
 */
export function certifySeparationWindow({
 stepS,maxSteps,initialClearanceLowerM,relativeSpeedUpperMps,relativeAccelerationUpperMps2
}={}){
 return certifyPredictionWindow({stepS,maxSteps,positionErrorM:0,
  velocityErrorMps:relativeSpeedUpperMps,accelerationBoundMps2:relativeAccelerationUpperMps2,
  positionToleranceM:initialClearanceLowerM,strictPosition:true});
}

// Two fixed positive masses, translation only, no impulses. The force bounds
// are on TOTAL net force on each body throughout the declared interval;
// actuator limits alone do not suffice. The initial deformation upper and
// capacity lower must bound the same norm in metres throughout this interval.
// Exact on supplied binary64 bounds, conditional on their physical validity.
export function certifyTranslationalForceWindow({
 massALowerKg,massBLowerKg,netForceAUpperN,netForceBUpperN,
 initialDeformationUpperM,relativeSpeedUpperMps,deformationCapacityLowerM,
 stepS,maxSteps
}={}){
 const ma=nonnegative(massALowerKg,'massALowerKg'),mb=nonnegative(massBLowerKg,'massBLowerKg');
 req(ma>0n&&mb>0n,'positive mass lower bounds');
 const fa=nonnegative(netForceAUpperN,'netForceAUpperN'),fb=nonnegative(netForceBUpperN,'netForceBUpperN');
 const an=fa*mb+fb*ma,ad=ma*mb;
 const result=certifyWindow({stepS,maxSteps,positionErrorM:initialDeformationUpperM,
  velocityErrorMps:relativeSpeedUpperMps,positionToleranceM:deformationCapacityLowerM,
  strictPosition:true},an,ad);
 let a=an,b=ad;while(b!==0n){const t=a%b;a=b;b=t;}
 return {...result,relativeAccelerationUpperRationalMps2:[(an/a).toString(),(ad/a).toString()],
  assumptions:'constant positive masses, translation, continuous bounded total net forces, no impulses, declared deformation capacity lower bound throughout horizon; not a rupture prediction'};
}
