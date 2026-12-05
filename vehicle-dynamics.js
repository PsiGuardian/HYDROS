// CONFLUENTIA: reciprocal reduced planar/vertical coupling. No clock or store.
import {stepPlanarTransmission} from './transmission.js';
import {stepSuspensionInertia} from './suspension.js';
const requireValue=(ok,msg)=>{if(!ok)throw new RangeError('HYDROS VEHICLE COUPLING: '+msg);};
const finite=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
/** Constant effective contact lever in a small-angle frame. The horizontal
 * contact velocity includes h*tiltRate; the reciprocal generalized moment
 * is h*horizontalForce. Coupled iterations are pure trials from one state. */
export function stepCoupledVehicle({planar,vertical,contactLeverM}={}){
 const p=planar,v=vertical,dt=p?.durationS;
 requireValue(finite(contactLeverM,0,3)&&p&&v&&dt===v.durationS&&p.wheels?.length===4&&v.config?.supports?.length===4&&v.wheelMassKg?.length===4,'configuration');
 const mass=v.sprungMassKg+v.wheelMassKg.reduce((s,x)=>s+x,0);
 requireValue(Number.isFinite(mass)&&Math.abs(p.massKg-mass)<=1e-10*mass,'mass identity');
 requireValue(p.wheels.every((w,i)=>{const a=v.config.supports[i];return w.id===a.id&&w.longM===a.longM&&w.crossM===a.crossM&&w.radiusM===v.tireRadiusM[i];}),'wheel identity');
 requireValue(p.contactFrameVelocityMps===undefined&&v.config.supports.every((s,i)=>s.groundHeightM===v.groundHeightsM?.[i])&&v.config.supports.every(s=>s.groundHeightM===v.config.supports[0].groundHeightM),'fixed horizontal support only');
 const baseLong=v.config.requiredLongMomentNm??0,baseCross=v.config.requiredCrossMomentNm??0;
 let longMoment=0,crossMoment=0,verticalSolves=0,planarSolves=0;
 const refuse=reason=>({version:1,accepted:false,reason});
 for(let iteration=1;iteration<=12;iteration++){
  const r=stepSuspensionInertia({...v,config:{...v.config,requiredLongMomentNm:baseLong-longMoment,requiredCrossMomentNm:baseCross-crossMoment}});
  if(!r.accepted)return refuse('vertical:'+r.reason);
  verticalSolves+=r.solves;
  const dLong=r.state.longSlope-v.state.longSlope,dCross=r.state.crossSlope-v.state.crossSlope;
  const a=stepPlanarTransmission({...p,wheels:p.wheels.map((w,i)=>({...w,normalN:r.wheels[i].midForceN})),contactFrameVelocityMps:[contactLeverM*dCross/dt,contactLeverM*dLong/dt]});
  if(!a.accepted)return refuse('planar:'+a.reason);
  planarSolves+=a.solves;
  const h=a.dHeadingRad/2,c=Math.cos(h),s=Math.sin(h);
  const f=a.wheels.reduce((t,w)=>[t[0]+w.forceXN,t[1]+w.forceZN],[0,0]);
  const nextCross=contactLeverM*(c*f[0]-s*f[1]),nextLong=contactLeverM*(s*f[0]+c*f[1]);
  const appliedWorkJ=longMoment*dLong+crossMoment*dCross;
  const exchangeResidualJ=a.contactExchangeJ-appliedWorkJ;
  // Remove the trial moments from the prescribed load potential. The remaining
  // potential is that of gravity and the unchanged base load, not a second credit.
  const deltaVerticalPotentialJ=r.deltaLoadPotentialJ+appliedWorkJ;
  const residualJ=a.residualJ+r.residualJ+exchangeResidualJ;
  if(Math.max(Math.abs(nextCross-crossMoment),Math.abs(nextLong-longMoment))<=1e-8*Math.max(1,Math.abs(nextCross),Math.abs(nextLong))&&Math.abs(exchangeResidualJ)<=1e-8*Math.max(1,Math.abs(a.contactExchangeJ))&&Math.abs(residualJ)<=1e-7*Math.max(1,Math.abs(a.motorWorkJ),Math.abs(a.deltaTranslationJ),Math.abs(r.deltaKineticJ),Math.abs(deltaVerticalPotentialJ))){
   return {...a,version:1,verticalState:r.state,supports:r.wheels,contactEvents:r.events,iterations:iteration,verticalSolves,planarSolves,deltaVerticalKineticJ:r.deltaKineticJ,deltaVerticalElasticJ:r.deltaElasticJ,deltaVerticalPotentialJ,dampingLossJ:r.dampingLossJ,contactMomentLongNm:longMoment,contactMomentCrossNm:crossMoment,exchangeResidualJ,residualJ};
  }
  longMoment=nextLong;crossMoment=nextCross;
 }
 return refuse('coupling-residual');
}
