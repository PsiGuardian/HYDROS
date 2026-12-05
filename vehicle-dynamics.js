// CONFLUENTIA: reciprocal reduced planar/vertical coupling. No clock or store.
import {stepPlanarTransmission} from './transmission.js';
import {compileSuspensionInertiaInterval,settleSuspensionInertia} from './suspension.js';
const requireValue=(ok,msg)=>{if(!ok)throw new RangeError('HYDROS VEHICLE COUPLING: '+msg);};
const finite=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
/** Constant effective contact lever in a small-angle frame. The horizontal
 * contact velocity includes h*tiltRate; the reciprocal generalized moment
 * is h*horizontalForce. Coupled iterations are pure trials from one state. */
export function stepCoupledVehicle(input={}){return stepVehicle(input,false);}
function stepVehicle({planar,vertical,contactLeverM}={},prescribedSupportMotion){
 const p=planar,v=vertical,dt=p?.durationS;
 requireValue(finite(contactLeverM,0,3)&&p&&v&&dt===v.durationS&&p.wheels?.length===4&&v.config?.supports?.length===4&&v.wheelMassKg?.length===4,'configuration');
 const mass=v.sprungMassKg+v.wheelMassKg.reduce((s,x)=>s+x,0);
 requireValue(Number.isFinite(mass)&&Math.abs(p.massKg-mass)<=1e-10*mass,'mass identity');
 requireValue(p.wheels.every((w,i)=>{const a=v.config.supports[i];return w.id===a.id&&w.longM===a.longM&&w.crossM===a.crossM&&w.radiusM===v.tireRadiusM[i];}),'wheel identity');
 requireValue(p.contactFrameVelocityMps===undefined&&(prescribedSupportMotion===true||v.config.supports.every((s,i)=>s.groundHeightM===v.groundHeightsM?.[i])&&v.config.supports.every(s=>s.groundHeightM===v.config.supports[0].groundHeightM)),'fixed horizontal support only');
 const baseLong=v.config.requiredLongMomentNm??0,baseCross=v.config.requiredCrossMomentNm??0;
 let longMoment=0,crossMoment=0,verticalSolves=0,planarSolves=0;
 const refuse=reason=>({version:1,accepted:false,reason});
 const prepared=compileSuspensionInertiaInterval(v);
 for(let iteration=1;iteration<=12;iteration++){
  const r=prepared.solve({requiredLongMomentNm:baseLong-longMoment,requiredCrossMomentNm:baseCross-crossMoment});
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
   return {...a,version:1,verticalState:r.state,supportWorkJ:r.supportWorkJ,supports:r.wheels,contactEvents:r.events,iterations:iteration,verticalSolves,planarSolves,deltaVerticalKineticJ:r.deltaKineticJ,deltaVerticalElasticJ:r.deltaElasticJ,deltaVerticalPotentialJ,dampingLossJ:r.dampingLossJ,contactMomentLongNm:longMoment,contactMomentCrossNm:crossMoment,exchangeResidualJ,residualJ};
  }
  longMoment=nextLong;crossMoment=nextCross;
 }
 return refuse('coupling-residual');
}

/** Reduced reciprocal terrain coupling. sampleHeights(dx,dz,heading) is a pure
 * observation at a displacement from the initial COM and yaw, in start axes.
 * Coordinate-increment discrete gradients account exactly for support work,
 * including yaw. Vertical tire reactions are not full 3D normal forces.
 * All trials restart from the same checkpoint; only the final receipt commits. */
export function stepTerrainVehicle({planar,vertical,contactLeverM,sampleHeights,maxGrade=.15}={}){
 const p=planar,dt=p?.durationS;
 requireValue(typeof sampleHeights==='function'&&finite(maxGrade,.001,.3)&&p?.wheels?.length===4&&p.externalWrench===undefined,'terrain configuration');
 const refuse=reason=>({version:1,accepted:false,reason});
 const observe=q=>{const h=sampleHeights(...q);requireValue(Array.isArray(h)&&h.length===4&&h.every(x=>finite(x,-1e5,1e5)),'terrain observation');return h;};
 const start=observe([0,0,0]),v=vertical&&{...vertical,config:{...vertical.config,supports:vertical.config.supports.map((w,i)=>({...w,groundHeightM:start[i]}))}};
 // A coordinate-increment discrete gradient telescopes even across a facet edge.
 const gradient=q=>{let a=[0,0,0],h=start;const g=[];for(let j=0;j<3;j++){const b=a.slice();b[j]=q[j];const next=observe(b);if(Math.abs(q[j])>1e-9)g.push(next.map((x,i)=>(x-h[i])/q[j]));else {const lo=a.slice(),hi=a.slice();lo[j]-=1e-5;hi[j]+=1e-5;const l=observe(lo),r=observe(hi);g.push(r.map((x,i)=>(x-l[i])/2e-5));}a=b;h=next;}return {g,end:h};};
 let q=[p.state.lateralMps*dt,p.state.speedMps*dt,p.state.yawRateRadS*dt],loads=p.wheels.map(w=>w.normalN),verticalSolves=0,planarSolves=0;
 for(let k=0;k<16;k++){
  const {g,end}=gradient(q);
  if(start.some((_,i)=>Math.hypot(g[0][i],g[1][i])>maxGrade+1e-8||Math.abs(g[2][i])>maxGrade*Math.hypot(p.wheels[i].longM,p.wheels[i].crossM)+1e-6))return refuse('terrain-grade');
  const externalWrench=g.map(row=>-row.reduce((sum,x,i)=>sum+x*loads[i],0));
  const input={...p,externalWrench};
  const r=v?stepVehicle({planar:input,vertical:{...v,groundHeightsM:end},contactLeverM},true):stepPlanarTransmission(input);
  if(!r.accepted)return r;
  planarSolves+=v?r.planarSolves:r.solves;verticalSolves+=r.verticalSolves??0;
  const next=[r.dxM,r.dzM,r.dHeadingRad],actual=observe(next),newLoads=v?r.supports.map(w=>w.midForceN):loads;
  const work=actual.reduce((sum,h,i)=>sum+newLoads[i]*(h-start[i]),0);
  const mismatch=r.externalWorkJ+work,positionError=Math.max(...actual.map((h,i)=>Math.abs(h-end[i])));
  if(Math.abs(mismatch)<=1e-8*Math.max(1,Math.abs(work))&&(!v||positionError<=1e-10&&Math.abs(r.externalWorkJ+r.supportWorkJ)<=1e-8*Math.max(1,Math.abs(work)))){
   return {...r,planarSolves,verticalSolves,terrainIterations:k+1,terrainWorkJ:work,externalWorkJ:v?0:r.externalWorkJ,terrainExchangeResidualJ:mismatch,residualJ:v?r.residualJ-r.externalWorkJ-r.supportWorkJ:r.residualJ};
  }
  q=next;loads=newLoads;
 }
 return refuse('terrain-coupling-residual');
}

/** Explicit terminal reduction on a fixed horizontal support. The planar
 * capture is the existing finite-interval brake/friction solve; the vertical
 * terminal tail is an opt-in bounded approximation, accounted separately.
 * If either fails, return the unchanged full coupled integration path. */
export function stepParkableVehicle({planar,vertical,contactLeverM,restCapture}={}){
 const p=planar,v=vertical,base={planar:{...p,parkingCaptureSpeedMps:0},vertical:v,contactLeverM};
 const ordinary=()=>stepCoupledVehicle(base);
 if(!restCapture||p.driveTorqueNm!==0||p.externalWrench!==undefined||p.externalForceN!==undefined&&p.externalForceN!==0||!p.state.angularRadS.every(x=>x===0)||!Array.isArray(p.brakeTorqueNm)||p.brakeTorqueNm.length!==4||!p.brakeTorqueNm.every(x=>x>0)||!(p.parkingCaptureSpeedMps>0))return ordinary();
 const span=Math.max(...p.wheels.map(w=>Math.hypot(w.crossM,w.longM)));
 if(Math.hypot(p.state.speedMps,p.state.lateralMps)+Math.abs(p.state.yawRateRadS)*span>p.parkingCaptureSpeedMps)return ordinary();
 const ready=settleSuspensionInertia(v,restCapture);if(!ready.accepted)return ordinary();
 const r=stepCoupledVehicle({planar:p,vertical:v,contactLeverM});
 if(!r.accepted||r.state.speedMps!==0||r.state.lateralMps!==0||r.state.yawRateRadS!==0||!r.state.angularRadS.every(x=>x===0))return ordinary();
 const tail=settleSuspensionInertia({...v,state:r.verticalState},restCapture);if(!tail.accepted)return ordinary();
 return {...r,verticalState:tail.state,supports:r.supports.map((w,i)=>({...w,forceAfterN:tail.wheels[i].forceN,suspensionCompressionM:tail.wheels[i].suspensionCompressionM,tireCompressionM:tail.wheels[i].tireCompressionM})),deltaVerticalKineticJ:r.deltaVerticalKineticJ+tail.deltaKineticJ,deltaVerticalElasticJ:r.deltaVerticalElasticJ+tail.deltaElasticJ,deltaVerticalPotentialJ:r.deltaVerticalPotentialJ+tail.deltaLoadPotentialJ,settlingLossJ:tail.settlingLossJ,restCapture:{maxDisplacementM:tail.maxDisplacementM,maxSpeedMps:tail.maxSpeedMps,maxTailDisplacementM:tail.maxTailDisplacementM,maxTailSpeedMps:tail.maxTailSpeedMps,excessJ:tail.excessJ}};
}
