import {createEventFixture} from './locomotio-event-fixture.js';
import {stabilitasPort as p} from '../locomotio-event.js';
export function createStabilitasFixture({sampleS=.004,actuationSteps=2,floorFriction=1,workUJ=1e8,extensionM=-.06,maxPhaseSamples=Math.round(.48/sampleS),maxRecoveryAttempts=2,lossSamples=Math.ceil(.032/sampleS),maxLateralM=.25,maxHeadingRad=.5,steering=false,perpetuitas=null,rampRad=0}={}){
 const e=createEventFixture({floorFriction,workUJ,sampleS,holdSamples:Math.round(.008/sampleS),maxPhaseSamples});
 if(typeof rampRad!=='number'||!Number.isFinite(rampRad)||Math.abs(rampRad)>.2)throw RangeError('ramp angle');
 if(rampRad!==0){const c=Math.cos(rampRad),sn=Math.sin(rampRad),q=[Math.cos(rampRad/2),0,0,Math.sin(rampRad/2)];for(const b of e.mechanics.bodies){const [x,y,z]=b.positionM;b.positionM=[c*x-sn*y,sn*x+c*y,z];b.orientation=q.slice();}}
 return p.create(e.mechanics,{...e.profile,actuationSteps,extensionM},{headingBodyId:'pelvis',maxLateralM,maxHeadingRad,lossSamples,recoveryHoldSamples:Math.ceil(.012/sampleS),recoveryMaxSamples:Math.ceil(.48/sampleS),maxRecoveryAttempts,...(rampRad!==0?{incline:{maxSlopeRad:.2}}:{}),...(steering?{steering:steering===true?{nominalStrideM:.025,maxBiasM:.01,advanceFraction:.48,headingGainMPerRad:.05,lateralGain:.1,velocityGainS:.005}:steering}:{}),...(perpetuitas?{perpetuitas}:{})});
}
export function runStabilitasFixture(options={},goal=4,maxSamples=1200){
 let s=createStabilitasFixture(options),start=p.observe(s).direction.centreOfMassM,workUJ=0,activationUJ=0,mechanicalWorkUJ=0,maxMomentumResidual=0,maxClosureJ=0,maxLateralM=0,maxHeadingRad=0,transitions=[];
 for(let k=0;k<maxSamples&&s.mode!=='stalled'&&s.event.completedSteps<goal;k++){
  const o=p.step(s),r=o.receipt;s=o.state;workUJ+=r.workUJ;activationUJ+=r.activationUJ;mechanicalWorkUJ+=r.mechanicalWorkUJ;maxMomentumResidual=Math.max(maxMomentumResidual,Math.hypot(...r.momentumResidualKgMps));maxClosureJ=Math.max(maxClosureJ,Math.abs(r.solver.closureJ));maxLateralM=Math.max(maxLateralM,Math.abs(r.direction.lateralOffsetM));maxHeadingRad=Math.max(maxHeadingRad,Math.abs(r.direction.headingRad??Math.PI));if(r.transition)transitions.push({tick:s.event.tick,...r.transition});
 }
 const end=p.observe(s),displacementM=end.direction.centreOfMassM.map((x,i)=>x-start[i]);
 return {state:s,report:{mode:s.mode,reason:s.reason,phase:s.event.phase,completedSteps:s.event.completedSteps,samples:s.event.tick,timeS:s.event.mechanics.timeS,displacementM,workUJ,activationUJ,mechanicalWorkUJ,maxMomentumResidual,maxClosureJ,maxLateralM,maxHeadingRad,recoveryTotal:s.recoveryTotal,joulesPerForwardMetre:displacementM[0]>1e-6?workUJ/1e6/displacementM[0]:null,transitions}};
}
