import {createBilateralFixture} from './locomotio-fixture.js';
import {eventLocomotioPort as p} from '../locomotio-event.js';
export function createEventFixture({floorFriction=1,workUJ=1e8,sampleS=.004,holdSamples=2,maxPhaseSamples=120}={}){
 const m=createBilateralFixture({floorFriction,workUJ}).mechanics;
 const legs=[0,1].map(i=>({footId:'foot'+i,advance:{jointId:'hip'+i,kp:1000,kd:30,activationCostW:.1},lift:{jointId:'leg'+i,kp:1800,kd:65,activationCostW:.1}}));
 return p.create(m,{floorId:'floor',feet:['foot0','foot1'],legs,sampleS,actuationSteps:2,iterations:48,skinM:.001,holdSamples,maxPhaseSamples,strideM:.025,extensionM:-.045,retractionM:-.001,preloadM:-.025,advanceThresholdM:.012,settleToleranceM:.01,liftClearanceM:.004,advanceClearanceM:.002,landClearanceM:.001,unloadN:2,supportN:5,unloadSupportN:25,landingN:10});
}
export function runEventFixture(options={},completedSteps=4,maxSamples=1000){
 let s=createEventFixture(options),start=null,end=null,workUJ=0,activationUJ=0,mechanicalWorkUJ=0,maxMomentumResidual=0,maxClosureJ=0,maxClearanceM=[0,0],transitions=[],landings=[],supportWitnesses=[];
 for(let k=0;k<maxSamples&&s.status==='running'&&s.completedSteps<completedSteps;k++){
  const o=p.step(s),r=o.receipt;s=o.state;start??=r.before;end=r.after;workUJ+=r.workUJ;activationUJ+=r.activationUJ;mechanicalWorkUJ+=r.mechanicalWorkUJ;maxMomentumResidual=Math.max(maxMomentumResidual,Math.hypot(...r.momentumResidualKgMps));maxClosureJ=Math.max(maxClosureJ,Math.abs(r.solver.closureJ));r.feet.forEach((f,i)=>maxClearanceM[i]=Math.max(maxClearanceM[i],f.clearanceM));
  if(r.transition){const w={tick:r.tick,...r.transition,feet:r.feet,centreOfMassM:r.after.centreOfMassM};transitions.push(w);if(r.transition.completedStep)landings.push({...w,jointCoordinates:p.observe(s).joints.map(j=>j.displacementM),momentumKgMps:r.after.momentumKgMps});}
 }
 return {state:s,report:{status:s.status,phase:s.phase,completedSteps:s.completedSteps,samples:s.tick,timeS:s.mechanics.timeS,displacementM:end?end.centreOfMassM.map((x,i)=>x-start.centreOfMassM[i]):[0,0,0],workUJ,activationUJ,mechanicalWorkUJ,maxMomentumResidual,maxClosureJ,maxClearanceM,transitions,landings}};
}
