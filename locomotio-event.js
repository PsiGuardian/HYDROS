// LOCOMOTIO II: event-gated bilateral gait on a finite horizontal box support.
// Experimental controller only; native mechanics retains all pose and work authority.
import {cinematicaPort as cin} from './cinematica.js';
import {mixedRigidEnvelope,mixedRigidProjection} from './rigid-contact.js';
import {advanceLocomotioSample} from './locomotio.js';
import {adaptResponse,validateAdaptResponse} from './adaptatio.js';
import {optimumStep,validateOptimum} from './optimum.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS LOCOMOTIO EVENT: '+m)};
const num=(x,l,h)=>typeof x==='number'&&Number.isFinite(x)&&x>=l&&x<=h;
const integer=(x,l,h)=>Number.isInteger(x)&&x>=l&&x<=h;
const copy=x=>JSON.parse(JSON.stringify(x));
const phases=['support','unload','lift','advance','land','settle'];
const dot3=(a,b)=>a.reduce((n,x,i)=>n+x*b[i],0);
function rampAxes(floor){const q=floor.orientation,a=2*Math.atan2(q[3],q[0]);return {u:[Math.cos(a),Math.sin(a),0],n:[-Math.sin(a),Math.cos(a),0],w:[0,0,1]};}
function validate(s,incline=null){
 req(s?.version===2&&integer(s.tick,0,1e9)&&integer(s.completedSteps,0,s.tick)&&integer(s.swing,0,1)&&s.swing===s.completedSteps%2&&phases.includes(s.phase)&&integer(s.phaseSamples,0,s.tick)&&integer(s.witnessSamples,0,s.phaseSamples)&&['running','stalled'].includes(s.status),'state');
 const p=s.profile,m=s.mechanics;req(m?.version===8&&p,'mechanics');
 const obs=cin.observe(m),ids=new Map(m.bodies.map(b=>[b.id,b])),fixed=m.bodies.filter(b=>b.fixed),floor=ids.get(p.floorId);
 req(fixed.length===1&&floor?.fixed&&floor.shape.kind==='box'&&(incline?Math.abs(floor.orientation[1])<1e-10&&Math.abs(floor.orientation[2])<1e-10:Math.abs(floor.orientation[0])===1&&floor.orientation.slice(1).every(x=>x===0)),'one finite box support');
 if(incline){req(num(incline.maxSlopeRad,.001,.2)&&rampAxes(floor).n[1]>=Math.cos(incline.maxSlopeRad)-1e-12,'ramp slope bound');}
 req(m.gravityMps2[0]===0&&m.gravityMps2[1]<0&&m.gravityMps2[2]===0,'vertical gravity');
 req(obs.joints.every(j=>!ids.get(j.a).fixed&&!ids.get(j.b).fixed)&&obs.grips.every(g=>g.status!=='active'||!ids.get(g.a).fixed&&!ids.get(g.b).fixed),'fixed attachment unsupported');
 req(num(p.sampleS,1e-5,.05)&&integer(p.actuationSteps,1,16)&&p.sampleS/p.actuationSteps>=1e-6&&integer(p.iterations,1,64)&&num(p.skinM,1e-6,.001)&&integer(p.holdSamples,1,16)&&integer(p.maxPhaseSamples,p.holdSamples,2048),'sample options');
 req(Array.isArray(p.legs)&&p.legs.length===2&&Array.isArray(p.feet)&&p.feet.length===2&&new Set(p.feet).size===2&&p.legs.every((l,i)=>l.footId===p.feet[i]&&ids.has(l.footId)&&!ids.get(l.footId).fixed),'legs');
 req(num(p.strideM,.001,.1)&&num(p.extensionM,-.1,-.002)&&num(p.retractionM,p.extensionM+.001,0)&&num(p.preloadM,p.extensionM,p.retractionM)&&num(p.advanceThresholdM,.001,p.strideM)&&num(p.settleToleranceM,.0001,p.strideM)&&num(p.liftClearanceM,.0001,.05)&&num(p.advanceClearanceM,.0001,p.liftClearanceM)&&num(p.landClearanceM,0,p.advanceClearanceM)&&num(p.unloadN,0,1e6)&&num(p.supportN,p.unloadN+1e-6,1e6)&&num(p.unloadSupportN,p.supportN,1e6)&&num(p.landingN,p.supportN,1e6),'thresholds');
 const trackIds=p.legs.flatMap(l=>[l.advance.jointId,l.lift.jointId]);req(new Set(trackIds).size===4,'distinct motors');
 for(const l of p.legs)for(const kind of ['advance','lift']){
  const t=l[kind],j=obs.joints.find(j=>j.id===t.jointId),a=ids.get(j?.a),b=ids.get(j?.b);
  req(j?.kind==='slider'&&j.maxMotorEffort>0&&a&&b&&(kind==='advance'?j.min<=-p.strideM&&j.max>=p.strideM:j.b===l.footId&&j.min<=p.extensionM&&j.max>=p.retractionM),'slider track');
  // Axes are COM-local; validate world alignment on creation, observe drift subsequently.
  if(s.tick===0){const ax=rampAxes(floor);req(dot3(j.axisWorld,kind==='advance'?ax.u:ax.n)>1-1e-8,'initial slider axis');}
  req(num(t.kp,0,1e8)&&num(t.kd,0,1e8)&&num(t.activationCostW,0,1e6)&&num(t.coactivation??0,0,.5),'feedback gains');
 }
 return {obs,ids,floor};
}
export function createEventLocomotio(mechanics,profile){
 const s=copy({version:2,tick:0,completedSteps:0,swing:0,phase:'support',phaseSamples:0,witnessSamples:0,status:'running',mechanics,profile});validate(s);return s;
}
function targets(s){
 const p=s.profile,forward=['advance','land','settle'].includes(s.phase),raised=['unload','lift','advance'].includes(s.phase);
 return p.legs.flatMap((l,i)=>[{...l.advance,target:forward?(i===s.swing?p.strideM:-p.strideM):s.completedSteps===0?0:(i===s.swing?-p.strideM:p.strideM)},{...l.lift,target:raised&&i===s.swing?p.retractionM:p.extensionM}]);
}
export function eventLocomotioCommands(s){validate(s);req(s.status==='running','controller stalled');return targets(s).map(t=>({...cin.feedback(s.mechanics,t),target:t.target}));}
function footClearances(s,p,floor){
 if(Math.abs(floor.orientation[3])>1e-12){
  const {u,n,w}=rampAxes(floor);
  return p.feet.map(id=>{const b=s.bodies.find(b=>b.id===id);
   for(const [v,k] of [[u,0],[w,2]]){const r=mixedRigidProjection(b,v),c=dot3(v,floor.positionM);req(r.minM>=c-floor.shape.halfM[k]&&r.maxM<=c+floor.shape.halfM[k],'foot outside ramp');}
   return mixedRigidProjection(b,n).minM-dot3(n,floor.positionM)-floor.shape.halfM[1];
  });
 }
 const top=floor.positionM[1]+floor.shape.halfM[1];
 return p.feet.map(id=>{const b=s.bodies.find(b=>b.id===id),h=mixedRigidEnvelope(b);req([0,2].every(k=>Math.abs(b.positionM[k]-floor.positionM[k])+h[k]<=floor.shape.halfM[k]),'foot outside finite support');return b.positionM[1]-h[1]-top;});
}
function witness(s,receipt,obs,clear){
 const p=s.profile,i=s.swing,o=1-i,load=receipt.feet.map(f=>f.meanVerticalReactionN),q=(i,k)=>obs.joints.find(j=>j.id===p.legs[i][k].jointId).displacementM;
 const supported=load[o]>p.supportN,unloaded=load[i]<p.unloadN,both=load.every(x=>x>p.supportN);
 if(s.phase==='support')return both&&[0,1].every(i=>q(i,'lift')<p.preloadM);
 if(s.phase==='unload')return unloaded&&load[o]>p.unloadSupportN;
 if(s.phase==='lift')return supported&&unloaded&&clear[i]>p.liftClearanceM;
 if(s.phase==='advance')return supported&&unloaded&&clear[i]>p.advanceClearanceM&&q(i,'advance')>p.advanceThresholdM;
 if(s.phase==='land')return supported&&load[i]>p.landingN&&clear[i]<p.landClearanceM;
 return both&&Math.abs(q(i,'advance')-p.strideM)<p.settleToleranceM&&Math.abs(q(o,'advance')+p.strideM)<p.settleToleranceM;
}
export function stepEventLocomotio(s){
 const {floor}=validate(s);req(s.status==='running'&&s.tick<1e9,'controller stalled or tick cap');
 const p=s.profile,commands=eventLocomotioCommands(s),o=advanceLocomotioSample(s.mechanics,p,commands),obs=cin.observe(o.mechanics),clear=footClearances(o.mechanics,p,floor);
 const met=witness(s,o.receipt,obs,clear),count=met?s.witnessSamples+1:0,elapsed=s.phaseSamples+1;
 let next={...s,mechanics:o.mechanics,tick:s.tick+1,phaseSamples:elapsed,witnessSamples:count},transition=null;
 if(count>=p.holdSamples){
  const done=s.phase==='settle',phase=done?'unload':phases[phases.indexOf(s.phase)+1];transition={from:s.phase,to:phase,swingFootId:p.feet[s.swing],witnessSamples:count,completedStep:done};
  next={...next,phase,phaseSamples:0,witnessSamples:0,completedSteps:s.completedSteps+(done?1:0),swing:done?1-s.swing:s.swing};
 }else if(elapsed>=p.maxPhaseSamples){next.status='stalled';transition={from:s.phase,to:null,reason:'phase-timeout',swingFootId:p.feet[s.swing],completedStep:false};}
 const receipt={...o.receipt,tick:s.tick,phase:s.phase,swingFootId:p.feet[s.swing],feet:o.receipt.feet.map((f,i)=>({...f,clearanceM:clear[i]})),witnessMet:met,witnessSamples:count,transition};
 validate(next);return copy({state:next,receipt});
}
export function observeEventLocomotio(s){return observeEventCore(s);}
function observeEventCore(s,incline=null){const {obs,floor}=validate(s,incline);return copy({version:2,tick:s.tick,phase:s.phase,status:s.status,swingFootId:s.profile.feet[s.swing],completedSteps:s.completedSteps,phaseSamples:s.phaseSamples,witnessSamples:s.witnessSamples,physicalTimeS:s.mechanics.timeS,feet:s.profile.feet.map((id,i)=>({id,clearanceM:footClearances(s.mechanics,s.profile,floor)[i]})),joints:obs.joints,actuators:obs.actuators});}
export const eventLocomotioPort=Object.freeze({version:2,create:createEventLocomotio,commands:eventLocomotioCommands,step:stepEventLocomotio,observe:observeEventLocomotio});

// STABILITAS: opt-in v3 controller around the unchanged v2 event profile.
// The nested native event snapshot is the sole mechanical state.
function direction(s){
 const b=s.event.mechanics.bodies.find(b=>b.id===s.config.headingBodyId),q=b.orientation;
 const x=1-2*(q[2]**2+q[3]**2),z=2*(q[1]*q[3]-q[0]*q[2]);
 const mobile=s.event.mechanics.bodies.filter(b=>!b.fixed),mass=mobile.reduce((n,b)=>n+b.massKg,0);
 const com=[0,1,2].map(i=>mobile.reduce((n,b)=>n+b.massKg*b.positionM[i],0)/mass);
 const lateralVelocityMps=mobile.reduce((n,b)=>n+b.massKg*b.velocityMps[2],0)/mass;
 const headingRad=Math.hypot(x,z)>1e-8?Math.atan2(z,x):null;
 if(s.navigationFrame){
  const f=s.navigationFrame,a=f.headingRad,n=[-Math.sin(a),0,Math.cos(a)],v=mobile.reduce((n,b)=>n+b.massKg*b.velocityMps[0],0)/mass;
  const relative=headingRad===null?null:Math.atan2(Math.sin(headingRad-a),Math.cos(headingRad-a));
  return {centreOfMassM:com,lateralOffsetM:dot3(com.map((x,i)=>x-f.originM[i]),n),lateralVelocityMps:v*n[0]+lateralVelocityMps*n[2],headingRad:relative,worldHeadingRad:headingRad,worldLateralVelocityMps:lateralVelocityMps,forwardVelocityMps:v*Math.cos(a)+lateralVelocityMps*Math.sin(a)};
 }
 return {centreOfMassM:com,lateralOffsetM:com[2]-s.originM[2],lateralVelocityMps,headingRad};
}
function validateStabilitas(s){
 req(s?.version===3&&s.event?.version===2&&['gait','recovering','stalled'].includes(s.mode),'stabilitas state');
 const data=validate(s.event,s.config?.incline??null),p=s.event.profile,c=s.config;
 if(s.navigationFrame){const f=s.navigationFrame;req(num(f.headingRad,-Math.PI,Math.PI)&&Array.isArray(f.originM)&&f.originM.length===3&&f.originM.every(Number.isFinite)&&c.homoeostasis&&!c.homoeostasis.directio&&!c.incline,'navigation frame');}
 req(c&&data.ids.has(c.headingBodyId)&&!data.ids.get(c.headingBodyId).fixed&&num(c.maxLateralM,.001,100)&&num(c.maxHeadingRad,.001,Math.PI)&&integer(c.lossSamples,1,2048)&&integer(c.recoveryHoldSamples,1,2048)&&integer(c.recoveryMaxSamples,c.recoveryHoldSamples,2048)&&integer(c.maxRecoveryAttempts,0,8),'stabilitas config');
 req(Array.isArray(s.originM)&&s.originM.length===3&&s.originM.every(x=>Number.isFinite(x))&&Array.isArray(s.contactLatch)&&s.contactLatch.length===2&&s.contactLatch.every(x=>['unknown','loaded','unloaded'].includes(x))&&Array.isArray(s.clearLatch)&&s.clearLatch.length===2&&s.clearLatch.every(x=>typeof x==='boolean'),'observations');
 req(integer(s.lossCount,0,s.event.tick)&&integer(s.recoverySamples,0,s.event.tick)&&integer(s.recoveryWitness,0,s.recoverySamples)&&integer(s.attempts,0,c.maxRecoveryAttempts)&&integer(s.recoveryTotal,s.attempts,s.event.tick),'counters');
 req(Array.isArray(s.holdHipM)&&s.holdHipM.length===2&&s.holdHipM.every((q,i)=>{const j=data.obs.joints.find(j=>j.id===p.legs[i].advance.jointId);return num(q,j.min,j.max);}), 'hold coordinates');
 if(c.steering){
  const k=c.steering;req(num(k.nominalStrideM,.002,.1)&&num(k.maxBiasM,0,k.nominalStrideM-.001)&&num(k.advanceFraction,.01,1)&&num(k.headingGainMPerRad,0,10)&&num(k.lateralGain,0,100)&&num(k.velocityGainS,0,10),'steering gains');
  const lo=k.nominalStrideM-k.maxBiasM,hi=k.nominalStrideM+k.maxBiasM;
  req(lo*k.advanceFraction>=.001&&hi<=.1&&p.settleToleranceM<=lo&&num(p.strideM,lo-1e-12,hi+1e-12)&&Math.abs(p.advanceThresholdM-p.strideM*k.advanceFraction)<1e-10,'steering stride range');
  req(p.legs.every(l=>{const j=data.obs.joints.find(j=>j.id===l.advance.jointId);return j.min<=-hi&&j.max>=hi;}),'steering joint range');
  if(s.event.tick===0)req(data.ids.get(p.feet[0]).positionM[2]<data.ids.get(p.feet[1]).positionM[2],'steering foot order');
 }
 if(c.perpetuitas){
  const k=c.perpetuitas;req(c.steering&&num(k.strideRateMps,.001,10)&&num(k.supportGainMPerN,0,.01)&&num(k.supportMaxOffsetM,0,.02)&&num(k.anticipationS,0,1)&&num(k.recoveryFraction,.5,1),'perpetuitas config');
  req(p.legs.every(l=>{const j=data.obs.joints.find(j=>j.id===l.lift.jointId);return j.min<=p.extensionM-k.supportMaxOffsetM&&j.max>=p.extensionM+k.supportMaxOffsetM;}),'support correction range');
  req(p.extensionM+k.supportMaxOffsetM<p.retractionM,'support vs lift target');
 }
 if(c.homoeostasis){
  const k=c.homoeostasis;
  req(!c.incline&&num(k.captureGain,0,10)&&num(k.transferGain,0,10)&&num(k.headingGain,0,10)&&num(k.maxLateralTargetM,.001,.1)&&num(k.maxYawRad,.001,.5)&&Array.isArray(k.legs)&&k.legs.length===2,'homoeostasis config');
  if(k.aequilibrium)req(num(k.aequilibrium.stanceYawScale,0,1),'aequilibrium config');
  if(k.cohaerentia){const h=k.cohaerentia;req(k.aequilibrium&&integer(h.minIterations,1,64)&&integer(h.maxIterations,h.minIterations,64)&&num(h.warningFraction,.01,1)&&num(h.pathGain,0,10)&&num(h.recoveryFraction,.5,1)&&num(h.anticipationS,0,1),'cohaerentia config');}
  if(k.directio){const q=k.directio;req(k.aequilibrium&&num(q.swingGain,0,10)&&num(q.stanceGain,0,10)&&num(q.rollGain,0,10)&&num(q.yawMomentumGain,0,10)&&typeof q.decoupleStride==='boolean','directio config');}
  if(k.concordia){const q=k.concordia;req(k.directio&&num(q.pressureGain,0,10)&&num(q.maxPressureOffsetM,0,.03)&&num(q.effortFraction,.5,1)&&num(q.coactivationScale,0,1)&&num(q.momentumWeight,0,1),'concordia config');
   req(s.pressureXZ===undefined||s.pressureXZ===null||Array.isArray(s.pressureXZ)&&s.pressureXZ.length===2&&s.pressureXZ.every(Number.isFinite),'concordia pressure snapshot');
  }
  if(k.adaptatio){const q=k.adaptatio;
   req(k.concordia&&num(q.minScale,.25,1)&&num(q.responseTimeS,.01,10)&&num(q.adjustRatePerS,0,10)&&num(q.minEffort,.001,100)&&num(q.deadband,0,100),'adaptatio config');
   const ids=k.legs.flatMap(l=>[l.lateral.jointId,l.yaw.jointId]);
   req(s.adaptatio===undefined||Array.isArray(s.adaptatio)&&s.adaptatio.length===ids.length&&s.adaptatio.every((r,i)=>r.jointId===ids[i]&&validateAdaptResponse(r,q)&&integer(r.swing,0,1)&&phases.includes(r.phase)&&['gait','recovering','stalled'].includes(r.mode)&&typeof r.contact==='string'),'adaptatio snapshot');
  }
  if(k.optimum){const q=k.optimum;req(k.concordia&&!k.adaptatio&&Array.isArray(q.scales)&&q.scales.length>=1&&q.scales.length<=8&&q.scales[0]===1&&new Set(q.scales).size===q.scales.length&&q.scales.every(x=>num(x,.5,1))&&num(q.driftWeight,0,1e4)&&num(q.maxDriftFraction,.1,.9)&&num(q.minForwardM,.001,.1)&&integer(q.trialsPerCandidate,1,8),'optimum config');
   req(s.optimum===undefined||validateOptimum(s.optimum,q),'optimum snapshot');
  }
  const used=new Set(p.legs.flatMap(l=>[l.advance.jointId,l.lift.jointId]));
  for(const l of k.legs)for(const kind of ['lateral','yaw']){
   const t=l?.[kind],j=data.obs.joints.find(j=>j.id===t?.jointId),bound=kind==='lateral'?k.maxLateralTargetM:k.maxYawRad;
   req(j&&!used.has(j.id)&&j.kind===(kind==='lateral'?'slider':'hinge')&&j.maxMotorEffort>0&&j.min<=-bound&&j.max>=bound,'homoeostasis native track');
   used.add(j.id);
   if(s.event.tick===0)req(dot3(j.axisWorld,kind==='lateral'?[0,0,1]:[0,1,0])>1-1e-8,'homoeostasis initial axis');
   req(num(t.kp,0,1e8)&&num(t.kd,0,1e8)&&num(t.activationCostW,0,1e6)&&num(t.coactivation??0,0,.5),'homoeostasis feedback');
  }
 }
 req((s.mode==='stalled')===(s.event.status==='stalled'),'status agreement');
 req(s.lastFeet===null||Array.isArray(s.lastFeet)&&s.lastFeet.length===2&&s.lastFeet.every((f,i)=>f.id===p.feet[i]&&Number.isFinite(f.meanVerticalReactionN)&&Number.isFinite(f.clearanceM)),'last feet');
 return data;
}
export function createStabilitas(mechanics,profile,config){
 const event=config?.incline?copy({version:2,tick:0,completedSteps:0,swing:0,phase:'support',phaseSamples:0,witnessSamples:0,status:'running',mechanics,profile}):createEventLocomotio(mechanics,profile),s={version:3,event,config:copy(config),mode:'gait',originM:[0,0,0],holdHipM:[0,0],contactLatch:['unknown','unknown'],clearLatch:[false,false],lossCount:0,recoverySamples:0,recoveryWitness:0,attempts:0,recoveryTotal:0,lastFeet:null,reason:null};
 validateStabilitas(s);s.originM=direction(s).centreOfMassM;return copy(s);
}
function observedHips(s,obs){return s.event.profile.legs.map(l=>{const j=obs.joints.find(j=>j.id===l.advance.jointId);return Math.max(j.min,Math.min(j.max,j.displacementM));});}
const clamp=(x,lo,hi)=>Math.max(lo,Math.min(hi,x));
// Update the current stride continuously until the landing phase, then freeze
// it for the original geometric/force witnesses. No body state is modified.
function continuousProfile(s){
 const p=s.event.profile,c=s.config,k=c.perpetuitas;
 if(c.homoeostasis?.directio?.decoupleStride||s.navigationFrame)return p;
 if(!k||s.navigationHold||s.mode!=='gait'||!['unload','lift','advance'].includes(s.event.phase))return p;
 const d=direction(s);if(d.headingRad===null)return p;
 const g=c.steering,raw=g.headingGainMPerRad*(d.headingRad-(s.navigationHeadingRad??0))+g.lateralGain*(d.lateralOffsetM+k.anticipationS*d.lateralVelocityMps)+g.velocityGainS*d.lateralVelocityMps;
 const desired=g.nominalStrideM+(s.event.swing===0?1:-1)*clamp(raw,-g.maxBiasM,g.maxBiasM);
 const step=k.strideRateMps*p.sampleS,stride=clamp(desired,p.strideM-step,p.strideM+step);
 return {...p,strideM:stride,advanceThresholdM:stride*g.advanceFraction};
}
function supportTarget(s,i,raised){
 const p=s.event.profile,k=s.config.perpetuitas;if(raised)return p.retractionM;
 if(!k||!s.lastFeet||k.supportGainMPerN===0)return p.extensionM;
 const load=s.lastFeet.map(f=>Math.max(0,f.meanVerticalReactionN)),both=s.navigationHold||s.mode==='recovering'||['support','land','settle'].includes(s.event.phase);
 const goal=both?(load[0]+load[1])*.5:p.unloadSupportN;
 const offset=clamp(k.supportGainMPerN*(load[i]-goal),-k.supportMaxOffsetM,k.supportMaxOffsetM);
 // Underloaded stance leg extends; loaded leg yields only in double support.
 return p.extensionM+(both?offset:Math.min(0,offset));
}
// Experimental lateral and yaw tracks; only native motor targets are emitted.
// Support geometry is a native observation, not an imposed balance constraint.
function aequilibriumSupport(s){
 const e=s.event,p=e.profile,feet=s.lastFeet;
 const ids=feet?p.feet.filter((id,i)=>feet[i].meanVerticalReactionN>p.supportN):p.feet;
 if(!ids.length)return {supportHullXZ:[],captureMarginM:null,captureXZ:null};
 const b=cin.balance(e.mechanics,{bodyIds:ids,supportIds:[p.floorId]});
 const d=direction(s),floor=e.mechanics.bodies.find(x=>x.id===p.floorId),height=Math.max(.05,d.centreOfMassM[1]-floor.positionM[1]-floor.shape.halfM[1]);
 const mobile=e.mechanics.bodies.filter(x=>!x.fixed),mass=mobile.reduce((a,x)=>a+x.massKg,0);
 const vx=mobile.reduce((a,x)=>a+x.massKg*x.velocityMps[0],0)/mass,omega=Math.sqrt(-e.mechanics.gravityMps2[1]/height);
 const q=[d.centreOfMassM[0]+vx/omega,d.centreOfMassM[2]+(d.worldLateralVelocityMps??d.lateralVelocityMps)/omega],h=b.supportHullXZ;
 const margin=h.length<3?null:Math.min(...h.map((a,i)=>{const z=h[(i+1)%h.length],dx=z[0]-a[0],dz=z[1]-a[1];return (dx*(q[1]-a[1])-dz*(q[0]-a[0]))/Math.hypot(dx,dz);}));
 return {supportHullXZ:h,captureMarginM:margin,captureXZ:q};
}
// Whole-body angular momentum about the instantaneous COM, in world axes.
function directioObservation(s){
 const m=s.event.mechanics,d=direction(s),bs=m.bodies.filter(b=>!b.fixed),mass=bs.reduce((n,b)=>n+b.massKg,0);
 const L=[0,0,0];for(const b of bs){
  const r=b.positionM.map((x,i)=>x-d.centreOfMassM[i]),v=b.velocityMps;
  const orbital=[r[1]*v[2]-r[2]*v[1],r[2]*v[0]-r[0]*v[2],r[0]*v[1]-r[1]*v[0]];
  for(let i=0;i<3;i++)L[i]+=b.angularMomentum[i]+b.massKg*orbital[i];
 }
 return {angularMomentumKgM2ps:L,massKg:mass,centreOfMassM:d.centreOfMassM};
}
// Aggregate wrench-derived pressure point on the horizontal support plane.
// Uses impulse and moment from accepted native fixed-contact receipts.
function directioPressure(s,receipt){
 const floor=s.event.mechanics.bodies.find(b=>b.id===s.event.profile.floorId),y=floor.positionM[1]+floor.shape.halfM[1],J=[0,0,0],M=[0,0,0];
 for(const c of receipt.solver.constraints)for(const r of c.fixedContactReactions){
  if(r.fixedId!==floor.id)continue;
  for(let i=0;i<3;i++){J[i]+=r.impulseOnMobileNs[i];M[i]+=r.angularImpulseAboutWorldOriginKgM2ps[i];}
 }
 return {impulseNs:J,momentKgM2ps:M,pointXZ:J[1]>1e-9?[(M[2]+y*J[0])/J[1],(y*J[2]-M[0])/J[1]]:null};
}
function homoeostasisTargets(s){
 const k=s.config.homoeostasis;if(!k)return [];
 const e=s.event,d=direction(s),floor=e.mechanics.bodies.find(b=>b.id===e.profile.floorId);
 const height=d.centreOfMassM[1]-floor.positionM[1]-floor.shape.halfM[1];
 const omega=Math.sqrt(-e.mechanics.gravityMps2[1]/Math.max(height,.05));
 const capture=d.lateralOffsetM+d.lateralVelocityMps/omega;
 const active=!s.navigationHold&&s.mode==='gait'&&['unload','lift','advance'].includes(e.phase),a=k.aequilibrium,support=a?aequilibriumSupport(s):null;
 return k.legs.flatMap((l,i)=>{
  const swing=active&&i===e.swing;
  let raw=swing?k.captureGain*capture:-k.transferGain*capture;
  if(a&&support.captureXZ&&support.supportHullXZ.length>=3&&!swing){
   const project=s.navigationFrame?([x,z])=>-Math.sin(s.navigationFrame.headingRad)*x+Math.cos(s.navigationFrame.headingRad)*z:([x,z])=>z;
   const zs=support.supportHullXZ.map(project),mid=(Math.min(...zs)+Math.max(...zs))/2;
   raw=-k.transferGain*(project(support.captureXZ)-mid);
  }
  if(k.cohaerentia)raw-=k.cohaerentia.pathGain*capture;
  if(k.directio){const q=k.directio,L=directioObservation(s).angularMomentumKgM2ps;raw=swing?q.swingGain*capture:-q.stanceGain*capture+q.rollGain*L[0]*(k.concordia?.momentumWeight??1);}
  if(k.concordia&&!swing&&s.pressureXZ&&support?.supportHullXZ.length>=3){
   const q=k.concordia,zs=support.supportHullXZ.map(p=>p[1]),lo=Math.min(...zs),hi=Math.max(...zs);
   const target=clamp(s.originM[2]-capture,lo,hi);
   raw+=clamp(q.pressureGain*(target-s.pressureXZ[1]),-q.maxPressureOffsetM,q.maxPressureOffsetM);
  }
  const lateral=clamp(raw,-k.maxLateralTargetM,k.maxLateralTargetM);
  const yaw=clamp((-k.headingGain*((d.headingRad??0)-(s.navigationHeadingRad??0))+(k.directio?k.directio.yawMomentumGain*directioObservation(s).angularMomentumKgM2ps[1]*(k.concordia?.momentumWeight??1):0))*(a&&!swing?a.stanceYawScale:1),-k.maxYawRad,k.maxYawRad);
  return [{...l.lateral,target:lateral},{...l.yaw,target:yaw}];
 });
}
function homoeostasisDiagnostic(s,feet,measurements,i){
 const e=s.event,p=e.profile,f=feet[i],d=direction(s);
 return {swingFootId:p.feet[i],clearanceM:f.clearanceM,clearanceMarginM:f.clearanceM-p.advanceClearanceM,loadMarginN:p.unloadN-f.meanVerticalReactionN,stanceMarginN:feet[1-i].meanVerticalReactionN-p.supportN,lateralOffsetM:d.lateralOffsetM,lateralVelocityMps:d.lateralVelocityMps,tracks:measurements.filter(m=>s.config.homoeostasis.legs.some(l=>[l.lateral.jointId,l.yaw.jointId].includes(m.jointId))),...(s.config.homoeostasis.aequilibrium?{support:aequilibriumSupport(s)}:{})};
}
function stabilitasTargets(s){
 const e=s.event,p=e.profile,forward=['advance','land','settle'].includes(e.phase),raised=['unload','lift','advance'].includes(e.phase);
 return [...p.legs.flatMap((l,i)=>[{...l.advance,target:s.navigationHold||s.mode==='recovering'||!forward?s.holdHipM[i]:i===e.swing?p.strideM:-p.strideM},{...l.lift,target:supportTarget(s,i,!s.navigationHold&&s.mode==='gait'&&raised&&i===e.swing)}]),...homoeostasisTargets(s)];
}
// Allocate within each owner and effort unit; native CINEMATICA remains final authority.
function concordiaCommands(s,t){
 const q=s.config.homoeostasis?.concordia,m=s.event.mechanics;
 const a=s.config.homoeostasis?.adaptatio;
 const f=cin.feedbackBatch(m,q?t.map(x=>{const scale=a?(s.adaptatio?.find(r=>r.jointId===x.jointId)?.scale??1):s.config.homoeostasis?.optimum&&s.config.homoeostasis.legs.some(l=>[l.lateral.jointId,l.yaw.jointId].includes(x.jointId))?s.config.homoeostasis.optimum.scales[s.optimum?.active??0]:1;return {...x,kp:x.kp*scale,kd:x.kd*Math.sqrt(scale),coactivation:(x.coactivation??0)*q.coactivationScale};}):t).map((x,i)=>({...x,target:t[i].target}));
 if(!q)return f;
 for(const owner of m.actuators)for(const kind of ['slider','hinge']){
  const rows=f.filter(x=>{const j=m.joints.find(j=>j.id===x.command.jointId);return j.ownerBody===owner.body&&j.kind===kind;});
  const cap=(kind==='slider'?owner.maxForceN:owner.maxTorqueNm)*q.effortFraction;
  const cost=x=>{const j=m.joints.find(j=>j.id===x.command.jointId);return (x.command.positive+x.command.negative)*j.maxMotorEffort;};
  const primary=rows.filter(x=>s.event.profile.legs.some(l=>l.lift.jointId===x.command.jointId)),secondary=rows.filter(x=>!primary.includes(x));
  const scale=(rs,budget)=>{const total=rs.reduce((a,x)=>a+cost(x),0),k=total>budget?budget/total:1;for(const x of rs){x.command.positive*=k;x.command.negative*=k;x.measurement={...x.measurement,allocationScale:k,boundedEffort:x.measurement.boundedEffort*k};}return total*k;};
  const used=scale(primary,cap);scale(secondary,Math.max(0,cap-used));
 }
 return f;
}
export function stabilitasCommands(s){validateStabilitas(s);req(s.mode!=='stalled','controller stalled');const t=stabilitasTargets({...s,event:{...s.event,profile:continuousProfile(s)}});return concordiaCommands(s,t);}
// Experimental bounded correction of secondary native motor commands only.
function correctedCommands(s,commands,delta){
 if(delta===null)return commands;
 const k=s.config.homoeostasis;
 req(k&&s.mode==='gait'&&Array.isArray(delta)&&delta.length===4&&delta.every(x=>Number.isFinite(x))&&Math.hypot(...delta)<=.100000000001,'predictive correction bound');
 const ids=k.legs.flatMap(l=>[l.lateral.jointId,l.yaw.jointId]),m=s.event.mechanics;
 const result=commands.map(f=>{
  const i=ids.indexOf(f.command.jointId);if(i<0)return f;
  const j=m.joints.find(j=>j.id===f.command.jointId),c=f.command,co=Math.min(c.positive,c.negative),u=c.positive-c.negative+delta[i];
  req(Math.abs(u)<=1-2*co+1e-12,'predictive activation bound');
  const positive=clamp(co+Math.max(0,u),0,1),negative=clamp(co+Math.max(0,-u),0,1);
  return {...f,command:{...c,positive,negative},measurement:{...f.measurement,boundedEffort:(positive-negative)*j.maxMotorEffort,predictiveDelta:delta[i]}};
 });
 for(const a of m.actuators)for(const kind of ['slider','hinge']){
  const sum=result.reduce((n,f)=>{const j=m.joints.find(j=>j.id===f.command.jointId);return n+(j.ownerBody===a.body&&j.kind===kind?(f.command.positive+f.command.negative)*j.maxMotorEffort:0);},0);
  req(sum<=(kind==='slider'?a.maxForceN:a.maxTorqueNm)*(k.concordia?.effortFraction??1)+1e-10,'predictive owner effort bound');
 }
 return result;
}
export function stepStabilitas(s,execution={}){return stepStabilitasCore(s,execution,null);}
export function stepStabilitasCorrected(s,execution,delta){return stepStabilitasCore(s,execution,delta);}
function stepStabilitasCore(s,execution,delta){
 const plan=prepareStabilitasSample(s,delta),o=advanceLocomotioSample(plan.e.mechanics,{...plan.p,iterations:plan.iterations},plan.commands,execution);
 return finishStabilitasSample(s,plan,o);
}
export function prepareStabilitasSample(s,delta=null){
 const {floor,obs:initialObs}=validateStabilitas(s);req(s.mode!=='stalled'&&s.event.tick<1e9,'controller stalled or tick cap');
 const c=s.config,h=c.homoeostasis?.cohaerentia,base=continuousProfile(s);
 const severity=h?Math.max(0,...initialObs.joints.map(j=>Math.max((j.axisErrorRad??0)/(j.maxAxisErrorRad??1), (j.kind==='slider'?j.transverseGapM:j.anchorGapM)/j.maxGapM,j.kind==='slider'?Math.abs(j.angleRad??0)/j.maxAxisErrorRad:0))):0;
 const iterations=h?Math.ceil(h.minIterations+(h.maxIterations-h.minIterations)*clamp(severity/h.warningFraction,0,1)):base.iterations;
 const e={...s.event,profile:base},p=e.profile,t=stabilitasTargets({...s,event:e}),commands=correctedCommands(s,concordiaCommands({...s,event:e},t),delta);
 return {e,p,t,commands,iterations,severity,floor};
}
export function finishStabilitasSample(s,plan,o,{collisionRecovery=false}={}){
 const {e,p,t,commands,iterations,severity,floor}=plan,c=s.config,h=c.homoeostasis?.cohaerentia;
 const obs=cin.observe(o.mechanics),clear=footClearances(o.mechanics,p,floor),feet=o.receipt.feet.map((f,i)=>({...f,clearanceM:clear[i]}));
 const contactLatch=feet.map((f,i)=>f.meanVerticalReactionN>=p.supportN?'loaded':f.meanVerticalReactionN<=p.unloadN?'unloaded':s.contactLatch[i]);
 const clearLatch=clear.map((x,i)=>x>=p.liftClearanceM?true:x<=p.advanceClearanceM?false:s.clearLatch[i]);
 const next={...s,event:{...e,mechanics:o.mechanics,tick:e.tick+1,phaseSamples:e.phaseSamples+1},contactLatch,clearLatch,lastFeet:feet};let transition=null;
 const stop=reason=>{next.mode='stalled';next.reason=reason;next.event.status='stalled';transition={from:e.phase,to:null,reason,completedStep:false};};
 const beginRecovery=reason=>{if(s.attempts>=c.maxRecoveryAttempts){stop(reason);return;}next.mode='recovering';next.reason=reason;next.holdHipM=observedHips(s,obs);next.attempts++;next.recoveryTotal++;next.recoverySamples=0;next.recoveryWitness=0;next.lossCount=0;next.event.phaseSamples=0;next.event.witnessSamples=0;transition={from:e.phase,to:'recovering',reason,completedStep:false};};
 if(c.homoeostasis?.concordia)next.pressureXZ=directioPressure(next,o.receipt).pointXZ;
 if(c.homoeostasis?.adaptatio){
  const k=c.homoeostasis,q=k.adaptatio,contact=s.contactLatch.join('/');
  next.adaptatio=k.legs.flatMap(l=>[l.lateral.jointId,l.yaw.jointId]).map(jointId=>{
   const measurement=commands.find(x=>x.command.jointId===jointId).measurement;
   const rows=o.receipt.solver.receipts.filter(r=>r.jointId===jointId&&Number.isFinite(r.effort));
   const effort=rows.length?rows.reduce((n,r)=>n+r.effort,0)/p.actuationSteps:0;
   const old=s.adaptatio?.find(r=>r.jointId===jointId);
   const comparable=!!old&&s.mode==='gait'&&old.mode===s.mode&&old.phase===e.phase&&old.swing===e.swing&&old.contact===contact;
   return {jointId,...adaptResponse(old,{rate:measurement.rate,effort},p.sampleS,q,comparable),phase:e.phase,swing:e.swing,mode:s.mode,contact};
  });
 }
 const d=direction(next);
 if(d.headingRad===null||Math.abs(d.headingRad)>c.maxHeadingRad||Math.abs(d.lateralOffsetM)>c.maxLateralM)stop('direction-envelope');
 else if(s.mode==='recovering'){
  next.recoverySamples++;const good=feet.every((f,i)=>contactLatch[i]==='loaded'&&f.meanVerticalReactionN>p.supportN&&f.clearanceM<p.landClearanceM);
  next.recoveryWitness=good?s.recoveryWitness+1:0;
  if(next.recoveryWitness>=c.recoveryHoldSamples){next.mode='gait';next.event.phase='unload';next.event.phaseSamples=0;next.event.witnessSamples=0;next.reason=null;next.lossCount=0;transition={from:'recovering',to:'unload',reason:'double-support-restored',completedStep:false};}
  else if(next.recoverySamples>=c.recoveryMaxSamples)stop('recovery-timeout');
 }else if(collisionRecovery){beginRecovery('inter-organism-contact');}
 else if(s.navigationHold){
  // Maintain double support using native feedback, not a pose lock.
  const good=feet.every((f,i)=>contactLatch[i]==='loaded'&&f.meanVerticalReactionN>p.supportN&&f.clearanceM<p.landClearanceM);
  next.event.phaseSamples=e.phaseSamples;next.event.witnessSamples=e.witnessSamples;
  next.lossCount=good?0:s.lossCount+1;
  if(next.lossCount>=p.maxPhaseSamples)beginRecovery('hold-support-lost');
 }
 else if(h&&e.phase==='advance'&&Math.abs(d.lateralOffsetM)>c.maxLateralM*h.recoveryFraction&&d.lateralOffsetM*d.lateralVelocityMps>0&&Math.abs(d.lateralOffsetM+h.anticipationS*d.lateralVelocityMps)>=c.maxLateralM){beginRecovery('cohaerentia-predicted-envelope');}
 else if(c.perpetuitas&&c.perpetuitas.anticipationS>0&&e.phase==='advance'&&Math.abs(d.lateralOffsetM)>c.maxLateralM*c.perpetuitas.recoveryFraction&&d.lateralOffsetM*d.lateralVelocityMps>0&&Math.abs(d.lateralOffsetM+c.perpetuitas.anticipationS*d.lateralVelocityMps)>=c.maxLateralM){beginRecovery('predicted-lateral-envelope');}
 else{
  const i=e.swing,loss=e.phase==='advance'&&(!clearLatch[i]||contactLatch[i]==='loaded');
  next.lossCount=loss?s.lossCount+1:0;
  const met=witness(e,o.receipt,obs,clear)&&(['lift','advance'].includes(e.phase)?clearLatch[i]&&contactLatch[i]==='unloaded':true);
  next.event.witnessSamples=met?e.witnessSamples+1:0;
  if(next.event.witnessSamples>=p.holdSamples){
   const done=e.phase==='settle',phase=done?'unload':phases[phases.indexOf(e.phase)+1];transition={from:e.phase,to:phase,swingFootId:p.feet[i],completedStep:done,witnessSamples:next.event.witnessSamples};
   next.event={...next.event,phase,phaseSamples:0,witnessSamples:0,completedSteps:e.completedSteps+(done?1:0),swing:done?1-i:i};next.lossCount=0;
   if(done){
    next.holdHipM=[0,1].map(k=>k===i?p.strideM:-p.strideM);next.attempts=0;
    // At completed-step boundaries only: adapt the next coordinate target, never a body pose.
    if(c.steering&&!s.navigationFrame&&!c.homoeostasis?.directio?.decoupleStride){const k=c.steering,raw=k.headingGainMPerRad*(d.headingRad-(s.navigationHeadingRad??0))+k.lateralGain*(d.lateralOffsetM+(c.perpetuitas?.anticipationS??0)*d.lateralVelocityMps)+k.velocityGainS*d.lateralVelocityMps,bias=Math.max(-k.maxBiasM,Math.min(k.maxBiasM,raw)),stride=k.nominalStrideM+(next.event.swing===0?1:-1)*bias;
     next.event.profile={...p,strideM:stride,advanceThresholdM:stride*k.advanceFraction};
     transition.steering={requestedBiasM:raw,boundedBiasM:bias,nextStrideM:stride,headingRad:d.headingRad,lateralOffsetM:d.lateralOffsetM,lateralVelocityMps:d.lateralVelocityMps};
    }
   }
  }else if(next.lossCount>=c.lossSamples)beginRecovery('swing-clearance-lost');
  else if(next.event.phaseSamples>=p.maxPhaseSamples)beginRecovery('phase-timeout');
 }
 if(c.homoeostasis?.optimum){
  const k=c.homoeostasis,q=k.optimum,ids=k.legs.flatMap(l=>[l.lateral.jointId,l.yaw.jointId]);
  const tracks=ids.map(id=>{const f=commands.find(x=>x.command.jointId===id),j=e.mechanics.joints.find(x=>x.id===id);const rows=o.receipt.solver.receipts.filter(r=>r.jointId===id&&Number.isFinite(r.effort));return {rate:f.measurement.rate,effort:rows.reduce((n,r)=>n+r.effort,0)/(p.actuationSteps*j.maxMotorEffort)};});
  next.optimum=optimumStep(s.optimum,q,{forwardM:o.receipt.displacementM[0],workUJ:o.receipt.workUJ,driftFraction:Math.abs(d.lateralOffsetM)/c.maxLateralM,completed:next.event.completedSteps,unsafe:next.mode!=='gait'||s.mode!=='gait',phase:e.phase+':'+e.swing+':'+s.contactLatch.join('/'),tracks});
 }
 validateStabilitas(next);
 return copy({state:next,receipt:{...o.receipt,tick:e.tick,phase:e.phase,mode:s.mode,swingFootId:p.feet[e.swing],feet,contactLatch,clearLatch,direction:d,transition,...(c.perpetuitas?{perpetuitas:{strideM:p.strideM,liftTargetsM:t.slice(0,4).filter((_,i)=>i%2===1).map(x=>x.target),predictedLateralM:d.lateralOffsetM+c.perpetuitas.anticipationS*d.lateralVelocityMps}}:{}),...(c.homoeostasis?{homoeostasis:homoeostasisDiagnostic(next,feet,o.receipt.measurements,e.swing)}:{}),...(h?{cohaerentia:{iterations,severity}}:{}),...(c.homoeostasis?.directio?{directio:{...directioObservation(next),pressure:directioPressure(next,o.receipt)}}:{}),...(c.homoeostasis?.adaptatio?{adaptatio:next.adaptatio}:{}),...(c.homoeostasis?.optimum?{optimum:next.optimum}:{})}});
}
export function observeStabilitas(s){validateStabilitas(s);return copy({...observeEventCore(s.event,s.config.incline??null),version:3,mode:s.mode,reason:s.reason,attempts:s.attempts,recoveryTotal:s.recoveryTotal,contactLatch:s.contactLatch,clearLatch:s.clearLatch,lastFeet:s.lastFeet,nextStrideM:s.event.profile.strideM,steeringEnabled:!!s.config.steering,supportModel:s.config.incline?'longitudinal-planar-ramp':'horizontal-plane',direction:direction(s)});}
export const stabilitasPort=Object.freeze({version:3,create:createStabilitas,step:stepStabilitas,observe:observeStabilitas,commands:stabilitasCommands});
