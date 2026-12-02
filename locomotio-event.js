// LOCOMOTIO II: event-gated bilateral gait on a finite horizontal box support.
// Experimental controller only; native mechanics retains all pose and work authority.
import {cinematicaPort as cin} from './cinematica.js';
import {mixedRigidEnvelope} from './rigid-contact.js';
import {advanceLocomotioSample} from './locomotio.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS LOCOMOTIO EVENT: '+m)};
const num=(x,l,h)=>typeof x==='number'&&Number.isFinite(x)&&x>=l&&x<=h;
const integer=(x,l,h)=>Number.isInteger(x)&&x>=l&&x<=h;
const copy=x=>JSON.parse(JSON.stringify(x));
const phases=['support','unload','lift','advance','land','settle'];
function validate(s){
 req(s?.version===2&&integer(s.tick,0,1e9)&&integer(s.completedSteps,0,s.tick)&&integer(s.swing,0,1)&&s.swing===s.completedSteps%2&&phases.includes(s.phase)&&integer(s.phaseSamples,0,s.tick)&&integer(s.witnessSamples,0,s.phaseSamples)&&['running','stalled'].includes(s.status),'state');
 const p=s.profile,m=s.mechanics;req(m?.version===8&&p,'mechanics');
 const obs=cin.observe(m),ids=new Map(m.bodies.map(b=>[b.id,b])),fixed=m.bodies.filter(b=>b.fixed),floor=ids.get(p.floorId);
 req(fixed.length===1&&floor?.fixed&&floor.shape.kind==='box'&&Math.abs(floor.orientation[0])===1&&floor.orientation.slice(1).every(x=>x===0),'one horizontal box support');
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
  if(s.tick===0)req(j.axisWorld[kind==='advance'?0:1]>1-1e-8,'initial slider axis');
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
export function observeEventLocomotio(s){const {obs,floor}=validate(s);return copy({version:2,tick:s.tick,phase:s.phase,status:s.status,swingFootId:s.profile.feet[s.swing],completedSteps:s.completedSteps,phaseSamples:s.phaseSamples,witnessSamples:s.witnessSamples,physicalTimeS:s.mechanics.timeS,feet:s.profile.feet.map((id,i)=>({id,clearanceM:footClearances(s.mechanics,s.profile,floor)[i]})),joints:obs.joints,actuators:obs.actuators});}
export const eventLocomotioPort=Object.freeze({version:2,create:createEventLocomotio,commands:eventLocomotioCommands,step:stepEventLocomotio,observe:observeEventLocomotio});
