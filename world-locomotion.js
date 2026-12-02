// PHYSICAL WORLD v5 locomotion bridge: controller snapshots only.
import {stabilitasPort as st,prepareStabilitasSample,finishStabilitasSample} from './locomotio-event.js';
import {measureLocomotioSample} from './locomotio.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS WORLD LOCOMOTION: '+m)};
const copy=x=>JSON.parse(JSON.stringify(x));
const add=(a,b)=>a.map((v,i)=>v+b[i]),neg=a=>a.map(v=>-v);
const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
const identifier=x=>typeof x==='string'&&/^[A-Za-z0-9][A-Za-z0-9_.:-]{0,95}$/.test(x);
const vector=x=>Array.isArray(x)&&x.length===3&&x.every(Number.isFinite);
const wrap=x=>Math.atan2(Math.sin(x),Math.cos(x));
const boundary=s=>s.event.phase==='support'&&s.event.phaseSamples===0||s.event.phase==='unload'&&s.event.phaseSamples===0;
const mobileAllowed=c=>!!c.config.homoeostasis&&!c.config.homoeostasis.directio&&!c.config.incline&&!!c.config.steering;
function validFrame(f){return f?.version===1&&Number.isFinite(f.headingRad)&&Math.abs(f.headingRad)<=Math.PI&&vector(f.originM)&&Number.isFinite(f.turnRad)&&Number.isSafeInteger(f.rebases)&&f.rebases>=0;}
function validIntent(i,c){
 return (i?.version===1||i?.version===2&&mobileAllowed(c)&&(i.speedMps===null||Number.isFinite(i.speedMps)&&i.speedMps>=.02&&i.speedMps<=.5))&&identifier(i.intentId)&&['move','stop'].includes(i.kind)&&Number.isFinite(i.targetHeadingRad)&&Math.abs(i.targetHeadingRad)<=c.config.maxHeadingRad*.5+1e-12&&typeof i.limited==='boolean'&&(i.kind==='stop'?i.directionXYZ===null:vector(i.directionXYZ)&&i.directionXYZ[1]===0&&Math.abs(Math.hypot(...i.directionXYZ)-1)<1e-9);
}
export function setLocomotionIntent(s,c){
 req(s.version===5,'world v5');
 req(Object.keys(c).every(k=>['id','kind','expectedRevision','actor','intent'].includes(k)),'intent command fields');
 const b=s.locomotion?.find(b=>b.actorId===c.actor),i=c.intent;
 req(b&&b.controller.mode!=='stalled','active locomotion binding required');
 req(i&&typeof i==='object'&&!Array.isArray(i)&&Object.keys(i).every(k=>['kind','directionXYZ','frameMode','speedMps'].includes(k))&&['move','stop'].includes(i.kind),'intent declaration');
 const state=attach(s,b),heading=st.observe(state).direction.headingRad;
 req(i.frameMode===undefined||i.frameMode==='mobile','frame mode');
 const mobile=!!b.frame||i.frameMode==='mobile';req(!mobile||mobileAllowed(state),'mobile controller compatibility');
 req(i.speedMps===undefined||mobile&&i.kind==='move'&&Number.isFinite(i.speedMps)&&i.speedMps>=.02&&i.speedMps<=.5,'speed request');
 const frame=mobile?(b.frame??{version:1,headingRad:0,originM:state.originM.slice(),turnRad:0,rebases:0}):null;
 req(heading!==null,'heading unavailable');
 const bound=state.config.maxHeadingRad*.5;
 let directionXYZ=null,targetHeadingRad=clamp(mobile?wrap(heading-frame.headingRad):heading,-bound,bound),limited=false,requestedHeadingRad=null;
 if(i.kind==='move'){
  req(state.config.homoeostasis&&!state.config.incline,'directional tracks required');
  req(vector(i.directionXYZ)&&i.directionXYZ[1]===0&&Number.isFinite(Math.hypot(...i.directionXYZ))&&Math.hypot(...i.directionXYZ)>1e-9,'nonzero horizontal direction required');
  const n=Math.hypot(...i.directionXYZ);directionXYZ=i.directionXYZ.map(x=>x/n);
  requestedHeadingRad=Math.atan2(directionXYZ[2],directionXYZ[0]);const error=mobile?wrap(requestedHeadingRad-frame.headingRad):requestedHeadingRad;targetHeadingRad=clamp(error,-bound,bound);limited=targetHeadingRad!==error;
 }else req(i.directionXYZ===undefined,'stop has no direction');
 const intention={version:mobile?2:1,intentId:c.id,kind:i.kind,directionXYZ,requestedHeadingRad,targetHeadingRad,limited,...(mobile?{speedMps:i.speedMps??null,frameMode:'mobile'}:{})};
 req(validIntent(intention,state),'intent invariant');
 b.intention=intention;b.progress=null;if(frame)b.frame=frame;
 return {actorId:c.actor,...intention,status:limited?'accepted-limited':'accepted',tick:state.event.tick,phase:state.event.phase,completedSteps:state.event.completedSteps,controllerReset:false};
}
function applyIntent(state,intention,frame,previous){
 if(!intention)return state;
 if(!frame){const atBoundary=state.event.phase==='support'||state.event.phase==='unload'&&state.event.phaseSamples===0;return {...state,navigationHeadingRad:intention.targetHeadingRad,navigationHold:intention.kind==='stop'&&state.mode==='gait'&&atBoundary};}
 const f={...state,navigationFrame:frame},d=st.observe(f).direction,bound=state.config.maxHeadingRad*.5;
 const error=intention.kind==='move'?wrap(intention.requestedHeadingRad-frame.headingRad):intention.targetHeadingRad;
 const obstacle=previous?.intentId===intention.intentId&&previous.opposingContactImpulseNs>.05;
 const hold=(intention.kind==='stop'||obstacle)&&state.mode==='gait'&&boundary(state);
 let event=state.event;
 // Change stride only at a fresh support boundary. The original force/contact
 // witnesses continue to use the selected stride throughout the next step.
 if(intention.kind==='move'&&!hold&&boundary(state)&&state.mode==='gait'&&intention.speedMps!==null){
  const k=state.config.steering,p=event.profile;
  const desired=clamp(p.strideM+.02*(intention.speedMps-d.forwardVelocityMps),k.nominalStrideM-k.maxBiasM,k.nominalStrideM+k.maxBiasM);
  const stride=clamp(desired,p.strideM-.002,p.strideM+.002);
  event={...event,profile:{...p,strideM:stride,advanceThresholdM:stride*k.advanceFraction}};
 }
 return {...f,event,navigationHeadingRad:clamp(error,-bound,bound),navigationHold:hold};
}
// Advance only a coordinate frame after an accepted, supported step. Preserve
// the signed cross-track displacement instead of erasing the stability debt.
export function advanceNavigationFrame(frame,intent,d,completed,supported){
 if(!frame||intent.kind!=='move'||!completed||!supported||d.headingRad===null)return frame;
 const error=wrap(intent.requestedHeadingRad-frame.headingRad);
 if(d.headingRad*error<=0)return frame;
 const delta=Math.sign(error)*Math.min(Math.abs(error),Math.abs(d.headingRad),.1);
 if(Math.abs(delta)<1e-9)return frame;
 const a=wrap(frame.headingRad+delta),normal=[-Math.sin(a),0,Math.cos(a)];
 return {...frame,headingRad:a,originM:d.centreOfMassM.map((x,i)=>x-normal[i]*d.lateralOffsetM),turnRad:frame.turnRad+delta,rebases:frame.rebases+1};
}
function progressFor(g,next,receipt,rows,opposingContactImpulseNs){
 const i=g.intention,ids=new Set(g.reserved),motor=rows.filter(r=>ids.has(r.jointId)&&r.kind!=='equilibrium'),eq=rows.filter(r=>ids.has(r.jointId)&&r.kind==='equilibrium');
 const sum=(rs,key)=>rs.reduce((n,r)=>n+(r[key]??0),0);
 const displacement=receipt.displacementM,velocity=receipt.after.momentumKgMps.map(x=>x/receipt.after.massKg);
 const supported=next.lastFeet?.every(f=>f.meanVerticalReactionN>next.event.profile.supportN&&f.clearanceM<next.event.profile.landClearanceM)??false;
 const held=g.state.navigationHold&&supported&&Math.hypot(...velocity)<=.02,holdSamples=held?(g.previous?.holdSamples??0)+1:0;
 const dynamicLimited=g.frame&&i.kind==='move'?Math.abs(wrap(i.requestedHeadingRad-g.frame.headingRad))>next.config.maxHeadingRad*.5:i.limited;
 const status=next.mode==='stalled'?'blocked':next.mode==='recovering'?'recovering':i.kind==='stop'?(held&&(!g.frame||holdSamples>=8)?'holding':'braking'):g.frame&&g.state.navigationHold?'obstacle-hold':dynamicLimited?'direction-limited':'moving';
 return {intentId:i.intentId,status,directionXYZ:i.directionXYZ,targetHeadingRad:g.state.navigationHeadingRad??i.targetHeadingRad,limited:dynamicLimited,...(g.frame?{frameHeadingRad:g.frame.headingRad,worldHeadingRad:receipt.direction?.worldHeadingRad??null,requestedSpeedMps:i.speedMps,holdSamples,opposingContactImpulseNs}:{}),completedSteps:next.event.completedSteps,displacementM:displacement,progressM:i.directionXYZ?displacement.reduce((n,x,k)=>n+x*i.directionXYZ[k],0):null,centreOfMassVelocityMps:velocity,headingRad:next.mode==='stalled'?receipt.direction?.headingRad??null:st.observe(next).direction.headingRad,doubleSupport:supported,reason:next.reason,locomotorWorkUJ:sum(motor,'workUJ')+sum(eq,'workUJ'),activationUJ:sum(motor,'activationCostUJ'),equilibriumWorkUJ:sum(eq,'workUJ'),motorExportedWorkJ:sum(motor,'exportedWorkJ'),motorNegativeKineticChangeJ:motor.reduce((n,r)=>n+Math.max(0,-(r.kineticChangeJ??0)),0),individualContactDissipationJ:null,dissipationStatus:'not-attributed; shared contacts and transfers'};
}
function anatomy(s,actorId){
 const primary=s.actorBindings.find(x=>x.actorId===actorId);
 req(primary,'actor binding');
 const bodyIds=[primary.bodyId,...s.actorSegments.filter(x=>x.actorId===actorId).map(x=>x.bodyId)],ids=new Set(bodyIds);
 const joints=s.mechanics.joints.filter(j=>ids.has(j.a)||ids.has(j.b));
 req(joints.every(j=>ids.has(j.a)&&ids.has(j.b)&&j.ownerBody===primary.bodyId),'cross-anatomy joint; use grips or links for interactions');
 return {primaryBodyId:primary.bodyId,bodyIds,jointIds:joints.map(j=>j.id)};
}
export function observeMechanicalAnatomy(s,actorId){
 req(s?.version===5,'world v5');const a=anatomy(s,actorId),ids=new Set(a.bodyIds);
 return copy({version:1,actorId,...a,bodies:s.mechanics.bodies.filter(b=>ids.has(b.id)).map(b=>({id:b.id,massKg:b.massKg,shape:b.shape,positionM:b.positionM,orientation:b.orientation})),joints:s.mechanics.joints.filter(j=>a.jointIds.includes(j.id)),actuator:s.mechanics.actuators.find(x=>x.body===a.primaryBodyId)});
}
function scope(s,actorId,floorId){
 const a=anatomy(s,actorId),ids=new Set(a.bodyIds),m=s.mechanics;
 req(m.bodies.some(b=>b.id===floorId&&b.fixed&&b.shape.kind==='box'),'fixed floor');
 const included=x=>x===floorId||ids.has(x);
 // External grips are observed in authoritative native receipts, never solved here.
 return {...m,bodies:m.bodies.filter(b=>included(b.id)),joints:m.joints.filter(j=>a.jointIds.includes(j.id)),actuators:m.actuators.filter(x=>x.body===a.primaryBodyId),grips:[],cache:m.cache.filter(c=>included(c.a)&&included(c.b))};
}
const strip=s=>{const {mechanics,...event}=s.event,{navigationHeadingRad,navigationHold,navigationFrame,...controller}=s;return {...controller,event};};
const attach=(w,b)=>({...b.controller,event:{...b.controller.event,mechanics:scope(w,b.actorId,b.controller.event.profile.floorId)}});
export function auditLocomotionBindings(s){
 req(Array.isArray(s.locomotion)&&s.locomotion.length<=4&&new Set(s.locomotion.map(b=>b.actorId)).size===s.locomotion.length,'binding cardinality');
 for(const b of s.locomotion){req(!('mechanics' in b.controller.event)&&!('navigationHold' in b.controller)&&!('navigationHeadingRad' in b.controller),'duplicate mechanics or transient navigation');st.observe(attach(s,b));if(b.intention!==undefined){req(validIntent(b.intention,b.controller)&&(b.intention.version===2?validFrame(b.frame):b.frame===undefined),'intent snapshot');req(b.progress===null||b.progress?.intentId===b.intention.intentId,'progress identity');}}
}
export function bindLocomotion(s,c){
 req(!s.locomotion?.some(b=>b.actorId===c.actor)&&!c.config?.incline,'binding identity or unsupported incline');
 const controller=st.create(scope(s,c.actor,c.profile.floorId),c.profile,c.config);
 s.locomotion=[...(s.locomotion??[]),{actorId:c.actor,controller:strip(controller)}];auditLocomotionBindings(s);
 return {actorId:c.actor,status:'bound',controllerVersion:controller.version};
}
export function unbindLocomotion(s,c){
 req(s.locomotion?.some(b=>b.actorId===c.actor),'binding missing');s.locomotion=s.locomotion.filter(b=>b.actorId!==c.actor);
 return {actorId:c.actor,status:'unbound',materialRetained:true};
}
export function prepareWorldLocomotion(s,c){
 auditLocomotionBindings(s);
 const groups=s.locomotion.map(b=>{
  const state=applyIntent(copy(attach(s,b)),b.intention,b.frame,b.progress),p=state.event.profile,a=anatomy(s,b.actorId);
  req(p.sampleS===c.durationS&&p.actuationSteps===c.substeps&&p.skinM===(c.skinM??.0001),'sampling contract');
  const plan=state.mode==='stalled'?null:prepareStabilitasSample(state);
  req((plan?.iterations??p.iterations)<=c.iterations,'iteration budget');
  // Explicit motor commands are allowed for non-locomotor tracks only.
  const reserved=p.legs.flatMap(l=>[l.advance.jointId,l.lift.jointId]).concat(state.config.homoeostasis?.legs.flatMap(l=>[l.lateral.jointId,l.yaw.jointId])??[]);
  req(!(c.contractions??[]).some(x=>reserved.includes(x.jointId)),'locomotor track reserved');
  return {actorId:b.actorId,state,plan,bodyIds:a.bodyIds,primaryBodyId:a.primaryBodyId,intention:b.intention,reserved,frame:b.frame,previous:b.progress};
 });
 return {groups,grips:copy(s.mechanics.grips),contractions:groups.flatMap(g=>(g.plan?.commands??[]).map(x=>({...x.command,actor:g.actorId})))};
}
export function finishWorldLocomotion(s,prepared,samples){
 const allConstraints=samples.flatMap(x=>x.report.constraints),allReceipts=samples.flatMap(x=>x.report.receipts),grips=new Map(prepared.grips.map(g=>[g.id,g]));
 const results=prepared.groups.map(g=>{
  const ids=new Set(g.bodyIds),p=g.plan?.p??g.state.event.profile,m=scope(s,g.actorId,p.floorId),jointIds=new Set(m.joints.map(j=>j.id));
  let external=[0,0,0],opposing=0;const push=(body,j)=>{if(ids.has(body))external=add(external,j);};
  const obstruction=(a,b,j)=>{if(!g.frame||!g.intention.directionXYZ||!ids.has(a)||ids.has(b))return;opposing+=Math.max(0,-j.reduce((n,x,k)=>n+x*g.intention.directionXYZ[k],0));};
  const constraints=allConstraints.map(c=>{
   for(const r of c.mobileContactReactions??[]){push(r.a,neg(r.impulseOnBNs));push(r.b,r.impulseOnBNs);obstruction(r.a,r.b,neg(r.impulseOnBNs));obstruction(r.b,r.a,r.impulseOnBNs);}
   for(const r of c.grips??[]){const grip=grips.get(r.id);req(grip,'grip receipt identity');push(grip.a,r.impulseOnANs);push(grip.b,r.impulseOnBNs);}
   for(const r of c.fixedContactReactions??[])if(r.fixedId!==p.floorId){push(r.mobileId,r.impulseOnMobileNs);obstruction(r.mobileId,r.fixedId,r.impulseOnMobileNs);}
   return {substep:c.substep,grips:[],joints:c.joints.filter(j=>jointIds.has(j.id)),fixedContactReactions:c.fixedContactReactions.filter(r=>r.fixedId===p.floorId&&ids.has(r.mobileId))};
  });
  for(const x of samples)for(const r of x.linkImpulses)push(r.body,r.impulseNs);
  // Wrenches on primary body are external to anatomical momentum; joint motors are reciprocal.
  for(const r of allReceipts)if(r.jointId===undefined&&Array.isArray(r.impulseNs))push(r.body,r.impulseNs);
  const receipts=allReceipts.filter(r=>r.body===g.primaryBodyId),workUJ=receipts.reduce((n,r)=>n+r.workUJ,0);
  req(workUJ===m.actuators[0].spentUJ-g.state.event.mechanics.actuators[0].spentUJ,'individual energy ledger');
  const scoped=measureLocomotioSample(g.state.event.mechanics,p,g.plan?.commands??[],{state:m,report:{workUJ,receipts,constraints,energyScope:'individual debit; global closure on physical world'}},external);
  req(Math.hypot(...scoped.receipt.momentumResidualKgMps)<=1e-7,'individual momentum ledger');
  const next=g.plan?finishStabilitasSample(g.state,g.plan,scoped):{state:{...g.state,event:{...g.state.event,tick:g.state.event.tick+1,mechanics:m}},receipt:{...scoped.receipt,passive:true}};
  const progress=g.intention?progressFor(g,next.state,next.receipt,receipts,opposing):null;
  const frame=g.frame?advanceNavigationFrame(g.frame,g.intention,next.receipt.direction??{headingRad:null},next.receipt.transition?.completedStep===true,progress.doubleSupport&&next.state.mode==='gait'):undefined;
  return {actorId:g.actorId,controller:strip(next.state),receipt:next.receipt,...(g.intention?{intention:g.intention,progress,...(frame?{frame}:{})}:{})};
 });
 s.locomotion=results.map(({actorId,controller,intention,progress,frame})=>({actorId,controller,...(intention?{intention,progress,...(frame?{frame}:{})}:{})}));
 return results.map(({actorId,controller,receipt,intention,progress})=>({actorId,...(intention?{intentId:intention.intentId,progress}:{}),mode:controller.mode,phase:controller.event.phase,completedSteps:controller.event.completedSteps,workUJ:receipt.workUJ,momentumResidualKgMps:receipt.momentumResidualKgMps,externalMobileImpulseNs:receipt.externalMobileImpulseNs??[0,0,0],transition:receipt.transition??null}));
}

// Growth is a topology/geometry transaction, never a locomotor sample.
// Retain phase, clock, step count, intention and frame. Discard force and
// identification observations which are no longer evidence for new geometry.
export function prepareGrowthController(s,actorId){
 const b=s.locomotion?.find(x=>x.actorId===actorId);if(!b)return null;
 const c=attach(s,b),e=c.event;
 req(c.mode==='gait'&&boundary(c)&&e.witnessSamples===0&&e.mechanics.bodies.filter(b=>!b.fixed).every(b=>b.velocityMps.every(x=>x===0)&&b.angularMomentum.every(x=>x===0)),'growth requires resting support boundary');
 req(e.tick===0||c.lastFeet?.every(f=>f.meanVerticalReactionN>e.profile.supportN&&f.clearanceM<e.profile.landClearanceM),'growth requires double support witness');
 return {tick:e.tick,phase:e.phase,completedSteps:e.completedSteps,intentId:b.intention?.intentId??null};
}
export function finishGrowthController(s,actorId,prior){
 const b=s.locomotion.find(x=>x.actorId===actorId),c=b.controller;
 req(c.event.tick===prior.tick&&c.event.phase===prior.phase&&c.event.completedSteps===prior.completedSteps,'growth controller identity');
 c.lastFeet=null;c.contactLatch=['unknown','unknown'];c.clearLatch=[false,false];c.lossCount=0;
 delete c.pressureXZ;delete c.adaptatio;delete c.optimum;
 if(b.intention)b.progress=null;
 // Validate the preserved controller against the new native geometry and
 // capacity. The original origin and frame remain; no stability debt erased.
 const q=attach(s,b),d=st.observe(b.frame?{...q,navigationFrame:b.frame}:q).direction;
 req(d.headingRad!==null&&Math.abs(d.headingRad)<=c.config.maxHeadingRad&&Math.abs(d.lateralOffsetM)<=c.config.maxLateralM,'growth controller stability envelope');
 return {...prior,controllerReset:false,observationsInvalidated:true};
}
