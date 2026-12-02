// PHYSICAL WORLD v5 locomotion bridge: controller snapshots only.
import {stabilitasPort as st,prepareStabilitasSample,finishStabilitasSample} from './locomotio-event.js';
import {measureLocomotioSample} from './locomotio.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS WORLD LOCOMOTION: '+m)};
const copy=x=>JSON.parse(JSON.stringify(x));
const add=(a,b)=>a.map((v,i)=>v+b[i]),neg=a=>a.map(v=>-v);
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
const strip=s=>{const {mechanics,...event}=s.event;return {...s,event};};
const attach=(w,b)=>({...b.controller,event:{...b.controller.event,mechanics:scope(w,b.actorId,b.controller.event.profile.floorId)}});
export function auditLocomotionBindings(s){
 req(Array.isArray(s.locomotion)&&s.locomotion.length<=4&&new Set(s.locomotion.map(b=>b.actorId)).size===s.locomotion.length,'binding cardinality');
 for(const b of s.locomotion){req(!('mechanics' in b.controller.event),'duplicate mechanics');st.observe(attach(s,b));}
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
  const state=copy(attach(s,b)),p=state.event.profile,a=anatomy(s,b.actorId);
  req(p.sampleS===c.durationS&&p.actuationSteps===c.substeps&&p.skinM===(c.skinM??.0001),'sampling contract');
  const plan=state.mode==='stalled'?null:prepareStabilitasSample(state);
  req((plan?.iterations??p.iterations)<=c.iterations,'iteration budget');
  // Explicit motor commands are allowed for non-locomotor tracks only.
  const reserved=p.legs.flatMap(l=>[l.advance.jointId,l.lift.jointId]).concat(state.config.homoeostasis?.legs.flatMap(l=>[l.lateral.jointId,l.yaw.jointId])??[]);
  req(!(c.contractions??[]).some(x=>reserved.includes(x.jointId)),'locomotor track reserved');
  return {actorId:b.actorId,state,plan,bodyIds:a.bodyIds,primaryBodyId:a.primaryBodyId};
 });
 return {groups,grips:copy(s.mechanics.grips),contractions:groups.flatMap(g=>(g.plan?.commands??[]).map(x=>({...x.command,actor:g.actorId})))};
}
export function finishWorldLocomotion(s,prepared,samples){
 const allConstraints=samples.flatMap(x=>x.report.constraints),allReceipts=samples.flatMap(x=>x.report.receipts),grips=new Map(prepared.grips.map(g=>[g.id,g]));
 const results=prepared.groups.map(g=>{
  const ids=new Set(g.bodyIds),p=g.plan?.p??g.state.event.profile,m=scope(s,g.actorId,p.floorId),jointIds=new Set(m.joints.map(j=>j.id));
  let external=[0,0,0];const push=(body,j)=>{if(ids.has(body))external=add(external,j);};
  const constraints=allConstraints.map(c=>{
   for(const r of c.mobileContactReactions??[]){push(r.a,neg(r.impulseOnBNs));push(r.b,r.impulseOnBNs);}
   for(const r of c.grips??[]){const grip=grips.get(r.id);req(grip,'grip receipt identity');push(grip.a,r.impulseOnANs);push(grip.b,r.impulseOnBNs);}
   for(const r of c.fixedContactReactions??[])if(r.fixedId!==p.floorId)push(r.mobileId,r.impulseOnMobileNs);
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
  return {actorId:g.actorId,controller:strip(next.state),receipt:next.receipt};
 });
 s.locomotion=results.map(({actorId,controller})=>({actorId,controller}));
 return results.map(({actorId,controller,receipt})=>({actorId,mode:controller.mode,phase:controller.event.phase,completedSteps:controller.event.completedSteps,workUJ:receipt.workUJ,momentumResidualKgMps:receipt.momentumResidualKgMps,externalMobileImpulseNs:receipt.externalMobileImpulseNs??[0,0,0],transition:receipt.transition??null}));
}
