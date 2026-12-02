// CINEMATICA: shared native grip, joint and contact solve; one actuator budget per owner.
import {actuatedManipulationPort as act,stepActuatedCore,validateActuatedSnapshot} from './actuated-manipulation.js';
import {articulatedWorldPort as joints,applySampledJointMotor,validateArticulatedSnapshot} from './articulated-world.js';
import {mixedRigidInertia} from './rigid-contact.js';
const req=(x,m)=>{if(!x)throw new RangeError('HYDROS CINEMATICA: '+m)};
const num=(x,l,h)=>typeof x==='number'&&Number.isFinite(x)&&x>=l&&x<=h;
const copy=x=>JSON.parse(JSON.stringify(x));
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),sub=(a,b)=>a.map((x,i)=>x-b[i]),norm=a=>Math.hypot(...a);
const v6=s=>({...s,version:6}),v7=s=>({...s,version:7});
function validateHeader(s){req(s?.version===8&&Array.isArray(s.joints)&&Array.isArray(s.grips)&&Array.isArray(s.actuators),'state');}
function validate(s){validateHeader(s);validateActuatedSnapshot(v6(s));validateArticulatedSnapshot(v7(s));validateFunding(s);}
function validateFunding(s){
 const owners=new Map(s.actuators.map(a=>[a.body,a]));
 for(const j of s.joints){const a=owners.get(j.ownerBody);req(a&&j.initialUJ===0&&j.remainingUJ===0&&j.spentUJ===0,'joint funding binding');req(j.maxMotorEffort<=(j.kind==='hinge'?a.maxTorqueNm:j.kind==='slider'?a.maxForceN:0),'owner motor capacity');}
}
export function createCinematica(config){return {...act.create(config),version:8,joints:[]};}
export function attachCinematicaGrip(s,c){validate(s);const next=act.attach(v6(s),c);return {...next,version:8,joints:copy(s.joints)};}
export function releaseCinematicaGrip(s,g){validate(s);return {...act.release(v6(s),g),version:8,joints:copy(s.joints)};}
export function attachCinematicaJoint(s,c){
 validate(s);req(s.actuators.some(a=>a.body===c.ownerBody),'joint owner');req(c.workUJ===undefined||c.workUJ===0,'no separate joint budget');
 const next=joints.attach(v7(s),{...c,workUJ:0});next.joints.at(-1).ownerBody=c.ownerBody;const out={...next,version:8,grips:copy(s.grips),actuators:copy(s.actuators)};validate(out);return out;
}
export function detachCinematicaJoint(s,id){validate(s);return {...joints.detach(v7(s),id).state,version:8,grips:copy(s.grips),actuators:copy(s.actuators)};}
// Private reusable topology plans. No geometry, velocities or budgets are trusted
// from a plan. The exact ordered topology must match on every execution.
const topologyPlans=new WeakMap();
function topologySignature(s){return JSON.stringify([s.bodies.map(b=>[b.id,b.fixed]),s.joints.map(j=>[j.id,j.a,j.b,j.kind,j.ownerBody]),s.grips.map(g=>[g.id,g.a,g.b,g.group]),s.actuators.map(a=>a.body)]);}
export function compileCinematicaTopology(s){
 validate(s);const handle=Object.freeze({version:1,bodyCount:s.bodies.length,jointCount:s.joints.length,gripCount:s.grips.length,actuatorCount:s.actuators.length});
 topologyPlans.set(handle,{signature:topologySignature(s),bodyIndices:new Map(s.bodies.map((b,i)=>[b.id,i])),jointIndices:new Map(s.joints.map((j,i)=>[j.id,i])),actuatorIndices:new Map(s.actuators.map((a,i)=>[a.body,i]))});return handle;
}
function resolveTopology(s,handle){if(handle===null)return null;const p=topologyPlans.get(handle);req(p&&p.signature===topologySignature(s),'stale or foreign topology plan');return p;}

export function stepCinematica(s,{contractions=[],topology=null,...options}={}){
 validate(s);const plan=resolveTopology(s,topology);req(Array.isArray(contractions)&&contractions.length<=(s.populationProfile==='scala-v1'?1024:s.populationProfile==='multitudo-v1'?256:32)&&new Set(contractions.map(x=>x.jointId)).size===contractions.length,'contractions');
 // Independent dimensionless activation of two opposing effort generators.
 // Coactivation is charged explicitly; it is not physiological reserve conversion.
 req(Array.isArray(options.wrenches??[]),'wrenches');
 const commands=contractions.map(c=>{const j=plan?s.joints[plan.jointIndices.get(c.jointId)]:s.joints.find(j=>j.id===c.jointId);req(j&&j.kind!=='ball'&&num(c.positive,0,1)&&num(c.negative,0,1)&&num(c.activationCostW,0,1e6),'contraction');return {...c,j,effort:(c.positive-c.negative)*j.maxMotorEffort};});
 const caps=new Map();for(const c of commands){const k=c.j.ownerBody,cap=caps.get(k)??{force:0,torque:0};cap[c.j.kind==='hinge'?'torque':'force']+=(c.positive+c.negative)*c.j.maxMotorEffort;caps.set(k,cap);}
 for(const a of s.actuators){const c=caps.get(a.body)??{force:0,torque:0},w=(options.wrenches??[]).find(w=>w.body===a.body);req(c.force+(w?norm(w.forceN):0)<=a.maxForceN+1e-10&&c.torque+(w?norm(w.torqueNm):0)<=a.maxTorqueNm+1e-10,'aggregate actuator effort');}
 const js=copy(s.joints);
 const extension={joints:js,bodyIndices:plan?.bodyIndices,kick(state,h,k){let changeJ=0,workUJ=0,exportedWorkJ=0;const receipts=[];
 for(const c of commands){const a=plan?state.actuators[plan.actuatorIndices.get(c.j.ownerBody)]:state.actuators.find(a=>a.body===c.j.ownerBody),overhead=Math.ceil(c.activationCostW*(c.positive+c.negative)*h*1e6);req(Number.isSafeInteger(overhead)&&overhead<=a.remainingUJ,'activation budget');
 const temp={...c.j,initialUJ:a.remainingUJ-overhead,remainingUJ:a.remainingUJ-overhead,spentUJ:0};
 const out=applySampledJointMotor(state,temp,c.effort,h,plan?.bodyIndices),debit=out.workUJ+overhead;a.remainingUJ-=debit;a.spentUJ+=debit;changeJ+=out.kineticChangeJ;workUJ+=debit;exportedWorkJ+=out.exportedWorkJ;
 receipts.push({...out,body:a.body,substep:k,positiveActivation:c.positive,negativeActivation:c.negative,activationCostUJ:overhead,mechanicalWorkUJ:out.workUJ,workUJ:debit});}
 return {changeJ,workUJ,exportedWorkJ,receipts};}};
 const o=stepActuatedCore(v6(s),options,extension);const state={...o.state,version:8,joints:js};validate(state);return copy({state,report:o.report});
}
export function observeCinematica(s){validateHeader(s);const j=joints.observe(v7(s)),g=act.observe(v6(s));validateFunding(s);return {joints:j,grips:g,actuators:copy(s.actuators)};}
function validatedJointFrames(s){validateHeader(s);validateActuatedSnapshot(v6(s));const frames=joints.observe(v7(s));validateFunding(s);return frames;}
export function observeBalance(s,{bodyIds,supportIds}){
 validate(s);req(Array.isArray(bodyIds)&&bodyIds.length>0&&new Set(bodyIds).size===bodyIds.length&&Array.isArray(supportIds)&&new Set(supportIds).size===supportIds.length,'balance scope');
 const bs=bodyIds.map(id=>s.bodies.find(b=>b.id===id));req(bs.every(b=>b&&!b.fixed)&&supportIds.every(id=>s.bodies.some(b=>b.id===id&&b.fixed)),'balance bodies');
 const g=s.gravityMps2;req(g[0]===0&&g[2]===0&&g[1]<0,'vertical gravity required');
 const mass=bs.reduce((n,b)=>n+b.massKg,0),com=[0,1,2].map(i=>bs.reduce((n,b)=>n+b.massKg*b.positionM[i],0)/mass),velocity=[0,1,2].map(i=>bs.reduce((n,b)=>n+b.massKg*b.velocityMps[i],0)/mass);
 // Native contact geometry only; no inferred support force or stability certificate.
 const points=[];for(const a of s.bodies.filter(b=>supportIds.includes(b.id)))for(const b of bs)for(const c of contact(a,b))if(c.normal[1]>.5)points.push(c.pointM);
 const p=[...new Map(points.map(x=>[JSON.stringify([x[0],x[2]]),[x[0],x[2]]])).values()].sort((a,b)=>a[0]-b[0]||a[1]-b[1]),cross=(a,b,c)=>(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);
 const half=ps=>{const h=[];for(const x of ps){while(h.length>=2&&cross(h.at(-2),h.at(-1),x)<=0)h.pop();h.push(x);}return h;};
 const h=p.length<=1?p:[...half(p).slice(0,-1),...half(p.slice().reverse()).slice(0,-1)],q=[com[0],com[2]];
 const margin=h.length>=3?Math.min(...h.map((a,i)=>cross(a,h[(i+1)%h.length],q)/norm(sub(h[(i+1)%h.length],a)))):null;
 return copy({centreOfMassM:com,centreVelocityMps:velocity,supportHullXZ:h,projectedMarginM:margin,status:margin===null?'insufficient-support-polygon':margin>=0?'inside':'outside',model:'geometric-static-indicator-not-dynamic-stability'});
}
import {convexWorldManifold as contact} from './rigid-contact.js';
// Explicit sampled feedback from measured joint state. Never writes poses.
export function feedbackContraction(s,options){
 return feedbackMeasured(s,options,validatedJointFrames(s),new Map());
}
function feedbackMeasured(s,{jointId,target,kp,kd,activationCostW,coactivation=0},frames,inertias){
 const j=s.joints.find(j=>j.id===jointId);req(j&&j.kind!=='ball'&&j.maxMotorEffort>0&&num(target,j.min,j.max)&&num(kp,0,1e8)&&num(kd,0,1e8)&&num(activationCostW,0,1e6)&&num(coactivation,0,.5),'feedback parameters');
 const a=s.bodies.find(b=>b.id===j.a),b=s.bodies.find(b=>b.id===j.b),f=frames.find(x=>x.id===jointId);
 const w=b=>{if(!inertias.has(b.id))inertias.set(b.id,mixedRigidInertia(b).angularRadps);return inertias.get(b.id);};const wa=w(a),wb=w(b),n=f.axisWorld;
 const add=(a,b)=>a.map((x,i)=>x+b[i]),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
 const q=j.kind==='hinge'?f.angleRad:f.displacementM;
 const va=add(a.velocityMps,cross(wa,sub(f.anchorAWorldM,a.positionM))),vb=add(b.velocityMps,cross(wb,sub(f.anchorBWorldM,b.positionM)));
 const rate=j.kind==='hinge'?dot(sub(wb,wa),n):dot(sub(vb,va),n)+dot(sub(f.anchorBWorldM,f.anchorAWorldM),cross(wa,n));
 req(Number.isFinite(q)&&Number.isFinite(rate),'feedback frame');
 const error=target-q,raw=kp*error-kd*rate,max=(1-2*coactivation)*j.maxMotorEffort,effort=Math.max(-max,Math.min(max,raw)),u=effort/j.maxMotorEffort;
 return {command:{jointId,positive:coactivation+Math.max(0,u),negative:coactivation+Math.max(0,-u),activationCostW},measurement:{coordinate:q,rate,error,unit:j.kind==='hinge'?'rad':'m',requestedEffort:raw,boundedEffort:effort,saturated:Math.abs(raw)>max}};
}
export function feedbackContractions(s,options){
 const frames=validatedJointFrames(s);req(Array.isArray(options)&&options.length<=32&&new Set(options.map(x=>x.jointId)).size===options.length,'feedback batch');
 const inertias=new Map();return options.map(o=>feedbackMeasured(s,o,frames,inertias));
}
export const cinematicaPort=Object.freeze({version:1,create:createCinematica,attachGrip:attachCinematicaGrip,releaseGrip:releaseCinematicaGrip,attachJoint:attachCinematicaJoint,detachJoint:detachCinematicaJoint,step:stepCinematica,observe:observeCinematica,balance:observeBalance,feedback:feedbackContraction,feedbackBatch:feedbackContractions,compileTopology:compileCinematicaTopology});
