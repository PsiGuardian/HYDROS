// COMPOSITIO v1 — finite state-conditioned native operation interpreter.
// No callbacks, arbitrary code, teleportation, or independent energy ledger.
import {cinematicaPhysicalWorldPort as pw,minimumNativeLinkSubsteps} from './physical-world.js';
import {physicalCompositionPort as native,observeCompositionCondition} from './exsecutio.js';
import {convexWorldManifold,mixedRigidInertia} from './rigid-contact.js';
import {observeCohesiveAlignment} from './cohaerentia.js';
import {physicalObservationPortV5 as observation} from './physical-observation.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS COMPOSITIO: '+m)};
const copy=x=>JSON.parse(JSON.stringify(x));
const nat=x=>Number.isSafeInteger(x)&&x>=0;
const num=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
const token=x=>typeof x==='string'&&/^[A-Za-z0-9][A-Za-z0-9_.:-]{0,95}$/.test(x);
const keys=(x,allowed)=>x&&typeof x==='object'&&!Array.isArray(x)&&Object.keys(x).every(k=>allowed.includes(k));
const vec=x=>Array.isArray(x)&&x.length===3&&x.every(v=>num(v,-1e6,1e6));
const body=(s,id)=>s.mechanics.bodies.find(b=>b.id===id);
const actor=(s,id)=>s.matter.actors.find(a=>a.id===id);
const binding=(s,id)=>s.actorBindings.find(a=>a.actorId===id);
const owned=(s,id,b)=>binding(s,id)?.bodyId===b||s.actorSegments.some(a=>a.actorId===id&&a.bodyId===b);
const clamp=(v,cap)=>{const n=Math.hypot(...v);return n>cap?v.map(x=>x*cap/n):v;};
function primitive(s,p){
 if(p.kind==='stable-advance'){
  req(keys(p,['kind','durationS','minSubsteps','maxSubsteps','iterations','skinM','wrenches','contractions','equilibrium','kernel'])&&num(p.durationS,1e-6,1)&&Number.isInteger(p.minSubsteps)&&Number.isInteger(p.maxSubsteps)&&p.minSubsteps>=1&&p.maxSubsteps>=p.minSubsteps&&p.maxSubsteps<=128,'stable advance primitive');
  const substeps=Math.max(p.minSubsteps,minimumNativeLinkSubsteps(s,p.durationS));
  req(substeps<=p.maxSubsteps,'stable advance exceeds declared substeps');
  const {kind,minSubsteps,maxSubsteps,...execution}=p;
  return {kind:'advance',...copy(execution),substeps};
 }
 if(p.kind==='contact-grip'){
  req(keys(p,['kind','actor','manipulatorBody','body','group','points','preloadN','maxForceN','maxTorqueNm','releaseDistanceM'])&&token(p.actor)&&token(p.manipulatorBody)&&token(p.body)&&token(p.group)&&Number.isInteger(p.points)&&p.points>=1&&p.points<=4,'grip primitive');
  const a=actor(s,p.actor),hand=body(s,p.manipulatorBody),target=body(s,p.body);
  req(a&&hand&&target&&owned(s,p.actor,hand.id)&&hand.id!==target.id,'actual owned manipulator required');
  req(num(p.preloadN,0,a.gripN)&&num(p.maxForceN,0,a.forceN)&&num(p.maxTorqueNm,0,a.torqueNm),'grip capacity');
  const points=convexWorldManifold(hand,target);
  req(points.length>=p.points,'insufficient actual contact points');
  return {kind:'constrain',actor:p.actor,manipulatorBody:hand.id,body:target.id,group:p.group,constraintKind:'grip',contactIndices:Array.from({length:p.points},(_,i)=>i),preloadN:p.preloadN,maxForceN:p.maxForceN,maxTorqueNm:p.maxTorqueNm,releaseDistanceM:p.releaseDistanceM};
 }
 if(p.kind==='correct-interface-alignment'){
  req(keys(p,['kind','actor','bodyId','linkId','kpNPerM','kdNsPerM','kpNmPerRad','kdNmsPerRad','maxForceN','maxTorqueNm','durationS','substeps','iterations','skinM','dominantWeight','brakingHorizonS'])&&(p.dominantWeight===undefined||num(p.dominantWeight,0,1))&&(p.brakingHorizonS===undefined||num(p.brakingHorizonS,1e-6,1))&&[p.actor,p.bodyId,p.linkId].every(token)&&[p.kpNPerM,p.kdNsPerM,p.kpNmPerRad,p.kdNmsPerRad,p.maxForceN,p.maxTorqueNm].every(v=>num(v,0,1e7))&&num(p.durationS,1e-6,1)&&Number.isInteger(p.substeps)&&p.substeps>=1&&p.substeps<=128&&Number.isInteger(p.iterations)&&p.iterations>=1&&p.iterations<=64,'interface alignment primitive');
  const a=actor(s,p.actor),root=binding(s,p.actor),l=s.links.find(l=>l.id===p.linkId&&l.cohesive),b=body(s,p.bodyId);
  req(a&&root&&b&&!b.fixed&&l&&[l.a,l.b].includes(b.id)&&!s.locomotion?.some(x=>x.actorId===p.actor),'actual interface actuator required');
  req(s.mechanics.grips.some(g=>g.a===root.bodyId&&g.b===b.id&&g.status==='active'),'interface endpoint must be held by the primary actuator');
  const other=body(s,l.a===b.id?l.b:l.a);
  req(other&&!s.mechanics.grips.some(g=>g.a===root.bodyId&&g.b===other.id&&g.status==='active'),'independently movable counterpart required');
  const o=observeCohesiveAlignment(s,l.id),src=o.gaps.map(g=>l.a===b.id?g.pointAM:g.pointBM),dst=o.gaps.map(g=>l.a===b.id?g.pointBM:g.pointAM);
  const mean=xs=>xs.reduce((a,b)=>a.map((v,i)=>v+b[i]/xs.length),[0,0,0]),sub=(a,b)=>a.map((v,i)=>v-b[i]),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
  req(src.length>=3,'three material anchor correspondences required');
  const centre=mean(src),target=mean(dst),u=src.map(x=>sub(x,centre)),v=dst.map(x=>sub(x,target));
  const scale=u.reduce((n,x)=>n+x.reduce((n,v)=>n+v*v,0),0);
  req(scale>1e-12&&u.some(x=>u.some(y=>Math.hypot(...cross(x,y))>1e-10)),'noncollinear material anchors required');
  const error=u.reduce((n,x,k)=>n.map((z,i)=>z+cross(x,v[k])[i]/scale),[0,0,0]),omega=mixedRigidInertia(b).angularRadps,otherOmega=mixedRigidInertia(other).angularRadps;
  // Damping must use the velocity of the material interface, not the
  // centres of mass: rotation can dominate the actual gap rate.
  const add=(x,y)=>x.map((v,i)=>v+y[i]);
  const sourceVelocity=add(b.velocityMps,cross(omega,sub(centre,b.positionM)));
  const targetVelocity=add(other.velocityMps,cross(otherOmega,sub(target,other.positionM)));
  const weight=p.dominantWeight??0;
  const worst=o.gaps.reduce((x,y)=>y.gapM>x.gapM?y:x);
  const k=o.gaps.indexOf(worst),sign=l.a===b.id?1:-1;
  const dominantError=sub(dst[k],src[k]),dominantVelocity=worst.relativeVelocityMps.map(x=>sign*x);
  const blendedError=sub(target,centre).map((x,i)=>(1-weight)*x+weight*dominantError[i]);
  const blendedVelocity=sub(targetVelocity,sourceVelocity).map((x,i)=>(1-weight)*x+weight*dominantVelocity[i]);
  const actuatorMass=body(s,root.bodyId).massKg;
  // Optional predictive damping: estimate the mass of the held assembly.
  // This is a conservative tuning heuristic, not a solved contact Jacobian.
  const damping=p.brakingHorizonS===undefined?p.kdNsPerM:Math.max(p.kdNsPerM,(actuatorMass+b.massKg)/p.brakingHorizonS);
  const forceN=clamp(blendedError.map((x,i)=>p.kpNPerM*x+damping*blendedVelocity[i]),Math.min(p.maxForceN,a.forceN));
  const actuator=body(s,root.bodyId);
  req(actuator,'primary actuator body required');
  // The wrench is applied at the primary actuator COM. Transport the
  // interface force to that origin before enforcing the actuator torque cap.
  const application=centre.map((x,i)=>(1-weight)*x+weight*src[k][i]);
  const moment=cross(sub(application,actuator.positionM),forceN);
  const torqueNm=clamp(error.map((x,i)=>p.kpNmPerRad*x-p.kdNmsPerRad*(omega[i]-otherOmega[i])+moment[i]),Math.min(p.maxTorqueNm,a.torqueNm));
  return {kind:'advance',durationS:p.durationS,substeps:p.substeps,iterations:p.iterations,...(p.skinM===undefined?{}:{skinM:p.skinM}),wrenches:[{actor:p.actor,forceN,torqueNm}],observeInterfaceLinks:l.broken?[]:[l.id]};
 }
 if(p.kind==='correct-position'){
  req(keys(p,['kind','actor','bodyId','positionM','kpNPerM','kdNsPerM','maxForceN','durationS','substeps','iterations','skinM'])&&token(p.actor)&&token(p.bodyId)&&vec(p.positionM)&&num(p.kpNPerM,0,1e7)&&num(p.kdNsPerM,0,1e7)&&num(p.maxForceN,0,1e7)&&num(p.durationS,1e-6,1)&&Number.isInteger(p.substeps)&&p.substeps>=1&&p.substeps<=128&&Number.isInteger(p.iterations)&&p.iterations>=1&&p.iterations<=64,'position correction primitive');
  const a=actor(s,p.actor),root=binding(s,p.actor),b=body(s,p.bodyId);
  req(a&&root&&b&&!b.fixed&&!s.locomotion?.some(x=>x.actorId===p.actor),'unbound native actuator required; locomotion controller must use native intents');
  // Track only the primary body or a load actually held by the actor.
  req(root.bodyId===b.id||s.mechanics.grips.some(g=>g.b===b.id&&g.status==='active'&&owned(s,p.actor,g.a)),'tracked body must be primary or actively gripped');
  const cap=Math.min(p.maxForceN,a.forceN),forceN=clamp(b.positionM.map((x,i)=>p.kpNPerM*(p.positionM[i]-x)-p.kdNsPerM*b.velocityMps[i]),cap);
  return {kind:'advance',durationS:p.durationS,substeps:p.substeps,iterations:p.iterations,...(p.skinM===undefined?{}:{skinM:p.skinM}),wrenches:[{actor:p.actor,forceN,torqueNm:[0,0,0]}]};
 }
 req(false,'unsupported motor primitive');
}
function runDynamicComposition(world,plan,captureFrames=false,trackedBodies=[]){
 req(Array.isArray(trackedBodies)&&trackedBodies.length<=16&&new Set(trackedBodies).size===trackedBodies.length&&trackedBodies.every(token),'tracked bodies');
 const position=(s,id)=>body(s,id)?.positionM??null;
 pw.audit(world);req(world.version===5,'physical world v5 required');
 req(keys(plan,['version','id','expectedRevision','maxDurationS','maxCommands','maxTransitions','budgets','entry','nodes'])&&plan.version===1&&token(plan.id)&&plan.id.length<=70&&plan.expectedRevision===world.revision&&num(plan.maxDurationS,0,32)&&Number.isInteger(plan.maxCommands)&&plan.maxCommands>=1&&plan.maxCommands<=128&&Number.isInteger(plan.maxTransitions)&&plan.maxTransitions>=1&&plan.maxTransitions<=256&&Array.isArray(plan.nodes)&&plan.nodes.length>=1&&plan.nodes.length<=64,'dynamic composition or stale revision');
 req(Array.isArray(plan.budgets)&&plan.budgets.length<=128&&new Set(plan.budgets.map(b=>b.actorId)).size===plan.budgets.length&&plan.budgets.every(b=>keys(b,['actorId','maxWorkUJ'])&&token(b.actorId)&&nat(b.maxWorkUJ)&&actor(world,b.actorId)&&b.maxWorkUJ<=actor(world,b.actorId).workUJ),'dynamic budgets');
 const nodes=new Map();
 for(const n of plan.nodes){
  req(token(n?.id)&&!nodes.has(n.id),'node identity');
  if(n.kind==='branch')req(keys(n,['id','kind','condition','yes','no'])&&token(n.yes)&&token(n.no),'branch declaration');
  else if(n.kind==='native'||n.kind==='primitive')req(keys(n,['id','kind','command','primitive','witnesses','next'])&&token(n.next)&&Array.isArray(n.witnesses??[])&&(n.witnesses??[]).length<=16&&(n.kind==='native'?n.command&&n.command.id===undefined&&n.command.expectedRevision===undefined&&n.primitive===undefined:n.primitive&&n.command===undefined),'operation declaration');
  else if(n.kind==='finish')req(keys(n,['id','kind','conditions'])&&Array.isArray(n.conditions)&&n.conditions.length<=16,'finish declaration');
  else req(false,'unknown node kind');
  nodes.set(n.id,n);
 }
 req(nodes.has(plan.entry)&&[...nodes.values()].every(n=>n.kind==='branch'?nodes.has(n.yes)&&nodes.has(n.no):n.kind==='finish'||nodes.has(n.next)),'node target');
 const start=new Map(world.matter.actors.map(a=>[a.id,a.spentUJ])),before=pw.audit(world);
 const debits=s=>s.matter.actors.map(a=>({actorId:a.id,spentUJ:a.spentUJ-start.get(a.id),maxWorkUJ:plan.budgets.find(b=>b.actorId===a.id)?.maxWorkUJ??0}));
 let state=world,next=plan.entry;const trace=[],stages=[],frames=[],motion=[];
 for(let i=0;i<plan.maxTransitions;i++){
  const n=nodes.get(next);
  if(n.kind==='branch'){
   const observed=observeCompositionCondition(state,n.condition);next=observed.passed?n.yes:n.no;
   trace.push({nodeId:n.id,kind:n.kind,revision:state.revision,observed,next});continue;
  }
  if(n.kind==='finish'){
   const conditions=n.conditions.map(q=>observeCompositionCondition(state,q));
   req(conditions.every(q=>q.passed),'finish condition unmet '+n.id);
   req(stages.length>0,'empty execution');
   trace.push({nodeId:n.id,kind:n.kind,revision:state.revision,conditions});
   const d=debits(state),workUJ=d.reduce((a,b)=>a+b.spentUJ,0),after=pw.audit(state);
   req(d.every(a=>nat(a.spentUJ)&&a.spentUJ<=a.maxWorkUJ)&&nat(workUJ)&&after.workSpentUJ-before.workSpentUJ===workUJ,'aggregate work closure');
   return {state,...(captureFrames?{frames}:{}),...(trackedBodies.length?{motion}:{}),receipt:copy({contractVersion:1,compositionId:plan.id,baseRevision:world.revision,finalRevision:state.revision,physicalDurationS:state.mechanics.timeS-world.mechanics.timeS,workUJ,debits:d,stages,trace,status:'executed',model:'bounded state-conditioned native execution; not a goal discovery engine'})};
  }
  if(stages.length>=plan.maxCommands){
   // Preserve the refusal; expose detached diagnostic data only.
   const error=new RangeError('HYDROS COMPOSITIO: native command limit');
   error.diagnostic=copy({compositionId:plan.id,baseRevision:world.revision,finalRevision:state.revision,physicalDurationS:state.mechanics.timeS-world.mechanics.timeS,stages:stages.map(x=>({index:x.index,command:x.command,revision:x.receipt.revision})),branches:trace.filter(x=>x.kind==='branch').map(x=>({revision:x.revision,nodeId:x.nodeId,observed:x.observed})),debits:debits(state),committed:false});
   throw error;
  }
  const command={...(n.kind==='native'?copy(n.command):primitive(state,n.primitive)),id:plan.id+':'+stages.length};
  const remaining=plan.budgets.map(b=>({actorId:b.actorId,maxWorkUJ:Math.min(actor(state,b.actorId).workUJ,b.maxWorkUJ-(actor(state,b.actorId).spentUJ-start.get(b.actorId)))}));
  const previous=captureFrames?observation.world(state,{includeContacts:false}):null;
  const tracked=trackedBodies.map(id=>({bodyId:id,before:copy(position(state,id))}));
  const result=native.execute(state,{version:1,id:plan.id,expectedRevision:state.revision,maxDurationS:Math.max(0,plan.maxDurationS-(state.mechanics.timeS-world.mechanics.timeS)),budgets:remaining,stages:[{command,witnesses:n.witnesses??[]}]});
  state=result.state;
  if(tracked.length)motion.push({kind:command.kind,revision:state.revision,bodies:tracked.map(x=>({...x,after:copy(position(state,x.bodyId))}))});
  const stage={...result.receipt.stages[0],index:stages.length,nodeId:n.id};
  if(captureFrames){const observed=observation.world(state,{includeContacts:false});req(previous.revision+1===observed.revision&&stage.command.expectedRevision===previous.revision&&stage.receipt.revision===observed.revision,'native frame adjacency');frames.push(copy({index:stage.index,nodeId:n.id,command:stage.command,receipt:stage.receipt,previous,observation:observed,status:'candidate-native'}));}
  stages.push(stage);trace.push({nodeId:n.id,kind:n.kind,revision:state.revision,stageIndex:stage.index,next:n.next});next=n.next;
 }
 req(false,'transition limit');
}
export function executeDynamicComposition(s,p){return runDynamicComposition(s,p);}
// MOTUS consumer owns the biological barrier and durable publication.
export function prepareMotusComposition(s,p){
 const out=runDynamicComposition(s,p,true);
 return {contractVersion:1,committed:false,expectedRevision:s.revision,finalRevision:out.state.revision,checkpoint:pw.checkpoint(out.state),receipt:out.receipt,frames:out.frames};
}
export function diagnoseDynamicComposition(s,p){try{const out=runDynamicComposition(s,p);return {status:'executed',committed:false,receipt:out.receipt};}catch(e){if(!e.diagnostic)throw e;return {status:'command-limit',...e.diagnostic};}}
export const dynamicCompositionPort=Object.freeze({version:1,diagnose:diagnoseDynamicComposition,execute:executeDynamicComposition,observeMotion:(s,p,ids)=>runDynamicComposition(s,p,false,ids),prepareMotus:prepareMotusComposition,preview:(s,p)=>({contractVersion:1,committed:false,baseRevision:s.revision,receipt:executeDynamicComposition(s,p).receipt})});
