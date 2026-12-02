// SOCIETAS: one authoritative world, controller-only member state.
import {cinematicaPort as cin} from './cinematica.js';
import {stabilitasPort as st,prepareStabilitasSample,finishStabilitasSample} from './locomotio-event.js';
import {measureLocomotioSample} from './locomotio.js';
import {autonomiaPort as aut} from './autonomia.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS SOCIETAS: '+m)};
const clone=x=>JSON.parse(JSON.stringify(x));
const add=(a,b)=>a.map((x,i)=>x+b[i]);
const scope=(w,ids)=>{const set=new Set(ids),fixed=new Set(w.bodies.filter(b=>b.fixed).map(b=>b.id)),includes=x=>set.has(x)||fixed.has(x);return {...w,bodies:w.bodies.filter(b=>includes(b.id)),joints:w.joints.filter(j=>set.has(j.a)&&set.has(j.b)),actuators:w.actuators.filter(a=>set.has(a.body)),grips:[],cache:w.cache.filter(c=>includes(c.a)&&includes(c.b))};};
const attach=(w,m)=>({...m.controller,event:{...m.controller.event,mechanics:scope(w,m.bodyIds)}});
const strip=s=>{const {mechanics,...event}=s.event;return {...s,event};};
function validate(s){
 req(s?.version===1&&s.model==='shared-locomotion'&&Array.isArray(s.members)&&s.members.length>=1&&s.members.length<=(s.world?.populationProfile==='scala-v1'?128:s.world?.populationProfile==='multitudo-v1'?32:4)&&Number.isInteger(s.tick)&&s.tick>=0,'state');
 const w=s.world;cin.observe(w);req(w.grips.length===0&&w.bodies.filter(b=>b.fixed).length===1,'single support/no grips');
 const ids=new Map(),mobileIds=new Set(w.bodies.filter(b=>!b.fixed).map(b=>b.id));req(new Set(s.members.map(m=>m.id)).size===s.members.length,'member identities');
 for(const m of s.members){
  req(typeof m.id==='string'&&m.id.length>0&&Array.isArray(m.bodyIds)&&m.bodyIds.length>0&&!('mechanics' in m.controller.event),'controller scope');
  for(const id of m.bodyIds){req(mobileIds.has(id)&&!ids.has(id),'body partition');ids.set(id,m.id);}
  const c=attach(w,m);st.observe(c);req(c.event.tick===s.tick&&c.event.profile.sampleS===s.sampleS&&c.event.profile.actuationSteps===s.actuationSteps&&c.event.profile.skinM===s.skinM,'controller clock and sampling');
 }
 req(ids.size===w.bodies.filter(b=>!b.fixed).length,'complete partition');
 for(const j of w.joints)req(ids.has(j.a)&&ids.get(j.a)===ids.get(j.b)&&ids.get(j.a)===ids.get(j.ownerBody),'joint scope');
 return ids;
}
export function createSocietas(world,members){
 req(Array.isArray(members)&&members.length>0,'members');
 const p=members[0].state.event.profile,s={version:1,model:'shared-locomotion',world:clone(world),tick:members[0].state.event.tick,sampleS:p.sampleS,actuationSteps:p.actuationSteps,skinM:p.skinM,members:members.map(m=>({id:m.id,bodyIds:clone(m.bodyIds),controller:strip(clone(m.state))}))};
 validate(s);
 // Ensure the supplied controller state really describes its view of the world.
 for(let i=0;i<members.length;i++)req(JSON.stringify(attach(s.world,s.members[i]).event.mechanics)===JSON.stringify(members[i].state.event.mechanics),'initial scope mismatch');
 return clone(s);
}
export function observeSocietas(s){validate(s);return clone({tick:s.tick,timeS:s.world.timeS,members:s.members.map(m=>({id:m.id,observation:st.observe(attach(s.world,m))}))});}
export function stepSocietas(s,{compiled=true,equilibrium=null,collisionImpulseNs=.1,maxIterations=64,passiveStalled=false,advanceScales={},islands=false,localIterations=false,exactSleep=false,kernel='reference',accelerator=false,topology=null}={}){
 const owners=validate(s);req(['reference','nucleus','nucleus-parallel'].includes(kernel)&&typeof accelerator==='boolean'&&(!accelerator||kernel.startsWith('nucleus'))&&(kernel==='reference'||(!islands&&!localIterations&&!exactSleep&&s.world.populationProfile==='scala-v1')),'packed execution options');req(typeof compiled==='boolean'&&Number.isFinite(collisionImpulseNs)&&collisionImpulseNs>=0&&Number.isInteger(maxIterations)&&maxIterations>=1&&maxIterations<=64,'options');
 req(typeof passiveStalled==='boolean'&&typeof islands==='boolean'&&typeof localIterations==='boolean'&&typeof exactSleep==='boolean'&&(!localIterations||islands)&&(!exactSleep||islands)&&(!islands||equilibrium===null||(s.world.populationProfile==='scala-v1'&&!exactSleep))&&advanceScales&&typeof advanceScales==='object'&&!Array.isArray(advanceScales)&&Object.entries(advanceScales).every(([id,x])=>s.members.some(m=>m.id===id)&&Number.isFinite(x)&&x>=0&&x<=1),'coexistence options');
 const states=s.members.map(m=>attach(s.world,m));req(passiveStalled||states.every(c=>c.mode!=='stalled'),'member stalled');
 const plans=states.map((c,i)=>{
  if(c.mode==='stalled')return null;
  const p=prepareStabilitasSample(c),scale=Object.hasOwn(advanceScales,s.members[i].id)?advanceScales[s.members[i].id]:1;
  if(scale===1)return p;
  const ids=new Set(p.p.legs.map(l=>l.advance.jointId));
  return {...p,commands:p.commands.map(f=>ids.has(f.command.jointId)?{...f,command:{...f.command,positive:f.command.positive*scale,negative:f.command.negative*scale},measurement:{...f.measurement,boundedEffort:f.measurement.boundedEffort*scale,proximityScale:scale}}:f)};
 }),iterations=Math.max(1,...plans.map(p=>p?.iterations??0),...states.filter(c=>c.mode==='stalled').map(c=>c.event.profile.iterations));req(iterations<=maxIterations,'global iteration budget');
 const groups=s.members.map((m,i)=>({id:m.id,bodyIds:m.bodyIds,contractions:plans[i]?.commands.map(x=>x.command)??[]}));
 const o=aut.stepShared(s.world,groups,{durationS:s.sampleS,actuationSteps:s.actuationSteps,skinM:s.skinM,iterations,compiled,equilibrium,islands,exactSleep,...(kernel==='reference'?{}:{kernel,accelerator,topology}),...(localIterations?{islandIterationRequests:Object.fromEntries(s.members.flatMap((m,i)=>m.bodyIds.map(id=>[id,plans[i]?.iterations??states[i].event.profile.iterations])))}:{}),observeMobileReactions:true});
 const solver=o.report.solver,impulses=new Map(s.members.map(m=>[m.id,[0,0,0]])),loads=new Map(s.members.map(m=>[m.id,0])),contacts=[];
 for(const c of solver.constraints)for(const r of c.mobileContactReactions){
  const a=owners.get(r.a),b=owners.get(r.b);if(a===b)continue;
  impulses.set(a,add(impulses.get(a),r.impulseOnBNs.map(x=>-x)));impulses.set(b,add(impulses.get(b),r.impulseOnBNs));
  loads.set(a,loads.get(a)+r.impulseMagnitudeSumNs);loads.set(b,loads.get(b)+r.impulseMagnitudeSumNs);
  contacts.push({...r,groupA:a,groupB:b,substep:c.substep});
 }
 const results=s.members.map((m,i)=>{
  const ids=new Set(m.bodyIds),plan=plans[i],workUJ=o.report.groups[i].workUJ;
  const report={workUJ,receipts:solver.receipts.filter(r=>ids.has(r.body)),constraints:solver.constraints.map(c=>({substep:c.substep,grips:[],joints:c.joints.filter(j=>states[i].event.mechanics.joints.some(k=>k.id===j.id)),fixedContactReactions:c.fixedContactReactions.filter(r=>ids.has(r.mobileId))})),energyScope:'group-debit-only; closure is global'};
  const c=states[i],scoped=measureLocomotioSample(c.event.mechanics,plan?.p??c.event.profile,plan?.commands??[],{state:scope(o.state,m.bodyIds),report},impulses.get(m.id));
  const passive=reason=>({state:{...c,mode:'stalled',reason,lastFeet:null,event:{...c.event,mechanics:scoped.mechanics,tick:c.event.tick+1,status:'stalled'}},receipt:{...scoped.receipt,tick:c.event.tick,phase:c.event.phase,mode:'stalled',transition:c.mode==='stalled'?null:{from:c.event.phase,to:null,reason,completedStep:false},passive:true}});
  let result;
  if(!plan)result=passive(c.reason);
  else try{result=finishStabilitasSample(c,plan,scoped,{collisionRecovery:loads.get(m.id)>collisionImpulseNs});}catch(e){if(!passiveStalled||!String(e).includes('HYDROS LOCOMOTIO EVENT: foot outside finite support'))throw e;result=passive('foot-outside-support');}
  return {id:m.id,...result,interGroupImpulseNs:impulses.get(m.id),interGroupLoadNs:loads.get(m.id)};
 });
 const next={...s,world:o.state,tick:s.tick+1,members:s.members.map((m,i)=>({...m,controller:strip(results[i].state)}))};
 validate(next);
 req(results.reduce((n,r)=>n+r.receipt.workUJ,0)===solver.workUJ,'member debit');
 return clone({state:next,report:{model:'shared-locomotion',iterations,shadowSolves:0,workUJ:solver.workUJ,closureJ:solver.closureJ,momentumResidualKgMps:o.report.momentumResidualKgMps,contacts,...(kernel.startsWith('nucleus')?{packedExecution:solver.execution.map(e=>({substep:e.substep,work:e.work,nucleus:e.nucleus}))}:{}),...(islands?{islandExecution:solver.execution.map(e=>({substep:e.substep,work:e.work,islands:e.islands}))}:{}),members:results.map(r=>({id:r.id,mode:r.state.mode,completedSteps:r.state.event.completedSteps,interGroupImpulseNs:r.interGroupImpulseNs,interGroupLoadNs:r.interGroupLoadNs,receipt:r.receipt}))}});
}
export const societasPort=Object.freeze({version:1,create:createSocietas,observe:observeSocietas,step:stepSocietas});
