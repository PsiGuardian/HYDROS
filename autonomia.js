// AUTONOMIA: bounded scheduling of native reactive and predictive control.
import {stabilitasPort as st} from './locomotio-event.js';
import {praevisioPort as p} from './praevisio.js';
import {identitasContextKey} from './identitas.js';
import {cinematicaPort as cin} from './cinematica.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS AUTONOMIA: '+m)};
const num=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
const integer=(x,l,h)=>Number.isSafeInteger(x)&&x>=l&&x<=h;
const clone=x=>JSON.parse(JSON.stringify(x));
const regime=s=>JSON.stringify([s.mode,s.event.phase,s.event.swing,s.contactLatch,s.clearLatch]);
const contactRegime=s=>JSON.stringify([s.mode,s.contactLatch,s.clearLatch]);
export function stepAutonomia(s,{creditCap=26,initialCredits=14,refillEveryTicks=4,riskThreshold=.35,noveltyFloor=.2,highRisk=.7,minEnergyFraction=.05,maxHorizon=8,anticipationS=.12,compiled=true,equilibrium=null}={},memory=null){
 req(integer(creditCap,0,10000)&&integer(initialCredits,0,creditCap)&&integer(refillEveryTicks,1,4096)&&num(riskThreshold,0,1)&&num(noveltyFloor,0,riskThreshold)&&num(highRisk,riskThreshold,1)&&num(minEnergyFraction,0,1)&&integer(maxHorizon,2,8)&&num(anticipationS,0,1)&&typeof compiled==='boolean','options');
 const o=st.observe(s),tick=s.event.tick,settings={creditCap,initialCredits,refillEveryTicks,riskThreshold,noveltyFloor,highRisk,minEnergyFraction,maxHorizon,anticipationS,compiled,equilibrium};
 const context=identitasContextKey(s,settings);
 req(memory===null||memory?.version===1&&typeof memory.context==='string'&&memory.nextTick===tick&&integer(memory.credits,0,10000)&&integer(memory.shadowSolves,0,1e15)&&integer(memory.plans,0,1e9)&&integer(memory.applied,0,memory.plans)&&integer(memory.switches,0,1e9)&&['reactive','predictive','recovery'].includes(memory.strategy)&&typeof memory.regime==='string'&&typeof memory.contactRegime==='string','memory clock or ledger');
 const same=memory?.context===context,previous=same?memory:null;
 // Reconfiguration at a nonzero tick does not create fresh credits.
 const priorCredits=previous?.credits??(tick===0?initialCredits:0);
 req(priorCredits<=creditCap,'credit ledger');
 const creditBefore=Math.min(creditCap,priorCredits+(tick>0&&tick%refillEveryTicks===0?1:0));
 const d=o.direction,c=s.config,m=s.event.mechanics;
 const risk=Math.max(Math.abs(d.lateralOffsetM)/c.maxLateralM,Math.abs(d.lateralOffsetM+anticipationS*d.lateralVelocityMps)/c.maxLateralM,d.headingRad===null?1:Math.abs(d.headingRad)/c.maxHeadingRad);
 const energyFraction=m.actuators.length?Math.min(...m.actuators.map(a=>a.initialUJ>0?a.remainingUJ/a.initialUJ:0)):0;
 const novelty=!!previous&&previous.contactRegime!==contactRegime(s);
 const desiredHorizon=risk>=highRisk?maxHorizon:Math.min(maxHorizon,3);
 const horizon=Math.min(desiredHorizon,Math.floor((creditBefore-10)/2));
 const eligible=s.mode==='gait'&&!!c.homoeostasis&&energyFraction>=minEnergyFraction&&(risk>=riskThreshold||novelty&&risk>=noveltyFloor)&&horizon>=2;
 let out,strategy,reason;
 if(eligible){
  strategy='predictive';reason=novelty?'contact change with risk':'directional risk';
  out=p.step(s,{horizon,period:1,compiled,equilibrium},previous?.predictive??null);
 }else{
  strategy=s.mode==='recovering'?'recovery':'reactive';
  reason=s.mode==='recovering'?'native recovery':!c.homoeostasis?'no predictive tracks':energyFraction<minEnergyFraction?'energy reserve':horizon<2?'compute budget':'low risk';
  out={...st.step(s,{compiled,equilibrium}),memory:previous?.regime===regime(s)?previous.predictive:null,prediction:{planned:false,applied:false,executions:0,reason}};
 }
 const debit=out.prediction.executions;
 req(integer(debit,0,creditBefore)&&(!eligible?debit===0:debit<=10+2*horizon),'shadow compute ledger');
 const nextMemory={version:1,context,nextTick:out.state.event.tick,credits:creditBefore-debit,shadowSolves:(memory?.shadowSolves??0)+debit,plans:(memory?.plans??0)+Number(eligible),applied:(memory?.applied??0)+Number(out.prediction.applied),switches:(memory?.switches??0)+Number(!!memory&&memory.strategy!==strategy),strategy,regime:regime(out.state),contactRegime:contactRegime(s),predictive:out.state.mode==='gait'&&regime(out.state)===regime(s)?out.memory:null};
 req(nextMemory.credits>=0&&Number.isSafeInteger(nextMemory.shadowSolves),'compute ledger overflow');
 return {state:out.state,receipt:out.receipt,memory:clone(nextMemory),decision:{strategy,reason,risk,novelty,energyFraction,horizon:eligible?horizon:null,creditBefore,creditSpent:debit,creditAfter:nextMemory.credits,prediction:out.prediction}};
}
// One actual common CINEMATICA world; disjoint organism scopes, shared collisions.
// Caller supplies already computed contractions. This does not advance STABILITAS phases.
export function stepAutonomiaShared(world,groups,execution={}){
 req(Array.isArray(groups)&&groups.length>=1&&groups.length<=(world.populationProfile==='scala-v1'?128:world.populationProfile==='multitudo-v1'?32:16)&&new Set(groups.map(g=>g.id)).size===groups.length,'groups');
 req(execution&&typeof execution==='object'&&!Array.isArray(execution)&&!('contractions' in execution)&&!('wrenches' in execution),'shared execution');
 const obs=cin.observe(world),owners=new Map(),mobile=world.bodies.filter(b=>!b.fixed),mobileIds=new Set(mobile.map(b=>b.id)),jointById=new Map(obs.joints.map(j=>[j.id,j]));
 req(world.grips.length===0,'shared grip scope not implemented');
 for(const g of groups){
  req(typeof g.id==='string'&&g.id.length>0&&Array.isArray(g.bodyIds)&&g.bodyIds.length>0&&Array.isArray(g.contractions),'group scope');
  for(const id of g.bodyIds){req(mobileIds.has(id)&&!owners.has(id),'disjoint mobile body scope');owners.set(id,g.id);}
 }
 req(owners.size===mobile.length,'complete mobile partition');
 for(const j of obs.joints)req(owners.has(j.a)&&owners.get(j.a)===owners.get(j.b)&&owners.get(j.a)===owners.get(j.ownerBody),'joint scope');
 for(const a of world.actuators)req(owners.has(a.body),'actuator scope');
 const contractions=groups.flatMap(g=>g.contractions.map(c=>{const j=jointById.get(c.jointId);req(j&&owners.get(j.ownerBody)===g.id,'command scope');return c;}));
 const before=mobile.reduce((v,b)=>v.map((x,i)=>x+b.massKg*b.velocityMps[i]),[0,0,0]),mass=mobile.reduce((n,b)=>n+b.massKg,0);
 const topology=execution.topology??(world.populationProfile==='scala-v1'?cin.compileTopology(world):null);
 const o=cin.step(world,{...execution,topology,contractions});
 const after=o.state.bodies.filter(b=>!b.fixed).reduce((v,b)=>v.map((x,i)=>x+b.massKg*b.velocityMps[i]),[0,0,0]);
 const fixed=o.report.constraints.flatMap(c=>c.fixedContactReactions).reduce((v,r)=>v.map((x,i)=>x+r.impulseOnMobileNs[i]),[0,0,0]);
 const residual=after.map((x,i)=>x-before[i]-fixed[i]-world.gravityMps2[i]*mass*execution.durationS);
 const prior=new Map(world.actuators.map(a=>[a.body,a.spentUJ])),debits=new Map(groups.map(g=>[g.id,0]));
 for(const a of o.state.actuators){const id=owners.get(a.body);debits.set(id,debits.get(id)+a.spentUJ-prior.get(a.body));}
 const reports=groups.map(g=>({id:g.id,workUJ:debits.get(g.id)}));
 req(reports.reduce((n,r)=>n+r.workUJ,0)===o.report.workUJ,'shared energy ledger');
 return {state:o.state,report:{model:'shared-native-world',workUJ:o.report.workUJ,groups:reports,momentumResidualKgMps:residual,solver:o.report}};
}
export const autonomiaPort=Object.freeze({version:1,step:stepAutonomia,stepShared:stepAutonomiaShared});
