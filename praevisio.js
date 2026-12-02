// PRAEVISIO: bounded receding-horizon trial, then fresh live native step.
// No trial snapshot is promoted to the live state.
import {stabilitasPort as st,stepStabilitasCorrected} from './locomotio-event.js';
import {identitasPort as id,identitasContextKey} from './identitas.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS PRAEVISIO: '+m)};
const num=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
const clone=x=>JSON.parse(JSON.stringify(x));
const signature=s=>JSON.stringify([s.mode,s.event.phase,s.event.swing,s.contactLatch,s.clearLatch]);
const features=s=>{const d=st.observe(s).direction;return [d.lateralOffsetM,d.lateralVelocityMps,d.headingRad,...st.commands(s).flatMap(f=>[f.measurement.coordinate,f.measurement.rate])];};
// Modified Gram-Schmidt on explicitly scaled output rows. Pivot ratio is a
// conditioning indicator, not an exact singular-value condition number.
export function praevisioCondition(j){
 if(!Array.isArray(j)||j.length!==6||!j.every(r=>Array.isArray(r)&&r.length===4))return {rank:0,pivotRatio:null};
 const units=[.2,1,.2,1,.2,.2],cols=Array.from({length:4},(_,i)=>j.every(r=>Number.isFinite(r[i]))?j.map((r,k)=>r[i]/units[k]):null).filter(Boolean);
 const pivots=[];while(cols.length){cols.sort((a,b)=>Math.hypot(...b)-Math.hypot(...a));const v=cols.shift(),n=Math.hypot(...v);if(n<=Math.max(1e-10,(pivots[0]??0)*1e-8))break;pivots.push(n);const u=v.map(x=>x/n);for(let i=0;i<cols.length;i++){const c=cols[i],d=c.reduce((a,x,k)=>a+x*u[k],0);cols[i]=c.map((x,k)=>x-d*u[k]);}}
 return {rank:pivots.length,pivotRatio:pivots.length===4?pivots[0]/pivots.at(-1):null};
}
export function stepPraevisio(s,{horizon=3,period=16,epsilon=.02,trust=.04,maxAge=64,featureTolerance=.03,energyWeight=.02,targetForwardMps=.2,routeGain=2,compiled=true,equilibrium=null}={},memory=null){
 req(Number.isInteger(horizon)&&horizon>=2&&horizon<=8&&Number.isInteger(period)&&period>=1&&period<=4096&&Number.isInteger(maxAge)&&maxAge>=0&&maxAge<=4096&&num(featureTolerance,0,1)&&num(epsilon,.001,.1)&&num(trust,.001,.1)&&num(energyWeight,0,10)&&num(targetForwardMps,0,2)&&num(routeGain,0,20)&&typeof compiled==='boolean','options');
 const execution={compiled,equilibrium},settings={horizon,period,epsilon,trust,maxAge,featureTolerance,energyWeight,targetForwardMps,routeGain,compiled,equilibrium},context=identitasContextKey(s,settings);
 const before=st.observe(s),tick=s.event.tick;
 req(memory===null||memory?.version===1&&typeof memory.context==='string'&&Number.isInteger(memory.tick)&&memory.tick>=0&&memory.tick<=tick&&typeof memory.signature==='string'&&Array.isArray(memory.features)&&memory.features.every(Number.isFinite)&&Array.isArray(memory.delta)&&memory.delta.length===4&&memory.delta.every(Number.isFinite)&&Math.hypot(...memory.delta)<=trust+1e-12,'memory');
 let cached=memory?.context===context?memory:null;
 if(s.mode!=='gait'||!s.config.homoeostasis||tick%period!==0){
  const o=st.step(s,execution);
  return {...o,memory:s.mode==='gait'&&o.state.mode==='gait'&&cached?.signature===signature(o.state)?cached:null,prediction:{planned:false,applied:false,executions:0,reason:'nominal sample'}};
 }
 const sig=signature(s),f=features(s),same=cached&&cached.signature===sig&&tick-cached.tick<=maxAge&&cached.features.length===f.length&&f.every((x,i)=>Math.abs(x-cached.features[i])<=featureTolerance);
 let delta=null,identification=null,executions=0,reused=false,condition=null;
 if(same){delta=cached.delta;condition=cached.condition;reused=true;}
 else{
  identification=id.identify(s,{epsilon,trust,targetForwardMps,routeGain,energyWeight,compiled,equilibrium});
  executions+=identification.executions;condition=praevisioCondition(identification.jacobian);
  if(identification.proposal?.accepted)delta=identification.proposal.delta;
  cached=delta?{version:1,context,tick,signature:sig,features:f,delta,condition}:null;
 }
 // Full controller rollout: witnesses, actual adaptive iterations and native ledger.
 // Only the first sample is corrected; all subsequent samples use nominal feedback.
 const rollout=d=>{
  let w=clone(s),cost=0,workUJ=0,regimes=[],first=null;
  try{
   for(let i=0;i<horizon;i++){
    executions++;
    const o=i===0&&d?stepStabilitasCorrected(w,execution,d):st.step(w,execution);
    if(i===0)first=o;
    if(o.state.mode!=='gait')return {ok:false,reason:o.state.reason??o.state.mode};
    const r=o.receipt,dir=r.direction,dt=r.physicalDurationS,vx=r.displacementM[0]/dt,vz=r.displacementM[2]/dt;
    cost+=((vx-targetForwardMps)/.2)**2+((vz+routeGain*dir.lateralOffsetM)/.2)**2+energyWeight*r.workUJ/1e6;
    workUJ+=r.workUJ;
    regimes.push(JSON.stringify([signature(o.state),r.feet.map(f=>f.meanVerticalReactionN>o.state.event.profile.supportN)]));
    if(!Number.isFinite(cost)||Math.abs(r.solver.closureJ)>1e-7||Math.hypot(...r.momentumResidualKgMps)>1e-7)return {ok:false,reason:'numerical audit'};
    w=o.state;
   }
   const spent=x=>x.event.mechanics.actuators.reduce((n,a)=>n+a.spentUJ,0);
   req(spent(w)-spent(s)===workUJ,'shadow ledger');
   return {ok:true,cost,workUJ,regimes,first};
  }catch(e){if(String(e).includes('HYDROS PRAEVISIO:'))throw e;return {ok:false,reason:String(e)};}
 };
 const baseline=delta?rollout(null):null,candidate=baseline?.ok?rollout(delta):null;
 const accepted=!!(candidate?.ok&&baseline.ok&&candidate.cost<baseline.cost-1e-12&&JSON.stringify(candidate.regimes)===JSON.stringify(baseline.regimes));
 const o=accepted?stepStabilitasCorrected(s,execution,delta):st.step(s,execution);
 if(accepted)req(JSON.stringify(o)===JSON.stringify(candidate.first),'live replay mismatch');
 const summary=x=>x?x.ok?{ok:true,cost:x.cost,workUJ:x.workUJ,regimes:x.regimes}:x:null;
 return {...o,memory:accepted&&signature(o.state)===sig?cached:null,prediction:{planned:true,applied:accepted,reused,executions,condition,baseline:summary(baseline),candidate:summary(candidate),delta:accepted?delta:null,reason:accepted?'validated finite horizon':!delta?'no admissible local proposal':'horizon rejected'}};
}
export const praevisioPort=Object.freeze({version:1,step:stepPraevisio,condition:praevisioCondition});
