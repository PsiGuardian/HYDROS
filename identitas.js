// IDENTITAS: counterfactual, same-state native motor experiments.
// A laboratory port. No trial state is ever substituted for the live world.
import {cinematicaPort as cin} from './cinematica.js';
import {stabilitasPort as st} from './locomotio-event.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS IDENTITAS: '+m)};
const num=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
const clamp=(x,l,h)=>Math.max(l,Math.min(h,x));
const clone=x=>JSON.parse(JSON.stringify(x));
const vector=(m,ids)=>{
 const frames=cin.feedbackBatch(m,ids.map(jointId=>({jointId,target:0,kp:0,kd:0,activationCostW:0})));
 const bs=m.bodies.filter(b=>!b.fixed),mass=bs.reduce((n,b)=>n+b.massKg,0);
 const vel=[0,1,2].map(i=>bs.reduce((n,b)=>n+b.massKg*b.velocityMps[i],0)/mass);
 return [...frames.map(f=>f.measurement.rate),vel[0],vel[2]];
};
export const identitasContextKey=(s,settings)=>{const {strideM,advanceThresholdM,...profile}=s.event.profile;return JSON.stringify([s.event.mechanics.gravityMps2,s.event.mechanics.bodies.map(b=>[b.id,b.fixed,b.massKg,b.shape,b.friction,b.restitution]),s.event.mechanics.joints.map(j=>[j.id,j.a,j.b,j.kind,j.ownerBody,j.axisALocal,j.axisBLocal,j.anchorALocalM,j.anchorBLocalM,j.min,j.max,j.maxMotorEffort,j.maxForceN,j.maxTorqueNm]),s.event.mechanics.actuators.map(a=>[a.body,a.maxForceN,a.maxTorqueNm]),profile,s.config,settings]);};
function adjusted(commands,ids,delta){
 const out=clone(commands);
 for(let i=0;i<ids.length;i++){
  const c=out.find(x=>x.jointId===ids[i]),co=Math.min(c.positive,c.negative),u=c.positive-c.negative+delta[i];
  if(Math.abs(u)>1-2*co+1e-12)return null;
  c.positive=co+Math.max(0,u);c.negative=co+Math.max(0,-u);
 }
 return out;
}
export function identifyStabilitas(s,{epsilon=.02,trust=.04,targetForwardMps=.2,routeGain=2,velocityScaleMps=.2,energyWeight=.02,equilibrium=null,compiled=true}={}){
 const observation=st.observe(s),k=s.config.homoeostasis,p=s.event.profile,m=s.event.mechanics;
 req(k&&s.mode==='gait'&&!s.config.incline,'flat gait scope');
 req(num(epsilon,.001,.1)&&num(trust,.001,.1)&&num(targetForwardMps,0,2)&&num(routeGain,0,20)&&num(velocityScaleMps,.01,2)&&num(energyWeight,0,10)&&typeof compiled==='boolean','options');
 const ids=k.legs.flatMap(l=>[l.lateral.jointId,l.yaw.jointId]),commands=st.commands(s).map(x=>x.command);
 req(ids.length===4&&new Set(ids).size===4,'motor tracks');
 const targetZ=-routeGain*observation.direction.lateralOffsetM;
 const opts={durationS:p.sampleS,actuationSteps:p.actuationSteps,iterations:p.iterations,skinM:p.skinM,compiled,equilibrium};
 const context=identitasContextKey(s,{epsilon,trust,targetForwardMps,routeGain,velocityScaleMps,energyWeight,compiled,equilibrium});
 let executions=0;
 const trial=delta=>{
  const contractions=adjusted(commands,ids,delta);if(!contractions)return {ok:false,reason:'activation bound'};
  executions++;
  try{
   const o=cin.step(clone(m),{...opts,contractions}),y=vector(o.state,ids),workUJ=o.report.workUJ;
   const b=o.state.bodies.find(b=>b.id===s.config.headingBodyId),q=b.orientation,heading=Math.atan2(2*(q[1]*q[3]-q[0]*q[2]),1-2*(q[2]**2+q[3]**2));
   const mobile=o.state.bodies.filter(b=>!b.fixed),mass=mobile.reduce((n,b)=>n+b.massKg,0),z=mobile.reduce((n,b)=>n+b.massKg*b.positionM[2],0)/mass-s.originM[2];
   if(Math.abs(heading)>s.config.maxHeadingRad||Math.abs(z)>s.config.maxLateralM)return {ok:false,reason:'predicted direction envelope'};
   const debit=o.state.actuators.reduce((n,a)=>n+a.spentUJ,0)-m.actuators.reduce((n,a)=>n+a.spentUJ,0);
   req(debit===workUJ&&Math.abs(o.report.closureJ)<1e-7&&y.every(Number.isFinite),'trial ledger');
   const cost=((y[4]-targetForwardMps)/velocityScaleMps)**2+((y[5]-targetZ)/velocityScaleMps)**2+energyWeight*workUJ/1e6;
   req(Number.isFinite(cost),'trial cost');
   const support=[...new Set(o.report.constraints.flatMap(c=>c.fixedContactReactions.filter(r=>r.impulseOnMobileNs[1]>1e-9).map(r=>r.mobileId)))].sort();
   return {ok:true,y,cost,workUJ,closureJ:o.report.closureJ,support,contractions};
  }catch(e){if(String(e).includes('HYDROS IDENTITAS:'))throw e;return {ok:false,reason:String(e)};}
 };
 const zero=[0,0,0,0],baseline=trial(zero);
 if(!baseline.ok)return {version:1,context,tick:s.event.tick,phase:s.event.phase,motorIds:ids,baseline,columns:[],jacobian:null,proposal:null,executions};
 const columns=ids.map((id,j)=>{
  const plus=zero.slice(),minus=zero.slice();plus[j]=epsilon;minus[j]=-epsilon;
  const a=trial(plus),b=trial(minus),same=a.ok&&b.ok&&JSON.stringify(a.support)===JSON.stringify(b.support)&&JSON.stringify(a.support)===JSON.stringify(baseline.support);
  return {jointId:id,plus:a.ok?{cost:a.cost,support:a.support}:a,minus:b.ok?{cost:b.cost,support:b.support}:b,derivative:same?a.y.map((v,i)=>(v-b.y[i])/(2*epsilon)):null,costGradient:same?(a.cost-b.cost)/(2*epsilon):null};
 });
 const jacobian=Array.from({length:6},(_,i)=>columns.map(c=>c.derivative?.[i]??null));
 const g=columns.map(c=>c.costGradient??0),norm=Math.hypot(...g);
 let proposal=null;
 if(norm>1e-12){
  const delta=g.map(v=>-trust*v/norm),candidate=trial(delta);
  proposal={delta,accepted:candidate.ok&&candidate.cost<baseline.cost&&JSON.stringify(candidate.support)===JSON.stringify(baseline.support),candidate};
 }
 return {version:1,context,tick:s.event.tick,phase:s.event.phase,motorIds:ids,outputUnits:ids.map(id=>m.joints.find(j=>j.id===id).kind==='hinge'?'rad/s':'m/s').concat(['m/s','m/s']),inputUnit:'fraction of motor effort cap',epsilon,baseline,columns,jacobian,proposal,executions};
}
// Caller-owned bounded per-organism memory; no global or cross-world cache.
export function rememberIdentification(memory,report){
 req(report?.version===1&&typeof report.context==='string'&&Number.isSafeInteger(report.tick),'report');
 req(memory===null||memory?.version===1&&memory.context===report.context&&Array.isArray(memory.entries)&&memory.entries.length<=16,'memory context');
 const entry={tick:report.tick,phase:report.phase,jacobian:report.jacobian,baselineCost:report.baseline.ok?report.baseline.cost:null,proposalCost:report.proposal?.candidate.ok?report.proposal.candidate.cost:null,accepted:report.proposal?.accepted??false};
 return clone({version:1,context:report.context,entries:[...(memory?.entries??[]),entry].slice(-16)});
}
export const identitasPort=Object.freeze({version:1,identify:identifyStabilitas,remember:rememberIdentification});
