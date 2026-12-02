// COEXISTENTIA: collective passive failures and bounded common-world prediction.
import {societasPort as soc} from './societas.js';
import {mixedRigidEnvelope} from './rigid-contact.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS COEXISTENTIA: '+m)};
const num=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
const integer=(x,l,h)=>Number.isSafeInteger(x)&&x>=l&&x<=h;
const clone=x=>JSON.parse(JSON.stringify(x));
// Signed AABB gap under constant linear velocity; not native time of impact.
// Orientation and angular velocity effects are not extrapolated.
function gap(a,b,t){
 const d=[0,1,2].map(i=>Math.abs(a.positionM[i]-b.positionM[i]+t*(a.velocityMps[i]-b.velocityMps[i]))-a.half[i]-b.half[i]);
 return d.some(x=>x>0)?Math.hypot(...d.map(x=>Math.max(0,x))):Math.max(...d);
}
export function coexistenceProximity(s,{lookaheadS=.12,safetyM=.08}={}){
 req(num(lookaheadS,0,1)&&num(safetyM,0,1),'proximity options');
 soc.observe(s);
 const owners=new Map(s.members.flatMap(m=>m.bodyIds.map(id=>[id,m.id])));
 const bs=s.world.bodies.filter(b=>!b.fixed).map(b=>({...b,half:mixedRigidEnvelope(b)}));
 const pairs=new Map();
 for(let i=0;i<bs.length;i++)for(let j=i+1;j<bs.length;j++){
  const a=bs[i],b=bs[j],ga=owners.get(a.id),gb=owners.get(b.id);if(ga===gb)continue;
  const ids=[ga,gb].sort(),key=JSON.stringify(ids),present=gap(a,b,0);
  // Sample the projected interval rather than only its endpoints.
  let predicted=present;for(let k=1;k<=4;k++)predicted=Math.min(predicted,gap(a,b,lookaheadS*k/4));
  const old=pairs.get(key)??{groups:ids,presentM:Infinity,predictedM:Infinity};
  old.presentM=Math.min(old.presentM,present);old.predictedM=Math.min(old.predictedM,predicted);pairs.set(key,old);
 }
 return [...pairs.values()].map(p=>({...p,risk:Math.max(0,safetyM-p.predictedM)})).sort((a,b)=>b.risk-a.risk||JSON.stringify(a.groups).localeCompare(JSON.stringify(b.groups)));
}
const score=(r,options)=>{
 const contacts=r.report.contacts.reduce((n,x)=>n+x.impulseMagnitudeSumNs,0);
 const risks=coexistenceProximity(r.state,options);
 return {contacts,risks:risks.reduce((n,p)=>n+p.risk,0),workUJ:r.report.workUJ,stalled:r.state.members.filter(m=>m.controller.mode==='stalled').length,recovering:r.state.members.filter(m=>m.controller.mode==='recovering').length};
};
export function stepCoexistentia(s,{lookaheadS=.12,safetyM=.08,advanceScale=.5,globalShadowBudget=2,individualShadowBudget=2,planEveryTicks=16,compiled=true,equilibrium=null,collisionImpulseNs=.1,maxIterations=64,islands=false}={}){
 req(num(advanceScale,0,1)&&integer(globalShadowBudget,0,2)&&integer(individualShadowBudget,0,2)&&integer(planEveryTicks,1,4096),'planning options');
 const opts={lookaheadS,safetyM},risks=coexistenceProximity(s,opts);
 const execution={compiled,equilibrium,collisionImpulseNs,maxIterations,islands,passiveStalled:true};
 const active=new Set(s.members.filter(m=>m.controller.mode==='gait').map(m=>m.id));
 // Deterministic highest-risk allocation; at most one group receives a trial.
 const group=risks.find(p=>p.risk>0&&p.groups.some(id=>active.has(id)))?.groups.find(id=>active.has(id))??null;
 const eligible=group!==null&&s.tick%planEveryTicks===0&&globalShadowBudget>=2&&individualShadowBudget>=2;
 let shadowSolves=0,accepted=false,baseline=null,candidate=null,acceptedShadow=null,reason='nominal',scales={};
 if(eligible){
  shadowSolves++;const b=soc.step(clone(s),execution);baseline=score(b,opts);
  try{
   shadowSolves++;const c=soc.step(clone(s),{...execution,advanceScales:{[group]:advanceScale}});candidate=score(c,opts);
   const audit=r=>Math.abs(r.report.closureJ)<=1e-7&&Math.hypot(...r.report.momentumResidualKgMps)<=1e-7&&r.report.members.every(m=>Math.hypot(...m.receipt.momentumResidualKgMps)<=1e-7);
   req(audit(b)&&audit(c),'shadow conservation audit');
   // No extra stalls/recoveries, no extra contact impulse or motor expenditure;
   // require a strict improvement of geometric risk or contact impulse.
   const individuallySafe=c.state.members.every((m,i)=>{const prior=b.state.members[i].controller.mode;return m.controller.mode==='gait'||m.controller.mode===prior;});
   accepted=individuallySafe&&candidate.stalled<=baseline.stalled&&candidate.recovering<=baseline.recovering&&candidate.contacts<=baseline.contacts+1e-12&&candidate.workUJ<=baseline.workUJ&&candidate.risks<=baseline.risks+1e-12&&(candidate.risks<baseline.risks-1e-9||candidate.contacts<baseline.contacts-1e-9);
   if(accepted){scales={[group]:advanceScale};acceptedShadow=c;}
   reason=accepted?'validated shared slowdown':'no comparative benefit';
  }catch(e){if(String(e).includes('HYDROS COEXISTENTIA:'))throw e;reason='candidate refused: '+String(e);}
 }
 // Recompute selected live transaction; never promote a shadow snapshot.
 const out=soc.step(s,{...execution,advanceScales:scales});
 if(accepted)req(JSON.stringify(out)===JSON.stringify(acceptedShadow),'live replay mismatch');
 return {...out,report:{...out.report,shadowSolves,coexistentia:{risks,selectedGroup:eligible?group:null,accepted,reason,baseline,candidate,globalShadowBudget,individualShadowBudget,individualDebit:eligible?{[group]:shadowSolves}:{},passiveMembers:out.state.members.filter(m=>m.controller.mode==='stalled').map(m=>m.id)}}};
}
export const coexistentiaPort=Object.freeze({version:1,step:stepCoexistentia,proximity:coexistenceProximity});
