// PRAXIS v1: experimental comparison, not cognitive authority or another solver.
import {cinematicaPhysicalWorldPort as pw} from './physical-world.js';
import {dynamicCompositionPort as composition} from './compositio.js';
import {observeCompositionCondition} from './exsecutio.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS PRAXIS: '+m)};
const copy=x=>JSON.parse(JSON.stringify(x));
const keys=(x,allowed)=>x&&typeof x==='object'&&!Array.isArray(x)&&Object.keys(x).every(k=>allowed.includes(k));
const token=x=>typeof x==='string'&&/^[A-Za-z0-9][A-Za-z0-9_.:-]{0,63}$/.test(x);
const nat=x=>Number.isSafeInteger(x)&&x>=0;
const num=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
const equal=(a,b)=>JSON.stringify(a)===JSON.stringify(b);
const order=(a,b)=>a<b?-1:a>b?1:0;
const body=(s,id)=>s.mechanics.bodies.find(b=>b.id===id);
function validateGoal(q){
 req(q&&typeof q.kind==='string','objective declaration');
 if(q.kind==='directional-progress'){
  req(keys(q,['kind','bodyId','directionXYZ','minM'])&&token(q.bodyId)&&num(q.minM,1e-12,1e6)&&Array.isArray(q.directionXYZ)&&q.directionXYZ.length===3&&q.directionXYZ.every(x=>num(x,-1e6,1e6))&&Math.hypot(...q.directionXYZ)>0,'progress objective');
 }else req(['body-at','body-speed-at-most','contact','grip-active','grip-released','material-bound-link','link-active','stock-at-least','joint-present','body-present','body-absent','instrument-damage-at-most','surface-wear-eligible','surface-wear-removed-at-most','surface-excision-qualified','interface-proof-load','interface-proof-hold','cohesive-proof-load','cohesive-mixed-hold','cohesive-fatigue-budget','cohesive-alignment'].includes(q.kind),'unsupported objective');
}
function assess(before,after,q,motion=[]){
 if(q.kind!=='directional-progress')return {...observeCompositionCondition(after,q),objective:copy(q)};
 const d=Math.hypot(...q.directionXYZ),a=body(before,q.bodyId),b=body(after,q.bodyId);
 const continuous=!!a&&!!b&&motion.every(m=>{const r=m.bodies.find(r=>r.bodyId===q.bodyId);return r?.before&&r?.after;});
 const evidence=continuous?motion.filter(m=>m.kind==='advance').map(m=>{
  const r=m.bodies.find(r=>r.bodyId===q.bodyId);
  return {revision:m.revision,deltaM:r.after.reduce((n,x,i)=>n+(x-r.before[i])*q.directionXYZ[i]/d,0)};
 }):[];
 const measured=continuous?evidence.reduce((n,e)=>n+e.deltaM,0):null;
 return {kind:q.kind,objective:copy(q),measured,evidence,passed:measured!==null&&evidence.length>0&&after.mechanics.timeS>before.mechanics.timeS&&measured>=q.minM};
}
function summary(s){
 return {revision:s.revision,timeS:s.mechanics.timeS,bodies:s.mechanics.bodies.map(b=>({id:b.id,massKg:b.massKg,positionM:copy(b.positionM),velocityMps:copy(b.velocityMps),shape:copy(b.shape)})),actors:s.matter.actors.map(a=>({id:a.id,workUJ:a.workUJ,forceN:a.forceN,gripN:a.gripN,torqueNm:a.torqueNm})),materials:copy(s.matter.materials),gravityMps2:s.matter.gravityMps2};
}
function validateCampaign(contexts,c){
 req(keys(c,['version','id','objectives','candidates','maxWorkUJ','maxDurationS'])&&c.version===1&&token(c.id)&&Array.isArray(c.objectives)&&c.objectives.length>=1&&c.objectives.length<=16&&Array.isArray(c.candidates)&&c.candidates.length>=1&&c.candidates.length<=8&&nat(c.maxWorkUJ)&&num(c.maxDurationS,0,32),'campaign declaration');
 c.objectives.forEach(validateGoal);
 req(Array.isArray(contexts)&&contexts.length>=1&&contexts.length<=8&&contexts.length*c.candidates.length<=32&&new Set(contexts.map(x=>x.id)).size===contexts.length&&contexts.every(x=>token(x.id)&&x.world?.version===5),'context declaration');
 req(new Set(c.candidates.map(x=>x.id)).size===c.candidates.length&&c.candidates.every(x=>keys(x,['id','program'])&&token(x.id)&&x.program?.version===1&&x.program.id===undefined&&x.program.expectedRevision===undefined&&Array.isArray(x.program.budgets)&&x.program.budgets.every(b=>nat(b.maxWorkUJ))&&x.program.budgets.reduce((n,b)=>n+b.maxWorkUJ,0)<=c.maxWorkUJ&&num(x.program.maxDurationS,0,c.maxDurationS)),'candidate declaration or common envelope exceeded');
 req(contexts.length*c.candidates.reduce((n,x)=>n+(Number.isInteger(x.program.maxCommands)&&x.program.maxCommands>0?x.program.maxCommands:129),0)<=512,'campaign native command budget');
}
function trial(context,c,candidate,index,checkpoint){
 const world=pw.restore(copy(checkpoint));
 const program={...copy(candidate.program),id:'prx:'+c.id+':'+index,expectedRevision:world.revision};
 try{
  const tracked=[...new Set(c.objectives.filter(q=>q.kind==='directional-progress').map(q=>q.bodyId))];
  const out=composition.observeMotion(world,program,tracked),before=pw.audit(world),after=pw.audit(out.state);
  req(equal(before.constituentG,after.constituentG)&&before.workRemainingUJ-after.workRemainingUJ===out.receipt.workUJ,'experimental conservation');
  const objectives=c.objectives.map(q=>assess(world,out.state,q,out.motion));
  return {contextId:context.id,candidateId:candidate.id,status:objectives.every(q=>q.passed)?'effective':'objective-unmet',objectives,workUJ:out.receipt.workUJ,durationS:out.receipt.physicalDurationS,commands:out.receipt.stages.length,receipt:out.receipt,final:summary(out.state)};
 }catch(e){
  // Only recognized contract refusals are experimental outcomes. Unexpected
  // programming errors and internal closure failures abort the campaign.
  if(!(e instanceof RangeError)||!/^HYDROS (COMPOSITIO|EXSECUTIO):/.test(e.message)||/aggregate work closure|native frame adjacency|unexpected native retry/.test(e.message))throw e;
  return {contextId:context.id,candidateId:candidate.id,status:'refused',reason:e.message,objectives:[],workUJ:null,durationS:null,commands:null};
 }
}
export function runPhysicalExperiments(contexts,campaign){
 validateCampaign(contexts,campaign);
 const checkpoints=contexts.map(x=>pw.checkpoint(x.world)),results=[];
 // Validate every common objective before trials, including unvisited paths.
 for(const x of contexts)for(const q of campaign.objectives)assess(x.world,x.world,q);
 for(const [i,x] of contexts.entries())for(const [j,c] of campaign.candidates.entries())results.push(trial(x,campaign,c,j,checkpoints[i]));
 const candidates=campaign.candidates.map(c=>{
  const rows=results.filter(r=>r.candidateId===c.id),effective=rows.filter(r=>r.status==='effective');
  return {candidateId:c.id,tested:rows.length,effective:effective.length,qualifiedContextIds:effective.map(r=>r.contextId),fullyEffective:effective.length===rows.length,worstWorkUJ:effective.length?Math.max(...effective.map(r=>r.workUJ)):null,worstDurationS:effective.length?Math.max(...effective.map(r=>r.durationS)):null};
 });
 // Compare only candidates effective in ALL tested contexts. Pareto order,
 // not an arbitrary score or cognitive selection.
 const complete=candidates.filter(c=>c.fullyEffective);
 const pareto=complete.filter(a=>!complete.some(b=>a!==b&&b.worstWorkUJ<=a.worstWorkUJ&&b.worstDurationS<=a.worstDurationS&&(b.worstWorkUJ<a.worstWorkUJ||b.worstDurationS<a.worstDurationS))).map(c=>c.candidateId).sort(order);
 return copy({contractVersion:1,campaignId:campaign.id,committed:false,objectives:campaign.objectives,contexts:contexts.map(x=>({id:x.id,initial:summary(x.world)})),results,candidates,pareto,validity:'observed finite contexts only; no extrapolation',model:'isolated native checkpoint trials; no live experience or cognitive decision'});
}
export function prepareExperimentReuse(world,campaign,candidateId){
 // A previously successful experiment grants no authority in a new world.
 const c=campaign.candidates.find(c=>c.id===candidateId);req(c,'candidate identity');
 const report=runPhysicalExperiments([{id:'current',world}],{...copy(campaign),candidates:[copy(c)]});
 const r=report.results[0];req(r.status==='effective','current context not qualified');
 const program={...copy(c.program),id:'prx:'+campaign.id+':0',expectedRevision:world.revision};
 const prepared=composition.prepareMotus(world,program);
 req(equal(prepared.receipt,r.receipt),'reuse deterministic receipt closure');
 return {contractVersion:1,committed:false,expectedRevision:world.revision,program,report,prepared};
}
export const physicalExperimentPort=Object.freeze({version:1,compare:runPhysicalExperiments,prepareReuse:prepareExperimentReuse});
