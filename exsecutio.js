// EXSECUTIO v1: bounded, atomic composition of native PHYSICAL WORLD v5 operations.
// A composition is a client transaction envelope, not another physical solver.
import {cinematicaPhysicalWorldPort as pw} from './physical-world.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS EXSECUTIO: '+m)};
const copy=x=>JSON.parse(JSON.stringify(x));
const nat=x=>Number.isSafeInteger(x)&&x>=0;
const num=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
const id=x=>typeof x==='string'&&/^[A-Za-z0-9][A-Za-z0-9_.:-]{0,95}$/.test(x);
const keys=(x,allowed)=>x&&typeof x==='object'&&!Array.isArray(x)&&Object.keys(x).every(k=>allowed.includes(k));
const kinds=new Set(['set-locomotion-intent','advance','constrain','release-constraint','attach-joint','detach-joint','attach','bond','detach','admit-anatomy','release-anatomy','remesh-resting-body','grow-anatomy','grow-articulated-anatomy','split-anatomical-body','merge-anatomical-bodies','transfer-body-material','circulate-material','repair-tissue','restore-structural-link','remodel-structural-link','adapt-physiology','allocate-functional-work','allocate-regional-work']);
function body(s,id){return s.mechanics.bodies.find(b=>b.id===id);}
function checkWitness(before,after,q){
 req(q&&typeof q.kind==='string','witness declaration');
 const simple=(field,collection,predicate)=>{req(keys(q,['kind',field])&&id(q[field]),'witness identity');return collection.some(x=>predicate(x));};
 let passed=false,measured=null;
 switch(q.kind){
  case 'body-present':passed=simple('bodyId',after.mechanics.bodies,b=>b.id===q.bodyId);break;
  case 'body-absent':passed=!simple('bodyId',after.mechanics.bodies,b=>b.id===q.bodyId);break;
  case 'joint-present':passed=simple('jointId',after.mechanics.joints,j=>j.id===q.jointId);break;
  case 'joint-absent':passed=!simple('jointId',after.mechanics.joints,j=>j.id===q.jointId);break;
  case 'link-active':passed=simple('linkId',after.links,l=>l.id===q.linkId&&!l.broken);break;
  case 'grip-active':
  case 'grip-released':{
   req(keys(q,['kind','group'])&&id(q.group),'grip witness identity');
   const gs=after.mechanics.grips.filter(g=>g.group===q.group);
   measured=gs.map(g=>({id:g.id,status:g.status}));
   passed=gs.length>0&&gs.every(g=>g.status===(q.kind==='grip-active'?'active':'released'));break;
  }
  case 'body-displacement':{
   req(keys(q,['kind','bodyId','directionXYZ','minM'])&&id(q.bodyId)&&num(q.minM,1e-12,1e6),'displacement witness');
   const a=body(before,q.bodyId),b=body(after,q.bodyId);
   if(!a||!b)break;
   const d=b.positionM.map((x,i)=>x-a.positionM[i]);
   if(q.directionXYZ!==undefined){
    const u=q.directionXYZ;req(Array.isArray(u)&&u.length===3&&u.every(Number.isFinite)&&Number.isFinite(Math.hypot(...u))&&Math.hypot(...u)>0,'witness direction');
    measured=d.reduce((n,x,i)=>n+x*(u[i]/Math.hypot(...u)),0);
   }else measured=Math.hypot(...d);
   // A topology operation is not evidence that a movement was executed.
   passed=after.mechanics.timeS>before.mechanics.timeS&&measured>=q.minM;break;
  }
  case 'body-at':{
   req(keys(q,['kind','bodyId','positionM','toleranceM'])&&id(q.bodyId)&&Array.isArray(q.positionM)&&q.positionM.length===3&&q.positionM.every(Number.isFinite)&&num(q.toleranceM,0,1e6),'position witness');
   const b=body(after,q.bodyId);if(!b)break;
   measured=Math.hypot(...b.positionM.map((x,i)=>x-q.positionM[i]));passed=measured<=q.toleranceM;break;
  }
  default:req(false,'unsupported witness '+q.kind);
 }
 req(passed,'unmet physical witness '+q.kind+' '+(q.bodyId??q.group??q.jointId??q.linkId??''));
 return {kind:q.kind,passed:true,...(measured===null?{}:{measured})};
}
export function executePhysicalComposition(world,plan){
 pw.audit(world);
 req(keys(plan,['version','id','expectedRevision','maxDurationS','budgets','stages'])&&plan.version===1&&id(plan.id)&&plan.expectedRevision===world.revision&&num(plan.maxDurationS,0,32)&&Array.isArray(plan.stages)&&plan.stages.length>=1&&plan.stages.length<=32,'composition declaration or stale revision');
 req(Array.isArray(plan.budgets)&&plan.budgets.length<=128&&new Set(plan.budgets.map(b=>b.actorId)).size===plan.budgets.length&&plan.budgets.every(b=>keys(b,['actorId','maxWorkUJ'])&&id(b.actorId)&&nat(b.maxWorkUJ)&&world.matter.actors.some(a=>a.id===b.actorId&&b.maxWorkUJ<=a.workUJ)),'composition budget');
 const original=new Map(world.matter.actors.map(a=>[a.id,a.spentUJ])),caps=new Map(plan.budgets.map(b=>[b.actorId,b.maxWorkUJ]));
 const ids=new Set(world.journal.map(j=>j.id)),before=pw.audit(world);
 req(plan.stages.every(x=>keys(x,['command','witnesses'])&&x.command&&id(x.command.id)&&kinds.has(x.command.kind)&&x.command.expectedRevision===undefined&&Array.isArray(x.witnesses??[])&&(x.witnesses??[]).length<=16),'stage declaration');
 for(const x of plan.stages){req(!ids.has(x.command.id),'fresh native stage identity');ids.add(x.command.id);}
 let state=world;const stages=[];
 for(let i=0;i<plan.stages.length;i++){
  const stage=plan.stages[i],previous=state;
  try{
   const cmd={...copy(stage.command),expectedRevision:state.revision};
   req(cmd.actor===undefined||caps.has(cmd.actor),'undeclared stage actor');
   if(cmd.kind==='advance'){
    req((cmd.wrenches??[]).every(x=>caps.has(x.actor))&&(cmd.contractions??[]).every(x=>caps.has(x.actor)),'undeclared actuation actor');
    req(num(cmd.durationS,1e-6,1)&&state.mechanics.timeS-world.mechanics.timeS+cmd.durationS<=plan.maxDurationS+1e-12,'duration budget');
   }
   const out=pw.step(state,cmd);req(!out.retry,'unexpected native retry');state=out.state;
   req(state.matter.actors.length===original.size&&state.matter.actors.every(a=>original.has(a.id)&&nat(a.spentUJ-original.get(a.id))&&a.spentUJ-original.get(a.id)<=(caps.get(a.id)??0)),'actor work budget exceeded');
   const witnesses=(stage.witnesses??[]).map(q=>checkWitness(previous,state,q));
   stages.push({index:i,receipt:out.receipt,witnesses,physicalTimeS:state.mechanics.timeS});
  }catch(e){throw RangeError('HYDROS EXSECUTIO: stage '+i+' ('+stage.command.kind+') refused: '+String(e));}
 }
 const after=pw.audit(state),debits=state.matter.actors.map(a=>({actorId:a.id,spentUJ:a.spentUJ-original.get(a.id),maxWorkUJ:caps.get(a.id)??0}));
 const workUJ=debits.reduce((n,a)=>n+a.spentUJ,0);
 req(nat(workUJ)&&after.workSpentUJ-before.workSpentUJ===workUJ,'aggregate work closure');
 return {state,receipt:copy({contractVersion:1,compositionId:plan.id,baseRevision:world.revision,finalRevision:state.revision,physicalDurationS:state.mechanics.timeS-world.mechanics.timeS,workUJ,debits,stages,status:'executed',model:'native sequence; declared physical witnesses only, no implicit goal completion'})};
}
export function previewPhysicalComposition(world,plan){
 const out=executePhysicalComposition(world,plan);
 return {contractVersion:1,committed:false,baseRevision:world.revision,receipt:out.receipt};
}
export const physicalCompositionPort=Object.freeze({version:1,execute:executePhysicalComposition,preview:previewPhysicalComposition});
