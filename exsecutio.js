// EXSECUTIO v1: bounded, atomic composition of native PHYSICAL WORLD v5 operations.
// A composition is a client transaction envelope, not another physical solver.
import {cinematicaPhysicalWorldPort as pw} from './physical-world.js';
import {convexWorldManifold} from './rigid-contact.js';
import {instrumentHistory} from './instrumentum.js';
import {surfaceWearHistory} from './attritio.js';
import {observeSurfaceExcision} from './reparatio.js';
import {observeInterfaceProof,observeInterfaceHold} from './integritas.js';
import {observeCohesiveProof,observeMixedCohesiveHold,observeFatigueBudget,observeCohesiveAlignment} from './cohaerentia.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS EXSECUTIO: '+m)};
const copy=x=>JSON.parse(JSON.stringify(x));
const nat=x=>Number.isSafeInteger(x)&&x>=0;
const num=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
const id=x=>typeof x==='string'&&/^[A-Za-z0-9][A-Za-z0-9_.:-]{0,95}$/.test(x);
const keys=(x,allowed)=>x&&typeof x==='object'&&!Array.isArray(x)&&Object.keys(x).every(k=>allowed.includes(k));
const kinds=new Set(['set-locomotion-intent','advance','constrain','funded-constrain','release-constraint','attach-joint','funded-attach-joint','detach-joint','attach','funded-bond','service-cohesive-patches','recover-cohesive-deposit','detach','matter','materialize-solid-stock','cut-solid-body','register-tool-wear','abrade-solid-body','service-instrument-joint','recondition-solid-body','recombine-solid-fragments','admit-anatomy','release-anatomy','remesh-resting-body','grow-anatomy','grow-articulated-anatomy','split-anatomical-body','merge-anatomical-bodies','transfer-body-material','circulate-material','repair-tissue','restore-structural-link','remodel-structural-link','adapt-physiology','allocate-functional-work','allocate-regional-work']);
function body(s,id){return s.mechanics.bodies.find(b=>b.id===id);}
function checkWitness(before,after,q,receipt,command,required=true){
 req(q&&typeof q.kind==='string','witness declaration');
 const simple=(field,collection,predicate)=>{req(keys(q,['kind',field])&&id(q[field]),'witness identity');return collection.some(x=>predicate(x));};
 let passed=false,measured=null;
 switch(q.kind){
  case 'body-present':passed=simple('bodyId',after.mechanics.bodies,b=>b.id===q.bodyId);break;
  case 'body-absent':passed=!simple('bodyId',after.mechanics.bodies,b=>b.id===q.bodyId);break;
  case 'joint-present':passed=simple('jointId',after.mechanics.joints,j=>j.id===q.jointId);break;
  case 'joint-absent':passed=!simple('jointId',after.mechanics.joints,j=>j.id===q.jointId);break;
  case 'link-active':passed=simple('linkId',after.links,l=>l.id===q.linkId&&!l.broken);break;
  case 'material-bound-link':{
   req(keys(q,['kind','linkId','materialSlot','minG'])&&id(q.linkId)&&id(q.materialSlot)&&nat(q.minG)&&q.minG>0,'material link witness');
   const l=after.links.find(l=>l.id===q.linkId),x=after.matter.slots.find(x=>x.id===q.materialSlot);
   measured=x?.grams.flat().reduce((n,g)=>n+g,0)??0;
   passed=!!l&&!l.broken&&l.materialSlot===q.materialSlot&&measured>=q.minG;break;
  }
  case 'grip-active':
  case 'grip-released':{
   req(keys(q,['kind','group'])&&id(q.group),'grip witness identity');
   const gs=after.mechanics.grips.filter(g=>g.group===q.group);
   measured=gs.map(g=>({id:g.id,status:g.status}));
   passed=gs.length>0&&gs.every(g=>g.status===(q.kind==='grip-active'?'active':'released'));break;
  }
  case 'contact':{
   req(keys(q,['kind','a','b','minPoints','maxDepthM'])&&id(q.a)&&id(q.b)&&q.a!==q.b&&Number.isInteger(q.minPoints)&&q.minPoints>=1&&q.minPoints<=4&&num(q.maxDepthM,0,.1),'contact witness');
   const a=body(after,q.a),b=body(after,q.b);if(!a||!b)break;
   const pts=convexWorldManifold(a,b);measured={points:pts.length,maxDepthM:pts.length?Math.max(...pts.map(p=>p.depthM)):null};
   passed=pts.length>=q.minPoints&&pts.every(p=>Number.isFinite(p.depthM)&&p.depthM<=q.maxDepthM);break;
  }
  case 'stock-at-least':{
   req(keys(q,['kind','slotId','constituent','phase','grams'])&&id(q.slotId)&&nat(q.constituent)&&['solid','liquid','gas'].includes(q.phase)&&nat(q.grams)&&q.grams>0,'stock condition');
   const g=after.matter.slots.find(x=>x.id===q.slotId)?.grams[q.constituent]?.[['solid','liquid','gas'].indexOf(q.phase)];
   measured=nat(g)?g:null;passed=nat(g)&&g>=q.grams;break;
  }
  case 'cohesive-alignment':{
   req(keys(q,['kind','linkId','maxGapM','maxSpeedMps','maxAngularMomentumKgM2ps','minContactPoints','maxDepthM'])&&id(q.linkId)&&num(q.maxGapM,0,1)&&num(q.maxSpeedMps,0,100)&&num(q.maxAngularMomentumKgM2ps,0,1e9)&&Number.isInteger(q.minContactPoints)&&q.minContactPoints>=0&&q.minContactPoints<=8&&num(q.maxDepthM,0,.1),'cohesive alignment condition');
   measured=after.version===5?observeCohesiveAlignment(after,q.linkId):null;passed=!!measured&&measured.maxGapM<=q.maxGapM&&measured.maxSpeedMps<=q.maxSpeedMps&&measured.maxAngularMomentumKgM2ps<=q.maxAngularMomentumKgM2ps&&measured.contactPoints>=q.minContactPoints&&measured.maxDepthM<=q.maxDepthM;break;
  }
  case 'cohesive-fatigue-budget':{
   req(keys(q,['kind','linkId','maxExposureDamage','maxDissipatedJ','minActiveFraction'])&&id(q.linkId)&&num(q.maxExposureDamage,0,1)&&num(q.maxDissipatedJ,0,1e30)&&num(q.minActiveFraction,1e-12,1),'fatigue budget condition');
   measured=after.version===5?observeFatigueBudget(after,q.linkId):null;passed=!!measured?.active&&measured.maxExposureDamage<=q.maxExposureDamage&&measured.dissipatedJ<=q.maxDissipatedJ&&measured.activeFraction+1e-12>=q.minActiveFraction;break;
  }
  case 'cohesive-mixed-hold':{
   req(keys(q,['kind','linkId','normalMode','minNormalN','minShearN','minMomentNm','minDurationS','minActiveFraction','maxDamage'])&&id(q.linkId)&&['tension','compression','magnitude'].includes(q.normalMode)&&[q.minNormalN,q.minShearN,q.minMomentNm].every(v=>num(v,1e-12,1e12))&&num(q.minDurationS,1e-6,1e9)&&num(q.minActiveFraction,1e-12,1)&&num(q.maxDamage,0,1),'mixed cohesive hold condition');
   measured=after.version===5?observeMixedCohesiveHold(after,q):null;passed=!!measured?.qualified;break;
  }
  case 'cohesive-proof-load':{
   req(keys(q,['kind','linkId','minActiveFraction','minShearN','minMomentNm','minDurationS'])&&id(q.linkId)&&num(q.minActiveFraction,1e-12,1)&&num(q.minShearN,0,1e12)&&num(q.minMomentNm,0,1e12)&&num(q.minDurationS,1e-6,1e9),'cohesive proof condition');
   measured=after.version===5?observeCohesiveProof(after,q):null;passed=!!measured?.qualified;break;
  }
  case 'interface-proof-hold':{
   req(keys(q,['kind','linkId','mode','minForceN','minDurationS'])&&id(q.linkId)&&['tension','compression','magnitude'].includes(q.mode)&&num(q.minForceN,1e-12,1e12)&&num(q.minDurationS,1e-6,1e9),'interface hold condition');
   measured=after.version===5?observeInterfaceHold(after,q):null;passed=!!measured?.qualified;break;
  }
  case 'interface-proof-load':{
   req(keys(q,['kind','linkId','minTensionN','minDurationS'])&&id(q.linkId)&&num(q.minTensionN,1e-12,1e12)&&num(q.minDurationS,1e-6,1e9),'interface proof condition');
   measured=after.version===5?observeInterfaceProof(after,q.linkId):null;
   passed=!!measured?.active&&!measured.fractureObserved&&measured.peakTensionN>=q.minTensionN&&measured.observedDurationS>=q.minDurationS;break;
  }
  case 'surface-excision-qualified':{
   req(keys(q,['kind','bodyId'])&&id(q.bodyId),'surface excision condition');
   measured=after.version===5?observeSurfaceExcision(after,q.bodyId):null;passed=!!measured?.qualified;break;
  }
  case 'surface-wear-eligible':
  case 'surface-wear-removed-at-most':{
   const eligible=q.kind==='surface-wear-eligible',field=eligible?'minG':'maxG';
   req(keys(q,['kind','bodyId',field])&&id(q.bodyId)&&nat(q[field])&&(!eligible||q[field]>0),'surface wear condition');
   const r=after.version===5?surfaceWearHistory(after).find(x=>x.bodyId===q.bodyId):null;
   measured=r?{eligibleG:r.eligibleG,removedG:r.removedG,epoch:r.epoch,status:r.status}:null;
   passed=!!r&&r.status==='active'&&(eligible?r.eligibleG>=q.minG:r.removedG<=q.maxG);break;
  }
  case 'instrument-load-path':{
   req(keys(q,['kind','gripGroup','jointIds','toolBodyId','workpieceBodyId','minGripForceN','minJointForceN','minContactImpulseNs'])&&id(q.gripGroup)&&id(q.toolBodyId)&&id(q.workpieceBodyId)&&q.toolBodyId!==q.workpieceBodyId&&Array.isArray(q.jointIds)&&q.jointIds.length>=1&&q.jointIds.length<=16&&q.jointIds.every(id)&&new Set(q.jointIds).size===q.jointIds.length&&num(q.minGripForceN,1e-12,1e8)&&num(q.minJointForceN,1e-12,1e8)&&num(q.minContactImpulseNs,1e-12,1e8),'instrument path witness');
   if(receipt?.kind!=='advance')break;
   const gs=before.mechanics.grips.filter(g=>g.group===q.gripGroup);
   if(!gs.length||!gs.every(g=>g.status==='active'&&g.b===gs[0].b&&after.mechanics.grips.some(x=>x.id===g.id&&x.status==='active')))break;
   let end=gs[0].b;const visited=new Set([end]);let connected=true;
   for(const id of q.jointIds){
    const j=before.mechanics.joints.find(j=>j.id===id);
    if(!j||!after.mechanics.joints.some(x=>x.id===id)||![j.a,j.b].includes(end)){connected=false;break;}
    end=j.a===end?j.b:j.a;if(visited.has(end)){connected=false;break;}visited.add(end);
   }
   if(!connected||end!==q.toolBodyId||visited.has(q.workpieceBodyId))break;
   measured=(receipt.result.gripReports??[]).map(sample=>{
    const gripForceN=Math.max(0,...sample.constraints.flatMap(c=>c.grips??[]).filter(g=>gs.some(x=>x.id===g.id)).map(g=>g.peakForceN));
    const jointForcesN=q.jointIds.map(id=>Math.max(0,...sample.constraints.flatMap(c=>c.joints??[]).filter(j=>j.id===id).map(j=>j.peakForceN)));
    const contactImpulseNs=(receipt.result.toolContactLoads??[]).filter(r=>r.outerSubstep===sample.outerSubstep&&r.toolBodyId===q.toolBodyId&&r.workpieceBodyId===q.workpieceBodyId).reduce((n,r)=>n+r.impulseMagnitudeSumNs,0);
    return {outerSubstep:sample.outerSubstep,gripForceN,jointForcesN,contactImpulseNs};
   });
   passed=measured.some(r=>r.gripForceN>=q.minGripForceN&&r.jointForcesN.every(n=>n>=q.minJointForceN)&&r.contactImpulseNs>=q.minContactImpulseNs);break;
  }
  case 'instrument-damage-at-most':{
   req(keys(q,['kind','jointId','maxDamage'])&&id(q.jointId)&&num(q.maxDamage,0,1),'instrument damage condition');
   const r=after.version===5?instrumentHistory(after).find(x=>x.jointId===q.jointId):null;
   measured=r?{damage:r.damage,status:r.status,loadedSamples:r.loadedSamples}:null;
   passed=!!r&&r.status==='active'&&r.damage<=q.maxDamage;break;
  }
  case 'body-speed-at-most':{
   req(keys(q,['kind','bodyId','maxMps'])&&id(q.bodyId)&&num(q.maxMps,0,1e6),'speed condition');
   const b=body(after,q.bodyId);if(!b)break;
   measured=Math.hypot(...b.velocityMps);passed=Number.isFinite(measured)&&measured<=q.maxMps;break;
  }
  case 'material-transfer':{
   req(keys(q,['kind','from','to','constituent','phase','grams'])&&id(q.from)&&id(q.to)&&q.from!==q.to&&nat(q.constituent)&&['solid','liquid','gas'].includes(q.phase)&&nat(q.grams)&&q.grams>0,'material transfer witness');
   const phase=['solid','liquid','gas'].indexOf(q.phase),stock=(s,id)=>s.matter.slots.find(x=>x.id===id)?.grams[q.constituent]?.[phase];
   const a=stock(before,q.from),b=stock(before,q.to),c=stock(after,q.from),d=stock(after,q.to);
   if(![a,b,c,d].every(nat))break;
   measured={sourceDebitG:a-c,targetCreditG:d-b};
   const native=receipt.kind==='circulate-material'?receipt.result.transfer:receipt.kind==='repair-tissue'?receipt.result.transfer:receipt.kind==='transfer-body-material'?receipt.result:null;
   const op=command.operation,raw=receipt.kind==='matter'?receipt.result:null;
   const rawWitness=raw&&op?.from===q.from&&op?.to===q.to&&raw.from===q.from&&raw.to===q.to&&(op.kind==='transfer-mixture'?raw.parts?.some(p=>p.constituent===q.constituent&&p.phase===q.phase&&p.grams===q.grams):op.constituent===q.constituent&&op.phase===q.phase&&raw.grams===q.grams);
   passed=(!!rawWitness||!!native&&native.from===q.from&&native.to===q.to&&native.grams===q.grams&&native.phase===q.phase)&&measured.sourceDebitG===q.grams&&measured.targetCreditG===q.grams;break;
  }
  case 'locomotion-sample':
  case 'locomotion-held':{
   req(keys(q,['kind','actorId','intentId','minProgressM'])&&id(q.actorId)&&id(q.intentId)&&(q.minProgressM===undefined||num(q.minProgressM,1e-12,1e6))&&(q.kind!=='locomotion-held'||q.minProgressM===undefined),'locomotion witness');
   const r=receipt.kind==='advance'?receipt.result.locomotion?.find(r=>r.actorId===q.actorId):null;
   const old=before.locomotion?.find(x=>x.actorId===q.actorId),now=after.locomotion?.find(x=>x.actorId===q.actorId);
   if(!r||!old||!now||r.intentId!==q.intentId||r.progress?.intentId!==q.intentId)break;
   measured={tick:now.controller.event.tick,phase:r.phase,mode:r.mode,status:r.progress.status,progressM:r.progress.progressM,doubleSupport:r.progress.doubleSupport};
   passed=now.controller.event.tick===old.controller.event.tick+1&&r.mode!=='stalled'&&(q.kind==='locomotion-held'?r.progress.status==='holding'&&r.progress.doubleSupport:q.minProgressM===undefined||Number.isFinite(r.progress.progressM)&&r.progress.progressM>=q.minProgressM);break;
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
 if(required)req(passed,'unmet physical witness '+q.kind+' '+(q.bodyId??q.group??q.jointId??q.linkId??''));
 return {kind:q.kind,passed,...(measured===null?{}:{measured})};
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
   if(cmd.kind==='matter')req(cmd.operation&&['transfer','excavate','mix','deposit','separate','transfer-mixture'].includes(cmd.operation.kind)&&caps.has(cmd.operation.actor),'declared material handling actor and operation');
   if(cmd.kind==='advance'){
    req((cmd.wrenches??[]).every(x=>caps.has(x.actor))&&(cmd.contractions??[]).every(x=>caps.has(x.actor)),'undeclared actuation actor');
    req(num(cmd.durationS,1e-6,1)&&state.mechanics.timeS-world.mechanics.timeS+cmd.durationS<=plan.maxDurationS+1e-12,'duration budget');
   }
   const out=pw.step(state,cmd);req(!out.retry,'unexpected native retry');state=out.state;
   req(state.matter.actors.length===original.size&&state.matter.actors.every(a=>original.has(a.id)&&nat(a.spentUJ-original.get(a.id))&&a.spentUJ-original.get(a.id)<=(caps.get(a.id)??0)),'actor work budget exceeded');
   const witnesses=(stage.witnesses??[]).map(q=>checkWitness(previous,state,q,out.receipt,cmd));
   stages.push({index:i,command:cmd,receipt:out.receipt,witnesses,physicalTimeS:state.mechanics.timeS});
  }catch(e){if(!(e instanceof RangeError))throw e;throw RangeError('HYDROS EXSECUTIO: stage '+i+' ('+stage.command.kind+') refused: '+String(e));}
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

// Only predicates of the current native state may govern branching.
export function observeCompositionCondition(s,q){
 req(['body-present','body-absent','joint-present','joint-absent','link-active','material-bound-link','grip-active','grip-released','contact','body-at','stock-at-least','body-speed-at-most','instrument-damage-at-most','surface-wear-eligible','surface-wear-removed-at-most','surface-excision-qualified','interface-proof-load','interface-proof-hold','cohesive-proof-load','cohesive-mixed-hold','cohesive-fatigue-budget','cohesive-alignment'].includes(q?.kind),'state condition required');
 return checkWitness(s,s,q,null,null,false);
}
