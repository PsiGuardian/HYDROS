// TRANSFIGURATIO v1: exact equal-volume partition of stationary axis-aligned boxes.
// Only secondary, unreserved anatomy. No duplicated budgets, no hidden topology.
import {preparePassivePartition,preparePassiveFusion,settlePassivePartition} from './vascularis.js';
import {partitionBox,partitionFraction,boxAngularVelocity,splitRigidBoxMotion,mergeRigidBoxMotion,activeAnatomicalPartitions} from './differentiatio.js';
import {prepareGrowthController,finishGrowthController} from './world-locomotion.js';
import {cinematicaPort as cin} from './cinematica.js';
import {spatialMatterPort as matter} from './spatial-matter.js';
import {convexWorldManifold,articulatedJointFrame,mixedRigidInertia} from './rigid-contact.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS TRANSFIGURATIO: '+m)};
const copy=x=>JSON.parse(JSON.stringify(x)),z=[0,0,0],zero=v=>v.every(n=>n===0),sub=(a,b)=>a.map((v,i)=>v-b[i]),add=(a,b)=>a.map((v,i)=>v+b[i]),norm=v=>Math.hypot(...v),same=(a,b)=>norm(sub(a,b))<=1e-10;
const id=x=>typeof x==='string'&&/^[A-Za-z0-9][A-Za-z0-9_.:-]{0,95}$/.test(x);
const keys=(x,allowed)=>x&&typeof x==='object'&&Object.keys(x).every(k=>allowed.includes(k));
const body=(s,id)=>s.mechanics.bodies.find(b=>b.id===id);
const slot=(s,id)=>s.matter.slots.find(b=>b.id===id);
const owned=(s,actor,id)=>s.actorSegments.some(b=>b.actorId===actor&&b.bodyId===id);
const frame=(s,j)=>articulatedJointFrame(body(s,j.a),body(s,j.b),j);
const inside=(b,p)=>p.every((v,i)=>Math.abs(v-b.positionM[i])<=b.shape.halfM[i]+1e-10);
const axisAlignedBox=b=>b&&!b.fixed&&b.shape.kind==='box'&&JSON.stringify(b.orientation)==='[1,0,0,0]';
const translating=(b,v)=>axisAlignedBox(b)&&b.velocityMps.every((x,i)=>x===v[i])&&zero(b.angularMomentum);
function reserved(s,id,allowed,gripMigration=false){return (!allowed?.includes(id)&&((s.genesis.vascularPolicy??[]).some(n=>n.compartments.some(c=>c.bodyId===id))||s.vascularPartitions?.some(p=>p.newBodyId===id)))||(s.genesis.fuelPolicy??[]).some(n=>n.sourceBodyId===id)||s.links.some(l=>l.a===id||l.b===id||l.materialSlot===id)||!gripMigration&&s.mechanics.grips.some(g=>g.a===id||g.b===id);}
function check(s,c,ids,allowed=null,rotating=false,gripMigration=false){
 req(s.version===5&&s.genesis.materialModel==='condensed-rigid-v1','condensed v5 required');
 const a=s.matter.actors.find(a=>a.id===c.actor),binding=s.actorBindings.find(x=>x.actorId===c.actor);
 req(a&&binding,'actor binding required');
 const activeController=s.locomotion?.find(b=>b.actorId===c.actor);
 if(rotating)req(!activeController&&!allowed&&!gripMigration,'rotating partition requires isolated nonvascular anatomy and no active gait');
 if(activeController){const e=activeController.controller.event;req(!ids.some(id=>e.profile.feet.includes(id)||id===activeController.controller.config.headingBodyId),'locomotor contact or heading body partition not supported');}
 const controller=prepareGrowthController(s,c.actor);
 const root=body(s,binding.bodyId),v=root.velocityMps;if(!rotating)req(zero(root.angularMomentum),'translation requires nonrotating primary');
 for(const id of ids){const b=body(s,id),x=slot(s,id);req(owned(s,c.actor,id)&&(rotating?axisAlignedBox(b):translating(b,v))&&x&&x.kind==='bulk'&&x.porosity===0&&!reserved(s,id,allowed,gripMigration)&&norm(sub(a.positionM,b.positionM))<=a.reachM,'resting unreserved secondary box or common translation required');}
 const joints=s.mechanics.joints.filter(j=>ids.includes(j.a)||ids.includes(j.b));
 if(rotating)req(joints.every(j=>j.ownerBody===binding.bodyId&&ids.includes(j.a)&&ids.includes(j.b)),'rotating partition requires isolated box or registered siblings');
 else req(joints.every(j=>j.ownerBody===binding.bodyId&&[j.a,j.b].every(id=>{const b=body(s,id);return b&&b.velocityMps.every((x,i)=>x===v[i])&&zero(b.angularMomentum)&&(id===binding.bodyId||owned(s,c.actor,id));})),'co-translating internal joints required');
 const grips=gripMigration?s.mechanics.grips.filter(g=>ids.includes(g.a)||ids.includes(g.b)):[];
 if(gripMigration){
  const obs=cin.observe(s.mechanics);
  req(grips.every(g=>g.status==='active'&&g.axisALocal===undefined&&s.mechanics.grips.filter(x=>x.group===g.group).length===1&&ids.includes(g.a)!==ids.includes(g.b)&&[g.a,g.b].every(id=>{const b=body(s,id);return axisAlignedBox(b)&&b.velocityMps.every((x,i)=>x===v[i])&&zero(b.angularMomentum)&&(id===binding.bodyId||owned(s,c.actor,id))&&norm(sub(a.positionM,b.positionM))<=a.reachM;})&&obs.grips.find(x=>x.id===g.id).anchorGapM<=1e-10),'active simple internal co-translating grips required');
 }
 return {a,owner:binding.bodyId,joints,controller,grips};
}
function nativeBody(s,b,shape,positionM,id,motion=null){const x=slot(s,id),massKg=x.grams.flat().reduce((n,g)=>n+g,0)/1000;return cin.create({gravityMps2:s.mechanics.gravityMps2,bodies:[{...b,...(motion?motion(massKg):{}),id,shape,positionM,massKg}],actuators:[]}).bodies[0];}
function moveJoints(s,joints,oldFrames,oldIds,newBodies){
 const out=[];
 for(const j of joints){
  const before=oldFrames.get(j.id),previous={a:j.a,b:j.b};
  for(const [end,anchor] of [['a','anchorALocalM'],['b','anchorBLocalM']]){
   if(!oldIds.includes(j[end]))continue;
   const p=end==='a'?before.anchorAWorldM:before.anchorBWorldM,b=newBodies.find(b=>inside(b,p));
   req(b,'anchor outside partition');j[end]=b.id;j[anchor]=sub(p,b.positionM);
  }
  req(j.a!==j.b,'joint collapses within merged body');
  const after=frame(s,j);
  req(same(before.anchorAWorldM,after.anchorAWorldM)&&same(before.anchorBWorldM,after.anchorBWorldM),'anchor world invariant');
  out.push({jointId:j.id,before:previous,after:{a:j.a,b:j.b},anchorAWorldM:after.anchorAWorldM,anchorBWorldM:after.anchorBWorldM});
 }
 return out;
}
function moveGrips(s,grips,oldFrames,oldIds,newBodies){
 const out=[],surface=(b,p)=>inside(b,p)&&p.some((x,i)=>Math.abs(Math.abs(x-b.positionM[i])-b.shape.halfM[i])<=1e-10);
 for(const g of grips){
  const prior=oldFrames.get(g.id),before={a:g.a,b:g.b};
  for(const [end,anchor] of [['a','anchorALocalM'],['b','anchorBLocalM']]){
   if(!oldIds.includes(g[end]))continue;
   const p=end==='a'?prior.anchorAWorldM:prior.anchorBWorldM,b=newBodies.find(b=>surface(b,p));
   req(b,'active grip anchor leaves represented surface');g[end]=b.id;g[anchor]=sub(p,b.positionM);
  }
  const a=body(s,g.a),b=body(s,g.b),pa=add(a.positionM,g.anchorALocalM),pb=add(b.positionM,g.anchorBLocalM);
  const pts=convexWorldManifold(a,b);
  req(g.a!==g.b&&surface(a,pa)&&surface(b,pb)&&same(pa,prior.anchorAWorldM)&&same(pb,prior.anchorBWorldM)&&same(pa,pb)&&pts.length>0&&pts.every(p=>Number.isFinite(p.depthM)&&p.depthM<=.0001),'active grip contact and anchor continuity');
  out.push({gripId:g.id,group:g.group,before,after:{a:g.a,b:g.b},anchorAWorldM:pa,anchorBWorldM:pb,preloadN:g.preloadN,maxForceN:g.maxForceN,maxTorqueNm:g.maxTorqueNm,status:g.status});
 }
 return out;
}
function noPenetration(s,bs){for(const b of bs)for(const y of s.mechanics.bodies)if(b.id!==y.id)req(convexWorldManifold(b,y).every(p=>Number.isFinite(p.depthM)&&p.depthM<=1e-10),'partition penetration');}
const equal=(a,b)=>JSON.stringify(a)===JSON.stringify(b);
function closure(s,before,oldBodies,newBodies,rational=false,rotating=false){
 const after=matter.audit(s.matter);
 req(equal(before, {...after,revision:before.revision}),'material and energy ledger');
 const mass=bs=>bs.reduce((n,b)=>n+b.massKg,0),moment=bs=>bs.reduce((p,b)=>add(p,b.positionM.map(x=>x*b.massKg)),z);
 const dot=(a,b)=>a.reduce((n,x,i)=>n+x*b[i],0),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
 const momentum=bs=>bs.reduce((p,b)=>add(p,b.velocityMps.map(x=>x*b.massKg)),z);
 const angular=bs=>bs.reduce((p,b)=>add(p,add(b.angularMomentum,cross(b.positionM,b.velocityMps.map(x=>x*b.massKg)))),z);
 const energy=bs=>bs.reduce((n,b)=>n+.5*b.massKg*dot(b.velocityMps,b.velocityMps)-b.massKg*dot(s.mechanics.gravityMps2,b.positionM)+(rotating?.5*dot(b.angularMomentum,boxAngularVelocity(b)):0),0);
 const P0=momentum(oldBodies),P1=momentum(newBodies),L0=angular(oldBodies),L1=angular(newBodies),E0=energy(oldBodies),E1=energy(newBodies);
 const dP=sub(P1,P0),dL=sub(L1,L0),dE=E1-E0;
 req((rational?Math.abs(mass(oldBodies)-mass(newBodies))<=1e-12*Math.max(1,mass(oldBodies)):mass(oldBodies)===mass(newBodies))&&same(moment(oldBodies),moment(newBodies)),'mass and first moment');
 req(norm(dP)<=1e-10*Math.max(1,norm(P0))&&norm(dL)<=1e-10*Math.max(1,norm(L0))&&Math.abs(dE)<=1e-10*Math.max(1,Math.abs(E0)),'mechanical balance');
 return {massKg:mass(newBodies),constituentDeltaG:before.constituentG.map(()=>0),momentumBeforeKgMps:P0,momentumAfterKgMps:P1,momentumDeltaKgMps:dP,angularMomentumBeforeKgM2ps:L0,angularMomentumAfterKgM2ps:L1,angularMomentumDeltaKgM2ps:dL,mechanicalEnergyBeforeJ:E0,mechanicalEnergyAfterJ:E1,mechanicalEnergyChangeJ:dE,workUJ:0,physicalTimeDeltaS:0};
}
export function splitAnatomicalBody(s,c){
 req(keys(c,['id','kind','expectedRevision','actor','bodyId','newBodyId','axis','seamJointId','vascularPartition','partitionRatio','rotationMode','constraintMigration'])&&id(c.newBodyId)&&id(c.seamJointId)&&[0,1,2].includes(c.axis),'split declaration');
 const ratio=c.partitionRatio;if(ratio!==undefined)partitionFraction(ratio);
 const rotating=c.rotationMode!==undefined;req(!rotating||c.rotationMode==='rigid-field-v1'&&c.vascularPartition===undefined,'rotation mode');
 const gripMigration=c.constraintMigration!==undefined;req(!gripMigration||c.constraintMigration==='simple-grip-v1'&&!rotating,'constraint migration mode');
 const vascular=preparePassivePartition(s,c),{a,owner,joints,controller,grips}=check(s,c,[c.bodyId],vascular?[c.bodyId]:null,rotating,gripMigration),old=body(s,c.bodyId);
 req(!body(s,c.newBodyId)&&!slot(s,c.newBodyId)&&!s.mechanics.joints.some(j=>j.id===c.seamJointId)&&!s.journal.some(j=>j.receipt.kind==='split-anatomical-body'&&(j.receipt.result.newBodyId===c.newBodyId||j.receipt.result.seamJointId===c.seamJointId)),'fresh topology identity');
 const before=matter.audit(s.matter),oldFrames=new Map(joints.map(j=>[j.id,frame(s,j)])),oldGripFrames=grips.length?new Map(cin.observe(s.mechanics).grips.map(g=>[g.id,g])):null;
 const half=old.shape.halfM.slice();half[c.axis]/=2;const shape={kind:'box',halfM:half};
 const off=z.map((_,i)=>i===c.axis?half[i]:0),partition=ratio===undefined?null:partitionBox(old.positionM,old.shape.halfM,c.axis,ratio);
 const left=partition?.left??sub(old.positionM,off),right=partition?.right??add(old.positionM,off);
 const op=matter.step(s.matter,{id:c.id,kind:'split-bulk',expectedRevision:s.matter.revision,actor:a.id,slot:old.id,otherId:c.newBodyId,positionM:left,otherPositionM:right,...(partition?{partitionRatio:ratio}:{})});req(!op.retry,'unexpected matter retry');s.matter=op.state;
 const shapes=partition?[{kind:'box',halfM:partition.leftHalf},{kind:'box',halfM:partition.rightHalf}]:[shape,shape];
 const motion=(shape,position)=>rotating?(m=>splitRigidBoxMotion(old,m,shape.halfM,position)):null;
 const bs=[nativeBody(s,old,shapes[0],left,old.id,motion(shapes[0],left)),nativeBody(s,old,shapes[1],right,c.newBodyId,motion(shapes[1],right))];
 s.mechanics.bodies=s.mechanics.bodies.map(b=>b.id===old.id?bs[0]:b);s.mechanics.bodies.push(bs[1]);s.mappedIds.push(c.newBodyId);s.actorSegments.push({actorId:a.id,bodyId:c.newBodyId});
 noPenetration(s,bs);
 const migratedJoints=moveJoints(s,joints,oldFrames,[old.id],bs),migratedGrips=moveGrips(s,grips,oldGripFrames,[old.id],bs);
 s.mechanics.cache=[];s.mechanics.lastStepS=0;
 s.mechanics=cin.attachJoint(s.mechanics,{id:c.seamJointId,ownerBody:owner,a:old.id,b:c.newBodyId,kind:'ball',contactIndex:'centroid',maxGapM:.001,maxForceN:a.forceN,maxTorqueNm:a.torqueNm,workUJ:0});
 const vascularMigration=settlePassivePartition(s,vascular),balance=closure(s,before,[old],bs,ratio!==undefined,rotating),controllerMigration=controller?finishGrowthController(s,a.id,controller):null;
 return {contractVersion:1,actorId:a.id,bodyId:old.id,newBodyId:c.newBodyId,seamJointId:c.seamJointId,axis:c.axis,...(gripMigration?{constraintMigration:c.constraintMigration,migratedGrips}:{}),...(rotating?{rotationMode:c.rotationMode}:{}),...(ratio!==undefined?{partitionRatio:copy(ratio)}:{}),...(controllerMigration?{controllerMigration}:{}),migratedJoints,...(vascularMigration?{vascularMigration}:{}),...balance,inertiaBefore:mixedRigidInertia(old),inertiasAfter:bs.map(b=>({bodyId:b.id,...mixedRigidInertia(b)})),model:rotating?'instantaneous axis-aligned rigid-field partition; no fracture work modeled':ratio===undefined?'equal co-translating nonrotating box partition; no fracture work modeled':'rational homogeneous co-translating nonrotating box partition; no fracture work modeled'};
}
export function mergeAnatomicalBodies(s,c){
 req(keys(c,['id','kind','expectedRevision','actor','bodyId','otherBodyId','seamJointId'])&&id(c.otherBodyId)&&id(c.seamJointId),'merge declaration');
 const original=s.journal.find(x=>x.receipt.kind==='split-anatomical-body'&&x.receipt.result.bodyId===c.bodyId&&x.receipt.result.newBodyId===c.otherBodyId&&x.receipt.result.seamJointId===c.seamJointId)?.receipt.result;
 req(original&&original.actorId===c.actor,'registered sibling partition');
 const open=activeAnatomicalPartitions(s.journal),target=open.find(p=>p.bodyId===c.bodyId&&p.newBodyId===c.otherBodyId&&p.seamJointId===c.seamJointId);
 req(target&&!open.some(p=>p.parentPartitionId===target.partitionId),'fusion requires descendant partitions closed');
 const ratio=original.partitionRatio,rotating=original.rotationMode==='rigid-field-v1',gripMigration=original.constraintMigration==='simple-grip-v1';
 const vascular=preparePassiveFusion(s,c,original),{a,joints,controller,grips}=check(s,c,[c.bodyId,c.otherBodyId],vascular?[c.bodyId,c.otherBodyId]:null,rotating,gripMigration),x=body(s,c.bodyId),y=body(s,c.otherBodyId),axis=original.axis,seam=joints.find(j=>j.id===c.seamJointId);
 req(seam&&seam.kind==='ball'&&seam.a===x.id&&seam.b===y.id&&frame(s,seam).anchorGapM<=1e-10,'intact relaxed seam');
 const match=ratio===undefined?equal(x.shape,y.shape):x.shape.halfM.every((h,i)=>i===axis?Math.abs(h-(h+y.shape.halfM[i])*partitionFraction(ratio))<=1e-10:Math.abs(h-y.shape.halfM[i])<=1e-10);
 req(match&&x.friction===y.friction&&x.restitution===y.restitution&&same(sub(y.positionM,x.positionM),z.map((_,i)=>i===axis?x.shape.halfM[i]+y.shape.halfM[i]:0)),'matching adjacent siblings');
 const external=joints.filter(j=>j.id!==seam.id);req(external.every(j=>![x.id,y.id].includes(j.a)||![x.id,y.id].includes(j.b)),'additional internal joint');
 const before=matter.audit(s.matter),oldFrames=new Map(external.map(j=>[j.id,frame(s,j)])),oldGripFrames=grips.length?new Map(cin.observe(s.mechanics).grips.map(g=>[g.id,g])):null;
 const op=matter.step(s.matter,{id:c.id,kind:'merge-bulk',expectedRevision:s.matter.revision,actor:a.id,slot:x.id,otherId:y.id,...(ratio!==undefined?{partitionRatio:ratio}:{})});req(!op.retry,'unexpected matter retry');s.matter=op.state;
 const half=x.shape.halfM.slice();half[axis]+=y.shape.halfM[axis];
 const centre=slot(s,x.id).positionM;
 const merged=nativeBody(s,x,{kind:'box',halfM:half},centre,x.id,rotating?(()=>mergeRigidBoxMotion(x,y,centre)):null);
 s.mechanics.joints=s.mechanics.joints.filter(j=>j.id!==seam.id);s.mechanics.bodies=s.mechanics.bodies.filter(b=>b.id!==y.id).map(b=>b.id===x.id?merged:b);
 s.mappedIds=s.mappedIds.filter(id=>id!==y.id);s.actorSegments=s.actorSegments.filter(b=>b.bodyId!==y.id);
 noPenetration(s,[merged]);const migratedJoints=moveJoints(s,external,oldFrames,[x.id,y.id],[merged]),migratedGrips=moveGrips(s,grips,oldGripFrames,[x.id,y.id],[merged]);
 s.mechanics.cache=[];s.mechanics.lastStepS=0;cin.observe(s.mechanics);
 const vascularMigration=settlePassivePartition(s,vascular,true),controllerMigration=controller?finishGrowthController(s,a.id,controller):null;
 return {contractVersion:1,actorId:a.id,bodyId:x.id,removedBodyId:y.id,removedSeamJointId:seam.id,...(gripMigration?{constraintMigration:original.constraintMigration,migratedGrips}:{}),...(controllerMigration?{controllerMigration}:{}),migratedJoints,...(vascularMigration?{vascularMigration}:{}),...closure(s,before,[x,y],[merged],ratio!==undefined,rotating),...(rotating?{rotationMode:original.rotationMode}:{}),...(ratio!==undefined?{partitionRatio:copy(ratio)}:{}),inertiaAfter:mixedRigidInertia(merged),model:rotating?'inverse instantaneous rigid-field partition; no fusion work modeled':ratio===undefined?'inverse equal co-translating nonrotating partition; no fusion work modeled':'inverse rational homogeneous co-translating nonrotating partition; no fusion work modeled'};
}
