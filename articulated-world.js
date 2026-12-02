// Generic articulated solid world; native collision solver, sampled reciprocal motor effort.
import {createConvexHybridWorld} from './hybrid-world.js';
import {articulatedJointFrame,convexWorldManifold,mixedRigidInertia,stepPersistentRigidWorld} from './rigid-contact.js';
import {linearTimeOfImpact} from './linear-ccd.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS JOINT: '+m)};
const num=(x,l,h)=>typeof x==='number'&&Number.isFinite(x)&&x>=l&&x<=h;
const v=x=>Array.isArray(x)&&x.length===3&&Array.from(x).every(n=>num(n,-1e6,1e6));
const id=x=>typeof x==='string'&&x.length>0&&x.length<=96;
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k);
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const norm=x=>Math.hypot(...x),unit=x=>mul(x,1/norm(x)),copy=x=>JSON.parse(JSON.stringify(x));
const axes=[[1,0,0],[0,1,0],[0,0,1]];
function rot(q,v){const t=mul(cross(q.slice(1),v),2);return add(v,add(mul(t,q[0]),cross(q.slice(1),t)));}
const local=(b,p)=>rot([b.orientation[0],...mul(b.orientation.slice(1),-1)],p);
const kinetic=b=>b.fixed?0:.5*b.massKg*dot(b.velocityMps,b.velocityMps)+.5*dot(b.angularMomentum,mixedRigidInertia(b).angularRadps);
const nat=x=>Number.isSafeInteger(x)&&x>=0&&x<=1e15;
const unitVec=x=>v(x)&&Math.abs(norm(x)-1)<1e-8;
function validate(s){
 req(s?.version===7&&Array.isArray(s.joints)&&s.joints.length<=(s.populationProfile==='scala-v1'?1024:s.populationProfile==='multitudo-v1'?256:32)&&Array.isArray(s.bodies)&&s.bodies.length<=(s.populationProfile==='scala-v1'?1280:s.populationProfile==='multitudo-v1'?320:128)&&num(s.timeS,0,1e9),'state');
 createConvexHybridWorld(s);const ids=new Map(s.bodies.map(b=>[b.id,b])),pairs=new Set();
 req(new Set(s.joints.map(j=>j.id)).size===s.joints.length,'duplicate joint');
 for(const j of s.joints){const a=ids.get(j.a),b=ids.get(j.b);req(id(j.id)&&a&&b&&a!==b&&!(a.fixed&&b.fixed)&&['ball','hinge','slider'].includes(j.kind)&&v(j.anchorALocalM)&&v(j.anchorBLocalM)&&num(j.maxGapM,1e-5,.05)&&num(j.maxForceN,0,1e8)&&num(j.maxTorqueNm,0,1e10),'joint');
 const key=JSON.stringify([j.a,j.b].sort());req(!pairs.has(key),'duplicate pair');pairs.add(key);
 req(j.kind!=='ball'||j.initialUJ===0,'passive ball joint budget');
 req(nat(j.initialUJ)&&nat(j.remainingUJ)&&nat(j.spentUJ)&&j.initialUJ===j.remainingUJ+j.spentUJ&&num(j.maxMotorEffort,0,j.kind==='hinge'?j.maxTorqueNm:j.kind==='slider'?j.maxForceN:0),'motor ledger');
 if(j.kind!=='ball'){const bound=j.kind==='hinge'?3:100;req(unitVec(j.axisALocal)&&unitVec(j.axisBLocal)&&unitVec(j.refALocal)&&unitVec(j.refBLocal)&&Math.abs(dot(j.axisALocal,j.refALocal))<1e-8&&Math.abs(dot(j.axisBLocal,j.refBLocal))<1e-8&&num(j.min,-bound,0)&&num(j.max,0,bound)&&j.min<j.max&&num(j.limitTolerance,1e-5,.05)&&num(j.maxAxisErrorRad,.001,.2),'axis or limits');}
 }return ids;
}
export function validateArticulatedSnapshot(s){validate(s);}
export function createArticulatedWorld(config){const s={...createConvexHybridWorld(config),version:7,joints:[]};validate(s);return s;}
export function attachArticulatedJoint(state,c){
 const ids=validate(state),a=ids.get(c?.a),b=ids.get(c?.b);req(a&&b&&a!==b&&id(c.id)&&state.joints.length<(state.populationProfile==='scala-v1'?1024:state.populationProfile==='multitudo-v1'?256:32),'identity');
 const pts=convexWorldManifold(a,b);
 // Explicit opt-in patch centroid, within the convex hull of native contact points.
 let p=pts[c.contactIndex];if(c.contactIndex==='centroid'&&pts.length){const n=pts[0].normal;req(pts.every(x=>dot(x.normal,n)>1-1e-8&&Math.abs(dot(sub(x.pointM,pts[0].pointM),n))<=.0001),'nonplanar contact patch');p={pointM:mul(pts.reduce((s,x)=>add(s,x.pointM),[0,0,0]),1/pts.length),depthM:Math.max(...pts.map(x=>x.depthM))};}
 req((Number.isInteger(c.contactIndex)||c.contactIndex==='centroid')&&p&&p.depthM<=.0001,'confirmed contact required');
 const j={id:c.id,a:a.id,b:b.id,kind:c.kind,anchorALocalM:local(a,sub(p.pointM,a.positionM)),anchorBLocalM:local(b,sub(p.pointM,b.positionM)),maxForceN:c.maxForceN,maxTorqueNm:c.maxTorqueNm,maxGapM:c.maxGapM,maxMotorEffort:c.maxMotorEffort??0,initialUJ:c.workUJ??0,remainingUJ:c.workUJ??0,spentUJ:0};
 if(c.kind!=='ball'){req(unitVec(c.axisWorld),'axis');const n=c.axisWorld,u=unit(cross(n,axes.reduce((a,b)=>Math.abs(dot(n,a))<Math.abs(dot(n,b))?a:b)));Object.assign(j,{axisALocal:local(a,n),axisBLocal:local(b,n),refALocal:local(a,u),refBLocal:local(b,u),min:c.min,max:c.max,limitTolerance:c.limitTolerance,maxAxisErrorRad:c.maxAxisErrorRad});}
 const s=copy(state);s.joints.push(j);validate(s);return copy(s);
}
export function detachArticulatedJoint(state,jointId){validate(state);const s=copy(state),j=s.joints.find(j=>j.id===jointId);req(j,'joint identity');s.joints=s.joints.filter(j=>j.id!==jointId);return {state:s,receipt:{jointId,unspentUJ:j.remainingUJ,spentUJ:j.spentUJ}};}
export function applySampledJointMotor(s,j,effort,h,indices=null){
 const i=indices?indices.get(j.a):s.bodies.findIndex(b=>b.id===j.a),k=indices?indices.get(j.b):s.bodies.findIndex(b=>b.id===j.b);
 req(s.bodies[i]?.id===j.a&&s.bodies[k]?.id===j.b,'motor endpoint indices');const a=s.bodies[i],b=s.bodies[k],f=articulatedJointFrame(a,b,j),q=j.kind==='hinge'?f.angleRad:f.displacementM;
 req(q!==null,'motor frame');const applied=(q<=j.min&&effort<0)||(q>=j.max&&effort>0)?0:effort;
 const impulse=mul(f.axisWorld,applied*h),hinge=j.kind==='hinge';
 const kick=(b,sign)=>{if(b.fixed)return b;const J=mul(impulse,sign);return hinge?{...b,angularMomentum:add(b.angularMomentum,J)}:{...b,velocityMps:add(b.velocityMps,mul(J,1/b.massKg)),angularMomentum:add(b.angularMomentum,cross(sub(f.pointM,b.positionM),J))};};
 const aa=kick(a,-1),bb=kick(b,1),delta=kinetic(aa)+kinetic(bb)-kinetic(a)-kinetic(b),debit=Math.ceil(Math.max(0,delta)*1e6);
 req(nat(debit)&&debit<=j.remainingUJ,'motor work budget');j.remainingUJ-=debit;j.spentUJ+=debit;s.bodies[i]=aa;s.bodies[k]=bb;
 return {jointId:j.id,kind:j.kind,effort:applied,impulseOnB:impulse,impulseOnA:mul(impulse,-1),impulseUnit:hinge?'kg*m^2/s':'N*s',kineticChangeJ:delta,workUJ:debit,exportedWorkJ:Math.max(0,-delta)};
}
export function stepArticulatedWorld(state,{durationS,substeps=1,iterations=48,skinM=.0001,maxSteps=4096,motors=[]}={}){
 validate(state);req(num(durationS,1e-6,1)&&Number.isInteger(substeps)&&substeps>=1&&substeps<=128&&durationS/substeps>=1e-6&&Number.isInteger(iterations)&&iterations>=1&&iterations<=64&&num(skinM,1e-6,.001)&&Number.isInteger(maxSteps)&&maxSteps>=1&&maxSteps<=4096,'options');
 req(Array.isArray(motors)&&motors.length<=(state.populationProfile==='scala-v1'?1024:state.populationProfile==='multitudo-v1'?256:32)&&new Set(motors.map(x=>x.jointId)).size===motors.length,'motors');
 for(const m of motors){const j=state.joints.find(j=>j.id===m.jointId);req(j&&j.kind!=='ball'&&num(m.effort,-j.maxMotorEffort,j.maxMotorEffort),'motor capacity');}
 let s=copy(state),first=null,last=null,work=0,workUJ=0,motorChangeJ=0,freeDriftJ=0,impulseChangeJ=0,projectionChangeJ=0;
 const h=durationS/substeps,receipts=[],reactions=[];
 for(let k=0;k<substeps;k++){
  let change=0;for(const m of motors){const r=applySampledJointMotor(s,s.joints.find(j=>j.id===m.jointId),m.effort,h);change+=r.kineticChangeJ;workUJ+=r.workUJ;req(nat(workUJ),'aggregate work');receipts.push({...r,substep:k});}
  const out=stepPersistentRigidWorld({...s,version:2},{durationS:h,iterations},{skinM,maxSteps,query:linearTimeOfImpact,convex:true,broadphase:true,joints:s.joints});
  if(first===null)first=out.report.beforeJ-change;last=out.report.afterJ;motorChangeJ+=change;work+=out.report.work;req(work<=20000000,'work cap');
  freeDriftJ+=out.report.freeDriftJ;impulseChangeJ+=out.report.impulseChangeJ;projectionChangeJ+=out.report.projectionChangeJ;reactions.push({substep:k,joints:out.report.joints});s={...out.state,version:7,joints:s.joints};
 }s.timeS=state.timeS+durationS;validate(s);return copy({state:s,report:{beforeJ:first,afterJ:last,motorChangeJ,workUJ,freeDriftJ,impulseChangeJ,projectionChangeJ,closureJ:last-first-motorChangeJ-freeDriftJ-impulseChangeJ-projectionChangeJ,work,receipts,reactions}});
}
export function observeArticulatedJoints(s){const ids=validate(s);return copy(s.joints.map(j=>({...j,...articulatedJointFrame(ids.get(j.a),ids.get(j.b),j)})));}
export const articulatedWorldPort=Object.freeze({version:1,create:createArticulatedWorld,attach:attachArticulatedJoint,detach:detachArticulatedJoint,step:stepArticulatedWorld,observe:observeArticulatedJoints});
