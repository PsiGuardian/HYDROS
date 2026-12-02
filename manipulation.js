// Generic reduced manipulation, axial link and ideal constraint primitives.
import {rigidInertia,rigidGeometry,mixedRigidInertia,mixedRigidEnvelope} from './rigid-contact.js';
const check=(x,m)=>{if(!x)throw new RangeError('HYDROS MANIPULATION: '+m)};
const num=(x,l,h)=>typeof x==='number'&&Number.isFinite(x)&&x>=l&&x<=h;
const v=x=>Array.isArray(x)&&x.length===3&&Array.from(x).every(a=>num(a,-1e6,1e6));
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,s)=>a.map(x=>x*s);
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],norm=a=>Math.hypot(...a);
const copy=x=>JSON.parse(JSON.stringify(x));
function valid(b){mixedRigidInertia(b);return copy(b);}
function envelope(b){if(b.shape.kind==='convex')return mixedRigidEnvelope(b);if(b.shape.kind==='sphere')return [0,1,2].map(()=>b.shape.radiusM);const q=b.orientation,w=q[0],x=q[1],y=q[2],z=q[3],R=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]];return R.map(row=>row.reduce((s,n,i)=>s+Math.abs(n)*b.shape.halfM[i],0));}
// Segment against OPEN expanded obstacle; touching is admitted, interior crossing refused.
function crosses(from,to,centre,half){let lo=0,hi=1;for(let i=0;i<3;i++){const a=from[i]-centre[i],d=to[i]-from[i],h=half[i];if(d===0){if(Math.abs(a)>=h)return false;continue;}const t1=(-h-a)/d,t2=(h-a)/d;lo=Math.max(lo,Math.min(t1,t2));hi=Math.min(hi,Math.max(t1,t2));if(lo>=hi)return false;}return lo<hi;}
export function planRigidCarry(body,obstacles,{path,actorPositionM,reachM,maxForceN,maxGripN,friction,gravityMps2=[0,-9.81,0],durationS,workBudgetJ}={}){
 const b=valid(body);check(!b.fixed&&norm(b.velocityMps)===0&&norm(b.angularMomentum)===0,'rest to rest only');
 check(Array.isArray(obstacles)&&obstacles.length<=2048&&Array.isArray(path)&&path.length>=2&&path.length<=64&&Array.from(path).every(v)&&v(actorPositionM)&&v(gravityMps2),'geometry');
 check(num(reachM,0,100)&&num(maxForceN,0,1e9)&&num(maxGripN,0,1e9)&&num(friction,0,2)&&num(durationS,1e-4,1e5)&&num(workBudgetJ,0,1e12),'limits');
 check(norm(sub(path[0],b.positionM))<1e-10,'path origin');
 const refuse=reason=>({accepted:false,reason,body:b,workJ:0});
 if(path.some(p=>norm(sub(p,actorPositionM))>reachM))return refuse('reach');
 const obs=Array.from(obstacles,valid).filter(o=>o.id!==b.id);check(new Set(obs.map(o=>o.id)).size===obs.length,'duplicate obstacles');
 if(obs.some(o=>norm(o.velocityMps)>0||norm(o.angularMomentum)>0))return refuse('moving obstacle');
 const bh=envelope(b);let length=0,segments=[],work=0,peakForce=0;
 for(let i=1;i<path.length;i++){const p=path[i-1],q=path[i],d=sub(q,p),l=norm(d);check(l>1e-10,'zero segment');length+=l;segments.push({p,q,d,l});for(const o of obs)if(crosses(p,q,o.positionM,add(bh,envelope(o))))return refuse('blocked path');}
 // Each segment has symmetric constant-acceleration halves and rest endpoints.
 // Duration proportional to segment length. Required force includes gravity.
 for(const s of segments){const t=durationS*s.l/length,acc=mul(s.d,4/t**2),f1=mul(sub(acc,gravityMps2),b.massKg),f2=mul(sub(mul(acc,-1),gravityMps2),b.massKg);
  peakForce=Math.max(peakForce,norm(f1),norm(f2));
  work+=Math.max(0,dot(f1,mul(s.d,.5)))+Math.max(0,dot(f2,mul(s.d,.5)));
 }
 if(peakForce>maxForceN)return refuse('force');if(peakForce>friction*maxGripN)return refuse('grip');if(work>workBudgetJ)return refuse('work');
 const final={...b,positionM:path[path.length-1].slice()};return {accepted:true,reason:null,body:final,workJ:work,peakForceN:peakForce,distanceM:length,durationS,gravityPotentialChangeJ:-b.massKg*dot(gravityMps2,sub(final.positionM,b.positionM))};
}
export function rigidImpulse(body,{impulseNs,pointM,durationS,maxForceN,maxTorqueNm,workBudgetJ}={}){
 const b=valid(body);check(!b.fixed&&v(impulseNs)&&v(pointM)&&num(durationS,1e-6,1e4)&&num(maxForceN,0,1e9)&&num(maxTorqueNm,0,1e12)&&num(workBudgetJ,0,1e12),'impulse input');
 const arm=sub(pointM,b.positionM),angular=cross(arm,impulseNs),force=norm(impulseNs)/durationS,torque=norm(angular)/durationS;
 const no=reason=>({accepted:false,reason,body:b,workJ:0});
 if(force>maxForceN||torque>maxTorqueNm)return no('effort');
 const energy=x=>.5*x.massKg*dot(x.velocityMps,x.velocityMps)+.5*dot(x.angularMomentum,mixedRigidInertia(x).angularRadps);
 const next={...b,velocityMps:add(b.velocityMps,mul(impulseNs,1/b.massKg)),angularMomentum:add(b.angularMomentum,angular)};
 valid(next);const delta=energy(next)-energy(b),work=Math.max(0,delta);if(work>workBudgetJ)return no('work');
 return {accepted:true,body:next,workJ:work,kineticChangeJ:delta,exportedWorkJ:Math.max(0,-delta),forceN:force,torqueNm:torque};
}
// Explicit axial link topology; no material created by joining two body identities.
export function createAxialLink(a,b,{id,restLengthM,stiffnessNpm,breakForceN}={}){
 a=valid(a);b=valid(b);check(a.id!==b.id&&typeof id==='string'&&id.length>0&&id.length<=128&&num(restLengthM,1e-6,1e5)&&num(stiffnessNpm,0,1e9)&&num(breakForceN,0,1e12),'link');
 return {version:1,id,a:a.id,b:b.id,restLengthM,stiffnessNpm,breakForceN,broken:false};
}
export function evaluateAxialLink(link,a,b){
 a=valid(a);b=valid(b);check(link?.version===1&&link.a===a.id&&link.b===b.id&&typeof link.broken==='boolean'&&num(link.restLengthM,1e-6,1e5)&&num(link.stiffnessNpm,0,1e9)&&num(link.breakForceN,0,1e12),'link');
 const d=sub(b.positionM,a.positionM),l=norm(d);check(l>1e-10,'coincident centres');
 const stretch=l-link.restLengthM,force=link.stiffnessNpm*stretch,stored=.5*link.stiffnessNpm*stretch**2;
 const broken=link.broken||Math.abs(force)>link.breakForceN;
 return {link:{...link,broken},forceOnAN:broken?[0,0,0]:mul(d,force/l),forceOnBN:broken?[0,0,0]:mul(d,-force/l),storedJ:broken?0:stored,fractureLossJ:!link.broken&&broken?stored:0,lengthM:l};
}
// Ideal scalar generalized-coordinate transformer, e.g. lever or rotational transmission.
// dx_out = ratio dx_in. Virtual work yields F_out = efficiency*F_in/ratio.
export function evaluateTransmission({ratio,inputEffort,inputDisplacement,efficiency}={}){
 check(num(ratio,1e-6,1e6)&&num(inputEffort,0,1e9)&&num(inputDisplacement,0,1e6)&&num(efficiency,0,1),'transmission');
 const inputWorkJ=inputEffort*inputDisplacement,outputEffort=efficiency*inputEffort/ratio,outputDisplacement=ratio*inputDisplacement,outputWorkJ=outputEffort*outputDisplacement;
 return {outputEffort,outputDisplacement,inputWorkJ,outputWorkJ,lossJ:inputWorkJ*(1-efficiency),residualJ:inputWorkJ-outputWorkJ-inputWorkJ*(1-efficiency)};
}
export const manipulationPort=Object.freeze({version:1,carry:planRigidCarry,impulse:rigidImpulse});
export const axialLinkPort=Object.freeze({version:1,create:createAxialLink,evaluate:evaluateAxialLink});
export const transmissionPort=Object.freeze({version:1,evaluate:evaluateTransmission});
