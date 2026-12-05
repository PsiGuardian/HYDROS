// TRANSMISSIO: reduced straight longitudinal wheel dynamics. No world or clock.
import {validWorkBudget,debitWorkBudget} from "./work-budget.js";
const check=(ok,msg)=>{if(!ok)throw new RangeError('HYDROS TRANSMISSION: '+msg);};
const n=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
const clip=(x,l,h)=>Math.max(l,Math.min(h,x));
function prepare({wheels,groups,mode,state,driveTorqueNm,brakeTorqueNm,durationS,massKg,externalForceN=0}={}){
 check(Array.isArray(wheels)&&wheels.length>=1&&wheels.length<=16&&Array.isArray(groups)&&groups.length<=16&&['primary','all'].includes(mode),'topology');
 check(n(durationS,1e-5,.05)&&n(massKg,1,1e7)&&n(driveTorqueNm,-1e7,1e7)&&n(externalForceN,-1e8,1e8)&&n(state?.speedMps,-300,300)&&['primary','all'].includes(state?.mode),'interval');
 check(Array.isArray(state.angularRadS)&&state.angularRadS.length===wheels.length&&Array.from(state.angularRadS).every(x=>n(x,-1e5,1e5))&&Array.isArray(brakeTorqueNm)&&brakeTorqueNm.length===wheels.length,'state or brakes');
 const ids=new Map();const rows=Array.from(wheels,(w,i)=>{check(w&&typeof w.id==='string'&&w.id.length>0&&w.id.length<=64&&!ids.has(w.id)&&typeof w.driven==='boolean'&&typeof w.braked==='boolean'&&n(w.radiusM,.001,5)&&n(w.inertiaKgM2,.001,1e6)&&n(w.normalN,0,1e8)&&n(w.friction,0,10)&&n(w.slipStiffnessNsPerM,1,1e7)&&n(brakeTorqueNm[i],0,1e7)&&(w.braked||brakeTorqueNm[i]===0),'wheel');ids.set(w.id,i);return {...w,cap:w.normalN*w.friction,omega:state.angularRadS[i],brake:brakeTorqueNm[i],drive:0};});
 const used=new Set(),active=[];for(const g of groups){check(g&&Array.isArray(g.wheels)&&g.wheels.length>=1&&g.wheels.length<=2&&['open','limited-slip'].includes(g.kind)&&typeof g.primary==='boolean'&&n(g.weight,1e-6,1e6)&&n(g.biasRatio,1,20)&&(g.kind==='open'?g.biasRatio===1&&(g.couplingNmsPerRad??0)===0:g.wheels.length===2&&n(g.couplingNmsPerRad,1e-6,1e5)),'group');const indices=Array.from(g.wheels,id=>{const i=ids.get(id);check(i!==undefined&&rows[i].driven&&!used.has(i),'driven membership');used.add(i);return i;});if(g.primary||mode==='all')active.push({...g,indices});}
 check(rows.every((w,i)=>w.driven===used.has(i)),'unmapped driven wheel');
 check(driveTorqueNm===0||active.length>0,'no driven group');
 // Disconnected groups are unpowered, but their wheel states are not removed.
 const weight=active.reduce((s,g)=>s+g.weight,0),differentials=[];
 for(const g of active){const torque=driveTorqueNm*g.weight/weight;const [i,j]=g.indices;rows[i].drive=j===undefined?torque:torque/2;if(j===undefined)continue;rows[j].drive=torque-rows[i].drive;
  if(g.kind==='limited-slip'&&g.biasRatio>1&&torque!==0)differentials.push({i,j,cap:Math.abs(torque)*.5*(g.biasRatio-1)/(g.biasRatio+1),coupling:g.couplingNmsPerRad});
 }
 return {rows,dt:durationS,massKg,externalForceN,mode,state,differentials};
}
// Monotone scalar midpoint wheel equation. Try the linear tyre branch, then
// the appropriate saturated branch. Static brake complementarity at zero.
function wheelAt(w,v,dt,torque=w.drive){
 const D=2*w.inertiaKgM2/dt,r=w.radiusM,c=w.slipStiffnessNsPerM,cap=w.cap;
 const f=u=>clip(c*(r*u-v),-cap,cap),base=D*w.omega+torque;
 const need=base-r*f(0);let u=0,brake=need;
 if(Math.abs(need)>w.brake){brake=Math.sign(need)*w.brake;const rhs=base-brake;u=(rhs+r*c*v)/(D+r*r*c);const linear=c*(r*u-v);if(linear>cap)u=(rhs-r*cap)/D;else if(linear< -cap)u=(rhs+r*cap)/D;}
 // If a commanded brake can stop the wheel within this discrete interval,
 // use the zero-endpoint branch with bounded mean braking torque, not reflection.
 if(w.brake>0&&w.omega!==0&&w.omega*(2*u-w.omega)<0){const stop=w.omega/2,required=base-D*stop-r*f(stop);if(required*w.omega>=0&&Math.abs(required)<=w.brake){u=stop;brake=required;}}
 const force=f(u),slip=r*u-v,omegaAfter=2*u-w.omega;
 const stopped=w.brake>0&&u===w.omega/2&&w.omega!==0;
 const slope=Math.abs(c*slip)>=cap?0:((u===0||stopped)?-c:-c*D/(D+r*r*c));
 const torqueSlope=(u===0||stopped)?0:1/(D+(Math.abs(c*slip)>=cap?0:r*r*c));
 return {u,brake,force,slip,omegaAfter,slope,torqueSlope,torque,residual:D*(u-w.omega)-torque+brake+r*force};
}
// A passive limited-slip clutch transfers torque against relative rotation.
// Open groups bypass this solve completely. A clipped monotone scalar law
// closes the two wheel equations and the clutch constitutive relation.
function coupledWheels(rows,differentials,v,dt){
 const result=rows.map(w=>wheelAt(w,v,dt));let lossJ=0,clutchSolves=0;
 for(const {i,j,cap,coupling} of differentials){
  let a=result[i],b=result[j],t=0,lo=-cap,hi=cap,converged=false;
  for(let k=0;k<32;k++){
   clutchSolves++;
   const target=clip(coupling*(a.u-b.u),-cap,cap),res=t-target;
   if(Math.abs(res)<=1e-10*Math.max(1,cap)){converged=true;break;}
   if(res>0)hi=t;else lo=t;
   const next=t-res/(1+(Math.abs(target)<cap?coupling*(a.torqueSlope+b.torqueSlope):0));
   t=next>=lo&&next<=hi&&next!==t?next:(lo+hi)/2;
   a=wheelAt(rows[i],v,dt,rows[i].drive-t);b=wheelAt(rows[j],v,dt,rows[j].drive+t);
  }
  if(!converged)return null;
  const loss=t*(a.u-b.u)*dt;if(loss<0)return null;
  lossJ+=loss;result[i]=a;result[j]=b;
 }
 return {result,lossJ,clutchSolves};
}
/** Coupled midpoint translation and independent wheel spin. Total torque is
 * specified at ideal differential carriers, not at an engine crankshaft. */
export function stepTransmission(input={}){
 const {rows,dt,massKg,externalForceN,mode,state,differentials}=prepare(input);
 const refuse=reason=>({version:1,accepted:false,reason});
 const budget=state.budget===undefined?null:{...state.budget};
 if(budget)check(validWorkBudget(budget)&&n(input.maxMotorPowerW,0,1e10),'motor budget');
 const rate=rows.reduce((s,w)=>s+(w.cap>0?w.slipStiffnessNsPerM:0),0)/massKg+Math.max(...rows.map(w=>w.cap>0?w.slipStiffnessNsPerM*w.radiusM**2/w.inertiaKgM2:0));
 const clutchRate=Math.max(0,...differentials.map(d=>d.coupling*(1/rows[d.i].inertiaKgM2+1/rows[d.j].inertiaKgM2)));
 if(dt*(rate+clutchRate)>1)return refuse('slip-phase-envelope');
 if(mode!==state.mode&&(Math.abs(state.speedMps)>1e-9||state.angularRadS.some(w=>Math.abs(w)>1e-9)))return refuse('engagement-requires-rest');
 // Optional low-speed parked capture: a separate bounded Coulomb closure.
 // Only stationary spins, zero source/external force, and available brake
 // reaction can enter this branch. No velocity clamping or lost energy.
 const captureSpeed=input.parkingCaptureSpeedMps??0;
 check(n(captureSpeed,0,.05),'parking capture speed');
 let parkingCaps,parkingCapacity=0,parkingForce=0,captured=false;
 if(captureSpeed>0&&Math.abs(state.speedMps)>0&&Math.abs(state.speedMps)<=captureSpeed&&input.driveTorqueNm===0&&externalForceN===0&&mode===state.mode&&rows.every(w=>w.omega===0)){
  parkingCaps=rows.map(w=>Math.min(w.cap,w.brake/w.radiusM));parkingCapacity=parkingCaps.reduce((a,b)=>a+b,0);parkingForce=-massKg*state.speedMps/dt;
  captured=parkingCapacity>0&&Math.abs(parkingForce)<=parkingCapacity;
 }
 const D=2*massKg/dt,limit=rows.reduce((s,w)=>s+w.cap,0),free=state.speedMps+externalForceN/D;
 let lo=free-limit/D,hi=free+limit/D,v=free,result,solves=0,differentialLossJ=0,clutchSolves=0;
 // A safeguarded scalar Newton solve of the common chassis equation. The
 // normal case stays on one affine branch; bisection is only a bounded guard.
 if(captured){
  v=state.speedMps/2;
  result=rows.map((w,i)=>{const force=parkingForce*parkingCaps[i]/parkingCapacity,brake=-w.radiusM*force;return {u:0,brake,force,slip:-v,omegaAfter:0,torque:0,residual:brake+w.radiusM*force};});
 }else for(;solves<48;solves++){const coupled=coupledWheels(rows,differentials,v,dt);if(!coupled)return refuse('differential-residual');({result,lossJ:differentialLossJ}=coupled);clutchSolves+=coupled.clutchSolves;const res=D*(v-free)-result.reduce((s,w)=>s+w.force,0);if(Math.abs(res)<=1e-9*Math.max(1,limit,Math.abs(externalForceN)))break;if(res>0)hi=v;else lo=v;const next=v-res/(D-result.reduce((s,w)=>s+w.slope,0));v=next>lo&&next<hi?next:(lo+hi)/2;}
 if(solves===48)return refuse('longitudinal-residual');
 const speedMps=2*v-state.speedMps;if(!n(speedMps,-300,300)||result.some((x,i)=>!n(x.omegaAfter,-1e5,1e5)||Math.abs(x.residual)>1e-8*Math.max(1,Math.abs(x.torque),rows[i].brake,rows[i].cap*rows[i].radiusM)||x.brake*x.u< -1e-9||(rows[i].brake>0&&rows[i].omega*x.omegaAfter< -1e-10)))return refuse('wheel-envelope');
 const wheels=rows.map((w,i)=>{const x=result[i];return {id:w.id,driveTorqueNm:x.torque,baseDriveTorqueNm:w.drive,brakeTorqueNm:x.brake,forceN:x.force,slipMps:x.slip,angularRadS:x.omegaAfter,angleRad:x.u*dt,motorWorkJ:w.drive*x.u*dt,outputWorkJ:x.torque*x.u*dt,brakeLossJ:x.brake*x.u*dt,slipLossJ:x.force*x.slip*dt,deltaSpinJ:.5*w.inertiaKgM2*(x.omegaAfter-w.omega)*(x.omegaAfter+w.omega)};});
 const sum=k=>wheels.reduce((s,w)=>s+w[k],0),motorWorkJ=sum('motorWorkJ'),brakeLossJ=sum('brakeLossJ'),slipLossJ=sum('slipLossJ'),deltaSpinJ=sum('deltaSpinJ'),deltaTranslationJ=.5*massKg*(speedMps-state.speedMps)*(speedMps+state.speedMps),externalWorkJ=externalForceN*v*dt;
 const residualJ=motorWorkJ+externalWorkJ-brakeLossJ-slipLossJ-differentialLossJ-deltaSpinJ-deltaTranslationJ;
 if(!Number.isFinite(residualJ)||Math.abs(residualJ)>1e-7*Math.max(1,Math.abs(motorWorkJ),Math.abs(externalWorkJ),brakeLossJ,slipLossJ,differentialLossJ,Math.abs(deltaSpinJ),Math.abs(deltaTranslationJ)))return refuse('energy-residual');
 let sourceWorkUJ=0,roundingUJ=0;
 if(budget){if(motorWorkJ<0)return refuse('reverse-source-work');if(motorWorkJ/dt>input.maxMotorPowerW)return refuse('motor-power');sourceWorkUJ=Math.ceil(motorWorkJ*1e6);if(!debitWorkBudget(budget,sourceWorkUJ))return refuse('insufficient-work');roundingUJ=sourceWorkUJ-motorWorkJ*1e6;}
 return {version:1,accepted:true,state:{mode,speedMps,angularRadS:wheels.map(w=>w.angularRadS),...(budget?{budget}:{})},sourceWorkUJ,roundingUJ,distanceM:v*dt,wheels,solves:captured?0:solves+1,parkingCaptured:captured,clutchSolves,differentialLossJ,motorWorkJ,brakeLossJ,slipLossJ,deltaSpinJ,deltaTranslationJ,externalWorkJ,residualJ};
}
