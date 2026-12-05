// TRANSMISSIO: reduced straight longitudinal wheel dynamics. No world or clock.
import {solveSmallLinear} from "./numeric-kernel.js";
import {validWorkBudget,admitSourceWork} from "./work-budget.js";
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
/** Reuse the validated TRANSMISSIO topology and carrier allocation without stepping.
 * NORMALIS currently supports open groups only; active LSD requires a coupled clutch law. */
export function allocateWheelTorques(input={}){
 const {rows,differentials}=prepare(input);
 if(differentials.length)return {version:1,accepted:false,reason:'limited-slip-not-coupled'};
 return {version:1,accepted:true,wheels:rows.map(w=>({id:w.id,driveTorqueNm:w.drive,brakeCapacityNm:w.brake}))};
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
 const speed=i=>Array.isArray(v)?v[i]:v;
 const result=rows.map((w,i)=>wheelAt(w,speed(i),dt));let lossJ=0,clutchSolves=0;
 for(const {i,j,cap,coupling} of differentials){
  let a=result[i],b=result[j],t=0,lo=-cap,hi=cap,converged=false;
  for(let k=0;k<32;k++){
   clutchSolves++;
   const target=clip(coupling*(a.u-b.u),-cap,cap),res=t-target;
   if(Math.abs(res)<=1e-10*Math.max(1,cap)){converged=true;break;}
   if(res>0)hi=t;else lo=t;
   const next=t-res/(1+(Math.abs(target)<cap?coupling*(a.torqueSlope+b.torqueSlope):0));
   t=next>=lo&&next<=hi&&next!==t?next:(lo+hi)/2;
   a=wheelAt(rows[i],speed(i),dt,rows[i].drive-t);b=wheelAt(rows[j],speed(j),dt,rows[j].drive+t);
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
 const debit=admitSourceWork(budget,motorWorkJ,dt,input.maxMotorPowerW);if(!debit.accepted)return refuse(debit.reason);
 return {version:1,accepted:true,state:{mode,speedMps,angularRadS:wheels.map(w=>w.angularRadS),...(budget?{budget}:{})},...debit,distanceM:v*dt,wheels,solves:captured?0:solves+1,parkingCaptured:captured,clutchSolves,differentialLossJ,motorWorkJ,brakeLossJ,slipLossJ,deltaSpinJ,deltaTranslationJ,externalWorkJ,residualJ};
}

/** Straight or curved planar motion, with independent wheel spin. All vectors
 * use the chassis frame at interval start: +x cross, +z forward, positive yaw
 * rotates forward toward +x. The midpoint orientation is part of the solve.
 * Suspension, terrain and steering actuator dynamics are not inferred. */
export function stepPlanarTransmission(input={}){
 const {rows,dt,massKg,externalForceN,mode,state,differentials}=prepare(input);
 const refuse=reason=>({version:1,accepted:false,reason});
 const inertia=input.yawInertiaKgM2,lat=state.lateralMps,yaw=state.yawRateRadS;
 check(n(inertia,.01,1e9)&&n(lat,-300,300)&&n(yaw,-30,30)&&externalForceN===0,'planar state or force');
 const wrenchExternal=input.externalWrench??[0,0,0];check(Array.isArray(wrenchExternal)&&wrenchExternal.length===3&&Array.from(wrenchExternal).every(x=>n(x,-1e8,1e8)),'external wrench');
 const capture=input.parkingCaptureSpeedMps??0;check(n(capture,0,.05),'parking capture speed');
 const offset=input.contactFrameVelocityMps??[0,0];check(Array.isArray(offset)&&offset.length===2&&Array.from(offset).every(x=>n(x,-5,5)),'contact frame velocity');
 for(const w of rows)check(n(w.crossM,-100,100)&&n(w.longM,-100,100)&&n(w.steerRad,-.8,.8)&&n(w.lateralStiffnessNsPerM,1,1e7),'planar wheel');
 const budget=state.budget===undefined?null:{...state.budget};
 if(budget)check(validWorkBudget(budget)&&n(input.maxMotorPowerW,0,1e10),'motor budget');
 if(mode!==state.mode&&(lat!==0||yaw!==0||state.speedMps!==0||rows.some(w=>w.omega!==0)))return refuse('engagement-requires-rest');
 const old=[lat,state.speedMps,yaw],mass=[massKg,massKg,inertia];
 const span=Math.max(...rows.map(w=>Math.hypot(w.crossM,w.longM)));
 // Bound the relaxation rate of the admitted reduced model. It is an accuracy
 // guard, not a continuous impact or nonlinear convergence certificate.
 const rate=rows.reduce((s,w)=>s+(w.cap>0?Math.max(w.slipStiffnessNsPerM,w.lateralStiffnessNsPerM)*(1/massKg+(w.crossM**2+w.longM**2)/inertia):0),0)+Math.max(...rows.map(w=>w.cap>0?w.slipStiffnessNsPerM*w.radiusM**2/w.inertiaKgM2:0))+Math.max(0,...differentials.map(d=>d.coupling*(1/rows[d.i].inertiaKgM2+1/rows[d.j].inertiaKgM2)));
 if(dt*rate>1||Math.abs(yaw)*dt>.05)return refuse('planar-phase-envelope');
 const geometry=q=>{const h=q[2]*dt/2,c=Math.cos(h),s=Math.sin(h);return rows.map(w=>{const x=c*w.crossM+s*w.longM,z=-s*w.crossM+c*w.longM,t=h+w.steerRad,tx=Math.sin(t),tz=Math.cos(t),vx=q[0]+q[2]*z+c*offset[0]+s*offset[1],vz=q[1]-q[2]*x-s*offset[0]+c*offset[1];return {x,z,tx,tz,long:vx*tx+vz*tz,cross:vx*tz-vz*tx};});};
 let q=old.slice(),result,geo,forces,lossJ=0,clutchSolves=0,solves=0,captured=false;
 // A low-speed parked capture allocates a bounded dissipative wrench, without
 // snapping any velocity or erasing yaw energy. Wheels must be locked first.
 if(capture>0&&Math.hypot(lat,state.speedMps)+Math.abs(yaw)*span<=capture&&(old.some(x=>x!==0)||wrenchExternal.some(x=>x!==0))&&input.driveTorqueNm===0&&rows.every(w=>w.omega===0)){
  const mid=old.map(x=>x/2),g=geometry(mid),columns=g.flatMap(a=>[[1,0,a.z],[0,1,-a.x]]),A=mass.map((_,i)=>mass.map((_,j)=>columns.reduce((v,a)=>v+a[i]*a[j],0))),lambda=solveSmallLinear(A,old.map((x,i)=>-mass[i]*x/dt-wrenchExternal[i]));
  if(lambda){const trial=g.map((a,i)=>{const fx=lambda[0]+lambda[2]*a.z,fz=lambda[1]-lambda[2]*a.x,long=fx*a.tx+fz*a.tz,cross=fx*a.tz-fz*a.tx;return {fx,fz,long,cross,slip:-a.long,brake:-rows[i].radiusM*long};});
   if(trial.every((f,i)=>Math.hypot(f.fx,f.fz)<=rows[i].cap&&Math.abs(f.brake)<=rows[i].brake&&f.long*f.slip-f.cross*g[i].cross>=0)){
    captured=true;q=mid;geo=g;forces=trial;result=trial.map(f=>({u:0,omegaAfter:0,torque:0,brake:f.brake,force:f.long,slip:f.slip,residual:0}));
   }
  }
 }
 if(!captured){
  // Lateral-priority reduced friction circle. The longitudinal solver uses
  // the remaining radial capacity, never a second independent friction cap.
  for(;solves<48;solves++){
   geo=geometry(q);const lateral=geo.map((g,i)=>clip(-rows[i].lateralStiffnessNsPerM*g.cross,-rows[i].cap,rows[i].cap));
   const local=rows.map((w,i)=>({...w,cap:Math.sqrt(Math.max(0,(w.cap-Math.abs(lateral[i]))*(w.cap+Math.abs(lateral[i]))))}));
   const coupled=coupledWheels(local,differentials,geo.map(g=>g.long),dt);if(!coupled)return refuse('differential-residual');({result,lossJ}=coupled);clutchSolves+=coupled.clutchSolves;
   forces=result.map((r,i)=>({fx:r.force*geo[i].tx+lateral[i]*geo[i].tz,fz:r.force*geo[i].tz-lateral[i]*geo[i].tx,long:r.force,cross:lateral[i],slip:r.slip}));
   const wrench=wrenchExternal.slice();for(let i=0;i<rows.length;i++){const f=forces[i];wrench[0]+=f.fx;wrench[1]+=f.fz;wrench[2]+=geo[i].z*f.fx-geo[i].x*f.fz;}
   const residual=q.map((v,i)=>2*mass[i]*(v-old[i])/dt-wrench[i]);
   if(residual.every((r,i)=>Math.abs(r)<=1e-10*Math.max(1,Math.abs(wrench[i]),rows.reduce((s,w)=>s+w.cap,0)*(i===2?Math.max(1,span):1))))break;
   q=wrench.map((f,i)=>old[i]+dt*f/(2*mass[i]));
  }
  if(solves===48)return refuse('planar-residual');
 }
 const next=q.map((v,i)=>2*v-old[i]),dh=q[2]*dt,c=Math.cos(dh),s=Math.sin(dh);
 if(!n(next[2],-30,30)||Math.abs(dh)>.05||!n(next[0],-300,300)||!n(next[1],-300,300)||result.some((r,i)=>!n(r.omegaAfter,-1e5,1e5)||Math.abs(r.residual)>1e-8*Math.max(1,Math.abs(r.torque),rows[i].brake,rows[i].cap*rows[i].radiusM)||r.brake*r.u< -1e-9||(rows[i].brake>0&&rows[i].omega*r.omegaAfter< -1e-10)))return refuse('wheel-envelope');
 const wheels=rows.map((w,i)=>{const r=result[i],f=forces[i],g=geo[i];return {id:w.id,driveTorqueNm:r.torque,brakeTorqueNm:r.brake,forceN:f.long,lateralForceN:f.cross,forceXN:f.fx,forceZN:f.fz,slipMps:r.slip,lateralSlipMps:g.cross,angularRadS:r.omegaAfter,angleRad:r.u*dt,motorWorkJ:w.drive*r.u*dt,brakeLossJ:r.brake*r.u*dt,slipLossJ:(f.long*r.slip-f.cross*g.cross)*dt,deltaSpinJ:.5*w.inertiaKgM2*(r.omegaAfter-w.omega)*(r.omegaAfter+w.omega)};});
 const half=dh/2,ox=Math.cos(half)*offset[0]+Math.sin(half)*offset[1],oz=-Math.sin(half)*offset[0]+Math.cos(half)*offset[1];
 const contactExchangeJ=wheels.reduce((v,w)=>v+(w.forceXN*ox+w.forceZN*oz)*dt,0);
 const sum=k=>wheels.reduce((v,w)=>v+w[k],0),motorWorkJ=sum('motorWorkJ'),brakeLossJ=sum('brakeLossJ'),slipLossJ=sum('slipLossJ'),deltaSpinJ=sum('deltaSpinJ'),deltaTranslationJ=.5*massKg*((next[0]-old[0])*(next[0]+old[0])+(next[1]-old[1])*(next[1]+old[1])),deltaYawJ=.5*inertia*(next[2]-yaw)*(next[2]+yaw),externalWorkJ=wrenchExternal.reduce((sum,f,i)=>sum+f*q[i]*dt,0),residualJ=motorWorkJ+externalWorkJ-brakeLossJ-slipLossJ-lossJ-deltaSpinJ-deltaTranslationJ-deltaYawJ-contactExchangeJ;
 if(!Number.isFinite(residualJ)||Math.abs(residualJ)>1e-7*Math.max(1,Math.abs(motorWorkJ),Math.abs(externalWorkJ),brakeLossJ,slipLossJ,lossJ,Math.abs(deltaSpinJ),Math.abs(deltaTranslationJ),Math.abs(deltaYawJ),Math.abs(contactExchangeJ))||wheels.some((w,i)=>w.slipLossJ< -1e-10||Math.hypot(w.forceN,w.lateralForceN)>rows[i].cap+1e-8))return refuse('energy-or-friction-residual');
 const debit=admitSourceWork(budget,motorWorkJ,dt,input.maxMotorPowerW);if(!debit.accepted)return refuse(debit.reason);
 return {version:1,accepted:true,state:{mode,speedMps:s*next[0]+c*next[1],lateralMps:c*next[0]-s*next[1],yawRateRadS:next[2],angularRadS:wheels.map(w=>w.angularRadS),...(budget?{budget}:{})},...debit,dxM:q[0]*dt,dzM:q[1]*dt,dHeadingRad:dh,distanceM:Math.hypot(q[0],q[1])*dt,wheels,solves:captured?0:solves+1,clutchSolves,parkingCaptured:captured,motorWorkJ,brakeLossJ,slipLossJ,differentialLossJ:lossJ,deltaSpinJ,deltaTranslationJ,deltaYawJ,contactExchangeJ,externalWorkJ,residualJ};
}

// Geometric Ackermann setpoint; steering actuation work and compliance are not modeled.
export function evaluateAckermannSteering({wheelbaseM,frontTrackM,centerSteerRad}={}){
 check(n(wheelbaseM,.01,100)&&n(frontTrackM,.01,100)&&n(centerSteerRad,-.6,.6),'steering geometry');
 const curvature=Math.tan(centerSteerRad)/wheelbaseM;
 check(Math.abs(curvature)*frontTrackM/2<1,'steering singularity');
 const leftRad=Math.atan2(curvature*wheelbaseM,1-curvature*frontTrackM/2),rightRad=Math.atan2(curvature*wheelbaseM,1+curvature*frontTrackM/2);
 check(Math.abs(leftRad)<=.8&&Math.abs(rightRad)<=.8,'steering angle envelope');
 return {version:1,leftRad,rightRad,curvaturePerM:curvature};
}
