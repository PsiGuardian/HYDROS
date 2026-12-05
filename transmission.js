// TRANSMISSIO: reduced straight longitudinal wheel dynamics. No world or clock.
const check=(ok,msg)=>{if(!ok)throw new RangeError('HYDROS TRANSMISSION: '+msg);};
const n=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
const clip=(x,l,h)=>Math.max(l,Math.min(h,x));
function prepare({wheels,groups,mode,state,driveTorqueNm,brakeTorqueNm,durationS,massKg,externalForceN=0}={}){
 check(Array.isArray(wheels)&&wheels.length>=1&&wheels.length<=16&&Array.isArray(groups)&&groups.length<=16&&['primary','all'].includes(mode),'topology');
 check(n(durationS,1e-5,.05)&&n(massKg,1,1e7)&&n(driveTorqueNm,-1e7,1e7)&&n(externalForceN,-1e8,1e8)&&n(state?.speedMps,-300,300)&&['primary','all'].includes(state?.mode),'interval');
 check(Array.isArray(state.angularRadS)&&state.angularRadS.length===wheels.length&&Array.from(state.angularRadS).every(x=>n(x,-1e5,1e5))&&Array.isArray(brakeTorqueNm)&&brakeTorqueNm.length===wheels.length,'state or brakes');
 const ids=new Map();const rows=Array.from(wheels,(w,i)=>{check(w&&typeof w.id==='string'&&w.id.length>0&&w.id.length<=64&&!ids.has(w.id)&&typeof w.driven==='boolean'&&typeof w.braked==='boolean'&&n(w.radiusM,.001,5)&&n(w.inertiaKgM2,.001,1e6)&&n(w.normalN,0,1e8)&&n(w.friction,0,10)&&n(w.slipStiffnessNsPerM,1,1e7)&&n(brakeTorqueNm[i],0,1e7)&&(w.braked||brakeTorqueNm[i]===0),'wheel');ids.set(w.id,i);return {...w,cap:w.normalN*w.friction,omega:state.angularRadS[i],brake:brakeTorqueNm[i],drive:0};});
 const used=new Set(),active=[];for(const g of groups){check(g&&Array.isArray(g.wheels)&&g.wheels.length>=1&&g.wheels.length<=2&&['open','biased'].includes(g.kind)&&typeof g.primary==='boolean'&&n(g.weight,1e-6,1e6)&&n(g.biasRatio,1,20)&&(g.kind!=='open'||g.biasRatio===1),'group');const indices=Array.from(g.wheels,id=>{const i=ids.get(id);check(i!==undefined&&rows[i].driven&&!used.has(i),'driven membership');used.add(i);return i;});if(g.primary||mode==='all')active.push({...g,indices});}
 check(rows.every((w,i)=>w.driven===used.has(i)),'unmapped driven wheel');
 check(driveTorqueNm===0||active.length>0,'no driven group');
 // Disconnected groups are unpowered, but their wheel states are not removed.
 const weight=active.reduce((s,g)=>s+g.weight,0);for(const g of active){const torque=driveTorqueNm*g.weight/weight;const [i,j]=g.indices;if(j===undefined){rows[i].drive=torque;continue;}const a=rows[i].cap*rows[i].radiusM,b=rows[j].cap*rows[j].radiusM;const share=g.kind==='open'||a+b===0?.5:clip(a/(a+b),1/(1+g.biasRatio),g.biasRatio/(1+g.biasRatio));rows[i].drive=torque*share;rows[j].drive=torque-rows[i].drive;}
 return {rows,dt:durationS,massKg,externalForceN,mode,state};
}
// Monotone scalar midpoint wheel equation. Try the linear tyre branch, then
// the appropriate saturated branch. Static brake complementarity at zero.
function wheelAt(w,v,dt){
 const D=2*w.inertiaKgM2/dt,r=w.radiusM,c=w.slipStiffnessNsPerM,cap=w.cap;
 const f=u=>clip(c*(r*u-v),-cap,cap),base=D*w.omega+w.drive;
 const need=base-r*f(0);let u=0,brake=need;
 if(Math.abs(need)>w.brake){brake=Math.sign(need)*w.brake;const rhs=base-brake;u=(rhs+r*c*v)/(D+r*r*c);const linear=c*(r*u-v);if(linear>cap)u=(rhs-r*cap)/D;else if(linear< -cap)u=(rhs+r*cap)/D;}
 // If a commanded brake can stop the wheel within this discrete interval,
 // use the zero-endpoint branch with bounded mean braking torque, not reflection.
 if(w.brake>0&&w.omega!==0&&w.omega*(2*u-w.omega)<0){const stop=w.omega/2,required=base-D*stop-r*f(stop);if(required*w.omega>=0&&Math.abs(required)<=w.brake){u=stop;brake=required;}}
 const force=f(u),slip=r*u-v,omegaAfter=2*u-w.omega;
 const stopped=w.brake>0&&u===w.omega/2&&w.omega!==0;
 const slope=Math.abs(c*slip)>=cap?0:((u===0||stopped)?-c:-c*D/(D+r*r*c));
 return {u,brake,force,slip,omegaAfter,slope,residual:D*(u-w.omega)-w.drive+brake+r*force};
}
/** Coupled midpoint translation and independent wheel spin. Total torque is
 * specified at the wheel outputs, not at an engine shaft. No gear/clutch model. */
export function stepTransmission(input={}){
 const {rows,dt,massKg,externalForceN,mode,state}=prepare(input);
 const refuse=reason=>({version:1,accepted:false,reason});
 const rate=rows.reduce((s,w)=>s+(w.cap>0?w.slipStiffnessNsPerM:0),0)/massKg+Math.max(...rows.map(w=>w.cap>0?w.slipStiffnessNsPerM*w.radiusM**2/w.inertiaKgM2:0));
 if(dt*rate>1)return refuse('slip-phase-envelope');
 if(mode!==state.mode&&(Math.abs(state.speedMps)>1e-9||state.angularRadS.some(w=>Math.abs(w)>1e-9)))return refuse('engagement-requires-rest');
 const D=2*massKg/dt,limit=rows.reduce((s,w)=>s+w.cap,0),free=state.speedMps+externalForceN/D;
 let lo=free-limit/D,hi=free+limit/D,v=free,result,solves=0;
 // A safeguarded scalar Newton solve of the common chassis equation. The
 // normal case stays on one affine branch; bisection is only a bounded guard.
 for(;solves<48;solves++){result=rows.map(w=>wheelAt(w,v,dt));const res=D*(v-free)-result.reduce((s,w)=>s+w.force,0);if(Math.abs(res)<=1e-9*Math.max(1,limit,Math.abs(externalForceN)))break;if(res>0)hi=v;else lo=v;const next=v-res/(D-result.reduce((s,w)=>s+w.slope,0));v=next>lo&&next<hi?next:(lo+hi)/2;}
 if(solves===48)return refuse('longitudinal-residual');
 const speedMps=2*v-state.speedMps;if(!n(speedMps,-300,300)||result.some((x,i)=>!n(x.omegaAfter,-1e5,1e5)||Math.abs(x.residual)>1e-8*Math.max(1,Math.abs(rows[i].drive),rows[i].brake,rows[i].cap*rows[i].radiusM)||x.brake*x.u< -1e-9||(rows[i].brake>0&&rows[i].omega*x.omegaAfter< -1e-10)))return refuse('wheel-envelope');
 const wheels=rows.map((w,i)=>{const x=result[i];return {id:w.id,driveTorqueNm:w.drive,brakeTorqueNm:x.brake,forceN:x.force,slipMps:x.slip,angularRadS:x.omegaAfter,angleRad:x.u*dt,motorWorkJ:w.drive*x.u*dt,brakeLossJ:x.brake*x.u*dt,slipLossJ:x.force*x.slip*dt,deltaSpinJ:.5*w.inertiaKgM2*(x.omegaAfter-w.omega)*(x.omegaAfter+w.omega)};});
 const sum=k=>wheels.reduce((s,w)=>s+w[k],0),motorWorkJ=sum('motorWorkJ'),brakeLossJ=sum('brakeLossJ'),slipLossJ=sum('slipLossJ'),deltaSpinJ=sum('deltaSpinJ'),deltaTranslationJ=.5*massKg*(speedMps-state.speedMps)*(speedMps+state.speedMps),externalWorkJ=externalForceN*v*dt;
 const residualJ=motorWorkJ+externalWorkJ-brakeLossJ-slipLossJ-deltaSpinJ-deltaTranslationJ;
 if(!Number.isFinite(residualJ)||Math.abs(residualJ)>1e-7*Math.max(1,Math.abs(motorWorkJ),Math.abs(externalWorkJ),brakeLossJ,slipLossJ,Math.abs(deltaSpinJ),Math.abs(deltaTranslationJ)))return refuse('energy-residual');
 return {version:1,accepted:true,state:{mode,speedMps,angularRadS:wheels.map(w=>w.angularRadS)},distanceM:v*dt,wheels,solves:solves+1,motorWorkJ,brakeLossJ,slipLossJ,deltaSpinJ,deltaTranslationJ,externalWorkJ,residualJ};
}
