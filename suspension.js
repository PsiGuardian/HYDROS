// Quasi-static vertical support of a rigid small-angle chassis on four columns.
// This query is not a dynamic integrator; no mass or energy state is mutated.
import {solveSmallLinear} from "./numeric-kernel.js";
const requireValue=(ok,msg)=>{if(!ok)throw new RangeError('HYDROS SUSPENSION: '+msg);};
const n=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
function prepare({supports,downwardForceN,requiredLongMomentNm=0,requiredCrossMomentNm=0,maxSlope=.15}={},allowStops=false){
 requireValue(Array.isArray(supports)&&supports.length===4&&n(downwardForceN,1,1e7)&&n(requiredLongMomentNm,-1e8,1e8)&&n(requiredCrossMomentNm,-1e8,1e8)&&n(maxSlope,1e-5,.3),'configuration');
 const seen=new Set();
 const rows=Array.from(supports,s=>{
  requireValue(s&&typeof s.id==='string'&&s.id.length>0&&s.id.length<=64&&!seen.has(s.id)&&n(s.longM,-100,100)&&n(s.crossM,-100,100)&&n(s.groundHeightM,-1e5,1e5)&&n(s.freeLengthM,.001,10)&&n(s.suspensionStiffnessNpm,1,1e9)&&n(s.tireStiffnessNpm,1,1e9)&&n(s.maxSuspensionCompressionM,0,s.freeLengthM)&&n(s.maxTireCompressionM,0,s.freeLengthM)&&n(s.contactAreaM2,1e-6,100)&&n(s.allowablePressurePa,1,1e10),'support');seen.add(s.id);
  const k=1/(1/s.suspensionStiffnessNpm+1/s.tireStiffnessNpm);
  if(!allowStops){requireValue(s.bumpStop===undefined,'bump stop');return {...s,k};}
  const hinges=[{thresholdM:0,k}];
  if(s.bumpStop!==undefined){const b=s.bumpStop;
   requireValue(allowStops&&b&&n(b.engageCompressionM,0,s.maxSuspensionCompressionM)&&b.engageCompressionM<s.maxSuspensionCompressionM&&n(b.stiffnessNpm,1,1e9),'bump stop');
   const thresholdM=b.engageCompressionM*(1+s.suspensionStiffnessNpm/s.tireStiffnessNpm),k2=1/(1/(s.suspensionStiffnessNpm+b.stiffnessNpm)+1/s.tireStiffnessNpm);
   hinges.push({thresholdM,k:k2-k});
  }
  return {...s,k,hinges};
 });
 const scale=Math.max(...rows.map(s=>Math.hypot(s.longM,s.crossM)));requireValue(scale>=.001,'support span');
 const datum=rows[0].groundHeightM;
 for(const r of rows){r.a=[1,r.longM/scale,r.crossM/scale];r.top=r.groundHeightM-datum+r.freeLengthM;}
 return {rows,scale,datum,load:[downwardForceN,requiredLongMomentNm/scale,requiredCrossMomentNm/scale],maxSlope};
}
/** Applied load moments are the required first moments of upward vertical
 * reactions about the chassis reference. All supports use world vertical axes. */
export function evaluateSuspensionSupport(input){
 const {rows,scale,datum,load,maxSlope}=prepare(input);let attempts=0;
 // A stable 3-DOF configuration requires at least three independent contacts.
 // Ordinary four-wheel contact uses one solve. Only lift-off tries triples.
 for(const mask of [15,7,11,13,14]){
  attempts++;const a=Array.from({length:3},()=>[0,0,0]),b=load.map(x=>-x);
  for(let i=0;i<4;i++)if(mask&(1<<i)){const r=rows[i];for(let j=0;j<3;j++){b[j]+=r.k*r.a[j]*r.top;for(let l=0;l<3;l++)a[j][l]+=r.k*r.a[j]*r.a[l];}}
  const q=solveSmallLinear(a,b,1e-12);if(!q||!q.every(Number.isFinite))continue;
  const delta=rows.map(r=>r.top-dot(r.a,q));
  // Refuse the exactly marginal supporting polygon instead of assigning a
  // fictitious restoring stiffness to a contact with zero reaction.
  if(delta.some((d,i)=>(mask&(1<<i))?d<=1e-10:d>1e-10))continue;
  const wheels=rows.map((r,i)=>{
   const active=!!(mask&(1<<i)),forceN=active?r.k*delta[i]:0;
   const suspensionCompressionM=forceN/r.suspensionStiffnessNpm,tireCompressionM=forceN/r.tireStiffnessNpm;
   return {id:r.id,active,forceN,gapM:active?0:Math.max(0,-delta[i]),suspensionCompressionM,tireCompressionM,pressurePa:forceN/r.contactAreaM2,elasticJ:.5*forceN*(suspensionCompressionM+tireCompressionM)};
  });
  const residual=load.map((v,j)=>wheels.reduce((s,w,i)=>s+w.forceN*rows[i].a[j],0)-v);
  if(residual.some((r,j)=>Math.abs(r)>1e-8*Math.max(1,load[0],Math.abs(load[j]))))continue;
  const longSlope=q[1]/scale,crossSlope=q[2]/scale,heightM=datum+q[0],elasticJ=wheels.reduce((s,w)=>s+w.elasticJ,0);
  let reason=null;
  if(Math.hypot(longSlope,crossSlope)>maxSlope)reason='small-angle-envelope';
  else if(wheels.some((w,i)=>w.suspensionCompressionM>rows[i].maxSuspensionCompressionM||w.tireCompressionM>rows[i].maxTireCompressionM))reason='compression-limit';
  else if(wheels.some((w,i)=>w.pressurePa>rows[i].allowablePressurePa))reason='bearing-limit';
  return {version:1,accepted:reason===null,reason,activeMask:mask,attempts,heightM,longSlope,crossSlope,wheels,elasticJ,forceResidualN:residual[0],longMomentResidualNm:residual[1]*scale,crossMomentResidualNm:residual[2]*scale};
 }
 return {version:1,accepted:false,reason:'no-stable-support',attempts};
}
/** Work of prescribed vertical support displacement, between equilibria of
 * the same linear system and fixed load. Active set must remain unchanged;
 * interpolation then remains within the admitted convex envelope. */
export function evaluateSuspensionDisplacement({initial,groundHeightsM}={}){
 requireValue(Array.isArray(groundHeightsM)&&groundHeightsM.length===4&&Array.from(groundHeightsM).every(h=>n(h,-1e5,1e5)),'displacement');
 const before=evaluateSuspensionSupport(initial);if(!before.accepted)return {version:1,accepted:false,reason:'initial-'+before.reason,before};
 const after=evaluateSuspensionSupport({...initial,supports:initial.supports.map((s,i)=>({...s,groundHeightM:groundHeightsM[i]}))});
 if(!after.accepted||before.activeMask!==after.activeMask)return {version:1,accepted:false,reason:after.accepted?'contact-transition':'final-'+after.reason,before,after};
 const supportWorkJ=before.wheels.reduce((sum,w,i)=>sum+.5*(w.forceN+after.wheels[i].forceN)*(groundHeightsM[i]-initial.supports[i].groundHeightM),0);
 const deltaElasticJ=after.elasticJ-before.elasticJ,deltaLoadPotentialJ=initial.downwardForceN*(after.heightM-before.heightM)+(initial.requiredLongMomentNm??0)*(after.longSlope-before.longSlope)+(initial.requiredCrossMomentNm??0)*(after.crossSlope-before.crossSlope);
 return {version:1,accepted:true,before,after,supportWorkJ,deltaElasticJ,deltaLoadPotentialJ,residualJ:supportWorkJ-deltaElasticJ-deltaLoadPotentialJ};
}

/** One explicit, reduced dynamic interval with four maintained vertical contacts.
 * Implicit midpoint for the linear heave/pitch/roll system; no internal substeps.
 * Damping is an equivalent parallel dashpot per series elastic support. */
export function stepSuspensionMidpoint(input){return stepReducedSuspension(input,false);}

// Average derivative of 1/2*k*max(d,0)^2 along the discrete linear path.
// This stable piecewise form avoids subtracting nearly equal squared energies.
function hingeMean(k,a,b){
 if(a>=0&&b>=0)return k*(a+b)/2;
 if(a<=0&&b<=0)return 0;
 const p=Math.max(a,b);return .5*k*p*(p/Math.abs(b-a));
}
function hingeForce(row,d){return row.hinges.reduce((f,h)=>f+h.k*Math.max(0,d-h.thresholdM),0);}
function hingeEnergy(row,d){return row.hinges.reduce((e,h)=>e+.5*h.k*Math.max(0,d-h.thresholdM)**2,0);}

/** Explicit undamped unilateral interval, including optional elastic bump stops.
 * Events are crossings of the discrete linear compression path, not exact TOI
 * of the continuous system. No hidden time subdivision or impulse is applied. */
export function stepSuspensionUnilateral(input){return stepReducedSuspension(input,true);}
function stepReducedSuspension({config,state,groundHeightsM,durationS,massKg,pitchInertiaKgM2,rollInertiaKgM2,dampingNspm}={},unilateral){
 const {rows,scale,datum,load,maxSlope}=prepare(config,unilateral),dt=durationS;
 requireValue(n(dt,1e-5,.1)&&[massKg,pitchInertiaKgM2,rollInertiaKgM2].every(x=>n(x,.01,1e9))&&Array.isArray(dampingNspm)&&dampingNspm.length===4&&Array.from(dampingNspm).every(x=>n(x,0,1e8))&&Array.isArray(groundHeightsM)&&groundHeightsM.length===4&&Array.from(groundHeightsM).every(x=>n(x,-1e5,1e5)),'dynamic interval');
 requireValue(!unilateral||dampingNspm.every(x=>x===0),'unilateral damping unsupported');
 const q0=[state?.heightM-datum,state?.longSlope*scale,state?.crossSlope*scale],v0=[state?.verticalMps,state?.longSlopePerS*scale,state?.crossSlopePerS*scale];
 requireValue(n(state?.heightM,-1e5,1e5)&&q0.every(x=>Number.isFinite(x))&&v0.every(x=>n(x,-1000,1000)),'dynamic state');
 const mass=[massKg,pitchInertiaKgM2/scale**2,rollInertiaKgM2/scale**2];
 // A trace upper bound on the squared undamped modal frequencies. The
 // phase cap is an accuracy admission, not a proof of arbitrary forcing fidelity.
 const frequencyBound=Math.sqrt(rows.reduce((s,r)=>s+(unilateral?r.hinges.reduce((k,h)=>k+h.k,0):r.k)*r.a.reduce((v,x,i)=>v+x*x/mass[i],0),0));
 const maxDurationS=Math.min(.1,.5/frequencyBound);
 const refuse=reason=>({version:1,accepted:false,reason,maxDurationS});
 if(dt>maxDurationS)return refuse('phase-envelope');
 const qEndTop=rows.map((r,i)=>groundHeightsM[i]-datum+r.freeLengthM),groundDelta=rows.map((r,i)=>groundHeightsM[i]-r.groundHeightM);
 const A=mass.map((m,i)=>[0,0,0].map((_,j)=>i===j?2*m/dt:0)),b=mass.map((m,i)=>2*m*v0[i]/dt-load[i]);
 const d0=unilateral?rows.map(r=>r.top-dot(r.a,q0)):null;
 for(let i=0;i<4;i++){const r=rows[i],c=dampingNspm[i],topMid=(r.top+qEndTop[i])/2;
  // Initial active-set tangent. With no crossings this is the exact solve.
  const active=unilateral?r.hinges.filter(h=>d0[i]>h.thresholdM):null;
  const stiffness=unilateral?active.reduce((s,h)=>s+h.k,0):r.k,offset=unilateral?active.reduce((s,h)=>s+h.k*h.thresholdM,0):0;
  for(let j=0;j<3;j++){b[j]+=r.a[j]*(stiffness*(topMid-dot(r.a,q0))-offset+c*groundDelta[i]/dt);for(let k=0;k<3;k++)A[j][k]+=(stiffness*dt/2+c)*r.a[j]*r.a[k];}}
 let vMid=solveSmallLinear(A,b,1e-12),solves=1;
 if(!vMid||!vMid.every(Number.isFinite))return refuse('dynamic-singular');
 if(unilateral){
  // Correct only if a hinge changes branch. The modal cap bounds the
  // mass-norm Lipschitz constant of this fixed-tangent correction by 1/16.
  // Iterations are algebraic, not physical substeps; a residual must pass.
  for(;;){
   const d1=rows.map((r,i)=>qEndTop[i]-dot(r.a,q0)-dt*dot(r.a,vMid));
   const forces=rows.map((r,i)=>r.hinges.reduce((f,h)=>f+hingeMean(h.k,d0[i]-h.thresholdM,d1[i]-h.thresholdM),0));
   const residual=mass.map((m,j)=>forces.reduce((f,x,i)=>f+x*rows[i].a[j],-load[j])-2*m*(vMid[j]-v0[j])/dt);
   const scaleF=Math.max(1,...load.map(Math.abs),...forces,mass[0]*Math.abs(vMid[0]-v0[0])*2/dt);
   if(residual.every(x=>Math.abs(x)<=1e-11*scaleF))break;
   if(solves>=16)return refuse('contact-solve-residual');
   const correction=solveSmallLinear(A,residual,1e-12);solves++;
   if(!correction||!correction.every(Number.isFinite))return refuse('dynamic-singular');
   vMid=vMid.map((x,j)=>x+correction[j]);
  }
 }
 const q1=q0.map((q,i)=>q+dt*vMid[i]),v1=v0.map((v,i)=>2*vMid[i]-v);
 if(Math.hypot(q0[1],q0[2])/scale>maxSlope||Math.hypot(q1[1],q1[2])/scale>maxSlope)return refuse('small-angle-envelope');
 if(!v1.every(x=>n(x,-1000,1000)))return refuse('velocity-envelope');
 const events=unilateral?[]:null;
 const wheels=rows.map((r,i)=>{
  const d0=r.top-dot(r.a,q0),d1=qEndTop[i]-dot(r.a,q1),rate=(d1-d0)/dt,dampingForceN=dampingNspm[i]*rate;
  const spring0N=unilateral?hingeForce(r,d0):r.k*d0,spring1N=unilateral?hingeForce(r,d1):r.k*d1,force0N=spring0N+dampingForceN,force1N=spring1N+dampingForceN;
  const midForceN=unilateral?r.hinges.reduce((f,h)=>f+hingeMean(h.k,d0-h.thresholdM,d1-h.thresholdM),0):(force0N+force1N)/2;
  const maxSpringN=Math.max(spring0N,spring1N),maxCompression=Math.max(0,d0,d1),tireCompressionM=spring1N/r.tireStiffnessNpm;
  const suspensionCompressionM=unilateral?Math.max(0,d1)-tireCompressionM:spring1N/r.suspensionStiffnessNpm;
  if(unilateral)for(const [h,hinge] of r.hinges.entries()){
   const a=d0-hinge.thresholdM,b=d1-hinge.thresholdM;
   if((a>0)!==(b>0))events.push({id:r.id,kind:h===0?(b>0?'contact-enter':'contact-exit'):(b>0?'stop-engage':'stop-release'),offsetS:dt*(a/(a-b))});
  }
  return {id:r.id,compressionBeforeM:d0,compressionAfterM:d1,forceBeforeN:force0N,forceAfterN:force1N,midForceN,dampingForceN,suspensionCompressionM,tireCompressionM,elasticBeforeJ:unilateral?hingeEnergy(r,d0):.5*r.k*d0*d0,elasticAfterJ:unilateral?hingeEnergy(r,d1):.5*r.k*d1*d1,dampingLossJ:dampingNspm[i]*rate*rate*dt,supportWorkJ:midForceN*groundDelta[i],contact:d0>0&&d1>0&&force0N>0&&force1N>0,compressionOK:(unilateral?maxCompression-maxSpringN/r.tireStiffnessNpm:maxSpringN/r.suspensionStiffnessNpm)<=r.maxSuspensionCompressionM&&maxSpringN/r.tireStiffnessNpm<=r.maxTireCompressionM,bearingOK:Math.max(force0N,force1N)/r.contactAreaM2<=r.allowablePressurePa};
 });
 if(!unilateral&&wheels.some(w=>!w.contact))return refuse('contact-transition');
 if(wheels.some(w=>!w.compressionOK))return refuse('compression-limit');
 if(wheels.some(w=>!w.bearingOK))return refuse('bearing-limit');
 const total=k=>wheels.reduce((s,w)=>s+w[k],0),kinetic=v=>v.reduce((s,x,i)=>s+.5*mass[i]*x*x,0);
 const deltaKineticJ=kinetic(v1)-kinetic(v0),deltaElasticJ=total('elasticAfterJ')-total('elasticBeforeJ'),deltaLoadPotentialJ=dot(load,q1.map((x,i)=>x-q0[i])),dampingLossJ=total('dampingLossJ'),supportWorkJ=total('supportWorkJ');
 const residualJ=supportWorkJ-dampingLossJ-deltaKineticJ-deltaElasticJ-deltaLoadPotentialJ;
 if(!Number.isFinite(residualJ)||Math.abs(residualJ)>1e-8*Math.max(1,Math.abs(supportWorkJ),dampingLossJ,Math.abs(deltaKineticJ),Math.abs(deltaElasticJ),Math.abs(deltaLoadPotentialJ)))return refuse('energy-residual');
 const next={heightM:datum+q1[0],longSlope:q1[1]/scale,crossSlope:q1[2]/scale,verticalMps:v1[0],longSlopePerS:v1[1]/scale,crossSlopePerS:v1[2]/scale};
 if(!n(next.heightM,-1e5,1e5))return refuse('height-envelope');
 return {version:1,accepted:true,reason:null,maxDurationS,state:next,wheels,supportWorkJ,deltaKineticJ,deltaElasticJ,deltaLoadPotentialJ,dampingLossJ,residualJ,...(unilateral?{solves,activeMaskBefore:wheels.reduce((m,w,i)=>m|(w.compressionBeforeM>0?1<<i:0),0),activeMaskAfter:wheels.reduce((m,w,i)=>m|(w.compressionAfterM>0?1<<i:0),0),events:events.sort((a,b)=>a.offsetS-b.offsetS)}:{})};
}

// INERTIA: independent vertical wheel masses, with a damped bilateral
// suspension and a unilateral elastic tire. All motion is prescribed in
// one fixed small-angle frame. Reuse CONTACTUS hinge quadrature and solver.
function prepareInertia(input){
 const {config,sprungMassKg,wheelMassKg,tireRadiusM,pitchInertiaKgM2,rollInertiaKgM2,dampingNspm,maxExtensionM,gravityMps2=9.81}=input;
 const four=(v,l,h)=>Array.isArray(v)&&v.length===4&&Array.from(v).every(x=>n(x,l,h));
 requireValue([sprungMassKg,pitchInertiaKgM2,rollInertiaKgM2].every(x=>n(x,.01,1e9))&&four(wheelMassKg,.01,1e5)&&four(tireRadiusM,.001,5)&&four(dampingNspm,0,1e8)&&four(maxExtensionM,0,5)&&n(gravityMps2,.001,100),'inertia parameters');
 const totalMassKg=sprungMassKg+wheelMassKg.reduce((s,x)=>s+x,0);
 requireValue(n(config?.downwardForceN,1,1e7)&&Math.abs(config.downwardForceN-totalMassKg*gravityMps2)<=1e-8*config.downwardForceN,'total weight');
 const sprungConfig={...config,downwardForceN:sprungMassKg*gravityMps2};
 const {rows,scale,datum,load,maxSlope}=prepare(sprungConfig,true);
 requireValue(rows.every((r,i)=>r.freeLengthM>tireRadiusM[i]),'free suspension length');
 const mass=[sprungMassKg,pitchInertiaKgM2/scale**2,rollInertiaKgM2/scale**2,...wheelMassKg];
 const loads=[...load,...wheelMassKg.map(m=>m*gravityMps2)];
 return {rows,scale,datum,load:loads,mass,maxSlope,sprungConfig,totalMassKg};
}
/** Build a four-contact equilibrium without inventing vertical wheel kinetic
 * energy. Inactive bump stops only; refuse unsupported starting configurations. */
export function initializeSuspensionInertia(input={}){
 const p=prepareInertia(input),{rows,sprungConfig}=p,g=input.gravityMps2??9.81;
 const effective=sprungConfig.supports.map((s,i)=>{const {bumpStop,...plain}=s;return {...plain,groundHeightM:s.groundHeightM-input.wheelMassKg[i]*g/s.tireStiffnessNpm};});
 const q=evaluateSuspensionSupport({...sprungConfig,supports:effective});
 if(!q.accepted||q.activeMask!==15)return {version:1,accepted:false,reason:q.reason??'initial-contact'};
 const wheels=rows.map((r,i)=>{const forceN=q.wheels[i].forceN+input.wheelMassKg[i]*g,tireCompressionM=forceN/r.tireStiffnessNpm;return {heightM:r.groundHeightM+input.tireRadiusM[i]-tireCompressionM,verticalMps:0,forceN,tireCompressionM};});
 if(wheels.some((w,i)=>w.tireCompressionM>rows[i].maxTireCompressionM||w.forceN/rows[i].contactAreaM2>rows[i].allowablePressurePa||(rows[i].bumpStop&&q.wheels[i].suspensionCompressionM>=rows[i].bumpStop.engageCompressionM)))return {version:1,accepted:false,reason:'initial-envelope'};
 return {version:1,accepted:true,totalMassKg:p.totalMassKg,state:{heightM:q.heightM,longSlope:q.longSlope,crossSlope:q.crossSlope,verticalMps:0,longSlopePerS:0,crossSlopePerS:0,wheels:wheels.map(({heightM,verticalMps})=>({heightM,verticalMps}))},wheels};
}
/** One explicit discrete-gradient interval. The arrow-shaped 7 DOF matrix
 * eliminates the four independent wheel rows before the shared 3x3 solve. */
export function stepSuspensionInertia(input={}){return compileSuspensionInertiaInterval(input).solve();}
/** Explicit immutable interval preparation; only the two load moments may
 * vary across trials from this prestate. No retained world or clock. */
export function compileSuspensionInertiaInterval(input={}){
 const p=prepareInertia(input),{rows,scale,datum,mass,load:baseLoad,maxSlope}=p,{state,groundHeightsM,durationS:dt}=input;
 requireValue(n(dt,1e-5,.1)&&Array.isArray(groundHeightsM)&&groundHeightsM.length===4&&Array.from(groundHeightsM).every(h=>n(h,-1e5,1e5))&&Array.isArray(state?.wheels)&&state.wheels.length===4&&Array.from(state.wheels).every(w=>w&&n(w.heightM,-1e5,1e5)&&n(w.verticalMps,-1000,1000)),'inertia state or interval');
 const q0=[state.heightM-datum,state.longSlope*scale,state.crossSlope*scale,...state.wheels.map(w=>w.heightM-datum)],v0=[state.verticalMps,state.longSlopePerS*scale,state.crossSlopePerS*scale,...state.wheels.map(w=>w.verticalMps)];
 requireValue(n(state.heightM,-1e5,1e5)&&q0.every(Number.isFinite)&&v0.every(x=>n(x,-1000,1000)),'inertia coordinates');
 const springs=[],groundDelta=rows.map((r,i)=>groundHeightsM[i]-r.groundHeightM);
 for(let i=0;i<4;i++){
  const r=rows[i],a=[...r.a.map(x=>-x),0,0,0,0];a[3+i]=1;
  const b=[0,0,0,0,0,0,0];b[3+i]=-1;
  springs.push({a,k:r.suspensionStiffnessNpm,c:input.dampingNspm[i],d:r.freeLengthM-input.tireRadiusM[i]+a.reduce((s,x,j)=>s+x*q0[j],0),ext:0,hinge:false,i,kind:'spring'});
  if(r.bumpStop)springs.push({a,k:r.bumpStop.stiffnessNpm,c:0,d:springs.at(-1).d-r.bumpStop.engageCompressionM,ext:0,hinge:true,i,kind:'stop'});
  springs.push({a:b,k:r.tireStiffnessNpm,c:0,d:r.groundHeightM-datum+input.tireRadiusM[i]-q0[3+i],ext:groundDelta[i],hinge:true,i,kind:'tire'});
 }
 // Mass-normalized Gershgorin bound: unlike trace, four independent wheel
 // modes do not add their squared frequencies to the timestep restriction.
 const bound=mass.map((_,i)=>springs.reduce((s,r)=>s+r.k*Math.abs(r.a[i])/Math.sqrt(mass[i])*r.a.reduce((t,x,j)=>t+Math.abs(x)/Math.sqrt(mass[j]),0),0));
 const maxDurationS=Math.min(.1,.5/Math.sqrt(Math.max(...bound)));
 const refuse=reason=>({version:1,accepted:false,reason,maxDurationS});
 const A=mass.map((m,i)=>mass.map((_,j)=>i===j?2*m/dt:0)),terms=[];
 for(const r of springs){const k=!r.hinge||r.d>0?r.k:0,coef=k*dt/2+r.c,f=k*(r.d+r.ext/2)+r.c*r.ext/dt;terms.push(r.a.map(x=>x*f));for(let i=0;i<7;i++)for(let j=0;j<7;j++)A[i][j]+=coef*r.a[i]*r.a[j];}
 const baseLong=input.config.requiredLongMomentNm??0,baseCross=input.config.requiredCrossMomentNm??0,maxExtensionM=input.maxExtensionM.slice();
 // Eliminate diagonal wheel block exactly. The chassis matrix is 3x3.
 const S=A.slice(0,3).map((r,i)=>r.slice(0,3).map((x,j)=>x-rows.reduce((s,_,w)=>s+A[i][w+3]*A[w+3][j]/A[w+3][w+3],0)));
 function solve(b){const q=solveSmallLinear(S,b.slice(0,3).map((x,i)=>x-rows.reduce((s,_,w)=>s+A[i][w+3]*b[w+3]/A[w+3][w+3],0)),1e-12);return q&&[...q,...rows.map((_,w)=>(b[w+3]-dot(A[w+3],q))/A[w+3][w+3])];}
 return Object.freeze({version:1,solve({requiredLongMomentNm=baseLong,requiredCrossMomentNm=baseCross}={}){
 requireValue(n(requiredLongMomentNm,-1e8,1e8)&&n(requiredCrossMomentNm,-1e8,1e8),'configuration');
 if(dt>maxDurationS)return refuse('phase-envelope');
 const load=[baseLoad[0],requiredLongMomentNm/scale,requiredCrossMomentNm/scale,...baseLoad.slice(3)],rhs=mass.map((m,i)=>2*m*v0[i]/dt-load[i]);
 for(const term of terms)for(let i=0;i<7;i++)rhs[i]-=term[i];
 let v=solve(rhs),solves=1,forces;
 if(!v||!v.every(Number.isFinite))return refuse('dynamic-singular');
 for(;;){
  forces=springs.map(r=>{const d1=r.d+r.ext+dt*r.a.reduce((s,x,j)=>s+x*v[j],0),rate=(d1-r.d)/dt;return {r,d1,rate,f:(r.hinge?hingeMean(r.k,r.d,d1):r.k*(r.d+d1)/2)+r.c*rate};});
  const residual=mass.map((m,i)=>2*m*(v[i]-v0[i])/dt+load[i]+forces.reduce((s,f)=>s+f.r.a[i]*f.f,0));
  const scaleF=Math.max(1,...load.map(Math.abs),...forces.map(f=>Math.abs(f.f)),...mass.map((m,i)=>Math.abs(2*m*(v[i]-v0[i])/dt)));
  if(residual.every(x=>Math.abs(x)<=1e-10*scaleF))break;
  if(solves>=16)return refuse('contact-correction');
  const d=solve(residual.map(x=>-x));if(!d||!d.every(Number.isFinite))return refuse('dynamic-singular');v=v.map((x,i)=>x+d[i]);solves++;
 }
 const q1=q0.map((x,i)=>x+dt*v[i]),v1=v0.map((x,i)=>2*v[i]-x);
 if([q0,q1].some(q=>Math.hypot(q[1],q[2])/scale>maxSlope)||!v1.every(x=>n(x,-1000,1000)))return refuse('state-envelope');
 let supportWorkJ=0,deltaElasticJ=0,dampingLossJ=0;const events=[];
 for(const {r,d1,rate,f} of forces){const energy=d=>.5*r.k*(r.hinge?Math.max(0,d):d)**2;deltaElasticJ+=energy(d1)-energy(r.d);dampingLossJ+=r.c*rate*rate*dt;supportWorkJ+=f*r.ext;
  if(r.hinge&&(r.d>0)!==(d1>0))events.push({id:rows[r.i].id,kind:r.kind==='tire'?(d1>0?'contact-enter':'contact-exit'):(d1>0?'stop-engage':'stop-release'),offsetS:dt*(-r.d)/(d1-r.d)});
 }
 const wheels=rows.map((r,i)=>{const s=forces.find(x=>x.r.i===i&&x.r.kind==='spring'),t=forces.find(x=>x.r.i===i&&x.r.kind==='tire');return {id:r.id,forceBeforeN:r.tireStiffnessNpm*Math.max(0,t.r.d),forceAfterN:r.tireStiffnessNpm*Math.max(0,t.d1),midForceN:t.f,suspensionCompressionM:s.d1,tireCompressionM:Math.max(0,t.d1),compressionOK:Math.max(s.r.d,s.d1)<=r.maxSuspensionCompressionM&&Math.min(s.r.d,s.d1)>=-maxExtensionM[i]&&Math.max(t.r.d,t.d1)<=r.maxTireCompressionM,bearingOK:r.tireStiffnessNpm*Math.max(0,t.r.d,t.d1)/r.contactAreaM2<=r.allowablePressurePa};});
 if(wheels.some(w=>!w.compressionOK))return refuse('compression-limit');if(wheels.some(w=>!w.bearingOK))return refuse('bearing-limit');
 const deltaKineticJ=mass.reduce((s,m,i)=>s+.5*m*(v1[i]-v0[i])*(v1[i]+v0[i]),0),deltaLoadPotentialJ=load.reduce((s,l,i)=>s+l*(q1[i]-q0[i]),0);
 const residualJ=supportWorkJ-dampingLossJ-deltaKineticJ-deltaElasticJ-deltaLoadPotentialJ;
 if(!Number.isFinite(residualJ)||Math.abs(residualJ)>1e-8*Math.max(1,Math.abs(supportWorkJ),dampingLossJ,Math.abs(deltaKineticJ),Math.abs(deltaElasticJ),Math.abs(deltaLoadPotentialJ)))return refuse('energy-residual');
 const next={heightM:datum+q1[0],longSlope:q1[1]/scale,crossSlope:q1[2]/scale,verticalMps:v1[0],longSlopePerS:v1[1]/scale,crossSlopePerS:v1[2]/scale,wheels:rows.map((_,i)=>({heightM:datum+q1[i+3],verticalMps:v1[i+3]}))};
 if(!n(next.heightM,-1e5,1e5)||next.wheels.some(w=>!n(w.heightM,-1e5,1e5)))return refuse('height-envelope');
 return {version:1,accepted:true,maxDurationS,state:next,wheels,solves,events:events.sort((a,b)=>a.offsetS-b.offsetS),supportWorkJ,deltaKineticJ,deltaElasticJ,deltaLoadPotentialJ,dampingLossJ,residualJ};
 }});
}

/** Opt-in bounded terminal approximation of the passive damped INERTIA tail.
 * No support motion, contact transition or bump stop admitted. The omitted
 * mechanical energy is a separate settling loss, never numerical residual.
 * Caller must establish horizontal arrest and no external excitation. */
export function settleSuspensionInertia(input={},limits={}){
 const {maxEnergyJ,maxPointDisplacementM,maxPointSpeedMps}=limits;
 requireValue(n(maxEnergyJ,0,.1)&&n(maxPointDisplacementM,0,.001)&&n(maxPointSpeedMps,0,.01),'settling limits');
 const refuse=reason=>({version:1,accepted:false,reason});
 const {rows,scale,datum,mass,load,maxSlope}=prepareInertia(input),s=input.state;
 if(!Array.isArray(input.groundHeightsM)||input.groundHeightsM.length!==4||rows.some((r,i)=>r.groundHeightM!==input.groundHeightsM[i])||input.dampingNspm.some(c=>c<=0))return refuse('settling-support');
 const eq=initializeSuspensionInertia(input);if(!eq.accepted)return refuse(eq.reason);
 const e=eq.state;
 requireValue(Array.isArray(s?.wheels)&&s.wheels.length===4,'settling state');
 const coord=t=>[t.heightM-datum,t.longSlope*scale,t.crossSlope*scale,...t.wheels.map(w=>w.heightM-datum)],vel=t=>[t.verticalMps,t.longSlopePerS*scale,t.crossSlopePerS*scale,...t.wheels.map(w=>w.verticalMps)];
 const q=coord(s),end=coord(e),v=vel(s),d=q.map((x,i)=>x-end[i]);
 requireValue(q.every(Number.isFinite)&&v.every(Number.isFinite),'settling coordinates');
 if(Math.hypot(s.longSlope,s.crossSlope)>maxSlope)return refuse('settling-envelope');
 const kineticJ=mass.reduce((sum,m,i)=>sum+.5*m*v[i]**2,0);
 let excessJ=kineticJ,deltaElasticJ=0,maxDisplacementM=0,maxSpeedMps=0,maxTailDisplacementM=0,maxTailSpeedMps=0;
 const endpoint=[];
 for(let i=0;i<4;i++){
  const r=rows[i],body=x=>dot(r.a,x),a=r.freeLengthM-input.tireRadiusM[i]+q[i+3]-body(q),b=r.freeLengthM-input.tireRadiusM[i]+end[i+3]-body(end),t=r.groundHeightM-datum+input.tireRadiusM[i]-q[i+3],u=r.groundHeightM-datum+input.tireRadiusM[i]-end[i+3];
  if(Math.min(a,b)<-input.maxExtensionM[i]||Math.max(a,b)>r.maxSuspensionCompressionM||Math.min(t,u)<=0||Math.max(t,u)>r.maxTireCompressionM||Math.max(t,u)*r.tireStiffnessNpm/r.contactAreaM2>r.allowablePressurePa||(r.bumpStop&&Math.max(a,b)>=r.bumpStop.engageCompressionM))return refuse('settling-contact');
  excessJ+=.5*r.suspensionStiffnessNpm*(a-b)**2+.5*r.tireStiffnessNpm*(t-u)**2;
  deltaElasticJ+=.5*r.suspensionStiffnessNpm*(b-a)*(b+a)+.5*r.tireStiffnessNpm*(u-t)*(u+t);
  maxDisplacementM=Math.max(maxDisplacementM,Math.abs(body(d)),Math.abs(d[i+3]));
  maxSpeedMps=Math.max(maxSpeedMps,Math.abs(body(v)),Math.abs(v[i+3]));
  endpoint.push({r,a,b,t,u});
 }
 // The energy ellipsoid bounds every spring/tire excursion of the omitted
 // passive vertical tail; keep it strictly inside the same contact regime.
 for(const {r,b,u} of endpoint){const ds=Math.sqrt(2*excessJ/r.suspensionStiffnessNpm),dt=Math.sqrt(2*excessJ/r.tireStiffnessNpm),i=rows.indexOf(r);maxTailDisplacementM=Math.max(maxTailDisplacementM,ds+dt);maxTailSpeedMps=Math.max(maxTailSpeedMps,Math.sqrt(2*excessJ/mass[i+3]),Math.sqrt(2*excessJ*r.a.reduce((sum,x,j)=>sum+x*x/mass[j],0)));if(b-ds< -input.maxExtensionM[i]||b+ds>r.maxSuspensionCompressionM||u-dt<=0||u+dt>r.maxTireCompressionM||(u+dt)*r.tireStiffnessNpm/r.contactAreaM2>r.allowablePressurePa||(r.bumpStop&&b+ds>=r.bumpStop.engageCompressionM))return refuse('settling-tail-envelope');}
 if(excessJ>maxEnergyJ||Math.max(maxDisplacementM,maxTailDisplacementM)>maxPointDisplacementM||Math.max(maxSpeedMps,maxTailSpeedMps)>maxPointSpeedMps)return refuse('settling-bound');
 const deltaKineticJ=-kineticJ,deltaLoadPotentialJ=-load.reduce((sum,l,i)=>sum+l*d[i],0),settlingLossJ=-(deltaKineticJ+deltaElasticJ+deltaLoadPotentialJ);
 if(settlingLossJ<0||settlingLossJ>maxEnergyJ||Math.abs(settlingLossJ-excessJ)>1e-10*Math.max(1,excessJ))return refuse('settling-energy');
 return {version:1,accepted:true,state:e,wheels:eq.wheels.map((w,i)=>({...w,suspensionCompressionM:endpoint[i].b})),deltaKineticJ,deltaElasticJ,deltaLoadPotentialJ,settlingLossJ,maxDisplacementM,maxSpeedMps,maxTailDisplacementM,maxTailSpeedMps,excessJ};
}
