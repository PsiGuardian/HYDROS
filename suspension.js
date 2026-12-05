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
