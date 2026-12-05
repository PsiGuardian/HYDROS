// NORMALIS B: one frozen affine interval, SI generalized coordinates.
// This is not a world/rigid pose integrator or a second vehicle authority.
import {buildContactJacobian} from './contact.js';
import {solveSmallLinearMany} from './numeric-kernel.js';
import {validWorkBudget,admitSourceWork} from './work-budget.js';
import {allocateWheelTorques} from './transmission.js';
const check=(ok,msg)=>{if(!ok)throw new RangeError('HYDROS COMPLIANT CONTACT: '+msg);};
const num=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
const vec=(x,n,l,h)=>Array.isArray(x)&&x.length===n&&Array.from(x).every(a=>num(a,l,h));
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
const refuse=reason=>({version:1,accepted:false,reason});
// Rank-aware minimum norm candidate; shared with static equilibrium.
function minimumNormRows(rows,rhs,tolerance,relativeScale=false){
 const m=rows[0].length,basis=[],values=[];
 for(let i=0;i<rows.length;i++){
  const row=rows[i],scale=Math.max(relativeScale?1e-300:1,Math.hypot(...row));let a=row.map(x=>x/scale),b=rhs[i]/scale;
  for(let pass=0;pass<2;pass++)for(let j=0;j<basis.length;j++){const v=dot(a,basis[j]);a=a.map((x,k)=>x-v*basis[j][k]);b-=v*values[j];}
  const length=Math.hypot(...a);if(length<=1e-10){if(Math.abs(b)>tolerance(i,scale))return null;continue;}
  basis.push(a.map(x=>x/length));values.push(b/length);
 }
 return Array.from({length:m},(_,i)=>basis.reduce((sum,row,j)=>sum+row[i]*values[j],0));
}

/** All elastic rows use compressionRate=-J*v. Contacts are already closed;
 * separation, impacts, moving supports and geometry changes require another
 * interval contract. Tangential slip and normal reaction share one solve. */
export function solveCompliantContactInterval(input={}){return solveInterval(input);}
function solveInterval({durationS:dt,massDiagonal:mass,velocity:old,externalForce,contacts,springs=[]}={},plan=null,brakeTorqueNm=null,stickCapture=false){
 const n=mass?.length;
 check(Number.isInteger(n)&&n>=1&&n<=32&&vec(mass,n,1e-3,1e7)&&vec(old,n,-1e5,1e5)&&vec(externalForce,n,-1e8,1e8)&&num(dt,1e-5,.05),'generalized interval');
 check(Array.isArray(contacts)&&contacts.length>=1&&contacts.length<=16&&Array.isArray(springs)&&springs.length<=32,'topology');
 const ids=new Set(),identity=c=>{check(typeof c?.id==='string'&&c.id.length>0&&c.id.length<=64&&!ids.has(c.id),'identity');ids.add(c.id);};
 const elastic=c=>{check(num(c.stiffnessNpm,1,1e8)&&num(c.dampingNspm,0,1e7)&&num(c.minCompressionM,-10,10)&&num(c.maxCompressionM,c.minCompressionM,10)&&num(c.compressionM,c.minCompressionM,c.maxCompressionM),'elastic domain');return {...c,k:c.stiffnessNpm,d:c.dampingNspm,c0:c.compressionM};};
 const tires=Array.from(contacts,(c,i)=>{identity(c);const t=elastic({...c,minCompressionM:plan?-10:0});check((plan?t.d===0:t.c0>0)&&num(t.maxNormalN,0,1e9)&&num(t.friction,0,10)&&num(t.slipStiffnessNsPerM,1,1e7)&&num(t.lateralStiffnessNsPerM,1,1e7),'contact domain');const j=buildContactJacobian(t);check(j.rows[0].length===n&&j.rows[0].some(x=>x!==0),'normal row');if(plan){j.rows[0]=plan[i].row;return {...t,frame:j.frame,rows:j.rows,row:j.rows[0],bias:plan[i].bias,coef:plan[i].coef};}return {...t,frame:j.frame,rows:j.rows,row:j.rows[0]};});
 const links=Array.from(springs,c=>{identity(c);check(vec(c.row,n,-1e3,1e3)&&c.row.some(x=>x!==0),'spring row');return {...elastic(c),row:c.row.slice()};});
 const elements=[...tires,...links],D=mass.map(m=>2*m/dt),A=mass.map((_,i)=>mass.map((_,j)=>i===j?D[i]:0)),base=old.map((v,i)=>D[i]*v+externalForce[i]);
 for(const e of elements){e.coef??=e.k*dt/2+e.d;e.bias??=e.k*e.c0;for(let i=0;i<n;i++){base[i]+=e.row[i]*e.bias;for(let j=0;j<n;j++)A[i][j]+=e.coef*e.row[i]*e.row[j];}}
 // Eliminate the linear normal/suspension block once. Reuse its response to
 // each tangent direction; the remaining nonlinear iteration is local.
 const tangentRows=tires.flatMap(t=>t.rows.slice(1)),brakes=brakeTorqueNm?tires.map((t,i)=>({index:t.spinIndex,cap:brakeTorqueNm[i]})).filter(b=>b.cap>0):[];
 const brakeRows=brakes.map(b=>mass.map((_,i)=>i===b.index?1:0)),solved=solveSmallLinearMany(A,[base,...tangentRows,...brakeRows]);if(!solved)return refuse('singular-elastic-block');
 const free=solved[0],responses=solved.slice(1,1+tangentRows.length),brakeResponses=solved.slice(1+tangentRows.length),brakeForces=brakes.map(()=>0);
 const force=(t,q,effort)=>{const vn=dot(t.row,q),longSlip=dot(t.rows[1],q),lateralSlip=dot(t.rows[2],q),normalN=t.bias-t.coef*vn,limitN=t.friction*Math.max(0,normalN),long=-t.slipStiffnessNsPerM*longSlip,lat=-t.lateralStiffnessNsPerM*lateralSlip,length=Math.hypot(long,lat),scale=length>limitN?limitN/length:1;return {normalN,longitudinalN:effort?.[0]??long*scale,lateralN:effort?.[1]??lat*scale,normalMps:vn,longitudinalSlipMps:longSlip,lateralSlipMps:lateralSlip,limitN};};
 let q=free.slice(),receipts,iterations=0,residual,forceScale;
 if(stickCapture){
  // Endpoint constraints use the endpoint frame; forces remain conjugate to
  // the midpoint slip rows. The rank-aware solve tolerates redundant wheel
  // constraints, but does not silently drop an inconsistent constraint.
  const selected=tires.flatMap((_,i)=>plan[i].stick?[2*i,2*i+1]:[]),sliding=tangentRows.map((_,i)=>i).filter(i=>!selected.includes(i));
  const endRows=plan.flatMap(p=>p.stick?p.endTangents:[]),constraintRows=[...endRows,...brakeRows],response=[...selected.map(i=>responses[i]),...brakeResponses];
  const compliance=constraintRows.map(row=>response.map(r=>dot(row,r)));
  for(;iterations<64;iterations++){
   const slidingEffort=tires.flatMap(t=>{const r=force(t,q);return [r.longitudinalN,r.lateralN];});
   const shifted=free.map((v,i)=>sliding.reduce((sum,j)=>sum+responses[j][i]*slidingEffort[j],v));
   const rhs=constraintRows.map(row=>dot(row,old)/2-dot(row,shifted));
   const effort=minimumNormRows(compliance,rhs,(_,scale)=>1e-10/scale,true);if(!effort)return refuse('stick-constraints');
   q=shifted.map((v,i)=>response.reduce((sum,r,j)=>sum+r[i]*effort[j],v));
   // Only round endpoint velocities within numerical precision. All force,
   // constraint and work checks below use the resulting actual velocity.
   q=q.map((v,i)=>Math.abs(v-old[i]/2)<=1e-12?old[i]/2:v);
   if(!vec(q,n,-1e5,1e5))return refuse('velocity-envelope');
   brakeForces.splice(0,brakeForces.length,...effort.slice(selected.length));
   const tangent=slidingEffort.slice();selected.forEach((j,i)=>{tangent[j]=effort[i];});
   receipts=tires.map((t,i)=>force(t,q,plan[i].stick?tangent.slice(2*i,2*i+2):undefined));
   const actualTangent=receipts.flatMap(r=>[r.longitudinalN,r.lateralN]);
   residual=q.map((v,i)=>dot(A[i],q)-base[i]-tangentRows.reduce((s,row,j)=>s+row[i]*actualTangent[j],0)-brakes.reduce((s,b,j)=>s+(b.index===i?brakeForces[j]:0),0));
   forceScale=mass.map((_,i)=>Math.max(1,Math.abs(externalForce[i]),...elements.map(e=>Math.abs(e.row[i]*(e.bias-e.coef*dot(e.row,q)))),...tangentRows.map((row,j)=>Math.abs(row[i]*actualTangent[j])),...brakes.map((b,j)=>b.index===i?Math.abs(brakeForces[j]):0)));
   if(residual.every((r,i)=>Math.abs(r)<=1e-9*forceScale[i]))break;
  }
  if(iterations===64)return refuse('stick-force-residual');
  if(constraintRows.some(row=>Math.abs(dot(row,q.map((v,i)=>2*v-old[i])))>1e-9))return refuse('stick-constraints');
  if(receipts.some((r,i)=>r.normalN<0||Math.hypot(r.longitudinalN,r.lateralN)>r.limitN+1e-8||r.longitudinalN*r.longitudinalSlipMps+r.lateralN*r.lateralSlipMps>1e-10))return refuse('stick-capacity-or-work');
  if(brakes.some(({index,cap},j)=>Math.abs(brakeForces[j])>cap+1e-9||brakeForces[j]*q[index]>0))return refuse('stick-brake-capacity-or-work');
 }else for(;iterations<64;iterations++){
  // Enforce the zero endpoint within roundoff before recomputing forces and residual.
  for(const {index} of brakes)if(Math.abs(q[index]-old[index]/2)<=1e-12)q[index]=old[index]/2;
  receipts=tires.map(t=>force(t,q));
  const tangent=receipts.flatMap(r=>[r.longitudinalN,r.lateralN]),target=free.map((v,i)=>responses.reduce((s,r,j)=>s+r[i]*tangent[j],v));
  // Bounded endpoint brake complementarity: stop at zero, not reversal.
  // The target midpoint speed is half the incoming speed; torque is signed
  // against the incoming rotation, or either direction at zero.
  for(let j=0;j<brakes.length;j++)for(let i=0;i<n;i++)target[i]+=brakeResponses[j][i]*brakeForces[j];
  for(let sweep=0;sweep<12;sweep++)for(let j=0;j<brakes.length;j++){
   const {index,cap}=brakes[j],before=brakeForces[j],lo=old[index]<0?0:-cap,hi=old[index]>0?0:cap;
   const after=Math.max(lo,Math.min(hi,before+(old[index]/2-target[index])/brakeResponses[j][index]));
   brakeForces[j]=after;for(let i=0;i<n;i++)target[i]+=brakeResponses[j][i]*(after-before);
  }
  residual=q.map((v,i)=>dot(A[i],q)-base[i]-tangentRows.reduce((s,row,j)=>s+row[i]*tangent[j],0)-brakes.reduce((s,b,j)=>s+(b.index===i?brakeForces[j]:0),0));
  forceScale=mass.map((_,i)=>Math.max(1,Math.abs(externalForce[i]),...elements.map(e=>Math.abs(e.row[i]*(e.bias-e.coef*dot(e.row,q)))),...tangentRows.map((row,j)=>Math.abs(row[i]*tangent[j]))));
  if(residual.every((r,i)=>Math.abs(r)<=1e-9*forceScale[i])&&brakes.every(({index,cap},j)=>{const f=brakeForces[j],lo=old[index]<0?0:-cap,hi=old[index]>0?0:cap,e=q[index]-old[index]/2;return Math.abs(e)<=1e-10||(f===lo&&e>=0)||(f===hi&&e<=0);}))break;
  if(!target.every(v=>num(v,-1e5,1e5)))return refuse('velocity-envelope');
  q=target;
 }
 if(iterations===64)return refuse('contact-residual');
 const next=q.map((v,i)=>2*v-old[i]),displacement=q.map(v=>v*dt);
 const brakeReceipts=brakes.map(({index,cap},j)=>({index,capacityNm:cap,torqueNm:brakeForces[j],lossJ:-brakeForces[j]*displacement[index],stopped:Math.abs(next[index])<=2e-10}));
 if(brakeReceipts.some(b=>b.lossJ<0||old[b.index]*next[b.index]<-1e-9||Math.abs(b.torqueNm)>b.capacityNm))return refuse('brake-envelope');
 const brakeLossJ=brakeReceipts.reduce((s,b)=>s+b.lossJ,0);
 if(!vec(next,n,-1e5,1e5))return refuse('velocity-envelope');
 const elasticResults=elements.map((e,i)=>{const speed=dot(e.row,q),compressionM=e.c0-speed*dt,unilateral=plan&&i<tires.length,a=unilateral?Math.max(0,e.c0):e.c0,b=unilateral?Math.max(0,compressionM):compressionM,forceN=unilateral?e.bias-e.coef*speed:e.k*(e.c0+compressionM)/2-e.d*speed;return {id:e.id,compressionM,forceN,deltaElasticJ:.5*e.k*(b-a)*(b+a),dampingLossJ:e.d*speed*speed*dt};});
 if(elasticResults.some((r,i)=>(!plan||i>=tires.length)&&!num(r.compressionM,elements[i].minCompressionM,elements[i].maxCompressionM)))return refuse('elastic-envelope');
 if(!plan&&receipts.some((r,i)=>{const t=tires[i],end=elasticResults[i].compressionM,firstN=t.k*t.c0-t.d*dot(t.row,old),lastN=t.k*end-t.d*dot(t.row,next);return !num(r.normalN,0,t.maxNormalN)||!num(firstN,0,t.maxNormalN)||!num(lastN,0,t.maxNormalN)||end<=0||Math.hypot(r.longitudinalN,r.lateralN)>r.limitN+1e-8;}))return refuse('contact-envelope');
 const wheelReceipts=receipts.map((r,i)=>{const t=tires[i],components=[r.normalN,r.longitudinalN,r.lateralN],axes=[t.frame.normal,t.frame.forward,t.frame.lateral];return {...r,id:t.id,compressionM:elasticResults[i].compressionM,forceN:[0,1,2].map(j=>axes.reduce((s,a,k)=>s+a[j]*components[k],0)),slipLossJ:-(r.longitudinalN*r.longitudinalSlipMps+r.lateralN*r.lateralSlipMps)*dt};});
 const externalWorkByCoordinateJ=externalForce.map((f,i)=>f*displacement[i]),externalWorkJ=externalWorkByCoordinateJ.reduce((s,x)=>s+x,0),deltaKineticJ=mass.reduce((s,m,i)=>s+.5*m*(next[i]-old[i])*(next[i]+old[i]),0),deltaElasticJ=elasticResults.reduce((s,r)=>s+r.deltaElasticJ,0),dampingLossJ=elasticResults.reduce((s,r)=>s+r.dampingLossJ,0),slipLossJ=wheelReceipts.reduce((s,r)=>s+r.slipLossJ,0),residualJ=externalWorkJ-deltaKineticJ-deltaElasticJ-dampingLossJ-slipLossJ-brakeLossJ;
 if(!Number.isFinite(residualJ)||(!plan&&Math.abs(residualJ)>1e-7*Math.max(1,externalWorkByCoordinateJ.reduce((s,x)=>s+Math.abs(x),0),Math.abs(deltaKineticJ),Math.abs(deltaElasticJ),dampingLossJ,slipLossJ))||wheelReceipts.some(r=>r.slipLossJ< -1e-10))return refuse('energy-residual');
 return {version:1,accepted:true,velocity:next,displacement,contacts:wheelReceipts,springs:elasticResults.slice(tires.length),iterations:iterations+1,linearSolves:1+responses.length+brakeResponses.length,matrixEliminations:1,maxForceResidual:Math.max(...residual.map(Math.abs)),externalWorkByCoordinateJ,externalWorkJ,deltaKineticJ,deltaElasticJ,dampingLossJ,slipLossJ,brakeLossJ,brakes:brakeReceipts,residualJ};
}

/** Compile the existing four-wheel small-angle INERTIA/TRANSMISSIO coordinates
 * into one affine contact interval. Normal directions and geometry are held
 * fixed. Heights are relative to the same datum as vertical.state; normals
 * and heading use the initial chassis axes (+X left, +Y up, +Z forward).
 * Torque is explicitly supplied per wheel, already authorized by the caller.
 * This query does not debit a source or select a driving/parking regime. */
export function buildAffineVehicleContactSystem({planar:p,vertical:v,contactLeverM:h,normals,wheelTorqueNm=[0,0,0,0]}={}){
 check(Array.isArray(p?.wheels)&&p.wheels.length===4&&Array.from(p.wheels).every(w=>w&&typeof w.id==='string'&&w.id.length>0&&w.id.length<=48&&num(w.crossM,-100,100)&&num(w.longM,-100,100))&&new Set(p.wheels.map(w=>w.id)).size===4&&Array.isArray(v?.config?.supports)&&v.config.supports.length===4&&Array.from(v.config.supports).every(w=>w)&&Array.isArray(v?.state?.wheels)&&v.state.wheels.length===4&&Array.from(v.state.wheels).every(w=>w)&&vec(v.wheelMassKg,4,.01,1e5)&&vec(v.tireRadiusM,4,.001,5)&&vec(v.dampingNspm,4,0,1e7)&&vec(v.maxExtensionM,4,0,5)&&vec(wheelTorqueNm,4,-1e7,1e7)&&Array.isArray(normals)&&normals.length===4&&num(h,0,3),'vehicle geometry');
 const g=v.gravityMps2??9.81,s=v.state,t=p.state;check(t&&vec(t.angularRadS,4,-1e5,1e5),'wheel angular state');const weight=v.sprungMassKg+v.wheelMassKg.reduce((a,b)=>a+b,0);
 check(num(g,.001,100)&&num(p.massKg,1,1e7)&&Math.abs(weight-p.massKg)<=1e-10*p.massKg&&Math.abs(v.config.downwardForceN-weight*g)<=1e-8*weight*g&&p.durationS===v.durationS&&!v.config.supports.some(w=>w.bumpStop),'vehicle mass, interval or contact regime');
 const coordinateNames=['lateralM','longitudinalM','yawRad','bodyHeightM','longSlope','crossSlope',...p.wheels.map(w=>w.id+':heightM'),...p.wheels.map(w=>w.id+':spinRad')];
 const massDiagonal=[p.massKg,p.massKg,p.yawInertiaKgM2,v.sprungMassKg,v.pitchInertiaKgM2,v.rollInertiaKgM2,...v.wheelMassKg,...p.wheels.map(w=>w.inertiaKgM2)];
 const velocity=[t.lateralMps,t.speedMps,t.yawRateRadS,s.verticalMps,s.longSlopePerS,s.crossSlopePerS,...s.wheels.map(w=>w.verticalMps),...t.angularRadS];
 const externalForce=[0,0,0,-v.sprungMassKg*g,-(v.config.requiredLongMomentNm??0),-(v.config.requiredCrossMomentNm??0),...v.wheelMassKg.map(m=>-m*g),...wheelTorqueNm];
 check(vec(massDiagonal,14,1e-3,1e7)&&vec(velocity,14,-1e5,1e5)&&vec(externalForce,14,-1e8,1e8)&&num(s.heightM,-1e5,1e5)&&num(v.config.maxSlope??.25,0,.5)&&Math.hypot(s.longSlope,s.crossSlope)<=(v.config.maxSlope??.25),'vehicle coordinates');
 const contacts=[],springs=[];
 for(let i=0;i<4;i++){
  const w=p.wheels[i],a=v.config.supports[i],normal=normals[i],radiusM=w.radiusM;
  check(w.id===a.id&&w.longM===a.longM&&w.crossM===a.crossM&&radiusM===v.tireRadiusM[i]&&num(w.steerRad,-.8,.8)&&num(a.groundHeightM,-1e5,1e5)&&num(s.wheels[i].heightM,-1e5,1e5)&&vec(normal,3,-1,1)&&normal[1]>0,'vehicle wheel identity or support');
  const pointColumns=Array.from({length:14},()=>[0,0,0]);
  pointColumns[0]=[1,0,0];pointColumns[1]=[0,0,1];pointColumns[2]=[w.longM,0,-w.crossM];pointColumns[4]=[0,0,h];pointColumns[5]=[h,0,0];pointColumns[6+i]=[0,1,0];
  contacts.push({id:w.id,normal:normal.slice(),heading:[Math.sin(w.steerRad),0,Math.cos(w.steerRad)],pointColumns,spinIndex:10+i,radiusM,compressionM:radiusM-(s.wheels[i].heightM-a.groundHeightM)*normal[1],stiffnessNpm:a.tireStiffnessNpm,dampingNspm:0,maxCompressionM:a.maxTireCompressionM,maxNormalN:a.contactAreaM2*a.allowablePressurePa,friction:w.friction,slipStiffnessNsPerM:w.slipStiffnessNsPerM,lateralStiffnessNsPerM:w.lateralStiffnessNsPerM});
  const row=Array(14).fill(0);row[3]=1;row[4]=w.longM;row[5]=w.crossM;row[6+i]=-1;
  springs.push({id:w.id+':suspension',row,compressionM:a.freeLengthM-radiusM+s.wheels[i].heightM-s.heightM-w.longM*s.longSlope-w.crossM*s.crossSlope,stiffnessNpm:a.suspensionStiffnessNpm,dampingNspm:v.dampingNspm[i],minCompressionM:-v.maxExtensionM[i],maxCompressionM:a.maxSuspensionCompressionM});
 }
 return {version:1,coordinateNames,durationS:p.durationS,massDiagonal,velocity,externalForce,contacts,springs};
}

// Positive-part spring potential. Its discrete gradient is valid on either
// side of zero and through a loss/recontact interval. No impact impulse.
function unilateralPlan(c0,c1,k,dt){
 const bias=k*Math.max(0,c0);
 if(c0>=0&&c1>=0)return {bias,coef:k*dt/2,mean:k*(c0+c1)/2};
 if(c0<=0&&c1<=0)return {bias,coef:0,mean:0};
 const fraction=Math.max(c0,c1)/Math.abs(c1-c0);
 return c0<=0?{bias,coef:k*dt/2*fraction*fraction,mean:k*c1*fraction/2}:{bias,coef:k*dt*fraction*(1-fraction/2),mean:k*c0*fraction/2};
}
/** Pure interval on evolving, stationary geometry. observeContacts(dq)
 * supplies continuous signed compressions and instantaneous frame columns.
 * dq is relative to the same prestate, not an accumulated world update. */
export function solveEvolvingContactInterval({system,observeContacts,maxNormalCorrection=.1,maxGeometryIterations=20,source,brakeTorqueNm=null,stickCapture=false,stickWheelIds}={}){
 const {durationS:dt,massDiagonal:mass,velocity,contacts}=system??{},n=mass?.length;
 check(Number.isInteger(n)&&n>=1&&n<=32&&vec(velocity,n,-1e5,1e5)&&num(dt,1e-5,.05)&&Array.isArray(contacts)&&contacts.length>=1&&contacts.length<=16&&typeof observeContacts==='function'&&num(maxNormalCorrection,0,.5)&&Number.isInteger(maxGeometryIterations)&&maxGeometryIterations>=1&&maxGeometryIterations<=32,'evolving interval');
 check(typeof stickCapture==='boolean'&&(stickWheelIds===undefined||stickCapture&&Array.isArray(stickWheelIds)&&stickWheelIds.length>=1&&new Set(stickWheelIds).size===stickWheelIds.length&&Array.from(stickWheelIds).every(id=>contacts.some(c=>c.id===id))),'stick capture selection');
 const stickIds=stickCapture?new Set(stickWheelIds??contacts.map(c=>c.id)):null;
 if(stickCapture&&(!vec(brakeTorqueNm,contacts.length,0,1e7)||!brakeTorqueNm.every(x=>x>0)||contacts.some(c=>system.externalForce[c.spinIndex]!==0)))return refuse('stick-command');
 const motorIndices=source===undefined?[]:contacts.map(c=>c.spinIndex);
 if(brakeTorqueNm!==null){const indices=contacts.map(c=>c.spinIndex);check(vec(brakeTorqueNm,contacts.length,0,1e7)&&indices.every(i=>Number.isInteger(i)&&i>=0&&i<n)&&new Set(indices).size===indices.length,'brake coordinates');}
 if(source!==undefined)check(validWorkBudget(source?.budget)&&num(source.maxMotorPowerW,0,1e10)&&motorIndices.every(i=>Number.isInteger(i)&&i>=0&&i<n)&&new Set(motorIndices).size===motorIndices.length,'source account or spin identity');
 const sample=d=>{const observed=observeContacts(d.slice());if(observed===null)return null;check(Array.isArray(observed)&&observed.length===contacts.length&&Array.from(observed).every((c,i)=>c?.id===contacts[i].id&&num(c.compressionM,-10,10)),'geometry observation');return observed;};
 const start=sample(Array(n).fill(0));if(!start)return refuse('geometry-domain');
 check(contacts.every((c,i)=>c.dampingNspm===0&&Math.abs(c.compressionM-start[i].compressionM)<=1e-10),'continuous compression prestate or tire damping');
 if(stickCapture&&start.some(c=>c.compressionM<=0))return refuse('stick-contact-open');
 if(contacts.some((c,i)=>start[i].compressionM>c.maxCompressionM||c.stiffnessNpm*Math.max(0,start[i].compressionM)>c.maxNormalN))return refuse('contact-envelope');
 let guess=velocity.map(v=>v*dt),linearSolves=0,matrixEliminations=0;
 for(let iteration=1;iteration<=maxGeometryIterations;iteration++){
  const middle=sample(guess.map(x=>x/2)),end=sample(guess);if(!middle||!end)return refuse('geometry-domain');
  // Correct the midpoint normal covector by the smallest Euclidean change
  // in the supplied SI coordinate convention to close actual compression work.
  const plans=[],trialContacts=[];
  for(let i=0;i<contacts.length;i++){
   const c=contacts[i],g=middle[i],c0=start[i].compressionM,c1=end[i].compressionM,j=buildContactJacobian({...c,normal:g.normal,heading:g.heading,pointColumns:g.pointColumns});
   const row=j.rows[0],direction=guess.map((x,k)=>g.pointColumns[k].some(v=>v!==0)?x:0),norm2=dot(direction,direction),defect=c0-c1-dot(row,guess),correction=norm2>1e-24?direction.map(x=>x*defect/norm2):direction.map(()=>0),correctionNorm=Math.hypot(...correction);
   if(correctionNorm>maxNormalCorrection||Math.abs(defect-dot(correction,guess))>1e-10)return refuse('geometry-gradient');
   const p=unilateralPlan(c0,c1,c.stiffnessNpm,dt);plans.push({...p,row:row.map((x,k)=>x+correction[k]),correctionNorm,...(stickCapture?{stick:stickIds.has(c.id),endTangents:buildContactJacobian({...c,normal:end[i].normal,heading:end[i].heading,pointColumns:end[i].pointColumns}).rows.slice(1)}:{})});trialContacts.push({...c,normal:g.normal,heading:g.heading,pointColumns:g.pointColumns,compressionM:c0});
  }
  const r=solveInterval({...system,contacts:trialContacts},plans,brakeTorqueNm,stickCapture);if(!r.accepted)return r;
  linearSolves+=r.linearSolves;matrixEliminations+=r.matrixEliminations;
  const actual=sample(r.displacement);if(!actual)return refuse('geometry-domain');
  const compressionError=Math.max(...actual.map((c,i)=>Math.abs(c.compressionM-r.contacts[i].compressionM))),positionError=Math.max(...guess.map((x,i)=>Math.abs(x-r.displacement[i])));
  const forces=actual.map((c,i)=>unilateralPlan(start[i].compressionM,c.compressionM,contacts[i].stiffnessNpm,dt).mean);
  const forceError=Math.max(...forces.map((f,i)=>Math.abs(f-r.contacts[i].normalN)));
  if(compressionError<=1e-10&&positionError<=1e-9&&forceError<=1e-5){
   if(actual.some((c,i)=>{const t=contacts[i],f=r.contacts[i];return !num(c.compressionM,-10,t.maxCompressionM)||Math.max(0,c.compressionM)*t.stiffnessNpm>t.maxNormalN||!num(f.normalN,0,t.maxNormalN)||Math.hypot(f.longitudinalN,f.lateralN)>f.limitN+1e-8;})||middle.some((c,i)=>c.compressionM>contacts[i].maxCompressionM||Math.max(0,c.compressionM)*contacts[i].stiffnessNpm>contacts[i].maxNormalN))return refuse('contact-envelope');
   if(stickCapture&&(middle.some(c=>c.compressionM<=0)||actual.some(c=>c.compressionM<=0)))return refuse('stick-contact-open');
   let maxEndpointSlipMps=0;
   if(stickCapture){for(let i=0;i<contacts.length;i++){const c=contacts[i],g=actual[i];if(!stickIds.has(c.id))continue;const j=buildContactJacobian({...c,normal:g.normal,heading:g.heading,pointColumns:g.pointColumns});maxEndpointSlipMps=Math.max(maxEndpointSlipMps,...j.rows.slice(1).map(row=>Math.abs(dot(row,r.velocity))));}if(maxEndpointSlipMps>1e-8)return refuse('stick-endpoint-slip');}
   let deltaElasticJ=r.deltaElasticJ;
   const receipts=r.contacts.map((f,i)=>{const a=Math.max(0,f.compressionM),b=Math.max(0,actual[i].compressionM);deltaElasticJ+=.5*contacts[i].stiffnessNpm*(b-a)*(b+a);const before=start[i].compressionM>0,after=actual[i].compressionM>0;return {...f,compressionM:actual[i].compressionM,normalRow:plans[i].row,normalRowCorrection:plans[i].correctionNorm,contactBefore:before,contactAfter:after,transition:before===after?'none':after?'recontact':'separation'};});
   const residualJ=r.externalWorkJ-r.deltaKineticJ-deltaElasticJ-r.dampingLossJ-r.slipLossJ-r.brakeLossJ;
   if(!Number.isFinite(residualJ)||Math.abs(residualJ)>1e-7*Math.max(1,r.externalWorkByCoordinateJ.reduce((s,x)=>s+Math.abs(x),0),Math.abs(r.deltaKineticJ),Math.abs(deltaElasticJ),r.dampingLossJ,r.slipLossJ))return refuse('energy-residual');
   let funding={};
   if(source!==undefined){const motorWorkJ=motorIndices.reduce((sum,i)=>sum+r.externalWorkByCoordinateJ[i],0),budget={...source.budget},debit=admitSourceWork(budget,motorWorkJ,dt,source.maxMotorPowerW);if(!debit.accepted)return refuse(debit.reason);funding={...debit,budget,motorWorkJ,otherExternalWorkJ:r.externalWorkJ-motorWorkJ};}
   return {...r,...funding,contacts:receipts,deltaElasticJ,residualJ,geometryIterations:iteration,linearSolves,matrixEliminations,maxCompressionResidualM:compressionError,maxNormalForceResidualN:forceError,...(stickCapture?{stickCapture:true,stickWheelIds:contacts.filter(c=>stickIds.has(c.id)).map(c=>c.id),maxEndpointSlipMps}: {})};
  }
  guess=r.displacement;
 }
 return refuse('geometry-residual');
}

/** Commands through the existing topology and integer source authority.
 * No preallocated spin forces, no LSD clutch, no world/checkpoint writer. */
export function stepModeratedVehicleContactInterval({system,observeContacts,transmission,source,staticHold=false,stickCapture=false,stickWheelIds}={}){
 check(system&&transmission&&source&&validWorkBudget(source.budget)&&system.durationS===transmission.durationS,'moderated interval');
 const allocation=allocateWheelTorques(transmission);if(!allocation.accepted)return allocation;
 const {contacts,externalForce,velocity,massDiagonal}=system;
 check(Array.isArray(contacts)&&contacts.length===allocation.wheels.length&&Array.isArray(externalForce),'moderated contacts');
 const forces=externalForce.slice();
 for(let i=0;i<contacts.length;i++){
  const c=contacts[i],w=transmission.wheels[i],a=allocation.wheels[i],k=c.spinIndex;
  check(c.id===a.id&&Number.isInteger(k)&&forces[k]===0&&velocity[k]===transmission.state.angularRadS[i]&&massDiagonal[k]===w.inertiaKgM2&&c.radiusM===w.radiusM,'moderated wheel identity or preallocated force');
  forces[k]=a.driveTorqueNm;
 }
 check(typeof staticHold==='boolean'&&typeof stickCapture==='boolean'&&!(staticHold&&stickCapture)&&(stickWheelIds===undefined||stickCapture),'static or stick selection');
 const input={system:{...system,externalForce:forces},observeContacts,source,brakeTorqueNm:allocation.wheels.map(w=>w.brakeCapacityNm),stickCapture,stickWheelIds};
 if(staticHold&&(transmission.driveTorqueNm!==0||transmission.state.speedMps!==0||!input.brakeTorqueNm.some(x=>x>0)))return refuse('static-command');
 const r=staticHold?holdStaticContactInterval(input):solveEvolvingContactInterval(input);
 return r.accepted?{...r,allocation:allocation.wheels}:r;
}

/** Find a static equilibrium candidate in the current affine contact model.
 * No velocity capture, time advance or state mutation. Optional relaxation
 * coordinates are an initialization/design query, not a physical transition.
 * Minimum-norm tangent/brake solution; refusal is not proof of infeasibility.
 */
export function solveStaticContactEquilibrium({system,brakeTorqueNm,relaxCoordinates=[]}={}){
 const {massDiagonal:mass,velocity,externalForce,contacts,springs=[]}=system??{},n=mass?.length;
 check(Number.isInteger(n)&&n>=1&&n<=32&&vec(mass,n,1e-3,1e7)&&vec(velocity,n,-1e5,1e5)&&vec(externalForce,n,-1e8,1e8)&&Array.isArray(contacts)&&contacts.length>=1&&contacts.length<=16&&Array.isArray(springs)&&springs.length<=32&&vec(brakeTorqueNm,contacts.length,0,1e7),'static system');
 if(velocity.some(v=>v!==0))return refuse('static-moving');
 const spins=Array.from(contacts,c=>c?.spinIndex),ids=new Set();
 check(spins.every(i=>Number.isInteger(i)&&i>=0&&i<n)&&new Set(spins).size===spins.length&&Array.isArray(relaxCoordinates)&&relaxCoordinates.length<=n&&new Set(relaxCoordinates).size===relaxCoordinates.length&&relaxCoordinates.every(i=>Number.isInteger(i)&&i>=0&&i<n&&!spins.includes(i)),'static coordinates');
 const elastic=(c,row,unilateral)=>{check(typeof c.id==='string'&&c.id.length>0&&!ids.has(c.id)&&vec(row,n,-1e3,1e3)&&row.some(x=>x!==0)&&num(c.stiffnessNpm,1,1e8)&&num(c.dampingNspm,0,1e7)&&num(c.compressionM,-10,10)&&num(c.maxCompressionM,0,10)&&row.every((v,i)=>!spins.includes(i)||v===0),'static elastic');ids.add(c.id);const min=unilateral?0:c.minCompressionM;check(num(min,-10,c.maxCompressionM),'static compression bounds');return {...c,row,k:c.stiffnessNpm,min};};
 const tires=Array.from(contacts,c=>{const j=buildContactJacobian(c);check(num(c.maxNormalN,0,1e9)&&num(c.friction,0,10),'static friction');return {...elastic(c,j.rows[0],true),rows:j.rows,frame:j.frame};});
 const links=Array.from(springs,c=>elastic(c,c.row,false)),elements=[...tires,...links];
 // The affine relaxation is intentionally restricted to closed contacts.
 if(elements.some(e=>!num(e.compressionM,e.min,e.maxCompressionM))||tires.some(t=>t.compressionM<=0||t.k*t.compressionM>t.maxNormalN))return refuse('static-contact-envelope');
 const base=externalForce.map((f,i)=>elements.reduce((sum,e)=>sum+e.row[i]*e.k*e.compressionM,f));
 const tangent=tires.flatMap(t=>t.rows.slice(1)),brakes=spins.map(i=>mass.map((_,j)=>i===j?1:0)),columns=[...tangent,...brakes],r=relaxCoordinates.length;
 const K=mass.map((_,i)=>relaxCoordinates.map(j=>elements.reduce((sum,e)=>sum+e.k*e.row[i]*e.row[j],0)));
 // Eliminate the elastic equilibrium of the free coordinates, then solve the
 // remaining linear force balance using an orthonormal row basis. No penalty
 // force or tolerance-dependent velocity is introduced.
 let free=[],responses=[];
 if(r){const A=relaxCoordinates.map(i=>K[i]),rhs=[base,...columns].map(col=>relaxCoordinates.map(i=>col[i])),solved=solveSmallLinearMany(A,rhs);if(!solved)return refuse('static-singular-elastic');[free,...responses]=solved;}
 const reducedBase=base.map((f,i)=>f-dot(K[i],free)),reducedColumns=columns.map((col,j)=>col.map((f,i)=>f-dot(K[i],responses[j]??[])));
 const effort=minimumNormRows(mass.map((_,i)=>reducedColumns.map(c=>c[i])),reducedBase.map(x=>-x),(i,scale)=>1e-7*Math.max(1,Math.abs(base[i])/scale));if(!effort)return refuse('static-force-balance');
 const relax=free.map((x,i)=>responses.reduce((sum,row,j)=>sum+row[i]*effort[j],x)),displacement=mass.map(()=>0);relaxCoordinates.forEach((j,i)=>{displacement[j]=relax[i];});
 if(!vec(displacement,n,-.25,.25))return refuse('static-relaxation-envelope');
 const compression=elements.map(e=>e.compressionM-dot(e.row,displacement));
 if(compression.some((c,i)=>!num(c,elements[i].min,elements[i].maxCompressionM))||tires.some((t,i)=>compression[i]<=0||t.k*compression[i]>t.maxNormalN))return refuse('static-contact-envelope');
 const receipts=tires.map((t,i)=>{const normalN=t.k*compression[i],longitudinalN=effort[2*i],lateralN=effort[2*i+1],brakeNm=effort[2*tires.length+i],limitN=t.friction*normalN;return {id:t.id,compressionM:compression[i],normalN,longitudinalN,lateralN,brakeNm,limitN,brakeCapacityNm:brakeTorqueNm[i]};});
 if(receipts.some(c=>Math.hypot(c.longitudinalN,c.lateralN)>c.limitN+1e-9||Math.abs(c.brakeNm)>c.brakeCapacityNm+1e-9))return refuse('static-capacity');
 const residual=externalForce.map((f,i)=>elements.reduce((sum,e,j)=>sum+e.row[i]*e.k*compression[j],f)+columns.reduce((sum,col,j)=>sum+col[i]*effort[j],0));
 const maxForceResidual=Math.max(...residual.map(Math.abs));
 if(!Number.isFinite(maxForceResidual)||maxForceResidual>1e-7*Math.max(1,...externalForce.map(Math.abs),...elements.map((e,i)=>e.k*Math.abs(compression[i]))))return refuse('static-force-balance');
 return {version:1,accepted:true,stationary:relaxCoordinates.length===0,displacement,contacts:receipts,springs:links.map((s,i)=>({id:s.id,compressionM:compression[tires.length+i]})),residual,maxForceResidual,...(r===0?{workJ:0}:{})};
}

// Explicit rest specialization of the same model. Geometry and loads must be
// stationary for the whole interval; the caller owns that guarantee.
function holdStaticContactInterval({system,observeContacts,source,brakeTorqueNm}){
 const n=system.massDiagonal?.length,dt=system.durationS;
 check(Number.isInteger(n)&&n>=1&&n<=32&&num(dt,1e-5,.05)&&num(source.maxMotorPowerW,0,1e10)&&typeof observeContacts==='function','static interval');
 if(!vec(system.velocity,n,0,0))return refuse('static-moving');
 const zero=Array(n).fill(0),observed=observeContacts(zero.slice());if(!observed)return refuse('geometry-domain');
 check(Array.isArray(observed)&&observed.length===system.contacts.length,'static observation');
 const contacts=system.contacts.map((c,i)=>{const g=observed[i];check(g?.id===c.id&&num(g.compressionM,-10,10),'static observation identity');return {...c,normal:g.normal,heading:g.heading,pointColumns:g.pointColumns};});
 const sameVector=(a,b)=>Array.isArray(a)&&Array.isArray(b)&&a.length===b.length&&a.every((x,i)=>x===b[i]);
 if(system.contacts.some((c,i)=>{const g=observed[i];return c.compressionM!==g.compressionM||!sameVector(c.normal,g.normal)||!sameVector(c.heading,g.heading)||!Array.isArray(g.pointColumns)||c.pointColumns.length!==g.pointColumns.length||c.pointColumns.some((col,j)=>!sameVector(col,g.pointColumns[j]));}))return refuse('static-support-changed');
 const certificate=solveStaticContactEquilibrium({system:{...system,contacts},brakeTorqueNm});if(!certificate.accepted)return certificate;
 const budget={...source.budget},debit=admitSourceWork(budget,0,dt,source.maxMotorPowerW);if(!debit.accepted)return refuse(debit.reason);
 const receipts=certificate.contacts.map((r,i)=>{const j=buildContactJacobian(contacts[i]),axes=[j.frame.normal,j.frame.forward,j.frame.lateral],components=[r.normalN,r.longitudinalN,r.lateralN];return {...r,forceN:[0,1,2].map(k=>axes.reduce((sum,a,l)=>sum+a[k]*components[l],0)),normalMps:0,longitudinalSlipMps:0,lateralSlipMps:0,slipLossJ:0,normalRow:j.rows[0],normalRowCorrection:0,contactBefore:true,contactAfter:true,transition:'none'};});
 return {version:1,accepted:true,staticHold:true,velocity:zero.slice(),displacement:zero.slice(),contacts:receipts,springs:certificate.springs.map((r,i)=>({...r,forceN:system.springs[i].stiffnessNpm*r.compressionM,deltaElasticJ:0,dampingLossJ:0})),brakes:receipts.map((r,i)=>({index:contacts[i].spinIndex,capacityNm:r.brakeCapacityNm,torqueNm:r.brakeNm,lossJ:0,stopped:true})),...debit,budget,motorWorkJ:0,otherExternalWorkJ:0,externalWorkByCoordinateJ:zero.slice(),externalWorkJ:0,deltaKineticJ:0,deltaElasticJ:0,dampingLossJ:0,slipLossJ:0,brakeLossJ:0,residualJ:0,iterations:0,geometryIterations:0,linearSolves:0,matrixEliminations:0,maxForceResidual:certificate.maxForceResidual,maxCompressionResidualM:0,maxNormalForceResidualN:0};
}
