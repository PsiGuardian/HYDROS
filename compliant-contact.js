// NORMALIS B: one frozen affine interval, SI generalized coordinates.
// This is not a world/rigid pose integrator or a second vehicle authority.
import {buildContactJacobian} from './contact.js';
import {solveSmallLinear} from './numeric-kernel.js';
const check=(ok,msg)=>{if(!ok)throw new RangeError('HYDROS COMPLIANT CONTACT: '+msg);};
const num=(x,l,h)=>Number.isFinite(x)&&x>=l&&x<=h;
const vec=(x,n,l,h)=>Array.isArray(x)&&x.length===n&&Array.from(x).every(a=>num(a,l,h));
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
const refuse=reason=>({version:1,accepted:false,reason});
/** All elastic rows use compressionRate=-J*v. Contacts are already closed;
 * separation, impacts, moving supports and geometry changes require another
 * interval contract. Tangential slip and normal reaction share one solve. */
export function solveCompliantContactInterval({durationS:dt,massDiagonal:mass,velocity:old,externalForce,contacts,springs=[]}={}){
 const n=mass?.length;
 check(Number.isInteger(n)&&n>=1&&n<=32&&vec(mass,n,1e-3,1e7)&&vec(old,n,-1e5,1e5)&&vec(externalForce,n,-1e8,1e8)&&num(dt,1e-5,.05),'generalized interval');
 check(Array.isArray(contacts)&&contacts.length>=1&&contacts.length<=16&&Array.isArray(springs)&&springs.length<=32,'topology');
 const ids=new Set(),identity=c=>{check(typeof c?.id==='string'&&c.id.length>0&&c.id.length<=64&&!ids.has(c.id),'identity');ids.add(c.id);};
 const elastic=c=>{check(num(c.stiffnessNpm,1,1e8)&&num(c.dampingNspm,0,1e7)&&num(c.minCompressionM,-10,10)&&num(c.maxCompressionM,c.minCompressionM,10)&&num(c.compressionM,c.minCompressionM,c.maxCompressionM),'elastic domain');return {...c,k:c.stiffnessNpm,d:c.dampingNspm,c0:c.compressionM};};
 const tires=Array.from(contacts,c=>{identity(c);const t=elastic({...c,minCompressionM:0});check(t.c0>0&&num(t.maxNormalN,0,1e9)&&num(t.friction,0,10)&&num(t.slipStiffnessNsPerM,1,1e7)&&num(t.lateralStiffnessNsPerM,1,1e7),'contact domain');const j=buildContactJacobian(t);check(j.rows[0].length===n&&j.rows[0].some(x=>x!==0),'normal row');return {...t,frame:j.frame,rows:j.rows,row:j.rows[0]};});
 const links=Array.from(springs,c=>{identity(c);check(vec(c.row,n,-1e3,1e3)&&c.row.some(x=>x!==0),'spring row');return {...elastic(c),row:c.row.slice()};});
 const elements=[...tires,...links],D=mass.map(m=>2*m/dt),A=mass.map((_,i)=>mass.map((_,j)=>i===j?D[i]:0)),base=old.map((v,i)=>D[i]*v+externalForce[i]);
 for(const e of elements){e.coef=e.k*dt/2+e.d;for(let i=0;i<n;i++){base[i]+=e.row[i]*e.k*e.c0;for(let j=0;j<n;j++)A[i][j]+=e.coef*e.row[i]*e.row[j];}}
 // Eliminate the linear normal/suspension block once. Reuse its response to
 // each tangent direction; the remaining nonlinear iteration is local.
 const free=solveSmallLinear(A,base);if(!free)return refuse('singular-elastic-block');
 const tangentRows=tires.flatMap(t=>t.rows.slice(1)),responses=tangentRows.map(row=>solveSmallLinear(A,row));
 if(responses.some(r=>!r))return refuse('singular-tangent-response');
 const force=(t,q)=>{const vn=dot(t.row,q),longSlip=dot(t.rows[1],q),lateralSlip=dot(t.rows[2],q),normalN=t.k*t.c0-t.coef*vn,limitN=t.friction*Math.max(0,normalN),long=-t.slipStiffnessNsPerM*longSlip,lat=-t.lateralStiffnessNsPerM*lateralSlip,length=Math.hypot(long,lat),scale=length>limitN?limitN/length:1;return {normalN,longitudinalN:long*scale,lateralN:lat*scale,normalMps:vn,longitudinalSlipMps:longSlip,lateralSlipMps:lateralSlip,limitN};};
 let q=free.slice(),receipts,iterations=0,residual,forceScale;
 for(;iterations<64;iterations++){
  receipts=tires.map(t=>force(t,q));
  const tangent=receipts.flatMap(r=>[r.longitudinalN,r.lateralN]),target=free.map((v,i)=>responses.reduce((s,r,j)=>s+r[i]*tangent[j],v));
  residual=q.map((v,i)=>dot(A[i],q)-base[i]-tangentRows.reduce((s,row,j)=>s+row[i]*tangent[j],0));
  forceScale=mass.map((_,i)=>Math.max(1,Math.abs(externalForce[i]),...elements.map(e=>Math.abs(e.row[i]*(e.k*e.c0-e.coef*dot(e.row,q)))),...tangentRows.map((row,j)=>Math.abs(row[i]*tangent[j]))));
  if(residual.every((r,i)=>Math.abs(r)<=1e-9*forceScale[i]))break;
  if(!target.every(v=>num(v,-1e5,1e5)))return refuse('velocity-envelope');
  q=target;
 }
 if(iterations===64)return refuse('contact-residual');
 const next=q.map((v,i)=>2*v-old[i]),displacement=q.map(v=>v*dt);
 if(!vec(next,n,-1e5,1e5))return refuse('velocity-envelope');
 const elasticResults=elements.map(e=>{const speed=dot(e.row,q),compressionM=e.c0-speed*dt,forceN=e.k*(e.c0+compressionM)/2-e.d*speed;return {id:e.id,compressionM,forceN,deltaElasticJ:.5*e.k*(compressionM-e.c0)*(compressionM+e.c0),dampingLossJ:e.d*speed*speed*dt};});
 if(elasticResults.some((r,i)=>!num(r.compressionM,elements[i].minCompressionM,elements[i].maxCompressionM)))return refuse('elastic-envelope');
 if(receipts.some((r,i)=>{const t=tires[i],end=elasticResults[i].compressionM,firstN=t.k*t.c0-t.d*dot(t.row,old),lastN=t.k*end-t.d*dot(t.row,next);return !num(r.normalN,0,t.maxNormalN)||!num(firstN,0,t.maxNormalN)||!num(lastN,0,t.maxNormalN)||end<=0||Math.hypot(r.longitudinalN,r.lateralN)>r.limitN+1e-8;}))return refuse('contact-envelope');
 const wheelReceipts=receipts.map((r,i)=>{const t=tires[i],components=[r.normalN,r.longitudinalN,r.lateralN],axes=[t.frame.normal,t.frame.forward,t.frame.lateral];return {...r,id:t.id,compressionM:elasticResults[i].compressionM,forceN:[0,1,2].map(j=>axes.reduce((s,a,k)=>s+a[j]*components[k],0)),slipLossJ:-(r.longitudinalN*r.longitudinalSlipMps+r.lateralN*r.lateralSlipMps)*dt};});
 const externalWorkByCoordinateJ=externalForce.map((f,i)=>f*displacement[i]),externalWorkJ=externalWorkByCoordinateJ.reduce((s,x)=>s+x,0),deltaKineticJ=mass.reduce((s,m,i)=>s+.5*m*(next[i]-old[i])*(next[i]+old[i]),0),deltaElasticJ=elasticResults.reduce((s,r)=>s+r.deltaElasticJ,0),dampingLossJ=elasticResults.reduce((s,r)=>s+r.dampingLossJ,0),slipLossJ=wheelReceipts.reduce((s,r)=>s+r.slipLossJ,0),residualJ=externalWorkJ-deltaKineticJ-deltaElasticJ-dampingLossJ-slipLossJ;
 if(!Number.isFinite(residualJ)||Math.abs(residualJ)>1e-7*Math.max(1,externalWorkByCoordinateJ.reduce((s,x)=>s+Math.abs(x),0),Math.abs(deltaKineticJ),Math.abs(deltaElasticJ),dampingLossJ,slipLossJ)||wheelReceipts.some(r=>r.slipLossJ< -1e-10))return refuse('energy-residual');
 return {version:1,accepted:true,velocity:next,displacement,contacts:wheelReceipts,springs:elasticResults.slice(tires.length),iterations:iterations+1,linearSolves:1+responses.length,maxForceResidual:Math.max(...residual.map(Math.abs)),externalWorkByCoordinateJ,externalWorkJ,deltaKineticJ,deltaElasticJ,dampingLossJ,slipLossJ,residualJ};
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
