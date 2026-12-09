// DYNAMICA: bounded instantaneous generalized response, not a world-stepper.
// Reuses the native contact Jacobian and shared linear algebra; no physical state mutation.
import {buildContactJacobian} from './contact.js';
import {solveSmallLinearMany,solveSmallLinear} from './numeric-kernel.js';
const req=(ok,msg)=>{if(!ok)throw new RangeError('HYDROS COMPOSITE RESPONSE: '+msg);};
const finite=(x,l=-1e12,h=1e12)=>typeof x==='number'&&Number.isFinite(x)&&x>=l&&x<=h;
const vector=(x,n)=>Array.isArray(x)&&x.length===n&&Array.from(x).every(v=>finite(v));
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),mul=(a,k)=>a.map(x=>x*k);
const handles=new WeakMap();
function validateMass(M){
 const n=M?.length;req(Number.isInteger(n)&&n>=1&&n<=32&&M.every(r=>vector(r,n)),'mass matrix');
 const A=M.map(r=>r.slice()),scale=Math.max(...A.flat().map(Math.abs));req(scale>0,'mass scale');
 // Exact symmetry at input; positive-definite check by scaled Cholesky (not a second inverse solver).
 req(A.every((r,i)=>r.every((x,j)=>x===A[j][i])),'symmetric mass matrix');
 const L=Array.from({length:n},()=>Array(n).fill(0));
 for(let i=0;i<n;i++)for(let j=0;j<=i;j++){
  const x=A[i][j]/scale-dot(L[i].slice(0,j),L[j].slice(0,j));
  if(i===j){req(x>1e-12,'positive definite well-conditioned mass matrix');L[i][j]=Math.sqrt(x);}
  else L[i][j]=x/L[j][j];
 }
 return A;
}
/** Contact point columns follow buildContactJacobian (generalized speed coordinates).
 * Mass matrix and contact topology are supplied by the authoritative physical host.
 * No assumed diagonal inertia, no inferred material, no solver step. */
export function buildCompositeContactResponse({massMatrix,contacts}={}){
 const M=validateMass(massMatrix),n=M.length;
 req(Array.isArray(contacts)&&contacts.length>=1&&contacts.length<=32&&contacts.every(c=>c&&typeof c.id==='string'&&c.id.length>0&&c.id.length<=256)&&new Set(contacts.map(c=>c.id)).size===contacts.length,'unique contact IDs');
 const frames=[],rows=[];
 for(const c of contacts){
  const jac=buildContactJacobian(c);req(jac.rows.every(r=>r.length===n),'contact column count');
  frames.push({id:c.id,frame:jac.frame});rows.push(...jac.rows);
 }
 const columns=solveSmallLinearMany(M,rows);req(columns!==null,'mass inverse solve');
 const W=rows.map(r=>columns.map(c=>dot(r,c)));
 req(W.flat().every(x=>Number.isFinite(x)),'finite response');
 const scale=Math.max(1,...W.flat().map(Math.abs));
 req(W.every((r,i)=>r.every((x,j)=>Math.abs(x-W[j][i])<=1e-10*scale)),'response symmetry residual');
 const handle=Object.freeze({version:1,dof:n,contactCount:contacts.length});
 handles.set(handle,{M,rows,columns,W,frames});
 return handle;
}
function data(h){const d=handles.get(h);req(d,'admitted response handle');return d;}
export function observeCompositeContactResponse(handle){
 const {rows,W,frames}=data(handle);
 return structuredClone({version:1,rows,delassus:W,frames,physicalEvaluation:'local-instantaneous-linear-response'});
}
function kinetic(M,v){return .5*dot(v,M.map(r=>dot(r,v)));}
function evaluate(d,v,j){
 const {M,rows,columns,W}=d,n=M.length;
 const delta=Array.from({length:n},(_,i)=>j.reduce((s,x,k)=>s+columns[k][i]*x,0));
 const next=v.map((x,i)=>x+delta[i]),before=rows.map(r=>dot(r,v)),after=rows.map(r=>dot(r,next));
 const kb=kinetic(M,v),ka=kinetic(M,next),work=dot(j,before)+.5*dot(j,W.map(r=>dot(r,j)));
 req([...next,...after,kb,ka,work].every(Number.isFinite),'finite impulse response');
 return {generalizedVelocityBefore:v.slice(),generalizedVelocityAfter:next,contactVelocityBefore:before,contactVelocityAfter:after,
 kineticBeforeJ:kb,kineticAfterJ:ka,kineticChangeJ:ka-kb,impulseWorkJ:work,energyResidualJ:ka-kb-work};
}
/** Caller-declared impulse, normal + forward + lateral per contact.
 * Admissibility is local and instantaneous: no unobserved loads, no prediction of geometry change. */
export function evaluateCompositeContactImpulse(handle,{generalizedVelocity,impulsesNs,friction,maxNormalImpulseNs,maxPositiveWorkJ=0,speedToleranceMps=1e-9,coneToleranceNs=1e-9,energyRelativeTolerance=1e-10}={}){
 const d=data(handle),n=handle.dof,k=handle.contactCount;
 req(vector(generalizedVelocity,n)&&vector(impulsesNs,3*k)&&vector(friction,k)&&friction.every(x=>x>=0&&x<=10)&&vector(maxNormalImpulseNs,k)&&maxNormalImpulseNs.every(x=>x>=0)&&finite(maxPositiveWorkJ,0,1e12)&&finite(speedToleranceMps,0,1e-6)&&finite(coneToleranceNs,0,1e-6)&&finite(energyRelativeTolerance,0,1e-6),'impulse policy');
 const result=evaluate(d,generalizedVelocity,impulsesNs),reasons=[];
 for(let i=0;i<k;i++){
  const [normal,a,b]=impulsesNs.slice(3*i,3*i+3);
  if(normal<0||normal>maxNormalImpulseNs[i])reasons.push({contact:i,reason:'normal-bound'});
  if(Math.hypot(a,b)>friction[i]*normal+coneToleranceNs)reasons.push({contact:i,reason:'friction-cone'});
  if(result.contactVelocityAfter[3*i]<-speedToleranceMps)reasons.push({contact:i,reason:'closing-normal'});
 }
 const energyTol=energyRelativeTolerance*Math.max(1,result.kineticBeforeJ,result.kineticAfterJ,Math.abs(result.impulseWorkJ));
 if(Math.abs(result.energyResidualJ)>energyTol)reasons.push({reason:'energy-residual'});
 if(result.kineticChangeJ>maxPositiveWorkJ+energyTol)reasons.push({reason:'positive-work-budget'});
 return {version:1,accepted:reasons.length===0,reasons,...result,physicalEvaluation:'candidate-local-impulse-not-world-step'};
}
// POTENTIA: bounded KKT search for small convex quadratic candidates.
// Inequalities A*x <= b, all rows normalized for the linear solve. Numerical
// residual checks are not interval certificates; failure is not infeasibility.
function boundedQuadratic(H,g,inequalities,maxActiveSets){
 const n=g.length,scale=Math.max(1e-300,...H.flat().map(Math.abs));
 req(Number.isFinite(scale)&&H.flat().every(Number.isFinite)&&g.every(Number.isFinite),'finite quadratic');
 const Q=H.map(r=>r.map(x=>x/scale)),q=g.map(x=>x/scale);
 req([...q,...Q.flat()].every(Number.isFinite),'scaled quadratic');
 const A=inequalities.map(({row,bound,tolerance})=>{
  const s=Math.max(...row.map(Math.abs))||1;
  return {row:row.map(x=>x/s),bound:bound/s,original:row,b:bound,tolerance};
 });
 req(A.every(a=>a.row.every(Number.isFinite)&&Number.isFinite(a.bound)),'scaled constraint');
 let tested=0,singular=0,exhausted=false;
 function trySet(active){
  if(tested>=maxActiveSets){exhausted=true;return null;}
  tested++;
  const k=active.length,rows=active.map(i=>A[i].row);
  const K=Q.map((r,i)=>[...r,...rows.map(a=>a[i])]);
  K.push(...rows.map(r=>[...r,...Array(k).fill(0)]));
  const result=solveSmallLinear(K,[...q.map(x=>-x),...active.map(i=>A[i].bound)]);
  if(!result||!result.every(Number.isFinite)){singular++;return null;}
  const x=result.slice(0,n),dual=result.slice(n);
  if(A.some(a=>!Number.isFinite(dot(a.original,x))||dot(a.original,x)>a.b+a.tolerance))return null;
  const gradient=Q.map((r,i)=>dot(r,x)+q[i]);
  const reaction=Array.from({length:n},(_,i)=>rows.reduce((s,r,j)=>s+r[i]*dual[j],0));
  const residual=Math.max(...gradient.map((v,i)=>Math.abs(v+reaction[i])));
  const magnitude=Math.max(1,...gradient.map(Math.abs),...reaction.map(Math.abs),...q.map(Math.abs));
  const dualTolerance=1e-10*Math.max(1,...dual.map(Math.abs));
  if(!Number.isFinite(residual)||residual>1e-9*magnitude||dual.some(v=>v < -dualTolerance))return null;
  if(active.some(i=>Math.abs(dot(A[i].original,x)-A[i].b)>A[i].tolerance))return null;
  return {x,active:active.slice(),stationarityResidual:residual};
 }
 function visit(start,left,active){
  if(left===0)return trySet(active);
  for(let i=start;i<=A.length-left&&!exhausted;i++){
   active.push(i);const found=visit(i+1,left-1,active);active.pop();
   if(found)return found;
  }
  return null;
 }
 for(let k=0;k<=Math.min(n,A.length)&&!exhausted;k++){
  const result=visit(0,k,[]);
  if(result)return {...result,work:{activeSets:tested,singularSets:singular},status:'candidate'};
 }
 return {status:exhausted?'search-budget-exhausted':'no-numerically-admitted-kkt-candidate',work:{activeSets:tested,singularSets:singular}};
}
const policyBudget=x=>Number.isSafeInteger(x)&&x>=1&&x<=65536;
const boxConstraints=(lo,hi,tolerance)=>lo.flatMap((l,i)=>{
 const r=lo.map((_,j)=>i===j?1:0);
 return [{row:r,bound:hi[i],tolerance},{row:mul(r,-1),bound:-l,tolerance}];
});

/** POTENTIA: project a target generalized velocity into a declared actuator
 * box and terminal velocity halfspaces. Frozen M, J, force columns and bias.
 * A column maps one actuator unit to a generalized force; units and all
 * constraints are owned by the caller. No contacts or reactions invented.
 * This is a reduced model query, never a world step or a safety certificate. */
export function projectCompositeActuation(handle,{
 generalizedVelocity,generalizedForceColumns,biasGeneralizedForce,
 actionLower,actionUpper,targetVelocity,velocityWeights,commandWeights,
 horizonS,minNormalVelocityMps,velocityConstraints=[],
 speedToleranceMps=1e-9,actionTolerance=1e-9,maxPositiveActuatorWorkJ,
 maxActiveSets=4096
}={}){
 const d=data(handle),n=handle.dof,k=handle.contactCount,m=generalizedForceColumns?.length;
 req(Array.isArray(generalizedForceColumns)&&Number.isInteger(m)&&m>=1&&m<=6&&Array.from(generalizedForceColumns).every(c=>vector(c,n))&&
 vector(generalizedVelocity,n)&&vector(biasGeneralizedForce,n)&&vector(targetVelocity,n)&&
 vector(actionLower,m)&&vector(actionUpper,m)&&actionLower.every((x,i)=>x<=actionUpper[i])&&
 vector(velocityWeights,n)&&velocityWeights.every(x=>x>=0)&&
 vector(commandWeights,m)&&commandWeights.every(x=>x>0)&&finite(horizonS,1e-6,32)&&
 vector(minNormalVelocityMps,k)&&finite(speedToleranceMps,1e-12,1e-6)&&
 finite(actionTolerance,1e-12,1e-6)&&policyBudget(maxActiveSets)&&
 (maxPositiveActuatorWorkJ===undefined||finite(maxPositiveActuatorWorkJ,0,1e12)),'actuation policy');
 req(Array.isArray(velocityConstraints)&&velocityConstraints.length<=8&&Array.from(velocityConstraints).every(c=>
 c&&vector(c.row,n)&&finite(c.min)&&finite(c.max)&&c.min<=c.max),'declared velocity constraints');
 const solved=solveSmallLinearMany(d.M,[biasGeneralizedForce,...generalizedForceColumns]);
 req(solved&&solved.flat().every(Number.isFinite),'actuation mass solve');
 const [bias,...directions]=solved;
 const B=directions.map(r=>mul(r,horizonS)),v0=generalizedVelocity.slice();
 const baseline=v0.map((v,i)=>v+horizonS*bias[i]),error=baseline.map((v,i)=>v-targetVelocity[i]);
 const H=B.map((r,i)=>B.map((s,j)=>r.reduce((sum,v,k)=>sum+(v*s[k])*velocityWeights[k],0)+(i===j?commandWeights[i]:0)));
 const g=B.map(r=>dot(r,error.map((v,i)=>v*velocityWeights[i])));
 const inequalities=boxConstraints(actionLower,actionUpper,actionTolerance);
 const addRange=(row,min,max)=>{
  const response=B.map(c=>dot(row,c)),offset=dot(row,baseline);
  if(min!==null)inequalities.push({row:mul(response,-1),bound:offset-min,tolerance:speedToleranceMps});
  if(max!==null)inequalities.push({row:response,bound:max-offset,tolerance:speedToleranceMps});
 };
 const normalRows=d.rows.filter((_,i)=>i%3===0);
 normalRows.forEach((row,i)=>addRange(row,minNormalVelocityMps[i],null));
 velocityConstraints.forEach(c=>addRange(c.row,c.min,c.max));
 const solvedQP=boundedQuadratic(H,g,inequalities,maxActiveSets);
 if(solvedQP.status!=='candidate')return {version:1,accepted:false,reason:solvedQP.status,work:solvedQP.work,physicalEvaluation:'no-state-change'};
 // Enforce literal actuator caps on the returned command, then independently
 // verify endpoint constraints, work and the kinetic identity.
 const u=solvedQP.x.map((x,i)=>Math.min(actionUpper[i],Math.max(actionLower[i],x)));
 const after=baseline.map((v,i)=>v+u.reduce((s,x,j)=>s+B[j][i]*x,0));
 const a=after.map((v,i)=>(v-v0[i])/horizonS);
 const mean=v0.map((v,i)=>(v+after[i])/2),displacement=mul(mean,horizonS);
 const force=Array.from({length:n},(_,i)=>u.reduce((s,x,j)=>s+generalizedForceColumns[j][i]*x,0));
 const actuatorWorkJ=dot(force,displacement),biasWorkJ=dot(biasGeneralizedForce,displacement);
 // Each actuator's power is affine in time in the frozen model. Integrate
 // positive work separately, without cancelling braking or other actuators.
 const positiveLinearWork=(p0,p1)=>{
  if(p0>=0&&p1>=0)return horizonS*(p0+p1)/2;
  if(p0<=0&&p1<=0)return 0;
  const p=Math.max(p0,p1);return horizonS*p*(p/(Math.abs(p0)+Math.abs(p1)))/2;
 };
 const positiveActuatorWorkJ=u.reduce((sum,x,j)=>sum+positiveLinearWork(
  x*dot(generalizedForceColumns[j],v0),x*dot(generalizedForceColumns[j],after)),0);
 const kineticBeforeJ=kinetic(d.M,v0),kineticAfterJ=kinetic(d.M,after);
 const energyResidualJ=kineticAfterJ-kineticBeforeJ-actuatorWorkJ-biasWorkJ;
 const objective=.5*(dot(after.map((v,i)=>v-targetVelocity[i]),after.map((v,i)=>(v-targetVelocity[i])*velocityWeights[i]))+
 dot(u,u.map((x,i)=>x*commandWeights[i])));
 req([...after,...a,...displacement,...force,actuatorWorkJ,positiveActuatorWorkJ,biasWorkJ,kineticBeforeJ,kineticAfterJ,energyResidualJ,objective].every(Number.isFinite),'finite actuation prediction');
 const reasons=[];
 if(inequalities.some(r=>dot(r.row,u)>r.bound+r.tolerance))reasons.push('terminal-constraint');
 const endNormals=normalRows.map(row=>dot(row,after)),startNormals=normalRows.map(row=>dot(row,v0));
 if(endNormals.some((v,i)=>v<minNormalVelocityMps[i]-speedToleranceMps)||
 velocityConstraints.some(c=>dot(c.row,after)<c.min-speedToleranceMps||dot(c.row,after)>c.max+speedToleranceMps))reasons.push('terminal-velocity');
 const eTol=1e-9*Math.max(1,kineticBeforeJ,kineticAfterJ,Math.abs(actuatorWorkJ),Math.abs(biasWorkJ));
 if(Math.abs(energyResidualJ)>eTol)reasons.push('energy-residual');
 if(maxPositiveActuatorWorkJ!==undefined&&positiveActuatorWorkJ>maxPositiveActuatorWorkJ)reasons.push('actuator-work-budget');
 return {version:1,accepted:reasons.length===0,reasons,actions:u,accelerationDirections:directions,
 acceleration:a,generalizedVelocityBefore:v0,generalizedVelocityAfter:after,generalizedDisplacement:displacement,
 normalVelocityBefore:startNormals,normalVelocityAfter:endNormals,
 normalFloorThroughoutFrozenModel:startNormals.every((v,i)=>v>=minNormalVelocityMps[i]-speedToleranceMps)&&endNormals.every((v,i)=>v>=minNormalVelocityMps[i]-speedToleranceMps),
 actuatorWorkJ,positiveActuatorWorkJ,biasWorkJ,kineticBeforeJ,kineticAfterJ,energyResidualJ,objective,
 activeConstraintIndices:solvedQP.active,stationarityResidual:solvedQP.stationarityResidual,
 work:solvedQP.work,physicalEvaluation:'frozen-constant-force-endpoint-candidate-not-world-step'};
}

/** Plastic, frictionless normal impact with distributed bounded impulses.
 * Additional active upper bounds resolve redundant contact directions.
 * A box-QP optimum
 * is only accepted after the original complementarity and energy checks. */
export function solveCompositeNormalImpact(handle,{
 generalizedVelocity,maxNormalImpulseNs,speedToleranceMps=1e-9,
 energyRelativeTolerance=1e-10,maxActiveSets=65536
}={}){
 const d=data(handle),k=handle.contactCount;
 req(k<=8&&vector(generalizedVelocity,handle.dof)&&vector(maxNormalImpulseNs,k)&&maxNormalImpulseNs.every(x=>x>=0)&&
 finite(speedToleranceMps,1e-12,1e-6)&&finite(energyRelativeTolerance,1e-12,1e-6)&&policyBudget(maxActiveSets),'bounded redundant impact policy');
 const v=d.rows.filter((_,i)=>i%3===0).map(r=>dot(r,generalizedVelocity));
 const W=Array.from({length:k},(_,i)=>Array.from({length:k},(_,j)=>(d.W[3*i][3*j]+d.W[3*j][3*i])/2));
 const q=boundedQuadratic(W,v,boxConstraints(Array(k).fill(0),maxNormalImpulseNs,1e-10),maxActiveSets);
 if(q.status!=='candidate')return {version:1,accepted:false,reason:q.status,work:q.work,physicalEvaluation:'no-state-change'};
 const impulsesNs=q.x.map((x,i)=>Math.max(0,Math.min(x,maxNormalImpulseNs[i]))).flatMap(x=>[x,0,0]);
 const result=evaluate(d,generalizedVelocity,impulsesNs);
 const energyTol=energyRelativeTolerance*Math.max(1,result.kineticBeforeJ,result.kineticAfterJ,Math.abs(result.impulseWorkJ));
 if(v.some((_,i)=>result.contactVelocityAfter[3*i]<-speedToleranceMps||
 (impulsesNs[3*i]>0&&Math.abs(result.contactVelocityAfter[3*i])>speedToleranceMps))||
 result.kineticChangeJ>energyTol||Math.abs(result.energyResidualJ)>energyTol)
 return {version:1,accepted:false,reason:'candidate-fails-impact-complementarity-or-energy',work:q.work,physicalEvaluation:'no-state-change'};
 return {version:1,accepted:true,impulsesNs,activeContactIndices:impulsesNs.flatMap((x,i)=>i%3===0&&x>0?[i/3]:[]),...result,lossJ:Math.max(0,-result.kineticChangeJ),
 work:q.work,physicalEvaluation:'bounded-plastic-frictionless-local-impact-candidate'};
}
