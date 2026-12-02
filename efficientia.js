// EFFICIENTIA v1: optional compiled execution and bounded local step-doubling.
import {cinematicaPort as cin} from './cinematica.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS EFFICIENTIA: '+m)};
const num=(x,l,h)=>typeof x==='number'&&Number.isFinite(x)&&x>=l&&x<=h;
const copy=x=>JSON.parse(JSON.stringify(x));
const distance=(a,b)=>Math.hypot(...a.map((x,i)=>x-b[i]));
const angle=(a,b)=>4*Math.asin(Math.min(1,Math.min(distance(a,b),distance(a,b.map(x=>-x)))/2));
const bounds=['positionM','velocityMps','orientationRad','angularMomentumKgM2ps','actuatorDebitUJ'];
export function compareEfficientiaStates(a,b){
 req(a?.version===8&&b?.version===8&&a.bodies.length===b.bodies.length&&a.actuators.length===b.actuators.length&&a.grips.length===b.grips.length,'comparison topology');
 const e={positionM:0,velocityMps:0,orientationRad:0,angularMomentumKgM2ps:0,actuatorDebitUJ:0,discreteAgreement:true};
 for(let i=0;i<a.bodies.length;i++){const x=a.bodies[i],y=b.bodies[i];req(x.id===y.id,'comparison identity');e.positionM=Math.max(e.positionM,distance(x.positionM,y.positionM));e.velocityMps=Math.max(e.velocityMps,distance(x.velocityMps,y.velocityMps));e.orientationRad=Math.max(e.orientationRad,angle(x.orientation,y.orientation));e.angularMomentumKgM2ps=Math.max(e.angularMomentumKgM2ps,distance(x.angularMomentum,y.angularMomentum));}
 for(let i=0;i<a.actuators.length;i++){const x=a.actuators[i],y=b.actuators[i];req(x.body===y.body,'comparison actuator');e.actuatorDebitUJ=Math.max(e.actuatorDebitUJ,Math.abs(x.spentUJ-y.spentUJ));}
 for(let i=0;i<a.grips.length;i++){const x=a.grips[i],y=b.grips[i];req(x.id===y.id,'comparison grip');if(x.status!==y.status||x.reason!==y.reason)e.discreteAgreement=false;}
 return e;
}
export function stepEfficientia(state,options={}){return cin.step(state,{compiled:true,islands:true,exactSleep:true,...options});}
export function adaptiveEfficientiaStep(state,options={},control={}){
 const {maxActuationSteps=16,tolerances}=control,start=options.actuationSteps??1;
 req(Number.isInteger(start)&&start>=1&&start<=64&&Number.isInteger(maxActuationSteps)&&maxActuationSteps>=2*start&&maxActuationSteps<=128,'refinement cap');
 req(tolerances&&bounds.every(k=>num(tolerances[k],0,1e15)),'explicit error tolerances');req(!options.profile,'nondeterministic profiling excluded');
 const topology=options.topology??cin.compileTopology(state),trials=[];let totalWork=0;
 const trial=n=>{const o=stepEfficientia(state,{...options,topology,actuationSteps:n});totalWork+=o.report.work;req(totalWork<=20000000,'aggregate trial work cap');trials.push({actuationSteps:n,work:o.report.work,workUJ:o.report.workUJ});return o;};
 let n=start,coarse=trial(n),lastError=null;
 while(2*n<=maxActuationSteps){
  const fine=trial(2*n),e=compareEfficientiaStates(coarse.state,fine.state);lastError=e;
  if(e.discreteAgreement&&bounds.every(k=>e[k]<=tolerances[k]))return {accepted:true,state:fine.state,report:fine.report,estimator:{model:'endpoint-step-doubling-not-rigorous-error-bound',acceptedActuationSteps:2*n,error:e,totalWork,trials}};
  coarse=fine;n*=2;
 }
 return {accepted:false,state:copy(state),report:null,estimator:{model:'endpoint-step-doubling-not-rigorous-error-bound',reason:'tolerance-not-met',error:lastError,totalWork,trials}};
}
export const efficientiaPort=Object.freeze({version:1,compile:cin.compileTopology,step:stepEfficientia,adaptiveStep:adaptiveEfficientiaStep});
