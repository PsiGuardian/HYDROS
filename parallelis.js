// PARALLELIS: experimental packed execution of the same SCALA world.
import {societasPort as soc} from './societas.js';
import {cinematicaPort as cin} from './cinematica.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS PARALLELIS: '+m)};
export function stepParallelis(s,{parallel=true,accelerator=true,maxIterations=64,collisionImpulseNs=.1,equilibrium=null,topology=null}={}){
 req(s?.world?.populationProfile==='scala-v1'&&typeof parallel==='boolean'&&typeof accelerator==='boolean','SCALA profile and options');
 const handle=topology??cin.compileTopology(s.world);
 const out=soc.step(s,{compiled:true,maxIterations,collisionImpulseNs,equilibrium,passiveStalled:true,kernel:parallel?'nucleus-parallel':'nucleus',accelerator,topology:handle});
 req(Math.abs(out.report.closureJ)<=1e-7&&Math.hypot(...out.report.momentumResidualKgMps)<=1e-7&&out.report.members.every(m=>Math.hypot(...m.receipt.momentumResidualKgMps)<=1e-7),'conservation audit');
 const n=out.report.packedExecution.map(x=>x.nucleus);
 return {...out,report:{...out.report,parallelis:{parallel,workerBatches:n.reduce((a,x)=>a+x.workerBatches,0),parallelIslands:n.reduce((a,x)=>a+x.parallelIslands,0),copiedBytes:n.reduce((a,x)=>a+x.workerCopiedBytes,0),sharedBytes:n.reduce((a,x)=>a+x.workerSharedBytes,0),maxBatchLoad:Math.max(0,...n.map(x=>x.maxBatchLoad??0)),packedBytes:Math.max(0,...n.map(x=>x.packedBytes)),work:out.report.packedExecution.reduce((a,x)=>a+x.work,0)}}};
}
export const parallelisPort=Object.freeze({version:1,step:stepParallelis});
