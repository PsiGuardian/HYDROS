// MULTITUDO: opt-in native population profile and audited shared island execution.
import {societasPort as soc} from './societas.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS MULTITUDO: '+m)};
export const MULTITUDO_PROFILE='multitudo-v1';
export const multitudoLimits=Object.freeze({members:32,bodies:320,joints:256,contractions:256});
export function stepMultitudo(s,{compiled=true,maxIterations=64,collisionImpulseNs=.1,exactSleep=false,localIterations=true}={}){
 req(s?.world?.populationProfile===MULTITUDO_PROFILE,'population profile required');
 // Keep one authoritative world; native CCD discovers contacts before island assembly.
 const o=soc.step(s,{compiled,maxIterations,collisionImpulseNs,passiveStalled:true,islands:true,localIterations,exactSleep});
 req(o.state.world.populationProfile===MULTITUDO_PROFILE,'profile persistence');
 req(Math.abs(o.report.closureJ)<=1e-7&&Math.hypot(...o.report.momentumResidualKgMps)<=1e-7&&o.report.members.every(m=>Math.hypot(...m.receipt.momentumResidualKgMps)<=1e-7),'conservation audit');
 return {...o,report:{...o.report,populationProfile:MULTITUDO_PROFILE}};
}
export const multitudoPort=Object.freeze({version:1,profile:MULTITUDO_PROFILE,limits:multitudoLimits,step:stepMultitudo});
