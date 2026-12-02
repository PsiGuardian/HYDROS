// SCALA: audited common-world island budgets and durable partition observations.
import {societasPort as soc} from './societas.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS SCALA: '+m)};
const clone=x=>JSON.parse(JSON.stringify(x));
export const SCALA_PROFILE='scala-v1';
export const scalaLimits=Object.freeze({members:128,bodies:1280,joints:1024,contractions:1024});
export function stepScala(s,{compiled=true,maxIterations=64,collisionImpulseNs=.1,equilibrium=null,localIterations=true,exactSleep=false}={},memory=null){
 req(s?.world?.populationProfile===SCALA_PROFILE,'population profile required');
 req(typeof localIterations==='boolean'&&typeof exactSleep==='boolean'&&(!equilibrium||!exactSleep),'equilibrium/sleep options');
 const signature=JSON.stringify([s.members.map(m=>[m.id,m.bodyIds]),s.world.joints.map(j=>[j.id,j.a,j.b]),s.world.bodies.map(b=>[b.id,b.fixed])]);
 req(memory===null||memory?.version===1&&memory.nextTick===s.tick&&memory.signature===signature&&Array.isArray(memory.partition),'memory context');
 const out=soc.step(s,{compiled,maxIterations,collisionImpulseNs,equilibrium,passiveStalled:true,islands:true,localIterations,exactSleep});
 req(out.state.world.populationProfile===SCALA_PROFILE,'profile persistence');
 req(Math.abs(out.report.closureJ)<=1e-7&&Math.hypot(...out.report.momentumResidualKgMps)<=1e-7&&out.report.members.every(m=>Math.hypot(...m.receipt.momentumResidualKgMps)<=1e-7),'conservation audit');
 const stats=out.report.islandExecution.map(e=>e.islands),partition=stats.at(-1)?.lastPartition??[];
 const attributed=Object.fromEntries(s.members.map(m=>[m.id,0])),owners=new Map(s.members.flatMap(m=>m.bodyIds.map(id=>[id,m.id])));
 let rowPasses=0,work=0;for(const e of out.report.islandExecution){work+=e.work;rowPasses+=e.islands.rowPasses??0;for(const [id,n] of Object.entries(e.islands.bodyRowShares??{})){req(owners.has(id),'body attribution');attributed[owners.get(id)]+=n;}}
 req(Math.abs(Object.values(attributed).reduce((a,b)=>a+b,0)-rowPasses)<=Math.max(1e-7,rowPasses*1e-10),'row share audit');
 const previous=memory?.partition??null,same=previous!==null&&JSON.stringify(previous.map(g=>g.bodyIds))===JSON.stringify(partition.map(g=>g.bodyIds));
 return {...out,memory:clone({version:1,nextTick:out.state.tick,signature,partition}),report:{...out.report,scala:{profile:SCALA_PROFILE,work,rowPasses,memberRowPassShares:attributed,partitionAvailable:localIterations,partitionUnchanged:localIterations&&same,partition,internalPartitionChanges:stats.reduce((n,x)=>n+(x.partitionChanges??0),0),model:'row-pass attribution; not measured CPU per member'}}};
}
export const scalaPort=Object.freeze({version:1,profile:SCALA_PROFILE,limits:scalaLimits,step:stepScala});
