// Reproducible same-process baseline vs accelerator comparisons.
// Profile calls are separated from measured runs; no timing metadata in snapshots.
import {performance} from 'node:perf_hooks';
import {cpus} from 'node:os';
import {readFileSync} from 'node:fs';
import {cinematicaPort as p,installNucleusWasm,compareEfficientiaStates,stabilitasPort as st} from '../index.js';
import {createNucleusWorkerPool} from '../nucleus-node.js';
import {createCompilerPopulation} from './compiler-population-fixture.js';
import {createStabilitasFixture} from './stabilitas-fixture.js';
const scalar=readFileSync(new URL('../.nucleus-build/scalar.wasm',import.meta.url)),simd=readFileSync(new URL('../.nucleus-build/simd.wasm',import.meta.url));
installNucleusWasm('nucleus-wasm',scalar);installNucleusWasm('nucleus-simd',simd);
const near=(a,b)=>{if(JSON.stringify(a)!==JSON.stringify(b))throw Error('accelerator reference mismatch');};
const sum=(xs,f)=>xs.reduce((a,x)=>a+f(x),0);
const info={node:process.version,cpu:cpus()[0]?.model,arch:process.arch,platform:process.platform};console.log(JSON.stringify(info));
function profile(state,opts){
 const r=p.step(state,{...opts,profile:true}).report.execution;
 const stages={};for(const e of r)for(const [k,v] of Object.entries(e.profile??{}))stages[k]=(stages[k]??0)+v;
 return {stages,substeps:sum(r,x=>x.actualSteps),axisHits:sum(r,x=>x.accelerator?.axisHits??0),directBytes:sum(r,x=>x.accelerator?.directBytes??0),scans:sum(r,x=>x.accelerator?.compiledScans??0),flights:sum(r,x=>x.accelerator?.compiledFlights??0)};
}
for(const n of [1,2,4,8]){
 const {state,options}=createCompilerPopulation(n),opts={...options,islands:false,exactSleep:false,kernel:'nucleus-simd'};
 const base=p.step(state,opts),fast=p.step(state,{...opts,accelerator:true});near(base.state,fast.state);near(base.report.constraints,fast.report.constraints);
 const count=10,times=[[],[]],cpu=[0,0];let out;
 for(let i=0;i<4;i++){p.step(state,opts);p.step(state,{...opts,accelerator:true});}
 for(let i=0;i<count;i++)for(const accelerator of (i%2?[true,false]:[false,true])){
  const j=Number(accelerator),t=performance.now(),c=process.cpuUsage();out=p.step(state,{...opts,accelerator});const delta=process.cpuUsage(c);times[j].push(performance.now()-t);cpu[j]+=(delta.user+delta.system)/1000;near(out.state,base.state);
 }
 console.log(JSON.stringify({fixture:'population',n,count,baseMs:sum(times[0],x=>x)/count,acceleratedMs:sum(times[1],x=>x)/count,baseCpuMs:cpu[0]/count,acceleratedCpuMs:cpu[1]/count,physicalMs:4,base:profile(state,opts),accelerated:profile(state,{...opts,accelerator:true}),rssBytes:process.memoryUsage().rss,maxRSSKiB:process.resourceUsage().maxRSS}));
}
const {state,options}=createCompilerPopulation(8),opts={...options,islands:false,exactSleep:false,accelerator:true};
let ref=null;
for(const shared of [false,true]){
 const pool=createNucleusWorkerPool({workers:4,mode:'nucleus',shared});
 try{const o={...opts,kernel:'nucleus-parallel'};for(let i=0;i<3;i++)p.step(state,o);let result;
 const count=5,t=performance.now(),cpu=process.cpuUsage();for(let i=0;i<count;i++)result=p.step(state,o);const ms=performance.now()-t,c=process.cpuUsage(cpu);
 if(ref)near(result.state,ref);else ref=result.state;
 console.log(JSON.stringify({fixture:'workers',shared,count,meanMs:ms/count,cpuMs:(c.user+c.system)/1000/count,copiedBytes:sum(result.report.execution,x=>x.nucleus.workerCopiedBytes),sharedBytes:sum(result.report.execution,x=>x.nucleus.workerSharedBytes),rssBytes:process.memoryUsage().rss}));
 }finally{pool.close();}
}
let gaitRef=null;
for(const accelerator of [false,true]){
 let s=createStabilitasFixture(),samples=0;const topology=p.compileTopology(s.event.mechanics),opts={compiled:true,islands:false,exactSleep:false,kernel:'nucleus-simd',accelerator,topology};const t=performance.now(),cpu=process.cpuUsage();
 while(s.event.completedSteps<4&&s.mode!=='stalled'&&samples<600){s=st.step(s,opts).state;samples++;}
 const elapsed=performance.now()-t,c=process.cpuUsage(cpu);if(gaitRef)near(s,gaitRef);else gaitRef=s;
 if(s.event.completedSteps!==4)throw Error('incomplete gait');
 console.log(JSON.stringify({fixture:'gait',accelerator,samples,steps:s.event.completedSteps,physicalS:s.event.mechanics.timeS,elapsedMs:elapsed,cpuMs:(c.user+c.system)/1000,realTimeFactor:s.event.mechanics.timeS*1000/elapsed,rssBytes:process.memoryUsage().rss,energyUJ:s.event.mechanics.actuators.reduce((a,x)=>a+x.spentUJ,0)}));
}
