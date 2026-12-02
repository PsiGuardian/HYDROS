import {performance} from 'node:perf_hooks';
import {cpus} from 'node:os';
import {readFileSync} from 'node:fs';
import {cinematicaPort as p,installNucleusWasm,stabilitasPort as st,createContinuumContext} from '../index.js';
import {createContinuumWasmPool} from '../continuum-node.js';
import {createNucleusWorkerPool} from '../nucleus-node.js';
import {createCompilerPopulation} from './compiler-population-fixture.js';
import {createStabilitasFixture} from './stabilitas-fixture.js';
const bytes=name=>readFileSync(new URL('../.nucleus-build/'+name+'.wasm',import.meta.url));
installNucleusWasm('nucleus-simd',bytes('simd'));
const same=(a,b)=>{if(JSON.stringify(a)!==JSON.stringify(b))throw Error('continuum differential mismatch');};
const sum=(a,f)=>a.reduce((n,x)=>n+f(x),0);
const run=(fn,count)=>{for(let i=0;i<3;i++)fn();const t=performance.now(),c=process.cpuUsage();let out;for(let i=0;i<count;i++)out=fn();const cpu=process.cpuUsage(c);return {out,meanMs:(performance.now()-t)/count,meanCpuMs:(cpu.user+cpu.system)/1000/count};};
console.log(JSON.stringify({node:process.version,cpu:cpus()[0]?.model,arch:process.arch,platform:process.platform}));
for(const n of [1,2,4,8]){
 const {state,options}=createCompilerPopulation(n),opts={...options,islands:false,exactSleep:false,kernel:'nucleus-simd',accelerator:true};
 const base=p.step(state,opts),context=createContinuumContext(),advanced={...opts,continuum:true,continuumContext:context};
 const a=p.step(state,advanced);same(a.state,base.state);same(a.report.constraints,base.report.constraints);
 const count=10,times=[[],[]],cpu=[0,0];
 for(let i=0;i<3;i++){p.step(state,opts);p.step(state,advanced);}
 for(let i=0;i<count;i++)for(const continuum of (i%2?[true,false]:[false,true])){
  const j=Number(continuum),t=performance.now(),c=process.cpuUsage(),out=p.step(state,continuum?advanced:opts),delta=process.cpuUsage(c);
  times[j].push(performance.now()-t);cpu[j]+=(delta.user+delta.system)/1000;same(out.state,base.state);
 }
 const profile=p.step(state,{...advanced,profile:true}).report.execution;
 const stages={};for(const e of profile)for(const [k,v] of Object.entries(e.profile))stages[k]=(stages[k]??0)+v;
 console.log(JSON.stringify({fixture:'population',n,count,baseMs:sum(times[0],x=>x)/count,continuumMs:sum(times[1],x=>x)/count,baseCpuMs:cpu[0]/count,continuumCpuMs:cpu[1]/count,physicalMs:4,stages,satCalls:sum(profile,x=>x.accelerator.continuum.satCalls),clipCalls:sum(profile,x=>x.accelerator.continuum.clipCalls),projectionCalls:sum(profile,x=>x.accelerator.continuum.projectionCalls),axisHits:sum(profile,x=>x.accelerator.continuum.persistentAxisHits),inertiaHits:sum(profile,x=>x.accelerator.continuum.persistentInertiaHits),rssBytes:process.memoryUsage().rss,maxRSSKiB:process.resourceUsage().maxRSS}));
}
const {state,options}=createCompilerPopulation(8),opts={...options,islands:false,exactSleep:false,accelerator:true,kernel:'nucleus-parallel'};
const reference=p.step(state,{...opts,kernel:'nucleus-simd'}).state;
for(const shared of [false,true]){
 const pool=shared?createContinuumWasmPool({workers:4,wasmBytes:bytes('shared')}):createNucleusWorkerPool({workers:4,mode:'nucleus-simd',wasmBytes:bytes('simd')});
 try{const x=run(()=>p.step(state,opts),10);same(x.out.state,reference);const e=x.out.report.execution;
 console.log(JSON.stringify({fixture:'workers',shared,meanMs:x.meanMs,meanCpuMs:x.meanCpuMs,copiedBytes:sum(e,x=>x.nucleus.workerCopiedBytes),sharedBytes:sum(e,x=>x.nucleus.workerSharedBytes),memoryBytes:pool.memoryBytes??null,rssBytes:process.memoryUsage().rss}));
 }finally{pool.close();}
}
for(const target of [4,16]){
 let reference=null;
 for(const continuum of [false,true]){
  let s=createStabilitasFixture(),samples=0;const topology=p.compileTopology(s.event.mechanics),execution={compiled:true,islands:false,exactSleep:false,kernel:'nucleus-simd',accelerator:true,continuum,topology,...(continuum?{continuumContext:createContinuumContext()}:{})};
  const t=performance.now(),c=process.cpuUsage();let reason=null,maxClosureJ=0,maxMomentumResidual=0,paid=0;
  try{while(s.event.completedSteps<target&&s.mode!=='stalled'&&samples<2400){const out=st.step(s,execution);s=out.state;samples++;paid+=out.receipt.workUJ;maxClosureJ=Math.max(maxClosureJ,Math.abs(out.receipt.solver.closureJ));maxMomentumResidual=Math.max(maxMomentumResidual,Math.hypot(...out.receipt.momentumResidualKgMps));}}catch(e){reason=String(e);}
  const elapsedMs=performance.now()-t,cpu=process.cpuUsage(c);if(reference)same(s,reference);else reference=s;
  console.log(JSON.stringify({fixture:'gait',target,continuum,samples,steps:s.event.completedSteps,physicalS:s.event.mechanics.timeS,elapsedMs,cpuMs:(cpu.user+cpu.system)/1000,realTimeFactor:s.event.mechanics.timeS*1000/elapsedMs,paidUJ:paid,mode:s.mode,reason:reason??s.reason??null,maxClosureJ,maxMomentumResidual,rssBytes:process.memoryUsage().rss}));
  if(target===4&&s.event.completedSteps!==4)throw Error('four step gate failed');
 }
}
