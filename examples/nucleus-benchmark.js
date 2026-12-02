import {performance} from 'node:perf_hooks';
import {cpus} from 'node:os';
import {readFileSync} from 'node:fs';
import {cinematicaPort as p,installNucleusWasm,compareEfficientiaStates,stabilitasPort as st} from '../index.js';
import {createCompilerPopulation} from './compiler-population-fixture.js';
import {createStabilitasFixture} from './stabilitas-fixture.js';
for(const [mode,file] of [['nucleus-wasm','scalar'],['nucleus-simd','simd']])installNucleusWasm(mode,readFileSync(new URL('../.nucleus-build/'+file+'.wasm',import.meta.url)));
import {createNucleusWorkerPool} from '../nucleus-node.js';
const pool=createNucleusWorkerPool({workers:4,mode:'nucleus-wasm',wasmBytes:readFileSync(new URL('../.nucleus-build/scalar.wasm',import.meta.url))});
const modes=['scalar','nucleus','nucleus-block','nucleus-wasm','nucleus-simd','nucleus-parallel'];
console.log(JSON.stringify({node:process.version,cpu:cpus()[0]?.model,arch:process.arch,platform:process.platform}));
for(const n of [1,2,4,8]){
 const {state,options}=createCompilerPopulation(n),opts={...options,islands:false,exactSleep:false};let ref=null;
 for(const kernel of modes){for(let i=0;i<3;i++)p.step(state,{...opts,kernel});let out;const count=10,t=performance.now(),cpu=process.cpuUsage();
  for(let i=0;i<count;i++)out=p.step(state,{...opts,kernel});const elapsed=performance.now()-t,c=process.cpuUsage(cpu);
  ref??=out;const error=compareEfficientiaStates(ref.state,out.state),packedBytes=Math.max(0,...out.report.execution.map(x=>x.nucleus?.packedBytes??0));
  if(Math.abs(out.report.closureJ)>1e-7||out.report.workUJ!==out.state.actuators.reduce((n,a)=>n+a.spentUJ,0))throw Error('ledger mismatch');
  console.log(JSON.stringify({fixture:'population',n,kernel,count,meanMs:elapsed/count,meanCpuMs:(c.user+c.system)/1000/count,rssBytes:process.memoryUsage().rss,maxRSSKiB:process.resourceUsage().maxRSS,packedBytes,error,workUJ:out.report.workUJ,closureJ:out.report.closureJ}));
 }
}
let reference=null;
for(const kernel of ['scalar','nucleus-wasm','nucleus-simd','nucleus-block']){
 let s=createStabilitasFixture(),samples=0,reason=null;const start=performance.now(),cpu=process.cpuUsage(),opts={compiled:true,islands:false,exactSleep:false,kernel,topology:p.compileTopology(s.event.mechanics)};
 try{while(s.event.completedSteps<4&&s.mode!=='stalled'&&samples<600){s=st.step(s,opts).state;samples++;}}catch(e){reason=String(e);}
 const elapsed=performance.now()-start,c=process.cpuUsage(cpu);reference??=s;
 console.log(JSON.stringify({fixture:'gait',kernel,samples,steps:s.event.completedSteps,physicalS:s.event.mechanics.timeS,elapsedMs:elapsed,cpuMs:(c.user+c.system)/1000,mode:s.mode,reason:reason??s.reason,direction:st.observe(s).direction,workUJ:s.event.mechanics.actuators.reduce((n,a)=>n+a.spentUJ,0),error:compareEfficientiaStates(reference.event.mechanics,s.event.mechanics),rssBytes:process.memoryUsage().rss}));
}

pool.close();
