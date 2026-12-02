import {performance} from 'node:perf_hooks';
import {cpus} from 'node:os';
import {cinematicaPort as p} from '../cinematica.js';
import {createStabilitasFixture} from './stabilitas-fixture.js';
const s=createStabilitasFixture().event.mechanics,o={durationS:.004,actuationSteps:2,iterations:48,skinM:.001,compiled:true,islands:true,exactSleep:false,topology:p.compileTopology(s),contractions:s.joints.map(j=>({jointId:j.id,positive:.2,negative:0,activationCostW:.1}))};
console.log(JSON.stringify({node:process.version,cpu:cpus()[0]?.model,arch:process.arch,platform:process.platform}));
let reference;for(const kernel of ['reference','scalar','wasm']){for(let i=0;i<5;i++)p.step(s,{...o,kernel});const count=30,t=performance.now(),c=process.cpuUsage();let out;for(let i=0;i<count;i++)out=p.step(s,{...o,kernel});const elapsed=performance.now()-t,cpu=process.cpuUsage(c),x=JSON.stringify(out.state);if(reference===undefined)reference=x;else if(reference!==x)throw Error('kernel state mismatch');console.log(JSON.stringify({kernel,count,meanMs:elapsed/count,meanCpuMs:(cpu.user+cpu.system)/1000/count,rssBytes:process.memoryUsage().rss,maxRSSKiB:process.resourceUsage().maxRSS,work:out.report.work,compilation:out.report.execution.map(e=>e.compilation)}));}

import {createCompilerPopulation} from './compiler-population-fixture.js';
import {compareEfficientiaStates} from '../efficientia.js';
const normalized=o=>{const x=structuredClone(o);delete x.report.execution;delete x.report.work;return x;};
for(const n of [1,2,4,8]){
 const {state,options}=createCompilerPopulation(n);
 const cases=[['reference',{}],['scalar',{kernel:'scalar'}],['wasm',{kernel:'wasm'}],['residual',{kernel:'scalar',jointWarm:true,residual:{minIterations:8,linearMps:1e-4,angularRadps:1e-4,frictionImpulseNs:1e-6}}]];
 let ref=null;
 for(const [mode,settings] of cases){
  const opts={...options,...settings},count=5;for(let i=0;i<2;i++)p.step(state,opts);let out;
  const start=performance.now(),cpu=process.cpuUsage();for(let i=0;i<count;i++)out=p.step(state,opts);const c=process.cpuUsage(cpu),elapsedMs=performance.now()-start;
  if(ref===null)ref=out;const equal=JSON.stringify(normalized(ref))===JSON.stringify(normalized(out)),error=compareEfficientiaStates(ref.state,out.state);
  if(mode!=='residual'&&!equal)throw Error('population exact-mode mismatch '+n+' '+mode);
  const debit=out.state.actuators.reduce((n,a)=>n+a.spentUJ,0);if(debit!==out.report.workUJ||Math.abs(out.report.closureJ)>1e-7)throw Error('population ledger mismatch');
  const es=out.report.execution??[];
  console.log(JSON.stringify({fixture:'population',organisms:n,mobileBodies:n*5,joints:n*4,mode,count,meanMs:elapsedMs/count,meanCpuMs:(c.user+c.system)/1000/count,rssBytes:process.memoryUsage().rss,maxRSSKiB:process.resourceUsage().maxRSS,work:out.report.work,workUJ:debit,closureJ:out.report.closureJ,equal,error,warmAccepted:es.reduce((n,x)=>n+(x.jointWarm?.accepted??0),0),residualStops:es.reduce((n,x)=>n+(x.residual?.stoppedIslands??0),0)}));
 }
}
import {stabilitasPort as st} from '../locomotio-event.js';
let gaitRef=null;
for(const kernel of ['reference','scalar','wasm']){
 let state=createStabilitasFixture(),samples=0;const topology=p.compileTopology(state.event.mechanics),execution={compiled:true,islands:true,exactSleep:false,kernel,topology};
 const start=performance.now(),cpu=process.cpuUsage();while(state.event.completedSteps<4&&state.mode!=='stalled'&&samples<600){state=st.step(state,execution).state;samples++;}
 const elapsedMs=performance.now()-start,c=process.cpuUsage(cpu);if(state.event.completedSteps!==4)throw Error('gait incomplete');
 if(gaitRef===null)gaitRef=JSON.stringify(state);else if(gaitRef!==JSON.stringify(state))throw Error('gait kernel mismatch');
 console.log(JSON.stringify({fixture:'gait',kernel,samples,steps:state.event.completedSteps,physicalS:state.event.mechanics.timeS,elapsedMs,cpuMs:(c.user+c.system)/1000,rssBytes:process.memoryUsage().rss,maxRSSKiB:process.resourceUsage().maxRSS,identical:true}));
}
