import {performance} from 'node:perf_hooks';
import {cpus} from 'node:os';
import {cinematicaPort as p} from '../cinematica.js';
import {createStabilitasFixture} from './stabilitas-fixture.js';
const s=createStabilitasFixture().event.mechanics,o={durationS:.004,actuationSteps:2,iterations:48,skinM:.001,compiled:true,islands:true,exactSleep:false,topology:p.compileTopology(s),contractions:s.joints.map(j=>({jointId:j.id,positive:.2,negative:0,activationCostW:.1}))};
console.log(JSON.stringify({node:process.version,cpu:cpus()[0]?.model,arch:process.arch,platform:process.platform}));
let reference;for(const kernel of ['reference','scalar','wasm']){for(let i=0;i<5;i++)p.step(s,{...o,kernel});const count=30,t=performance.now(),c=process.cpuUsage();let out;for(let i=0;i<count;i++)out=p.step(s,{...o,kernel});const elapsed=performance.now()-t,cpu=process.cpuUsage(c),x=JSON.stringify(out.state);if(reference===undefined)reference=x;else if(reference!==x)throw Error('kernel state mismatch');console.log(JSON.stringify({kernel,count,meanMs:elapsed/count,meanCpuMs:(cpu.user+cpu.system)/1000/count,rssBytes:process.memoryUsage().rss,maxRSSKiB:process.resourceUsage().maxRSS,work:out.report.work,compilation:out.report.execution.map(e=>e.compilation)}));}
