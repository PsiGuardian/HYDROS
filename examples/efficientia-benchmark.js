import {performance} from 'node:perf_hooks';
import {cpus} from 'node:os';
import {cinematicaPort as cin} from '../cinematica.js';
import {createStabilitasFixture} from './stabilitas-fixture.js';
const s=createStabilitasFixture().event.mechanics,options={durationS:.004,actuationSteps:2,iterations:48,skinM:.001,contractions:s.joints.map(j=>({jointId:j.id,positive:.2,negative:0,activationCostW:.1}))};
const count=30;
console.log(JSON.stringify({node:process.version,cpu:cpus()[0]?.model,arch:process.arch,platform:process.platform}));
for(const compiled of [false,true]){for(let i=0;i<5;i++)cin.step(s,{...options,compiled});let out;const start=performance.now(),cpu=process.cpuUsage();for(let i=0;i<count;i++)out=cin.step(s,{...options,compiled});const c=process.cpuUsage(cpu);console.log(JSON.stringify({compiled,count,meanMs:(performance.now()-start)/count,meanCpuMs:(c.user+c.system)/(1000*count),rssBytes:process.memoryUsage().rss,maxRSSKiB:process.resourceUsage().maxRSS,work:out.report.work,compilation:out.report.execution?.map(x=>x.compilation)}));}
for(const compiled of [false,true]){const o=cin.step(s,{...options,compiled,profile:true});console.log(JSON.stringify({compiled,profile:o.report.execution}));}
