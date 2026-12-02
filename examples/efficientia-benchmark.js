import {performance} from 'node:perf_hooks';
import {cpus} from 'node:os';
import {cinematicaPort as cin} from '../cinematica.js';
import {createStabilitasFixture} from './stabilitas-fixture.js';
const s=createStabilitasFixture().event.mechanics,options={durationS:.004,actuationSteps:2,iterations:48,skinM:.001,contractions:s.joints.map(j=>({jointId:j.id,positive:.2,negative:0,activationCostW:.1}))};
const count=30;
console.log(JSON.stringify({node:process.version,cpu:cpus()[0]?.model,arch:process.arch,platform:process.platform}));
for(const compiled of [false,true]){for(let i=0;i<5;i++)cin.step(s,{...options,compiled});let out;const start=performance.now(),cpu=process.cpuUsage();for(let i=0;i<count;i++)out=cin.step(s,{...options,compiled});const c=process.cpuUsage(cpu);console.log(JSON.stringify({compiled,count,meanMs:(performance.now()-start)/count,meanCpuMs:(c.user+c.system)/(1000*count),rssBytes:process.memoryUsage().rss,maxRSSKiB:process.resourceUsage().maxRSS,work:out.report.work,compilation:out.report.execution?.map(x=>x.compilation)}));}
for(const compiled of [false,true]){const o=cin.step(s,{...options,compiled,profile:true});console.log(JSON.stringify({compiled,profile:o.report.execution}));}

const floor={id:'floor',positionM:[0,-.125,0],massKg:1,fixed:true,shape:{kind:'box',halfM:[10,.125,10]},orientation:[1,0,0,0],velocityMps:[0,0,0],angularMomentum:[0,0,0],friction:0,restitution:0};
for(const n of [8,32,64]){
 const bodies=[floor,...Array.from({length:n},(_,i)=>({...floor,id:'b'+i,fixed:false,shape:{kind:'sphere',radiusM:.125},positionM:[(i%8)*.5,.125,Math.floor(i/8)*.5]}))],state=cin.create({gravityMps2:[0,-10,0],bodies,actuators:[]}),opts={durationS:.004,actuationSteps:2,iterations:48,skinM:.001,compiled:true};
 for(const exactSleep of [false,true]){const settings={...opts,islands:exactSleep,exactSleep};for(let i=0;i<2;i++)cin.step(state,settings);let out;const start=performance.now(),cpu=process.cpuUsage();for(let i=0;i<5;i++)out=cin.step(state,settings);const c=process.cpuUsage(cpu);console.log(JSON.stringify({fixture:'loaded-spheres',n,exactSleep,meanMs:(performance.now()-start)/5,meanCpuMs:(c.user+c.system)/5000,rssBytes:process.memoryUsage().rss,maxRSSKiB:process.resourceUsage().maxRSS,work:out.report.work,islands:out.report.execution?.map(e=>e.islands)}));}
}

import {stabilitasPort as st} from '../locomotio-event.js';
let reference=null;
for(const optimized of [false,true]){
 let state=createStabilitasFixture();const execution=optimized?{compiled:true,islands:true,exactSleep:true,topology:cin.compileTopology(state.event.mechanics)}:{};let steps=0,work=0,skips=0;
 const start=performance.now(),cpu=process.cpuUsage();
 while(state.event.completedSteps<4&&state.mode!=='stalled'&&steps<600){const o=st.step(state,execution);state=o.state;work+=o.receipt.solver.work;skips+=(o.receipt.solver.execution??[]).reduce((n,x)=>n+(x.islands?.skippedPasses??0),0);steps++;}
 const elapsedMs=performance.now()-start,c=process.cpuUsage(cpu);
 if(state.event.completedSteps!==4)throw Error('gait incomplete');
 if(reference===null)reference=JSON.stringify(state);else if(JSON.stringify(state)!==reference)throw Error('optimized gait mismatch');
 console.log(JSON.stringify({fixture:'full-gait',optimized,samples:steps,completedSteps:state.event.completedSteps,physicalS:state.event.mechanics.timeS,elapsedMs,cpuMs:(c.user+c.system)/1000,rssBytes:process.memoryUsage().rss,maxRSSKiB:process.resourceUsage().maxRSS,work,skips,identicalToReference:true}));
}
