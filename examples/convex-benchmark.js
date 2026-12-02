import {performance} from 'node:perf_hooks';
import {cpus} from 'node:os';
import {convexHybridWorldPort as p,convexContactPort as g} from '../index.js';
const vertices=[[-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],[-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]].map(v=>v.map(x=>x*.1)),triangles=[[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[3,7,6],[3,6,2],[0,4,7],[0,7,3],[1,2,6],[1,6,5]];
const shape=g.createShape(vertices,triangles),z=[0,0,0];
const b=(id,positionM,extra={})=>({id,positionM,massKg:1,fixed:false,velocityMps:z,angularMomentum:z,orientation:[1,0,0,0],friction:.5,restitution:0,shape,...extra});
console.log(JSON.stringify({node:process.version,cpu:cpus()[0]?.model,arch:process.arch,platform:process.platform}));
for(const n of [8,32,64])for(const layout of ['sparse','supported']){
 const bodies=Array.from({length:n},(_,i)=>b('b'+i,[i*(layout==='sparse'?1:.25),.1,0]));
 if(layout==='supported')bodies.unshift(b('floor',[n*.125,-.1,0],{fixed:true,shape:{kind:'box',halfM:[n*.125+1,.1,1]}}));
 const s=p.create({gravityMps2:layout==='supported'?[0,-9.81,0]:z,bodies});
 const options={durationS:.005,iterations:32,skinM:.001};let o;for(let i=0;i<2;i++)p.step(s,options);const times=[],cpu=process.cpuUsage();
 for(let i=0;i<5;i++){const start=performance.now();o=p.step(s,options);times.push(performance.now()-start);}
 const c=process.cpuUsage(cpu);console.log(JSON.stringify({layout,n,meanElapsedMs:times.reduce((a,b)=>a+b)/times.length,maxElapsedMs:Math.max(...times),meanCpuMs:(c.user+c.system)/5000,rssBytes:process.memoryUsage().rss,work:o.report.work,steps:o.report.actualSteps,points:o.report.points,closureJ:o.report.closureJ}));
}
