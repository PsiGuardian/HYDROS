import assert from 'node:assert/strict';
import {HydrosVelocityMoments as M} from '../dispersio.js';
import {HydrosPressureRelaxation as R} from '../fluids-aequilibrium.js';
const n=4096,steps=12,trials=7,dt=.125;
const mass=m=>M.fromUniform(1,m,[1,0,0]);
const interfaces=Array.from({length:n-1},(_,i)=>({a:i,b:i+1,areaM2:1,distanceM:1,mobilityKgPerMPaS:1}));
const volumesM3=new Float64Array(n).fill(1);
const elapsed=start=>{const d=process.cpuUsage(start);return (d.user+d.system)/1000;};
function run(kind,localReduction){
 const states=Array.from({length:n},(_,i)=>mass(kind==='dense'?1+(i%2):1));
 const setup=process.cpuUsage(),s=new R({volumesM3,states,interfaces,pressureSlopePaM3PerKg:1,localReduction}),setupMs=elapsed(setup);
 const begin=process.cpuUsage();if(kind==='local')s.setCell(n/2,mass(2));let examined=0,rechecked=0,transfers=0;
 for(let t=0;t<steps;t++){const w=s.step(dt);examined+=w.examinedInterfaces;rechecked+=w.recheckedInterfaces;transfers+=w.groupedTransfers;}
 const updateMs=elapsed(begin),observation=process.cpuUsage(),final=s.snapshot().map(m=>m?.report()??null),observeMs=elapsed(observation);
 return {setupMs,updateMs,observeMs,totalMs:setupMs+updateMs+observeMs,examined,rechecked,transfers,final};
}
const median=a=>a.sort((x,y)=>x-y)[Math.floor(a.length/2)];
const rows=[];
for(const kind of ['rest','local','dense']){
 run(kind,true);run(kind,false);const values={scan:[],local:[]};
 for(let i=0;i<trials;i++){const a=i%2?run(kind,true):run(kind,false),b=i%2?run(kind,false):run(kind,true);
 const scan=i%2?b:a,local=i%2?a:b;
 assert.deepEqual(scan.final,local.final);
 values.scan.push(scan);values.local.push(local);}
 const stats=xs=>Object.fromEntries(['setupMs','updateMs','observeMs','totalMs','examined','rechecked','transfers'].map(k=>[k,median(xs.map(x=>x[k]))]));
 rows.push({kind,scan:stats(values.scan),local:stats(values.local),scanTrials:values.scan.map(x=>x.totalMs),localTrials:values.local.map(x=>x.totalMs)});
}
console.log(JSON.stringify({n,steps,trials,dt,rows},null,2));
