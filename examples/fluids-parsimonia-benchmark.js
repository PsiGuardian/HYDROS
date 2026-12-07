import {HydrosFluidsPreview3D} from '../fluids-preview3d.js';
import {performance} from 'node:perf_hooks';
import {cpus} from 'node:os';
const cases=[
 {name:'uniform-rest',size:32,steps:24,options:()=>({})},
 {name:'uniform-current',size:32,steps:24,options:n=>({u:new Float64Array(n).fill(.3),v:new Float64Array(n).fill(-.1),marker:new Float64Array(n).fill(.4),acceleration:[0,.02,0]})},
 {name:'uniform-current-heterogeneous-marker',size:32,steps:24,options:n=>({u:new Float64Array(n).fill(.3),marker:Float64Array.from({length:n},(_,k)=>k<n/2?.9:.1)})},
 {name:'stationary-with-obstacles',size:32,steps:24,options:n=>({solid:Uint8Array.from({length:n},(_,k)=>k%97===0?1:0),marker:Float64Array.from({length:n},(_,k)=>k%3/3)})},
 {name:'nonuniform-current',size:16,steps:8,options:n=>({u:Float64Array.from({length:n},(_,k)=>.1*Math.sin(Math.floor(k/16)%16*Math.PI/8)),marker:Float64Array.from({length:n},(_,k)=>k%5/5)})}
];
const median=a=>a.slice().sort((x,y)=>x-y)[Math.floor(a.length/2)];
function execute(c,uniformReduction){const t0=performance.now();const flow=new HydrosFluidsPreview3D({size:c.size,...c.options(c.size**3),uniformReduction});const setupMs=performance.now()-t0;for(let i=0;i<3;i++)flow.step(.015);const start=performance.now();for(let i=0;i<c.steps;i++)flow.step(.015);const stepMs=performance.now()-start;const s0=performance.now(),snapshot=flow.snapshot(),snapshotMs=performance.now()-s0;return {setupMs,stepMs,snapshotMs,work:flow.workReport(),snapshot};}
const rows=[];
for(const c of cases){const samples=[[],[]];for(let i=0;i<5;i++)for(const opt of (i%2?[false,true]:[true,false]))samples[opt?0:1].push(execute(c,opt));const [a,b]=samples.map(s=>({setupMs:median(s.map(x=>x.setupMs)),stepMs:median(s.map(x=>x.stepMs)),snapshotMs:median(s.map(x=>x.snapshotMs)),work:s[0].work,snapshot:s[0].snapshot}));let maxFieldError=0;for(const k of ['u','v','w','marker','pressure'])for(let i=0;i<a.snapshot[k].length;i++)maxFieldError=Math.max(maxFieldError,Math.abs(a.snapshot[k][i]-b.snapshot[k][i]));delete a.snapshot;delete b.snapshot;rows.push({name:c.name,size:c.size,steps:c.steps,optimized:a,dense:b,stepSpeedup:b.stepMs/a.stepMs,maxFieldError});}
console.log(JSON.stringify({runtime:process.version,cpu:cpus()[0]?.model,method:'median of five runs per mode, 3 warmup steps; alternating order, same observation schedule, no snapshots inside timed loop. Setup includes field construction. Owned typed arrays exclude temporary buffers and JS overhead.',rows},null,2));
