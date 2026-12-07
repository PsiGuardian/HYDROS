import {HydrosVelocityField as F} from '../dispersio-field.js';
import {HydrosVelocityMoments as M} from '../dispersio.js';
import assert from 'node:assert/strict';
const n=32,N=n**3,steps=1000,trials=5,median=a=>a.sort((x,y)=>x-y)[Math.floor(a.length/2)];
const elapsed=s=>{const d=process.cpuUsage(s);return (d.user+d.system)/1000;};
const edits=Array.from({length:steps},(_,i)=>({x:i%32,y:Math.floor(i/32)%32,z:(i*17)%32,v:[i%5-2,i%7-3,i%3-1]}));
function run(mode,heterogeneous){
 const a=heterogeneous?Float64Array.from({length:3*N},(_,i)=>Math.sin(i*.07)):undefined;
 const start=process.cpuUsage(),f=new F({size:n,mode,velocities:a}),setupMs=elapsed(start),update=process.cpuUsage();
 let r;for(const {x,y,z,v} of edits){f.setVelocity(x,y,z,v);r=f.report();}
 const updateMs=elapsed(update),totalMs=elapsed(start),work=f.workReport(),snapshot=f.snapshot(),c=process.cpuUsage();f.convert(mode==='tree'?'dense':'tree');const conversionMs=elapsed(c);
 assert.deepEqual(f.snapshot(),snapshot);const ref=M.fromSamples(snapshot).report();for(const candidate of [r,f.report()])for(const k of Object.keys(ref)){const x=[ref[k]].flat(),y=[candidate[k]].flat();x.forEach((v,i)=>assert.ok(Math.abs(v-y[i])<1e-9*Math.max(1,Math.abs(v),Math.abs(y[i])),k));}
 return {setupMs,updateMs,totalMs,conversionMs,work,snapshot};
}
const rows=[];for(const heterogeneous of [false,true]){for(const m of ['tree','dense'])run(m,heterogeneous);const samples={tree:[],dense:[]};for(let i=0;i<trials;i++){const r={};for(const m of i%2?['dense','tree']:['tree','dense']){r[m]=run(m,heterogeneous);samples[m].push(r[m]);}assert.deepEqual(r.tree.snapshot,r.dense.snapshot);}const stats=m=>({...Object.fromEntries(['setupMs','updateMs','totalMs','conversionMs'].map(k=>[k,median(samples[m].map(x=>x[k]))])),work:samples[m][0].work});rows.push({heterogeneous,tree:stats('tree'),dense:stats('dense')});}console.log(JSON.stringify({n,steps,trials,rows},null,2));
