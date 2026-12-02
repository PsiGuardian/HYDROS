// Node-only bounded synchronous worker pool, explicitly installed by the host.
// A browser must use the serial kernels or a different asynchronous integration.
import {Worker} from 'node:worker_threads';
import {registerNucleusParallel,solvePackedConstraints,installNucleusWasm} from './nucleus-kernel.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS NUCLEUS PARALLEL: '+m)};
const ROW=43,LANES=16;
export function nucleusConstraintComponents(p){
 const parent=Array.from({length:p.n},(_,i)=>i),root=i=>{while(parent[i]!==i){parent[i]=parent[parent[i]];i=parent[i];}return i;},mobile=i=>p.state[6*p.n+i]>0;
 for(let k=0;k<p.m;k++){const a=p.rows[k*ROW],b=p.rows[k*ROW+1];req(mobile(a)||mobile(b),'fixed-only row');if(mobile(a)&&mobile(b)){const x=root(a),y=root(b);if(x!==y)parent[y]=x;}}
 const groups=new Map();
 for(let k=0;k<p.m;k++){const a=p.rows[k*ROW],b=p.rows[k*ROW+1],id=root(mobile(a)?a:b);if(!groups.has(id))groups.set(id,{ids:new Set(),rows:[]});const g=groups.get(id);g.ids.add(a);g.ids.add(b);g.rows.push(k);}
 return [...groups.values()].map(g=>({ids:[...g.ids].sort((a,b)=>a-b),rows:g.rows}));
}
function copyGroup(p,g){
 const n=g.ids.length,m=g.rows.length,state=new Float64Array(new SharedArrayBuffer(n*LANES*8)),rows=new Float64Array(new SharedArrayBuffer(m*ROW*8)),map=new Map(g.ids.map((id,i)=>[id,i]));
 for(let lane=0;lane<LANES;lane++)for(let i=0;i<n;i++)state[lane*n+i]=p.state[lane*p.n+g.ids[i]];
 for(let i=0;i<m;i++){rows.set(p.rows.subarray(g.rows[i]*ROW,(g.rows[i]+1)*ROW),i*ROW);rows[i*ROW]=map.get(rows[i*ROW]);rows[i*ROW+1]=map.get(rows[i*ROW+1]);}
 const bias=p.bias?new Float64Array(new SharedArrayBuffer(m*8*8)):null;
 if(bias)for(let i=0;i<m;i++)bias.set(p.bias.subarray(g.rows[i]*8,(g.rows[i]+1)*8),i*8);
 return {n,m,state,rows,bias,cachedEnergy:p.cachedEnergy};
}
function merge(p,g,q){
 req(q.state.every(Number.isFinite)&&q.rows.every(Number.isFinite)&&(!q.bias||q.bias.every(Number.isFinite)),'nonfinite worker result');
 for(let i=0;i<q.n;i++){const id=g.ids[i],mobile=p.state[6*p.n+id]>0;for(let lane=0;lane<LANES;lane++){const v=q.state[lane*q.n+i],k=lane*p.n+id;
  if(mobile&&lane<6)p.state[k]=v;else req(v===p.state[k],'immutable body coefficient');}}
 for(let i=0;i<q.m;i++){const k=g.rows[i]*ROW,j=i*ROW;for(let lane=2;lane<ROW;lane++)if(lane>=18&&lane<=24)p.rows[k+lane]=q.rows[j+lane];else req(p.rows[k+lane]===q.rows[j+lane],'immutable row coefficient');
  if(q.bias){const a=g.rows[i]*8,b=i*8;for(let k=0;k<6;k++)req(p.bias[a+k]===q.bias[b+k],'immutable equilibrium target');req(q.bias[b+6]>=p.bias[a+6],'equilibrium debit');p.bias[a+6]=q.bias[b+6];p.bias[a+7]=q.bias[b+7];}
 }
}
export function createNucleusWorkerPool({workers=2,mode='nucleus',wasmBytes=null,timeoutMs=10000,shared=false}={}){
 req(Number.isInteger(workers)&&workers>=2&&workers<=8&&['nucleus','nucleus-wasm','nucleus-simd'].includes(mode)&&Number.isInteger(timeoutMs)&&timeoutMs>=100&&timeoutMs<=60000&&typeof shared==='boolean'&&(!shared||mode==='nucleus'),'pool options');
 if(mode!=='nucleus'){req(wasmBytes,'trusted wasm bytes required');installNucleusWasm(mode,wasmBytes);}
 const pool=[],workerData={mode,wasmBytes,shared};let closed=false,unregister=null;
 const close=()=>{if(closed)return;closed=true;unregister?.();for(const w of pool)void w.terminate();};
 try{
  for(let i=0;i<workers;i++){const w=new Worker(new URL('./nucleus-worker.js',import.meta.url),{workerData,execArgv:[]});w.on('error',()=>close());w.unref();pool.push(w);}
  unregister=registerNucleusParallel((p,iterations)=>{
   req(!closed,'pool closed');const groups=nucleusConstraintComponents(p);
   if(groups.length<2){solvePackedConstraints(p,iterations,mode);return {islands:groups.length,workerBatches:0,copiedBytes:0,sharedBytes:0};}
   // Fixed bodies may be replicated but never mutated; each mobile body is owned by one group.
   const direct=shared&&p.state.buffer instanceof SharedArrayBuffer&&p.rows.buffer instanceof SharedArrayBuffer&&(!p.bias||p.bias.buffer instanceof SharedArrayBuffer);
   let bytes=0;const tasks=direct?groups.map(g=>g.rows):groups.map(g=>{const q=copyGroup(p,g);bytes+=q.state.byteLength+q.rows.byteLength+(q.bias?.byteLength??0);req(bytes<=128*1024*1024,'shared memory cap');return q;});
   const batchCount=Math.min(workers,tasks.length),batches=Array.from({length:batchCount},()=>[]),loads=Array(batchCount).fill(0);
   // Stable longest-processing-time proxy: joint rows are costlier, and
   // equilibrium rows additionally account for kinetic energy.
   const weights=groups.map(g=>g.rows.reduce((n,k)=>n+(p.rows[k*ROW+2]>=1&&p.rows[k*ROW+2]<=3?(p.bias?8:4):1),0));
   for(const i of groups.map((_,i)=>i).sort((a,b)=>weights[b]-weights[a]||a-b)){const k=loads.indexOf(Math.min(...loads));batches[k].push(tasks[i]);loads[k]+=weights[i];}
   const signals=batches.map(()=>new Int32Array(new SharedArrayBuffer(4)));
   try{for(let i=0;i<batchCount;i++)pool[i].postMessage({tasks:batches[i],iterations,signal:signals[i],...(direct?{packed:p}: {})});
    const deadline=Date.now()+timeoutMs;
    for(const sig of signals){while(Atomics.load(sig,0)===0){const remaining=deadline-Date.now();req(remaining>0&&Atomics.wait(sig,0,0,remaining)!=='timed-out','worker timeout');}req(Atomics.load(sig,0)===1,'worker refused');}
    if(!direct)for(let i=0;i<groups.length;i++)merge(p,groups[i],tasks[i]);
   }catch(e){close();throw e;}
   return {islands:groups.length,workerBatches:batchCount,copiedBytes:2*bytes,sharedBytes:direct?p.state.byteLength+p.rows.byteLength+(p.bias?.byteLength??0):0,batchLoads:loads};
  });
 }catch(e){close();throw e;}
 return Object.freeze({version:1,workers,mode,shared,close});
}
