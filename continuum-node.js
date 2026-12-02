// Experimental Node-only shared WebAssembly backend. One memory, distinct stacks
// and index regions, and exclusive ownership of all mutable mobile endpoints.
import {Worker} from 'node:worker_threads';
import {registerNucleusParallel} from './nucleus-kernel.js';
import {nucleusConstraintComponents} from './nucleus-node.js';
const req=(x,m)=>{if(!x)throw RangeError('HYDROS CONTINUUM SHARED: '+m)};
const PAGE=65536,STACK=PAGE*2,INDEX_BYTES=400000,align=n=>Math.ceil(n/8)*8;
export function createContinuumWasmPool({workers=2,wasmBytes,timeoutMs=10000}={}){
 req(Number.isInteger(workers)&&workers>=2&&workers<=8&&wasmBytes&&Number.isInteger(timeoutMs)&&timeoutMs>=100&&timeoutMs<=60000,'pool options');
 const module=new WebAssembly.Module(wasmBytes),memory=new WebAssembly.Memory({initial:1024,maximum:1024,shared:true});
 const main=new WebAssembly.Instance(module,{env:{memory}}).exports;
 req(typeof main.solve_rows==='function'&&typeof main.solve==='function'&&main.__stack_pointer instanceof WebAssembly.Global&&Number.isInteger(main.__heap_base?.value),'shared wasm ABI');
 // Leave the main instance's original stack untouched. All worker stacks grow
 // downward within disjoint reserved 128 KiB regions, above the static heap.
 const base=align(main.__heap_base.value),indexBase=base+workers*STACK,dataBase=align(indexBase+workers*INDEX_BYTES);
 req(dataBase<memory.buffer.byteLength,'workspace layout');
 const pool=[];let closed=false,unregister=null;
 const close=()=>{if(closed)return;closed=true;unregister?.();for(const w of pool)void w.terminate();};
 const alloc=(sn,rn)=>{req(!closed&&dataBase+8*(sn+rn)<=memory.buffer.byteLength,'shared workspace cap');return {state:new Float64Array(memory.buffer,dataBase,sn),rows:new Float64Array(memory.buffer,dataBase+sn*8,rn)};};
 try{
  // Worker initialization barrier before any state is packed or dispatched.
  for(let i=0;i<workers;i++){
   const ready=new Int32Array(new SharedArrayBuffer(4)),stackTop=base+(i+1)*STACK,indexOffset=indexBase+i*INDEX_BYTES;
   const w=new Worker(new URL('./continuum-wasm-worker.js',import.meta.url),{workerData:{module,memory,stackTop,indexOffset,ready},execArgv:[]});w.on('error',close);w.unref();pool.push(w);
   if(Atomics.load(ready,0)===0)req(Atomics.wait(ready,0,0,timeoutMs)!=='timed-out','initialization timeout');
   req(Atomics.load(ready,0)===1,'worker initialization refused');
  }
  unregister=registerNucleusParallel((p,iterations)=>{
   req(!closed&&p.state.buffer instanceof SharedArrayBuffer&&p.state.byteOffset===dataBase&&p.rows.byteOffset===dataBase+p.state.byteLength,'shared workspace requires accelerator');
   const groups=nucleusConstraintComponents(p),s=p.state.byteOffset,r=p.rows.byteOffset;
   if(groups.length<2){req(main.solve(s,p.n,r,p.m,iterations)===0,'serial solve refused');return {islands:groups.length,workerBatches:0,copiedBytes:0,sharedBytes:0};}
   const count=Math.min(workers,groups.length),batches=Array.from({length:count},()=>[]);
   // Each task maintains original native row order within its component.
   groups.forEach((g,i)=>batches[i%count].push(...g.rows));
   const signals=batches.map(()=>new Int32Array(new SharedArrayBuffer(4)));
   try{
    for(let i=0;i<count;i++){
     req(batches[i].length<=INDEX_BYTES/4,'row index capacity');
     new Uint32Array(memory.buffer,indexBase+i*INDEX_BYTES,batches[i].length).set(batches[i]);
     pool[i].postMessage({s,r,n:p.n,count:batches[i].length,iterations,signal:signals[i]});
    }
    const deadline=Date.now()+timeoutMs;
    for(const sig of signals){while(Atomics.load(sig,0)===0){const remaining=deadline-Date.now();req(remaining>0&&Atomics.wait(sig,0,0,remaining)!=='timed-out','worker timeout');}req(Atomics.load(sig,0)===1,'worker solve refused');}
   }catch(e){close();throw e;}
   return {islands:groups.length,workerBatches:count,copiedBytes:0,sharedBytes:p.state.byteLength+p.rows.byteLength};
  },alloc);
 }catch(e){close();throw e;}
 return Object.freeze({version:1,workers,memoryBytes:memory.buffer.byteLength,close});
}
