import {parentPort,workerData} from 'node:worker_threads';
const {module,memory,stackTop,indexOffset,ready}=workerData;
let x;
try{x=new WebAssembly.Instance(module,{env:{memory}}).exports;x.__stack_pointer.value=stackTop;Atomics.store(ready,0,1);}
catch{Atomics.store(ready,0,-1);}
finally{Atomics.notify(ready,0);}
if(x&&Atomics.load(ready,0)===1)parentPort.on('message',({s,r,n,count,iterations,signal})=>{
 try{if(x.solve_rows(s,n,r,count,iterations,indexOffset)!==0)throw Error('solve refused');Atomics.store(signal,0,1);}
 catch{Atomics.store(signal,0,-1);}
 finally{Atomics.notify(signal,0);}
});
