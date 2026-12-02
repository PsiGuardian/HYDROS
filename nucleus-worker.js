import {parentPort,workerData} from 'node:worker_threads';
import {solvePackedConstraints,installNucleusWasm} from './nucleus-kernel.js';
const {mode,wasmBytes}=workerData;
if(mode!=='nucleus')installNucleusWasm(mode,wasmBytes);
parentPort.on('message',({tasks,iterations,signal})=>{
 try{for(const p of tasks)solvePackedConstraints(p,iterations,mode);Atomics.store(signal,0,1);}
 catch{Atomics.store(signal,0,-1);}
 finally{Atomics.notify(signal,0);}
});
