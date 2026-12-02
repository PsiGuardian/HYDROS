import {parentPort,workerData} from 'node:worker_threads';
import {solvePackedConstraints,installNucleusWasm,solveSharedNucleusRows} from './nucleus-kernel.js';
const {mode,wasmBytes}=workerData;
if(mode!=='nucleus')installNucleusWasm(mode,wasmBytes);
parentPort.on('message',({tasks,iterations,signal,packed})=>{
 try{if(packed){for(const indices of tasks)solveSharedNucleusRows(packed,iterations,indices);}else for(const p of tasks)solvePackedConstraints(p,iterations,mode);Atomics.store(signal,0,1);}
 catch{Atomics.store(signal,0,-1);}
 finally{Atomics.notify(signal,0);}
});
