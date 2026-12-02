import {createHydrosProtocol} from './integration.js';
const handle=createHydrosProtocol();
if(typeof self!=='undefined'&&typeof self.postMessage==='function'){self.onmessage=({data})=>self.postMessage(handle(data))}else{const {parentPort}=await import('node:worker_threads');if(!parentPort)throw Error('worker required');parentPort.on('message',data=>parentPort.postMessage(handle(data)))}
